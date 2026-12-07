use std::collections::VecDeque;

use crate::design::{ActuatorDesign, ValidationReport, validate_design};

use super::analytics::{PerformanceSummary, analyze_performance_with_report};
use super::kinematics::{AssemblyPose, motor_angle_for_output_angle, solve_assembly_kinematics};

/// Smooth C^1 cosine ramp-in duration (seconds) when starting or switching into Sine Tracking.
const SINE_RAMP_IN_S: f32 = 0.20;
const VISCOUS_DAMPING_NM_PER_RAD_S: f32 = 0.025;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TestbenchMode {
    KinematicPreview,
    StepResponse,
    SineTracking,
    TorquePulse,
}

impl TestbenchMode {
    pub const ALL: [Self; 4] = [
        Self::KinematicPreview,
        Self::StepResponse,
        Self::SineTracking,
        Self::TorquePulse,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::KinematicPreview => "Kinematic Preview",
            Self::StepResponse => "Step Response (PID)",
            Self::SineTracking => "Sine Trajectory",
            Self::TorquePulse => "Stall / Torque Pulse",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimSample {
    pub time_s: f64,
    pub target_deg: f64,
    pub output_deg: f64,
    pub output_rpm: f64,
    pub torque_nm: f64,
    pub current_a: f64,
    pub temp_c: f64,
}

#[derive(Debug, Clone)]
pub struct TestbenchState {
    pub mode: TestbenchMode,
    pub playing: bool,
    pub sim_time_s: f64,

    // Kinematic mode controls
    pub preview_output_rpm: f32,

    // Closed-loop / load parameters
    pub target_angle_deg: f32,
    pub sine_amp_deg: f32,
    pub sine_freq_hz: f32,
    pub kp_nm_per_rad: f32,
    pub kd_nm_per_rad_s: f32,
    pub ki_nm_per_rad: f32,
    pub auto_tune_gains: bool,
    pub load_inertia_kg_m2: f32,
    pub load_torque_nm: f32,
    pub pulse_current_a: f32,
    pub ambient_temp_c: f32,

    // Stateful sine generator & controller integrator (prevents phase jumps & droop)
    pub sine_phase_rad: f32,
    pub sine_center_rad: f32,
    pub sine_elapsed_s: f32,
    integral_err_rad_s: f32,

    // Dynamic states
    pub output_angle_rad: f32,
    pub output_vel_rad_s: f32,
    pub current_a: f32,
    pub id_current_a: f32,
    pub output_torque_nm: f32,
    pub winding_temp_c: f32,

    // Rolling plot buffer (100 Hz, max 1000 samples = 10 s)
    pub history: VecDeque<SimSample>,
    sample_accum_s: f64,
}

impl Default for TestbenchState {
    fn default() -> Self {
        Self {
            mode: TestbenchMode::KinematicPreview,
            playing: false,
            sim_time_s: 0.0,
            preview_output_rpm: 35.0,
            target_angle_deg: 90.0,
            sine_amp_deg: 60.0,
            sine_freq_hz: 0.8,
            kp_nm_per_rad: 50.0,
            kd_nm_per_rad_s: 2.1,
            ki_nm_per_rad: 10.5,
            auto_tune_gains: true,
            load_inertia_kg_m2: 0.015,
            load_torque_nm: 0.0,
            pulse_current_a: 38.0,
            ambient_temp_c: 25.0,
            sine_phase_rad: 0.0,
            sine_center_rad: 0.0,
            sine_elapsed_s: 0.0,
            integral_err_rad_s: 0.0,
            output_angle_rad: 0.0,
            output_vel_rad_s: 0.0,
            current_a: 0.0,
            id_current_a: 0.0,
            output_torque_nm: 0.0,
            winding_temp_c: 25.0,
            history: VecDeque::with_capacity(1024),
            sample_accum_s: 0.0,
        }
    }
}

impl TestbenchState {
    pub fn reset(&mut self) {
        self.sim_time_s = 0.0;
        self.sine_phase_rad = 0.0;
        self.sine_center_rad = 0.0;
        self.sine_elapsed_s = 0.0;
        self.integral_err_rad_s = 0.0;
        self.output_angle_rad = 0.0;
        self.output_vel_rad_s = 0.0;
        self.current_a = 0.0;
        self.id_current_a = 0.0;
        self.output_torque_nm = 0.0;
        self.winding_temp_c = self.ambient_temp_c;
        self.history.clear();
        self.sample_accum_s = 0.0;
    }

    pub fn clear_history_and_clock(&mut self) {
        self.sim_time_s = 0.0;
        self.history.clear();
        self.sample_accum_s = 0.0;
    }

    /// Compute inertia- and torque-scaled PID gains for the active actuator and attached load.
    pub fn tune_gains_for_design(&mut self, report: &ValidationReport, perf: &PerformanceSummary) {
        let j_total = (report.mass.reflected_inertia_kg_m2 + self.load_inertia_kg_m2).max(1e-4);
        let tau_pk = perf.peak_output_torque_nm.max(0.5);
        let wn = (tau_pk / (j_total * 0.6)).sqrt().clamp(18.0, 55.0);
        self.kp_nm_per_rad = (j_total * wn * wn).max(0.1);
        self.kd_nm_per_rad_s = (2.0 * 0.95 * j_total * wn - VISCOUS_DAMPING_NM_PER_RAD_S).max(0.01);
        self.ki_nm_per_rad = (0.12 * wn * self.kd_nm_per_rad_s).max(0.05);
    }

    /// Switch testbench modes safely: clamps speed inside rated envelope, cleans up unwrapped
    /// `KinematicPreview` turns, resets sine ramp/phase + controller integrator, and clears plots.
    pub fn set_mode(&mut self, mode: TestbenchMode, perf: &PerformanceSummary) {
        if self.mode == mode {
            return;
        }
        let prev_mode = self.mode;
        self.mode = mode;

        let max_rad_s = perf.no_load_output_rad_s.max(0.1);
        self.preview_output_rpm = self
            .preview_output_rpm
            .clamp(-perf.no_load_output_rpm, perf.no_load_output_rpm);
        self.output_vel_rad_s = self.output_vel_rad_s.clamp(-max_rad_s, max_rad_s);

        if matches!(
            prev_mode,
            TestbenchMode::KinematicPreview | TestbenchMode::TorquePulse
        ) || self.output_angle_rad.abs() > std::f32::consts::TAU
        {
            self.output_angle_rad = 0.0;
            self.output_vel_rad_s = 0.0;
            self.current_a = 0.0;
            self.id_current_a = 0.0;
            self.output_torque_nm = 0.0;
        }

        self.sine_phase_rad = 0.0;
        self.sine_center_rad = 0.0;
        self.sine_elapsed_s = 0.0;
        self.integral_err_rad_s = 0.0;
        self.clear_history_and_clock();
    }

    /// Evaluate `(target_angle_rad, target_vel_rad_s, target_accel_rad_s2)` for `SineTracking`
    /// using the integrated phase accumulator and smooth C^1 cosine ramp-in.
    pub fn current_sine_reference(&self) -> (f32, f32, f32) {
        let amp = self.sine_amp_deg.to_radians();
        let wf = std::f32::consts::TAU * self.sine_freq_hz.max(0.0);
        let phi = self.sine_phase_rad;
        let (s_phi, c_phi) = phi.sin_cos();

        let (r, dr, ddr) = if self.sine_elapsed_s < SINE_RAMP_IN_S {
            let u = (self.sine_elapsed_s / SINE_RAMP_IN_S).clamp(0.0, 1.0);
            let k = std::f32::consts::PI / SINE_RAMP_IN_S;
            let (sk, ck) = (std::f32::consts::PI * u).sin_cos();
            (0.5 * (1.0 - ck), 0.5 * k * sk, 0.5 * k * k * ck)
        } else {
            (1.0, 0.0, 0.0)
        };

        let pos = self.sine_center_rad + amp * r * s_phi;
        let vel = amp * (dr * s_phi + r * wf * c_phi);
        let accel = amp * (ddr * s_phi + 2.0 * dr * wf * c_phi - r * wf * wf * s_phi);
        (pos, vel, accel)
    }

    pub fn current_target_rad(&self) -> f32 {
        match self.mode {
            TestbenchMode::KinematicPreview | TestbenchMode::TorquePulse => self.output_angle_rad,
            TestbenchMode::StepResponse => self.target_angle_deg.to_radians(),
            TestbenchMode::SineTracking => self.current_sine_reference().0,
        }
    }

    pub fn current_target_vel_rad_s(&self) -> f32 {
        match self.mode {
            TestbenchMode::SineTracking => self.current_sine_reference().1,
            TestbenchMode::KinematicPreview => {
                self.preview_output_rpm * std::f32::consts::TAU / 60.0
            }
            TestbenchMode::StepResponse | TestbenchMode::TorquePulse => 0.0,
        }
    }

    /// Advance dynamics by `dt_s` using adaptive stability-bounded substeps and coupled R(T).
    pub fn step(&mut self, design: &ActuatorDesign, dt_s: f32) {
        if !self.playing || dt_s <= 0.0 {
            return;
        }
        let report = validate_design(design);
        let perf = analyze_performance_with_report(design, &report, self.ambient_temp_c);
        self.step_with_summary(design, &report, &perf, dt_s);
    }

    /// Zero-allocation ODE step using cached `ValidationReport` and `PerformanceSummary`.
    pub fn step_with_summary(
        &mut self,
        design: &ActuatorDesign,
        report: &ValidationReport,
        perf: &PerformanceSummary,
        dt_s: f32,
    ) {
        if !self.playing || dt_s <= 0.0 {
            return;
        }

        let m = &design.motor;
        let ratio = perf.gear_ratio.max(1.0);
        let eff = perf.gearbox_efficiency.clamp(0.5, 0.99);
        let kt_motor = perf.kt_motor_nm_per_a.max(1e-4);
        let kt_out_motoring = kt_motor * ratio * eff;
        let kt_out_regen = kt_motor * ratio / eff;
        let i_peak = m.peak_current_a.max(0.5);
        let tau_pk = (i_peak * kt_out_motoring).max(0.2);
        let j_total = (report.mass.reflected_inertia_kg_m2 + self.load_inertia_kg_m2).max(1e-4);
        let viscous = VISCOUS_DAMPING_NM_PER_RAD_S;

        // Include electromagnetic BEMF damping stiffness b_em = Kt_out * N * Ke / R_ph(T) in h_damp
        // so high-ratio, low-voltage, low-resistance designs cannot limit-cycle across no-load speed.
        let r_curr = m.phase_resistance_at_temp_c(self.winding_temp_c);
        let b_em = (kt_out_motoring * ratio * m.ke_v_per_rad_s()) / r_curr.max(1e-4);
        let h_damp = 0.25 * j_total / (self.kd_nm_per_rad_s.abs() + viscous + b_em).max(1e-3);
        let h_stiff = 0.25 * (j_total / self.kp_nm_per_rad.abs().max(1e-3)).sqrt();
        let h_max = 0.001_f32.min(h_damp).min(h_stiff).max(2e-5);
        let substeps = ((dt_s / h_max).ceil() as usize).clamp(1, 20_000);
        let h = dt_s / substeps as f32;

        let v_rated = perf.no_load_output_rad_s.max(0.1);
        let v_cap = 0.94 * v_rated;
        // Binary search maximum safe speed where 2D FOC braking torque still holds an assisting load
        // with positive deceleration margin (prevents high-load lowering from accelerating past the
        // voltage-circle braking horizon into multi-thousand-RPM runaway).
        let max_brake_torque_at = |vel_out_abs: f32| -> f32 {
            let (iq_lim, _) = m.foc_voltage_current_limit(
                -i_peak,
                vel_out_abs * ratio,
                self.winding_temp_c,
                i_peak,
            );
            iq_lim.abs() * kt_out_regen
        };
        let load_abs = self.load_torque_nm.abs();
        let v_assist = if load_abs <= 0.1 {
            v_cap
        } else {
            let req_brake = load_abs * 1.15 + 0.05 * tau_pk;
            if max_brake_torque_at(0.0) <= req_brake {
                0.04 * v_rated
            } else {
                let (mut lo, mut hi) = (0.0_f32, v_cap);
                for _ in 0..16 {
                    let mid = 0.5 * (lo + hi);
                    if max_brake_torque_at(mid) >= req_brake {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                lo.max(0.04 * v_rated)
            }
        };
        let v_lo = if self.load_torque_nm > 0.1 { -v_assist } else { -v_cap };
        let v_hi = if self.load_torque_nm < -0.1 { v_assist } else { v_cap };

        let tau_net_brake = (max_brake_torque_at(v_assist) - load_abs).clamp(0.3, 0.30 * tau_pk);
        let a_brake = tau_net_brake / j_total;
        let pos_gain = self.kp_nm_per_rad / self.kd_nm_per_rad_s.abs().max(1e-3);
        let e_lin = 0.5 * a_brake / (pos_gain * pos_gain).max(1.0);
        let max_integ = (1.1 * tau_pk) / self.ki_nm_per_rad.abs().max(1e-3);

        // Rough speed-dependent iron/core loss coefficient (scales with electrical frequency^1.5)
        let pole_pairs = m.pole_pairs.max(1) as f32;
        let stator_mass_kg = (report.mass.stator_g * 1e-3).max(0.02);

        for _ in 0..substeps {
            self.sim_time_s += h as f64;
            let temp_c = self.winding_temp_c;

            match self.mode {
                TestbenchMode::KinematicPreview => {
                    let clamped_rpm = self
                        .preview_output_rpm
                        .clamp(-perf.no_load_output_rpm, perf.no_load_output_rpm);
                    let target_vel = clamped_rpm * std::f32::consts::TAU / 60.0;
                    self.output_vel_rad_s = target_vel;
                    self.output_angle_rad += target_vel * h;
                    let drag = self.load_torque_nm + viscous * target_vel;
                    let kt_eff = if drag * target_vel >= 0.0 {
                        kt_out_motoring
                    } else {
                        kt_out_regen
                    };
                    self.current_a = (drag / kt_eff).clamp(-i_peak, i_peak);
                    self.id_current_a = 0.0;
                    self.output_torque_nm = self.current_a * kt_eff;
                }
                TestbenchMode::StepResponse | TestbenchMode::SineTracking => {
                    let (target_rad, target_vel, target_accel) =
                        if self.mode == TestbenchMode::SineTracking {
                            self.sine_elapsed_s += h;
                            self.sine_phase_rad = (self.sine_phase_rad
                                + std::f32::consts::TAU * self.sine_freq_hz.max(0.0) * h)
                                .rem_euclid(std::f32::consts::TAU);
                            self.current_sine_reference()
                        } else {
                            (self.target_angle_deg.to_radians(), 0.0, 0.0)
                        };

                    let err = target_rad - self.output_angle_rad;
                    // Cascaded square-root deceleration law + rated speed ceiling so assisting
                    // loads trigger braking before running past no-load speed.
                    let v_pos = if err.abs() <= e_lin {
                        pos_gain * err
                    } else {
                        (2.0 * a_brake * (err.abs() - 0.5 * e_lin)).sqrt().copysign(err)
                    };
                    let v_cmd = (target_vel + v_pos).clamp(v_lo, v_hi);
                    let vel_err = v_cmd - self.output_vel_rad_s;
                    let tv_clamped = target_vel.clamp(v_lo, v_hi);
                    let ff_torque = j_total * target_accel + viscous * tv_clamped;
                    let cmd_torque = ff_torque
                        + self.kd_nm_per_rad_s * vel_err
                        + self.ki_nm_per_rad * self.integral_err_rad_s;

                    let motoring_cmd = cmd_torque * self.output_vel_rad_s >= 0.0;
                    let kt_cmd = if motoring_cmd {
                        kt_out_motoring
                    } else {
                        kt_out_regen
                    };
                    let cmd_i = (cmd_torque / kt_cmd).clamp(-i_peak, i_peak);

                    // Full 2D (Id <= 0, Iq) FOC voltage-circle current limiting preserves braking
                    // torque above ~70% speed while holding the Id=0 motoring no-load ceiling.
                    let motor_omega = self.output_vel_rad_s * ratio;
                    let (mut actual_i, id_a) =
                        m.foc_voltage_current_limit(cmd_i, motor_omega, temp_c, i_peak);

                    // Cap active regenerative braking power below no-load speed without disarming
                    // overspeed braking above no_load_output_rad_s.
                    if actual_i * self.output_vel_rad_s < 0.0
                        && motor_omega.abs() > 1.0
                        && self.output_vel_rad_s.abs() <= v_rated
                    {
                        let max_regen_power_w = 0.75 * m.bus_voltage_v.max(6.0) * i_peak;
                        let i_regen_bus_cap = (max_regen_power_w
                            / (kt_motor * motor_omega.abs()).max(1e-3))
                        .clamp(0.5, i_peak);
                        actual_i = actual_i.clamp(-i_regen_bus_cap, i_regen_bus_cap);
                    }

                    // Velocity-loop PI conditional anti-windup: integrates vel_err cleanly (holding
                    // assisting/opposing loads without slewing position windup or exceeding v_assist).
                    if (cmd_i - actual_i).abs() < 1e-3 || vel_err * (cmd_i - actual_i) < 0.0 {
                        self.integral_err_rad_s =
                            (self.integral_err_rad_s + vel_err * h).clamp(-max_integ, max_integ);
                    }

                    // Standstill deadband + smooth asymmetric efficiency blend across [-2.0, -0.5] rad/s
                    // avoids stick-slip micro-oscillation when holding static loads at zero speed.
                    let vel_along_i =
                        self.output_vel_rad_s * if actual_i >= 0.0 { 1.0 } else { -1.0 };
                    let regen_frac = ((-vel_along_i - 0.5) / 1.5).clamp(0.0, 1.0);
                    let eff_cur = eff + regen_frac * (1.0 / eff - eff);
                    let em_torque = actual_i * kt_motor * ratio * eff_cur;

                    let denom = 1.0 + (viscous * h) / j_total;
                    let next_vel = (self.output_vel_rad_s
                        + ((em_torque - self.load_torque_nm) / j_total) * h)
                        / denom;
                    self.output_vel_rad_s = next_vel;
                    self.output_angle_rad += self.output_vel_rad_s * h;
                    self.current_a = actual_i;
                    self.id_current_a = id_a;
                    self.output_torque_nm = em_torque;
                }
                TestbenchMode::TorquePulse => {
                    // Locked-rotor / dyno torque pulse respecting SVPWM stall voltage limit at R_ph(T)
                    let i_stall = m.max_motoring_iq_a(0.0, temp_c);
                    let i_cap = i_peak.min(i_stall);
                    let cmd_i = self.pulse_current_a.clamp(-i_cap, i_cap);
                    self.current_a = cmd_i;
                    self.id_current_a = 0.0;
                    self.output_torque_nm = cmd_i * kt_out_motoring;
                    // Rotor held against test dyno with tiny compliance decay
                    self.output_vel_rad_s *= (-20.0 * h).exp();
                }
            }

            // Coupled Thermal ODE: C_th * dT/dt = P_cu(T) + P_fe(omega) - (T - T_amb) / R_th
            let p_cu = m.total_copper_loss_w_at_temp(self.current_a, self.id_current_a, temp_c);
            let elec_hz =
                (self.output_vel_rad_s.abs() * ratio * pole_pairs) / std::f32::consts::TAU;
            // M19 0.35mm core loss ~ 4 W/kg at 400 Hz, B~1.2T -> scales as (f / 400)^1.5
            let p_fe = stator_mass_kg * 4.0 * (elec_hz / 400.0).powf(1.5);
            let r_th = m.thermal_resistance_c_per_w.max(0.1);
            let c_th = m.thermal_capacitance_j_per_c.max(1.0);
            let cooling = (self.winding_temp_c - self.ambient_temp_c) / r_th;
            let d_temp = (p_cu + p_fe - cooling) / c_th;
            self.winding_temp_c = (self.winding_temp_c + d_temp * h).clamp(-40.0, 500.0);

            // Record sample at 100 Hz
            self.sample_accum_s += h as f64;
            if self.sample_accum_s >= 0.01 {
                self.sample_accum_s -= 0.01;
                if self.history.len() >= 1000 {
                    self.history.pop_front();
                }
                self.history.push_back(SimSample {
                    time_s: self.sim_time_s,
                    target_deg: self.current_target_rad().to_degrees() as f64,
                    output_deg: self.output_angle_rad.to_degrees() as f64,
                    output_rpm: (self.output_vel_rad_s * 60.0 / std::f32::consts::TAU) as f64,
                    torque_nm: self.output_torque_nm as f64,
                    current_a: self.current_a as f64,
                    temp_c: self.winding_temp_c as f64,
                });
            }
        }
    }

    pub fn current_kinematic_pose(&self, design: &ActuatorDesign) -> AssemblyPose {
        let motor_angle = motor_angle_for_output_angle(design, self.output_angle_rad);
        solve_assembly_kinematics(design, motor_angle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{DesignPreset, GearboxSpec};

    #[test]
    fn step_response_converges_to_target_and_heats_up() {
        let design = DesignPreset::Qdd36R8.build();
        let mut tb = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 90.0,
            ..Default::default()
        };

        for _ in 0..200 {
            tb.step(&design, 0.01);
        }

        let err_deg = (tb.output_angle_rad.to_degrees() - 90.0).abs();
        assert!(
            err_deg < 2.0,
            "Step response did not converge: err={err_deg} deg"
        );
        assert!(!tb.history.is_empty());

        // Now test TorquePulse heating
        let temp_before = tb.winding_temp_c;
        tb.mode = TestbenchMode::TorquePulse;
        tb.pulse_current_a = 40.0;
        for _ in 0..300 {
            tb.step(&design, 0.01);
        }
        assert!(
            tb.winding_temp_c > temp_before + 1.0,
            "Winding should heat up under 40A torque pulse"
        );
    }

    #[test]
    fn low_inertia_ode_stays_stable_and_models_regen_and_thermal_r_feedback() {
        // 1. Low inertia (j_total ~ 1e-4) with high kd=2.2 and kp=65 stays strictly stable
        let mut d = DesignPreset::Qdd24R6.build();
        d.motor.phase_resistance_ohm = 0.12;
        let mut tb = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 45.0,
            kp_nm_per_rad: 65.0,
            kd_nm_per_rad_s: 2.2,
            load_inertia_kg_m2: 0.0,
            ..Default::default()
        };
        let mut rep = validate_design(&d);
        rep.mass.reflected_inertia_kg_m2 = 1e-4;
        let perf = analyze_performance_with_report(&d, &rep, tb.ambient_temp_c);
        for _ in 0..100 {
            tb.step_with_summary(&d, &rep, &perf, 0.01);
        }
        assert!(tb.output_angle_rad.is_finite() && tb.output_vel_rad_s.is_finite());
        assert!(
            (tb.output_angle_rad.to_degrees() - 45.0).abs() < 5.0,
            "Low-inertia PID step failed to settle stably: {:.2} deg",
            tb.output_angle_rad.to_degrees()
        );

        // 2. Overspeed back-EMF must produce strong negative regenerative braking current
        let mut tb_over = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 360.0,
            output_vel_rad_s: perf.no_load_output_rad_s * 1.4,
            ..Default::default()
        };
        tb_over.step_with_summary(&d, &rep, &perf, 0.002);
        assert!(
            tb_over.current_a < -5.0,
            "Overspeed backdrive must draw strong negative regen braking current, got {:.2} A",
            tb_over.current_a
        );

        // 3. Coupled R(T): higher winding temp increases copper heating at fixed current and lowers stall ceiling
        let i_stall_cold = d.motor.max_motoring_iq_a(0.0, 20.0);
        let i_stall_hot = d.motor.max_motoring_iq_a(0.0, 120.0);
        assert!(
            i_stall_hot < i_stall_cold * 0.80,
            "Hot R(120C) should cut voltage-limited stall current: cold={i_stall_cold:.1}, hot={i_stall_hot:.1}"
        );

        let mut tb_cold = TestbenchState {
            mode: TestbenchMode::TorquePulse,
            playing: true,
            pulse_current_a: 25.0,
            winding_temp_c: 25.0,
            ambient_temp_c: 25.0,
            ..Default::default()
        };
        let mut tb_hot = TestbenchState {
            mode: TestbenchMode::TorquePulse,
            playing: true,
            pulse_current_a: 25.0,
            winding_temp_c: 110.0,
            ambient_temp_c: 110.0,
            ..Default::default()
        };
        tb_cold.step_with_summary(&d, &rep, &perf, 0.1);
        tb_hot.step_with_summary(&d, &rep, &perf, 0.1);
        let dt_cold = tb_cold.winding_temp_c - 25.0;
        let dt_hot = tb_hot.winding_temp_c - 110.0;
        assert!(
            dt_hot > dt_cold * 1.25,
            "Hot winding should experience higher copper heating dT/dt: cold={dt_cold:.4}, hot={dt_hot:.4}"
        );
    }

    #[test]
    fn assisting_load_never_runs_away_past_overspeed() {
        let design = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&design);
        let perf = analyze_performance_with_report(&design, &rep, 25.0);
        let mut tb = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 180.0,
            load_torque_nm: -10.0,
            ..Default::default()
        };
        tb.tune_gains_for_design(&rep, &perf);

        let mut max_rpm = 0.0_f32;
        for _ in 0..300 {
            tb.step_with_summary(&design, &rep, &perf, 0.01);
            let rpm = (tb.output_vel_rad_s.abs() * 60.0) / std::f32::consts::TAU;
            max_rpm = max_rpm.max(rpm);
        }

        assert!(
            max_rpm <= perf.no_load_output_rpm * 1.05,
            "Assisting load caused overspeed runaway: max={max_rpm:.1} RPM vs rated {:.1} RPM",
            perf.no_load_output_rpm
        );
        let err_deg = (tb.output_angle_rad.to_degrees() - 180.0).abs();
        assert!(err_deg < 1.0, "Did not hold position against -10 Nm load: err={err_deg:.2} deg");
    }

    #[test]
    fn high_bemf_stiffness_low_voltage_high_ratio_no_chatter_overspeed() {
        let mut design = DesignPreset::Qdd36C15.build();
        design.motor.bus_voltage_v = 12.0;
        design.motor.kv_rpm_per_v = 60.0;
        design.motor.phase_resistance_ohm = 0.12;
        if let GearboxSpec::Cycloidal(ref mut c) = design.gearbox {
            c.num_lobes = 29;
            c.pin_count = 30;
        }
        let rep = validate_design(&design);
        let perf = analyze_performance_with_report(&design, &rep, 25.0);

        let mut tb = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 180.0,
            load_inertia_kg_m2: 0.0,
            ..Default::default()
        };
        tb.tune_gains_for_design(&rep, &perf);

        let mut max_rpm = 0.0_f32;
        let mut sign_flips = 0_u32;
        let mut prev_i = 0.0_f32;
        for step_idx in 0..400 {
            tb.step_with_summary(&design, &rep, &perf, 0.005);
            let rpm = (tb.output_vel_rad_s.abs() * 60.0) / std::f32::consts::TAU;
            max_rpm = max_rpm.max(rpm);
            if step_idx > 0 && tb.current_a * prev_i < -1.0 {
                sign_flips += 1;
            }
            prev_i = tb.current_a;
        }

        assert!(
            max_rpm <= perf.no_load_output_rpm + 0.6,
            "High-BEMF stiffness caused overspeed: max={max_rpm:.2} vs rated {:.2} RPM",
            perf.no_load_output_rpm
        );
        assert!(sign_flips <= 4, "Bang-bang current chatter detected: {sign_flips} reversals");
        assert!((tb.output_angle_rad.to_degrees() - 180.0).abs() < 2.0);
    }

    #[test]
    fn sine_frequency_change_and_mode_switch_phase_continuity() {
        let design = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&design);
        let perf = analyze_performance_with_report(&design, &rep, 25.0);

        let mut tb = TestbenchState {
            mode: TestbenchMode::KinematicPreview,
            playing: true,
            preview_output_rpm: 150.0,
            ..Default::default()
        };
        for _ in 0..200 {
            tb.step_with_summary(&design, &rep, &perf, 0.01);
        }
        assert!(tb.output_angle_rad.to_degrees() > 1000.0);

        tb.set_mode(TestbenchMode::SineTracking, &perf);
        assert_eq!(tb.output_angle_rad, 0.0);
        assert_eq!(tb.current_target_vel_rad_s(), 0.0);

        tb.sine_amp_deg = 60.0;
        tb.sine_freq_hz = 1.0;
        for _ in 0..100 {
            tb.step_with_summary(&design, &rep, &perf, 0.01);
        }

        let prev_target = tb.current_target_rad();
        tb.sine_freq_hz = 2.0; // live slider frequency change must NOT jump phase!
        tb.step_with_summary(&design, &rep, &perf, 0.01);
        let next_target = tb.current_target_rad();
        let max_expected_delta = 60.0_f32.to_radians() * std::f32::consts::TAU * 2.0 * 0.01 + 1e-3;
        assert!(
            (next_target - prev_target).abs() <= max_expected_delta,
            "Sine frequency change caused discontinuous phase jump: delta={:.4} rad",
            (next_target - prev_target).abs()
        );
    }

    #[test]
    fn sine_tracking_with_feedforward_meets_bandwidth_budget() {
        let design = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&design);
        let perf = analyze_performance_with_report(&design, &rep, 25.0);
        let mut tb = TestbenchState {
            mode: TestbenchMode::SineTracking,
            playing: true,
            sine_amp_deg: 60.0,
            sine_freq_hz: 2.5,
            ..Default::default()
        };
        tb.tune_gains_for_design(&rep, &perf);

        let mut sq_err_sum = 0.0_f64;
        let mut n = 0_usize;
        let mut max_rpm = 0.0_f32;
        for step_idx in 0..250 {
            tb.step_with_summary(&design, &rep, &perf, 0.01);
            let rpm = (tb.output_vel_rad_s.abs() * 60.0) / std::f32::consts::TAU;
            max_rpm = max_rpm.max(rpm);
            if step_idx >= 50 {
                let err_deg = (tb.current_target_rad() - tb.output_angle_rad).to_degrees() as f64;
                sq_err_sum += err_deg * err_deg;
                n += 1;
            }
        }
        let rms_deg = (sq_err_sum / n as f64).sqrt();
        assert!(
            rms_deg < 2.0,
            "Sine tracking RMS lag too large even with feedforward: {rms_deg:.2} deg"
        );
        assert!(max_rpm <= perf.no_load_output_rpm);
    }

    #[test]
    fn step_response_rejects_static_load_with_zero_droop() {
        let design = DesignPreset::Qdd36R8.build();
        let rep = validate_design(&design);
        let perf = analyze_performance_with_report(&design, &rep, 25.0);
        let mut tb = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 90.0,
            load_torque_nm: 10.0,
            ..Default::default()
        };
        tb.tune_gains_for_design(&rep, &perf);

        for _ in 0..250 {
            tb.step_with_summary(&design, &rep, &perf, 0.01);
        }
        let err_deg = (tb.output_angle_rad.to_degrees() - 90.0).abs();
        assert!(err_deg < 0.5, "Static load droop too high: err={err_deg:.2} deg");
    }

    #[test]
    fn step_0_to_90_to_minus_90_with_above_rated_load_never_runs_away() {
        for preset in [DesignPreset::Qdd36R8, DesignPreset::Qdd36C15] {
            let design = preset.build();
            let rep = validate_design(&design);
            let perf = analyze_performance_with_report(&design, &rep, 25.0);
            let high_load = (perf.cont_output_torque_nm * 1.75)
                .min(perf.peak_output_torque_nm * 0.92);

            let mut tb = TestbenchState {
                mode: TestbenchMode::StepResponse,
                playing: true,
                target_angle_deg: 90.0,
                load_torque_nm: high_load,
                ..Default::default()
            };
            tb.tune_gains_for_design(&rep, &perf);

            let mut max_rpm = 0.0_f32;
            for _ in 0..250 {
                tb.step_with_summary(&design, &rep, &perf, 0.01);
                max_rpm = max_rpm.max((tb.output_vel_rad_s.abs() * 60.0) / std::f32::consts::TAU);
            }

            tb.target_angle_deg = -90.0;
            for _ in 0..350 {
                tb.step_with_summary(&design, &rep, &perf, 0.01);
                max_rpm = max_rpm.max((tb.output_vel_rad_s.abs() * 60.0) / std::f32::consts::TAU);
            }

            assert!(
                max_rpm <= perf.no_load_output_rpm,
                "{preset:?} ran away at load {high_load:.1} Nm: max={max_rpm:.1} vs rated {:.1} RPM",
                perf.no_load_output_rpm
            );
            let err_deg = (tb.output_angle_rad.to_degrees() - (-90.0)).abs();
            assert!(
                err_deg < 2.5,
                "{preset:?} failed to settle at -90 deg under {high_load:.1} Nm: end={:.2} deg",
                tb.output_angle_rad.to_degrees()
            );
        }
    }
}
