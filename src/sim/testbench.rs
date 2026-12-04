use std::collections::VecDeque;

use crate::design::{ActuatorDesign, ValidationReport, validate_design};

use super::analytics::{PerformanceSummary, analyze_performance_with_report};
use super::kinematics::{AssemblyPose, motor_angle_for_output_angle, solve_assembly_kinematics};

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
            Self::StepResponse => "Step Response (PD)",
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
    pub load_inertia_kg_m2: f32,
    pub load_torque_nm: f32,
    pub pulse_current_a: f32,
    pub ambient_temp_c: f32,

    // Dynamic states
    pub output_angle_rad: f32,
    pub output_vel_rad_s: f32,
    pub current_a: f32,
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
            kp_nm_per_rad: 65.0,
            kd_nm_per_rad_s: 2.2,
            load_inertia_kg_m2: 0.015,
            load_torque_nm: 0.0,
            pulse_current_a: 38.0,
            ambient_temp_c: 25.0,
            output_angle_rad: 0.0,
            output_vel_rad_s: 0.0,
            current_a: 0.0,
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
        self.output_angle_rad = 0.0;
        self.output_vel_rad_s = 0.0;
        self.current_a = 0.0;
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

    pub fn current_target_rad(&self) -> f32 {
        match self.mode {
            TestbenchMode::KinematicPreview | TestbenchMode::TorquePulse => self.output_angle_rad,
            TestbenchMode::StepResponse => self.target_angle_deg.to_radians(),
            TestbenchMode::SineTracking => {
                self.sine_amp_deg.to_radians()
                    * (std::f32::consts::TAU * self.sine_freq_hz * self.sim_time_s as f32).sin()
            }
        }
    }

    pub fn current_target_vel_rad_s(&self) -> f32 {
        match self.mode {
            TestbenchMode::SineTracking => {
                let omega_f = std::f32::consts::TAU * self.sine_freq_hz;
                self.sine_amp_deg.to_radians() * omega_f * (omega_f * self.sim_time_s as f32).cos()
            }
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
        let j_total = (report.mass.reflected_inertia_kg_m2 + self.load_inertia_kg_m2).max(1e-4);
        let viscous = 0.025_f32;

        // Stability-bounded adaptive substep step size `h`:
        // Require h <= min(1 ms, 0.25 * J / (kd + viscous), 0.25 * sqrt(J / kp))
        // so low-inertia / high-gain PD loops stay strictly stable without divergence.
        let h_damp = 0.25 * j_total / (self.kd_nm_per_rad_s.abs() + viscous).max(1e-3);
        let h_stiff = 0.25 * (j_total / self.kp_nm_per_rad.abs().max(1e-3)).sqrt();
        let h_max = 0.001_f32.min(h_damp).min(h_stiff).max(2e-5);
        let substeps = ((dt_s / h_max).ceil() as usize).clamp(1, 2000);
        let h = dt_s / substeps as f32;

        // Rough speed-dependent iron/core loss coefficient (scales with electrical frequency^1.5)
        let pole_pairs = m.pole_pairs.max(1) as f32;
        let stator_mass_kg = (report.mass.stator_g * 1e-3).max(0.02);

        for _ in 0..substeps {
            self.sim_time_s += h as f64;
            let temp_c = self.winding_temp_c;

            match self.mode {
                TestbenchMode::KinematicPreview => {
                    let target_vel = self.preview_output_rpm * std::f32::consts::TAU / 60.0;
                    self.output_vel_rad_s = target_vel;
                    self.output_angle_rad += target_vel * h;
                    let drag = self.load_torque_nm + viscous * target_vel;
                    let kt_eff = if drag * target_vel >= 0.0 {
                        kt_out_motoring
                    } else {
                        kt_out_regen
                    };
                    self.current_a = (drag / kt_eff).clamp(-i_peak, i_peak);
                    self.output_torque_nm = self.current_a * kt_eff;
                }
                TestbenchMode::StepResponse | TestbenchMode::SineTracking => {
                    let target_rad = self.current_target_rad();
                    let target_vel = self.current_target_vel_rad_s();
                    let err = target_rad - self.output_angle_rad;
                    let vel_err = target_vel - self.output_vel_rad_s;
                    let cmd_torque = self.kp_nm_per_rad * err + self.kd_nm_per_rad_s * vel_err;
                    let motoring_cmd = cmd_torque * self.output_vel_rad_s >= 0.0;
                    let kt_cmd = if motoring_cmd {
                        kt_out_motoring
                    } else {
                        kt_out_regen
                    };
                    let cmd_i = (cmd_torque / kt_cmd).clamp(-i_peak, i_peak);

                    // Exact SVPWM voltage circle at current winding temperature T and motor speed:
                    // Preserves passive overspeed regenerative braking when |E| > V_bus / sqrt(3).
                    let motor_omega = self.output_vel_rad_s * ratio;
                    let (v_imin, v_imax) = m.voltage_limited_iq_bounds(motor_omega, temp_c);
                    let mut i_lo = v_imin.max(-i_peak);
                    let mut i_hi = v_imax.min(i_peak);
                    if i_lo > i_hi {
                        // Overspeed beyond peak current envelope: clamp to voltage-ellipse center
                        let regen_i = (0.5 * (v_imin + v_imax)).clamp(-i_peak, i_peak);
                        i_lo = regen_i;
                        i_hi = regen_i;
                    }
                    let mut actual_i = cmd_i.clamp(i_lo, i_hi);

                    // Cap active regenerative braking power to protect DC bus against overvoltage
                    // (allow up to 0.75 * V_bus * I_peak bus regen while preserving passive overspeed clamping)
                    if actual_i * self.output_vel_rad_s < 0.0 && motor_omega.abs() > 1.0 {
                        let max_regen_power_w = 0.75 * m.bus_voltage_v.max(6.0) * i_peak;
                        let i_regen_bus_cap = (max_regen_power_w
                            / (kt_motor * motor_omega.abs()).max(1e-3))
                        .clamp(0.5, i_peak);
                        // Do not violate passive diode overspeed bound [i_lo, i_hi]
                        let capped = actual_i.clamp(-i_regen_bus_cap, i_regen_bus_cap);
                        actual_i = capped.clamp(i_lo, i_hi);
                    }

                    // Power-flow asymmetric gearbox efficiency:
                    // Motoring (I * omega >= 0) loses friction (tau = I * Kt * N * eta);
                    // Braking/regenerating (I * omega < 0) is assisted by gearbox friction (tau = I * Kt * N / eta).
                    let em_torque = if actual_i * self.output_vel_rad_s >= 0.0 {
                        actual_i * kt_out_motoring
                    } else {
                        actual_i * kt_out_regen
                    };

                    // Semi-implicit velocity step with viscous damping treated implicitly for extra stability
                    let denom = 1.0 + (viscous * h) / j_total;
                    let next_vel = (self.output_vel_rad_s
                        + ((em_torque - self.load_torque_nm) / j_total) * h)
                        / denom;
                    self.output_vel_rad_s = next_vel;
                    self.output_angle_rad += self.output_vel_rad_s * h;
                    self.current_a = actual_i;
                    self.output_torque_nm = em_torque;
                }
                TestbenchMode::TorquePulse => {
                    // Locked-rotor / dyno torque pulse respecting SVPWM stall voltage limit at R_ph(T)
                    let i_stall = m.max_motoring_iq_a(0.0, temp_c);
                    let i_cap = i_peak.min(i_stall);
                    let cmd_i = self.pulse_current_a.clamp(-i_cap, i_cap);
                    self.current_a = cmd_i;
                    self.output_torque_nm = cmd_i * kt_out_motoring - self.load_torque_nm;
                    // Rotor held against test dyno with tiny compliance decay
                    self.output_vel_rad_s *= (-20.0 * h).exp();
                }
            }

            // Coupled Thermal ODE: C_th * dT/dt = P_cu(T) + P_fe(omega) - (T - T_amb) / R_th
            let p_cu = m.copper_loss_w_at_temp(self.current_a, temp_c);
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
    use crate::design::DesignPreset;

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
        // 1. Low inertia (j_total ~ 1e-4) with high kd=2.2 and kp=65 previously diverged immediately (h*kd/J = 22 >> 2)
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
            "Low-inertia PD step failed to settle stably: {:.2} deg",
            tb.output_angle_rad.to_degrees()
        );

        // 2. Overspeed back-EMF must produce negative (passive regenerative braking) current, not 0.0
        let mut tb_over = TestbenchState {
            mode: TestbenchMode::StepResponse,
            playing: true,
            target_angle_deg: 360.0,
            output_vel_rad_s: perf.no_load_output_rad_s * 1.4,
            ..Default::default()
        };
        tb_over.step_with_summary(&d, &rep, &perf, 0.002);
        assert!(
            tb_over.current_a < -0.5,
            "Overspeed backdrive must draw negative regen braking current, got {:.2} A",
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
            ambient_temp_c: 110.0, // Equal ambient so cooling == 0; delta_T isolates pure P_cu(T)!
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
}
