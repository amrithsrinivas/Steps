use std::collections::VecDeque;

use crate::design::{ActuatorDesign, ValidationReport, validate_design};

use super::analytics::{PerformanceSummary, analyze_performance};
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

    /// Advance dynamics by `dt_s` using 1 ms internal substeps for stiff PD stability.
    pub fn step(&mut self, design: &ActuatorDesign, dt_s: f32) {
        if !self.playing || dt_s <= 0.0 {
            return;
        }
        let report = validate_design(design);
        let perf = analyze_performance(design, self.ambient_temp_c);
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

        let ratio = perf.gear_ratio;
        let kt_out = perf.kt_output_nm_per_a.max(1e-4);
        let ke = design.motor.ke_v_per_rad_s();
        let r_ll = design.motor.line_resistance_ohm().max(0.01);
        let v_bus = design.motor.bus_voltage_v;
        let i_peak = design.motor.peak_current_a;
        let j_total = (report.mass.reflected_inertia_kg_m2 + self.load_inertia_kg_m2).max(1e-4);
        let viscous = 0.025_f32;

        let substeps = ((dt_s / 0.001).ceil() as usize).clamp(1, 50);
        let h = dt_s / substeps as f32;

        for _ in 0..substeps {
            self.sim_time_s += h as f64;

            match self.mode {
                TestbenchMode::KinematicPreview => {
                    let target_vel = self.preview_output_rpm * std::f32::consts::TAU / 60.0;
                    self.output_vel_rad_s = target_vel;
                    self.output_angle_rad += target_vel * h;
                    let drag = self.load_torque_nm + viscous * target_vel;
                    self.current_a = (drag / kt_out).clamp(-i_peak, i_peak);
                    self.output_torque_nm = self.current_a * kt_out;
                }
                TestbenchMode::StepResponse | TestbenchMode::SineTracking => {
                    let target_rad = self.current_target_rad();
                    let err = target_rad - self.output_angle_rad;
                    let cmd_torque = self.kp_nm_per_rad * err - self.kd_nm_per_rad_s * self.output_vel_rad_s;
                    let cmd_i = (cmd_torque / kt_out).clamp(-i_peak, i_peak);

                    // Bus voltage limit envelope against back-EMF
                    let motor_omega = self.output_vel_rad_s * ratio;
                    let back_emf = ke * motor_omega;
                    let i_pos_max = ((v_bus - back_emf) / r_ll).max(0.0).min(i_peak);
                    let i_neg_min = ((-v_bus - back_emf) / r_ll).min(0.0).max(-i_peak);
                    let actual_i = cmd_i.clamp(i_neg_min, i_pos_max);

                    let em_torque = actual_i * kt_out;
                    let accel = (em_torque - self.load_torque_nm - viscous * self.output_vel_rad_s) / j_total;
                    self.output_vel_rad_s += accel * h;
                    self.output_angle_rad += self.output_vel_rad_s * h;
                    self.current_a = actual_i;
                    self.output_torque_nm = em_torque;
                }
                TestbenchMode::TorquePulse => {
                    // Locked-rotor / high-load torque pulse test
                    let cmd_i = self.pulse_current_a.clamp(-i_peak, i_peak);
                    self.current_a = cmd_i;
                    self.output_torque_nm = cmd_i * kt_out;
                    // Rotor held against test dyno with tiny compliance oscillation
                    self.output_vel_rad_s *= (-20.0 * h).exp();
                }
            }

            // Thermal ODE: C_th * dT/dt = P_cu - (T - T_amb) / R_th
            let p_cu = 1.5 * self.current_a * self.current_a * design.motor.phase_resistance_ohm;
            let cooling = (self.winding_temp_c - self.ambient_temp_c)
                / design.motor.thermal_resistance_c_per_w.max(0.1);
            let d_temp = (p_cu - cooling) / design.motor.thermal_capacitance_j_per_c.max(1.0);
            self.winding_temp_c += d_temp * h;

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
        assert!(err_deg < 2.0, "Step response did not converge: err={err_deg} deg");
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
}
