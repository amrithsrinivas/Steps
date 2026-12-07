use crate::design::{
    ActuatorDesign, GearboxSpec, MaterialPreset, MotorParams, ValidationReport, validate_design,
};

#[derive(Debug, Clone, PartialEq)]
pub struct TorqueSpeedPoint {
    pub output_rpm: f32,
    pub cont_torque_nm: f32,
    pub peak_torque_nm: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PerformanceSummary {
    pub gear_ratio: f32,
    pub gearbox_efficiency: f32,
    pub kt_motor_nm_per_a: f32,
    pub kt_output_nm_per_a: f32,
    pub cont_output_torque_nm: f32,
    pub continuous_rating_current_a: f32,
    pub ambient_temp_c: f32,
    pub peak_output_torque_nm: f32,
    pub no_load_output_rpm: f32,
    pub no_load_output_rad_s: f32,
    /// Coupled steady-state copper loss `P_cu(T_ss) = 1.5 * I_cont^2 * R_ph(T_ss)` [W].
    pub cont_copper_loss_w: f32,
    /// Coupled steady-state winding temperature [°C] (capped at `f32::INFINITY` / `999.0` on runaway).
    pub steady_state_temp_c: f32,
    /// True if `alpha_Cu * P_20 * R_th >= 1.0` (positive thermal resistance feedback causes unbounded runaway).
    pub thermal_runaway: bool,
    pub lewis_bending_stress_mpa: f32,
    pub tooth_safety_factor: f32,
    pub stress_metric_short: &'static str,
    pub winding_factor: f32,
    pub cogging_factor: f32,
    pub bearing_l10h_hours: f32,
    pub moment_safety_factor: f32,
    pub pin_shear_sf: f32,
    pub coupler_slip_sf: f32,
    pub tooth_flux_b_t: f32,
    pub torque_speed_curve: Vec<TorqueSpeedPoint>,
}

/// Compute analytical electromechanical, stress, and coupled thermal steady-state metrics,
/// computing a fresh `ValidationReport`. Prefer [`analyze_performance_with_report`] when a
/// `ValidationReport` is already cached.
pub fn analyze_performance(design: &ActuatorDesign, ambient_temp_c: f32) -> PerformanceSummary {
    let report = validate_design(design);
    analyze_performance_with_report(design, &report, ambient_temp_c)
}

/// Zero-redundant-validation analytical performance solver reusing a cached `ValidationReport`.
pub fn analyze_performance_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
    ambient_temp_c: f32,
) -> PerformanceSummary {
    let m = &design.motor;
    let ratio = report.dims.gear_ratio;

    let winding_factor = report.emag.winding_factor_kw;
    let cogging_factor = m.stator_topology.cogging_factor();
    // Exact FOC/SVPWM torque constant (never double-count k_w; k_w is already inside derived_kv)
    let kt_motor = m.kt_nm_per_a();
    let peak_motor_torque_nm = m.peak_current_a * kt_motor;

    let (efficiency, stress_metric_short, limiting_stress_mpa, safety_factor) = match &design
        .gearbox
    {
        GearboxSpec::Planetary(g) => {
            let mu = match design.gear_material {
                MaterialPreset::Steel4140 | MaterialPreset::Aluminum7075 => 0.045,
                MaterialPreset::CarbonNylonPA12 => 0.075,
                MaterialPreset::Petg => 0.095,
            };
            let zs = g.sun_teeth.max(6) as f32;
            let zp = g.planet_teeth.max(6) as f32;
            let zr = g.ring_teeth.max(12) as f32;
            let beta_rad = g.helix_angle_deg.abs().to_radians();
            let cos_beta = beta_rad.cos().max(0.5);
            // Helical mesh sliding loss slightly rises by ~1 / cos(beta) due to thrust & normal load
            let loss_sun_planet = (mu * std::f32::consts::PI * (1.0 / zs + 1.0 / zp)) / cos_beta;
            let loss_planet_ring =
                (mu * std::f32::consts::PI * (1.0 / zp - 1.0 / zr).max(0.01)) / cos_beta;
            let eff = (1.0 - (loss_sun_planet + loss_planet_ring) * (zr / (zs + zr)) * 1.35)
                .clamp(0.65, 0.97);

            // Pressure-angle, profile-shift, and helical geometry factor for Lewis bending on BOTH sun and planet:
            // Equivalent virtual teeth Z_v = Z / cos^3(beta), normal module m_n = m_t * cos(beta),
            // pressure angle factor scales with (alpha / 20 deg) tooth-root broadening, and helical
            // face overlap reduces peak bending stress by factor ~cos(beta) (AGMA Y_beta ~ 1 - beta/120).
            let alpha_scale = (g.pressure_angle_deg.clamp(14.5, 30.0) / 20.0).powf(0.45);
            let y_beta = (1.0 - g.helix_angle_deg.abs() / 120.0).clamp(0.75, 1.0);
            let m_n = (g.module_mm.max(0.1) * cos_beta).max(0.08);
            let cos3 = cos_beta * cos_beta * cos_beta;

            let lewis_y_for = |z: f32, x: f32| -> f32 {
                let z_v = (z / cos3 + 2.0 * x).max(10.0);
                let y_20 = (0.154 - 0.912 / z_v).max(0.06) * std::f32::consts::PI;
                y_20 * alpha_scale
            };
            let y_sun = lewis_y_for(zs, g.profile_shift_sun);
            // Planets experience reversed double-sided bending (sun & ring), so effective allowable is ~0.85x
            let y_planet = lewis_y_for(zp, g.profile_shift_planet) * 0.85;
            let y_min = y_sun.min(y_planet);

            let (r_ws, _, _) = g.working_pitch_radii_mm();
            let r_sun_m = (r_ws * 1e-3).max(0.002);
            let tangential_total_n = peak_motor_torque_nm / r_sun_m;
            let eff_planets = if g.num_planets <= 1 {
                1.0
            } else {
                g.num_planets as f32 * 0.80
            };
            let ft_per_planet_n = tangential_total_n / eff_planets;
            // Tangential force / (b * m_n * Y) * Y_beta (note F_n * cos(beta) = F_t, so cos(beta) cancels cleanly)
            let sigma_b = (ft_per_planet_n * y_beta) / (g.face_width_mm.max(1.0) * m_n * y_min);
            let sf = (design.gear_material.allowable_bending_mpa() / sigma_b.max(0.1)).min(99.0);
            (eff, "TOOTH SF", sigma_b, sf)
        }
        GearboxSpec::Cycloidal(c) => {
            // Rolling ring-pin + output-roller + cam needle bearing efficiency (~84-93% for needle/roller cycloids)
            let mat_loss = match design.gear_material {
                MaterialPreset::Steel4140 => 0.006,
                MaterialPreset::Aluminum7075 => 0.008,
                MaterialPreset::CarbonNylonPA12 => 0.015,
                MaterialPreset::Petg => 0.022,
            };
            let k1 = c.profile_curvature_ratio().clamp(0.2, 0.85);
            let base_loss = 0.055 + mat_loss * (ratio * 0.14).max(1.0) + 0.028 * k1;
            let eff = (1.0 - base_loss).clamp(0.70, 0.94);

            // Hertzian contact stress across simultaneous lobe-roller pairs (~35% of ring pins carry load),
            // including cycloid lobe curvature radius rho_lobe in 1/R_eff = 1/r_roller + 1/rho_lobe.
            let est_out_torque_nm = peak_motor_torque_nm * ratio * eff;
            let eff_contact_pins =
                (0.35 * c.pin_count.max(6) as f32 * c.disc_count.clamp(1, 2) as f32).max(2.0);
            let rp_m = (c.pin_circle_radius_mm * 1e-3).max(0.01);
            let fn_per_pin_n = est_out_torque_nm / (rp_m * 0.65 * eff_contact_pins);

            let e1_gpa = design.gear_material.youngs_modulus_gpa();
            let e2_gpa = 205.0_f32; // Hardened steel roller pins
            let nu_term = 0.91; // 1 - nu^2 (~0.3^2)
            let e_star_mpa = 1000.0 / (nu_term / e1_gpa + nu_term / e2_gpa);
            let r_roller = c.roller_radius_mm.max(0.5);
            // Minimum convex lobe curvature radius on the offset cycloid profile: rho_lobe >= rho_min - r_roller
            let rho_lobe = (c.min_profile_curvature_radius_mm() - r_roller).max(0.4 * r_roller);
            let inv_r_eff = (1.0 / r_roller) + (1.0 / rho_lobe);
            let r_eff = (1.0 / inv_r_eff).max(0.25);
            let sigma_h = (fn_per_pin_n * e_star_mpa
                / (std::f32::consts::PI * c.disc_thickness_mm.max(1.5) * r_eff))
                .sqrt();
            let sf = (design.gear_material.allowable_contact_mpa() / sigma_h.max(0.1)).min(99.0);
            (eff, "CONTACT SF", sigma_h, sf)
        }
    };

    let kt_output = kt_motor * ratio * efficiency;

    // Exact SVPWM no-load speed: omega_0 = (sqrt(3)/2) * V_bus / K_t == K_v * V_bus * 2*pi/60
    let no_load_motor_rpm = m.kv_rpm_per_v * m.bus_voltage_v;
    let no_load_output_rpm = no_load_motor_rpm / ratio;
    let no_load_output_rad_s = no_load_output_rpm * std::f32::consts::TAU / 60.0;

    // Coupled steady-state thermal equilibrium solving:
    //   T_ss - T_amb = P_20 * (1 + alpha_Cu * (T_ss - 20)) * R_th
    // => T_ss = (T_amb + P_20 * R_th * (1 - 20 * alpha_Cu)) / (1 - alpha_Cu * P_20 * R_th)
    // Thermal runaway occurs whenever alpha_Cu * P_20 * R_th >= 1.
    let alpha_cu = MotorParams::COPPER_TEMP_COEFF_PER_C;
    let p_cu_20 = 1.5 * m.cont_current_a * m.cont_current_a * m.phase_resistance_ohm.max(1e-4);
    let r_th = m.thermal_resistance_c_per_w.max(0.05);
    let feedback_ratio = alpha_cu * p_cu_20 * r_th;
    let (steady_state_temp_c, cont_copper_loss_w, thermal_runaway) = if feedback_ratio >= 1.0 - 1e-4
    {
        (999.0, p_cu_20 * (1.0 + alpha_cu * (999.0 - 20.0)), true)
    } else {
        let t_ss =
            (ambient_temp_c + p_cu_20 * r_th * (1.0 - 20.0 * alpha_cu)) / (1.0 - feedback_ratio);
        let p_hot = m.copper_loss_w_at_temp(m.cont_current_a, t_ss);
        (t_ss, p_hot, false)
    };

    // Torque-speed envelope (48 samples from 0 -> no_load_output_rpm) using exact SVPWM voltage circle
    // with synchronous reactance p*omega*L_ph and hot winding temperature for continuous / warm for peak.
    let limit_temp_c = m.winding_max_temp_c;
    let thermal_current_a = ((limit_temp_c - ambient_temp_c).max(0.0)
        / (1.5 * r_th * m.phase_resistance_at_temp_c(limit_temp_c)))
    .sqrt();
    let t_curve_cont = steady_state_temp_c.min(limit_temp_c).max(ambient_temp_c);
    let continuous_rating_current_a = m
        .cont_current_a
        .max(0.0)
        .min(thermal_current_a)
        .min(m.max_motoring_iq_a(0.0, t_curve_cont));
    let cont_output_torque_nm = continuous_rating_current_a * kt_output;
    let t_curve_peak = (0.5 * (ambient_temp_c + t_curve_cont)).min(limit_temp_c);
    let peak_output_torque_nm = m.peak_current_a.min(m.max_motoring_iq_a(0.0, t_curve_peak)) * kt_output;
    let samples = 48;
    let mut torque_speed_curve = Vec::with_capacity(samples + 1);
    for k in 0..=samples {
        let frac = k as f32 / samples as f32;
        let out_rpm = no_load_output_rpm * frac;
        let motor_omega = (out_rpm * ratio) * std::f32::consts::TAU / 60.0;
        let i_vlim_cont = m.max_motoring_iq_a(motor_omega, t_curve_cont);
        let i_vlim_peak = m.max_motoring_iq_a(motor_omega, t_curve_peak);
        let i_cont = continuous_rating_current_a.min(i_vlim_cont);
        let i_peak = m.peak_current_a.min(i_vlim_peak);
        torque_speed_curve.push(TorqueSpeedPoint {
            output_rpm: out_rpm,
            cont_torque_nm: i_cont * kt_output,
            peak_torque_nm: i_peak * kt_output,
        });
    }

    PerformanceSummary {
        gear_ratio: ratio,
        gearbox_efficiency: efficiency,
        kt_motor_nm_per_a: kt_motor,
        kt_output_nm_per_a: kt_output,
        cont_output_torque_nm,
        continuous_rating_current_a,
        ambient_temp_c,
        peak_output_torque_nm,
        no_load_output_rpm,
        no_load_output_rad_s,
        cont_copper_loss_w,
        steady_state_temp_c,
        thermal_runaway,
        lewis_bending_stress_mpa: limiting_stress_mpa,
        tooth_safety_factor: safety_factor,
        stress_metric_short,
        winding_factor,
        cogging_factor,
        bearing_l10h_hours: report.bearing_l10h_hours,
        moment_safety_factor: report.moment_safety_factor,
        pin_shear_sf: report.pin_shear_sf,
        coupler_slip_sf: report.coupler_slip_sf,
        tooth_flux_b_t: report.emag.tooth_flux_b_t,
        torque_speed_curve,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{DesignPreset, GearboxSpec};

    #[test]
    fn coupled_thermal_equilibrium_and_runaway_detection() {
        let mut d = DesignPreset::Qdd36R8.build();
        d.motor.phase_resistance_ohm = 0.09;
        d.motor.cont_current_a = 18.0;
        d.motor.thermal_resistance_c_per_w = 1.65;
        let perf = analyze_performance(&d, 25.0);
        assert!(!perf.thermal_runaway);
        // Verify exact coupled identity: T_ss - T_amb == 1.5 * I^2 * R(T_ss) * R_th
        let r_hot = d.motor.phase_resistance_at_temp_c(perf.steady_state_temp_c);
        let p_hot = 1.5 * d.motor.cont_current_a.powi(2) * r_hot;
        assert!((perf.cont_copper_loss_w - p_hot).abs() < 1e-3);
        let expected_t = 25.0 + p_hot * d.motor.thermal_resistance_c_per_w;
        assert!(
            (perf.steady_state_temp_c - expected_t).abs() < 1e-2,
            "Coupled T_ss {} != {}",
            perf.steady_state_temp_c,
            expected_t
        );
        // Must be significantly higher than cold-R approximation
        let t_cold = 25.0 + 1.5 * 18.0 * 18.0 * 0.09 * 1.65;
        assert!(perf.steady_state_temp_c > t_cold + 15.0);

        // Force thermal runaway: alpha_Cu * P_20 * R_th >= 1
        d.motor.cont_current_a = 45.0;
        d.motor.thermal_resistance_c_per_w = 3.0;
        let perf_run = analyze_performance(&d, 25.0);
        assert!(perf_run.thermal_runaway);
    }

    #[test]
    fn continuous_rating_is_derated_at_winding_limit() {
        let mut design = DesignPreset::Qdd36R8.build();
        design.motor.auto_sync_emag = false;
        design.motor.phase_resistance_ohm = 0.020;
        design.motor.thermal_resistance_c_per_w = 1.72;
        design.motor.cont_current_a = 43.8;
        design.motor.winding_max_temp_c = 125.0;
        let perf = analyze_performance(&design, 40.0);
        assert!((perf.steady_state_temp_c - 214.76).abs() < 0.02);
        assert!((perf.continuous_rating_current_a - 34.148).abs() < 0.002);
        assert_eq!(
            perf.torque_speed_curve[0].cont_torque_nm,
            perf.cont_output_torque_nm
        );
        assert_eq!(
            analyze_performance(&design, 125.0).cont_output_torque_nm,
            0.0
        );
    }

    #[test]
    fn helical_thrust_reduces_bearing_life_and_planet_undercut_warns() {
        let mut spur = DesignPreset::Qdd36R8.build();
        spur.motor.cont_current_a = 45.0;
        let rep_spur = validate_design(&spur);
        if let GearboxSpec::Planetary(ref mut g) = spur.gearbox {
            g.helix_angle_deg = 20.0;
        }
        let rep_hel = validate_design(&spur);
        assert!(
            rep_hel.bearing_l10h_hours < rep_spur.bearing_l10h_hours
                && rep_hel.moment_safety_factor < rep_spur.moment_safety_factor,
            "Helical axial thrust should reduce bearing L10h ({} vs {}) and static SF ({} vs {})",
            rep_hel.bearing_l10h_hours,
            rep_spur.bearing_l10h_hours,
            rep_hel.moment_safety_factor,
            rep_spur.moment_safety_factor
        );

        // Small unshifted planet tooth count (< 17 at 20 deg) must trigger planet undercut warning
        let mut uc = DesignPreset::Qdd36R8.build();
        if let GearboxSpec::Planetary(ref mut g) = uc.gearbox {
            g.planet_teeth = 12;
            g.profile_shift_planet = 0.0;
            g.ring_teeth = g.sun_teeth + 2 * g.planet_teeth;
        }
        let rep_uc = validate_design(&uc);
        assert!(
            rep_uc
                .issues
                .iter()
                .any(|i| i.title.to_lowercase().contains("planet")
                    && i.title.to_lowercase().contains("undercut")),
            "Expected planet undercut warning, got {:?}",
            rep_uc.issues
        );
    }
}
