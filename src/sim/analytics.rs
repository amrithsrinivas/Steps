use crate::design::{ActuatorDesign, GearboxSpec, MaterialPreset, validate_design};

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
    pub peak_output_torque_nm: f32,
    pub no_load_output_rpm: f32,
    pub no_load_output_rad_s: f32,
    pub cont_copper_loss_w: f32,
    pub steady_state_temp_c: f32,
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

/// Compute analytical electromechanical, stress, and thermal steady-state metrics across all modular topologies.
pub fn analyze_performance(design: &ActuatorDesign, ambient_temp_c: f32) -> PerformanceSummary {
    let report = validate_design(design);
    let m = &design.motor;
    let ratio = report.dims.gear_ratio;

    let winding_factor = report.emag.winding_factor_kw;
    let cogging_factor = m.stator_topology.cogging_factor();
    // Normalized relative to baseline concentrated stator k_w ~ 0.90
    let kt_motor = m.kt_nm_per_a() * (winding_factor / 0.90).clamp(0.92, 1.07);
    let peak_motor_torque_nm = m.peak_current_a * kt_motor;

    let (efficiency, stress_metric_short, limiting_stress_mpa, safety_factor) =
        match &design.gearbox {
            GearboxSpec::Planetary(g) => {
                let mu = match design.gear_material {
                    MaterialPreset::Steel4140 | MaterialPreset::Aluminum7075 => 0.045,
                    MaterialPreset::CarbonNylonPA12 => 0.075,
                    MaterialPreset::Petg => 0.095,
                };
                let zs = g.sun_teeth.max(6) as f32;
                let zp = g.planet_teeth.max(6) as f32;
                let zr = g.ring_teeth.max(12) as f32;
                let loss_sun_planet = mu * std::f32::consts::PI * (1.0 / zs + 1.0 / zp);
                let loss_planet_ring = mu * std::f32::consts::PI * (1.0 / zp - 1.0 / zr).max(0.01);
                let eff = (1.0 - (loss_sun_planet + loss_planet_ring) * (zr / (zs + zr)) * 1.35)
                    .clamp(0.65, 0.97);

                let z_eff = (zs + 2.0 * g.profile_shift_sun).max(10.0);
                let lewis_y = (0.154 - 0.912 / z_eff).max(0.06) * std::f32::consts::PI;
                let r_sun_m = (report.dims.sun_pitch_dia_mm * 0.5e-3).max(0.002);
                let tangential_total_n = peak_motor_torque_nm / r_sun_m;
                let eff_planets = if g.num_planets <= 1 {
                    1.0
                } else {
                    g.num_planets as f32 * 0.80
                };
                let ft_per_planet_n = tangential_total_n / eff_planets;
                let sigma_b =
                    ft_per_planet_n / (g.face_width_mm.max(1.0) * g.module_mm.max(0.1) * lewis_y);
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

                // Hertzian contact stress across simultaneous lobe-roller pairs (~35% of ring pins carry load)
                let est_out_torque_nm = peak_motor_torque_nm * ratio * eff;
                let eff_contact_pins =
                    (0.35 * c.pin_count.max(6) as f32 * c.disc_count.clamp(1, 2) as f32).max(2.0);
                let rp_m = (c.pin_circle_radius_mm * 1e-3).max(0.01);
                let fn_per_pin_n = est_out_torque_nm / (rp_m * 0.65 * eff_contact_pins);

                let e1_gpa = design.gear_material.youngs_modulus_gpa();
                let e2_gpa = 205.0_f32; // Hardened steel roller pins
                let nu_term = 0.91; // 1 - nu^2 (~0.3^2)
                let e_star_mpa = 1000.0 / (nu_term / e1_gpa + nu_term / e2_gpa);
                let sigma_h = (fn_per_pin_n * e_star_mpa
                    / (std::f32::consts::PI * c.disc_thickness_mm.max(1.5) * c.roller_radius_mm.max(0.5)))
                .sqrt();
                let sf = (design.gear_material.allowable_contact_mpa() / sigma_h.max(0.1)).min(99.0);
                (eff, "CONTACT SF", sigma_h, sf)
            }
        };

    let kt_output = kt_motor * ratio * efficiency;
    let cont_output_torque_nm = m.cont_current_a * kt_output;
    let peak_output_torque_nm = m.peak_current_a * kt_output;

    let no_load_motor_rpm = m.kv_rpm_per_v * m.bus_voltage_v;
    let no_load_output_rpm = no_load_motor_rpm / ratio;
    let no_load_output_rad_s = no_load_output_rpm * std::f32::consts::TAU / 60.0;

    // Copper loss P_cu = 1.5 * I_q^2 * R_ph
    let cont_copper_loss_w = 1.5 * m.cont_current_a * m.cont_current_a * m.phase_resistance_ohm;
    let steady_state_temp_c = ambient_temp_c + cont_copper_loss_w * m.thermal_resistance_c_per_w;

    // Torque-speed envelope (48 samples from 0 -> no_load_output_rpm)
    let r_ll = m.line_resistance_ohm().max(0.01);
    let ke = m.ke_v_per_rad_s();
    let samples = 48;
    let mut torque_speed_curve = Vec::with_capacity(samples + 1);
    for k in 0..=samples {
        let frac = k as f32 / samples as f32;
        let out_rpm = no_load_output_rpm * frac;
        let motor_omega = (out_rpm * ratio) * std::f32::consts::TAU / 60.0;
        let v_avail = (m.bus_voltage_v - ke * motor_omega).max(0.0);
        let i_vlim = v_avail / r_ll;
        let i_cont = m.cont_current_a.min(i_vlim);
        let i_peak = m.peak_current_a.min(i_vlim);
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
        peak_output_torque_nm,
        no_load_output_rpm,
        no_load_output_rad_s,
        cont_copper_loss_w,
        steady_state_temp_c,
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
