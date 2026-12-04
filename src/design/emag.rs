use serde::{Deserialize, Serialize};

use super::cots::{BEARINGS_MAGNET_GAP_DEFAULT_MM, nearest_n52sh_block_magnet};
use super::params::{
    ActuatorDesign, EngineeringMode, FabricationProcess, GearboxKind, GearboxSpec,
    HousingParams, ManufacturingParams, MaterialPreset, MotorParams, MotorSourceMode,
    StatorTopology, planetary_ratio_tuple,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AwgWireSpec {
    pub awg: u32,
    pub bare_dia_mm: f32,
    pub enamel_od_mm: f32,
    pub area_mm2: f32,
    pub ohm_per_m_20c: f32,
}

/// Standard NEMA MW 35-C heavy-build enameled copper magnet wire table.
pub const AWG_WIRE_TABLE: &[AwgWireSpec] = &[
    AwgWireSpec { awg: 16, bare_dia_mm: 1.291, enamel_od_mm: 1.377, area_mm2: 1.309, ohm_per_m_20c: 0.01317 },
    AwgWireSpec { awg: 18, bare_dia_mm: 1.024, enamel_od_mm: 1.102, area_mm2: 0.823, ohm_per_m_20c: 0.02095 },
    AwgWireSpec { awg: 20, bare_dia_mm: 0.812, enamel_od_mm: 0.884, area_mm2: 0.518, ohm_per_m_20c: 0.03331 },
    AwgWireSpec { awg: 21, bare_dia_mm: 0.723, enamel_od_mm: 0.792, area_mm2: 0.410, ohm_per_m_20c: 0.04200 },
    AwgWireSpec { awg: 22, bare_dia_mm: 0.644, enamel_od_mm: 0.711, area_mm2: 0.326, ohm_per_m_20c: 0.05296 },
    AwgWireSpec { awg: 23, bare_dia_mm: 0.573, enamel_od_mm: 0.638, area_mm2: 0.258, ohm_per_m_20c: 0.06680 },
    AwgWireSpec { awg: 24, bare_dia_mm: 0.511, enamel_od_mm: 0.574, area_mm2: 0.205, ohm_per_m_20c: 0.08422 },
    AwgWireSpec { awg: 25, bare_dia_mm: 0.455, enamel_od_mm: 0.516, area_mm2: 0.162, ohm_per_m_20c: 0.10620 },
    AwgWireSpec { awg: 26, bare_dia_mm: 0.405, enamel_od_mm: 0.465, area_mm2: 0.129, ohm_per_m_20c: 0.13390 },
    AwgWireSpec { awg: 28, bare_dia_mm: 0.321, enamel_od_mm: 0.376, area_mm2: 0.081, ohm_per_m_20c: 0.21290 },
    AwgWireSpec { awg: 30, bare_dia_mm: 0.255, enamel_od_mm: 0.305, area_mm2: 0.051, ohm_per_m_20c: 0.33860 },
];

#[derive(Debug, Clone, PartialEq)]
pub struct EmagAnalysis {
    pub winding_factor_kw: f32,
    pub parallel_paths: u32,
    pub turns_per_coil: u32,
    pub wire_spec: &'static AwgWireSpec,
    pub strands_in_hand: u32,
    pub actual_copper_fill: f32,
    pub slot_area_mm2: f32,
    pub mean_turn_length_mm: f32,
    pub wire_length_total_m: f32,
    pub airgap_flux_b_t: f32,
    pub tooth_flux_b_t: f32,
    pub stator_yoke_flux_b_t: f32,
    pub rotor_yoke_flux_b_t: f32,
    pub derived_kv_rpm_per_v: f32,
    pub derived_kt_nm_per_a: f32,
    pub derived_phase_r_20c_ohm: f32,
    pub derived_phase_r_hot_ohm: f32,
    pub derived_inductance_uh: f32,
    pub thermal_r_c_per_w: f32,
    pub thermal_c_j_per_c: f32,
    pub cont_current_thermal_a: f32,
}

/// Exact star-of-slots fundamental 3-phase winding factor k_w for any (slot_count, pole_pairs).
pub fn star_of_slots_kw(slot_count: u32, pole_pairs: u32, topology: &StatorTopology) -> f32 {
    let q = slot_count.max(3) as usize;
    let p = pole_pairs.max(1) as usize;
    match topology {
        StatorTopology::ToroidalWound { .. } => 0.92,
        StatorTopology::Slotless { .. } => 0.955,
        StatorTopology::DistributedWound { coil_pitch_slots, .. } => {
            let mut sum_x = 0.0_f32;
            let mut sum_y = 0.0_f32;
            let mut count = 0.0_f32;
            let coil_span_elec = std::f32::consts::TAU * (p as f32) * (*coil_pitch_slots as f32) / (q as f32);
            let kp = (0.5 * coil_span_elec).sin().abs();
            for s in 0..q {
                let elec = (std::f32::consts::TAU * (p as f32) * (s as f32) / (q as f32) + 1e-4)
                    .rem_euclid(std::f32::consts::TAU);
                // Strictly partition into 6 non-overlapping 60-deg phase belts: belt 0 -> A+, belt 3 -> A-
                let belt = ((elec / (std::f32::consts::FRAC_PI_3)).floor() as usize) % 6;
                if belt == 0 || belt == 3 {
                    let sign = if belt == 0 { 1.0_f32 } else { -1.0_f32 };
                    sum_x += sign * elec.cos();
                    sum_y += sign * elec.sin();
                    count += 1.0;
                }
            }
            if count > 0.0 {
                let kd = sum_x.hypot(sum_y) / count;
                (kd * kp).clamp(0.45, 0.97)
            } else {
                0.86
            }
        }
        StatorTopology::SlottedConcentrated { .. } => {
            let coil_span_elec = std::f32::consts::TAU * (p as f32) / (q as f32);
            let kp = (0.5 * coil_span_elec).sin().abs();
            let mut sum_x = 0.0_f32;
            let mut sum_y = 0.0_f32;
            let mut count = 0.0_f32;
            for s in 0..q {
                // Vector midpoint of tooth s = (s + 0.5)
                let elec = (std::f32::consts::TAU * (p as f32) * (s as f32 + 0.5) / (q as f32) + 1e-4)
                    .rem_euclid(std::f32::consts::TAU);
                let belt = ((elec / (std::f32::consts::FRAC_PI_3)).floor() as usize) % 6;
                if belt == 0 || belt == 3 {
                    let sign = if belt == 0 { 1.0_f32 } else { -1.0_f32 };
                    sum_x += sign * elec.cos();
                    sum_y += sign * elec.sin();
                    count += 1.0;
                }
            }
            if count > 0.0 {
                let kd = sum_x.hypot(sum_y) / count;
                (kd * kp).clamp(0.35, 0.966)
            } else {
                0.866
            }
        }
    }
}

/// Analyze real magnetic flux densities, slot fill, wire turns/strands, resistance, Kv, and thermal capacity.
pub fn analyze_stator_emag(design: &ActuatorDesign) -> EmagAnalysis {
    let m = &design.motor;
    let q = m.slot_count.clamp(6, 72);
    let p = m.pole_pairs.clamp(2, 32);
    let kw = star_of_slots_kw(q, p, &m.stator_topology);

    let r_out = 0.5 * m.stator_od_mm;
    let r_in = 0.5 * m.stator_id_mm.max(6.0);
    let l_stk = m.stator_height_mm.max(4.0);
    let rad_span = (r_out - r_in).max(3.0);

    // Physical stator core geometry (matches `motor.rs` lamination builders)
    let r_root = (r_out - 5.5).max(r_out * 0.68).max(r_in + 2.2);
    let h_yoke = (r_root - r_in).max(1.5);
    let tooth_pitch = std::f32::consts::TAU * (0.5 * (r_root + r_out)) / q as f32;
    let tooth_w = match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } => (tooth_pitch * 0.44).max(1.3),
        StatorTopology::DistributedWound { .. } => (tooth_pitch * 0.36).max(1.1),
        StatorTopology::ToroidalWound { yoke_thickness_mm, .. } => yoke_thickness_mm.max(2.0),
        StatorTopology::Slotless { .. } => rad_span * 0.5,
    };
    let single_slot_area = match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } | StatorTopology::DistributedWound { .. } => {
            let h_tooth = (r_out - 1.0 - r_root).max(1.5);
            let ring_area = std::f32::consts::PI * ((r_out - 1.0).powi(2) - r_root.powi(2)) / q as f32;
            (ring_area - tooth_w * h_tooth).max(3.0) * 0.88 // 12% slot liner & shoe inset allowance
        }
        StatorTopology::ToroidalWound { radial_build_mm, .. } => {
            (std::f32::consts::TAU * r_in / q as f32 * radial_build_mm * 0.85).max(3.0)
        }
        StatorTopology::Slotless { winding_thickness_mm, .. } => {
            (std::f32::consts::TAU * (r_out - 0.5 * winding_thickness_mm) / q as f32 * winding_thickness_mm * 0.88)
                .max(3.0)
        }
    };

    // Airgap magnetic flux density B_gap (N52SH Br = 1.44 T, permeance PC = t_m / g_eff)
    let mag_blk = nearest_n52sh_block_magnet(l_stk, tooth_pitch, 2.0);
    let mag_thick = match design.manufacturing.motor_source {
        MotorSourceMode::FramelessCotsKit { .. } => 2.2,
        MotorSourceMode::CustomLaminationDxf => {
            if design.manufacturing.use_standard_block_magnets {
                mag_blk.thickness_mm
            } else {
                (rad_span * 0.16).clamp(1.6, 3.2)
            }
        }
    };
    let physical_gap = BEARINGS_MAGNET_GAP_DEFAULT_MM
        + match &m.stator_topology {
            StatorTopology::Slotless { winding_thickness_mm, .. } => *winding_thickness_mm,
            _ => 0.0,
        };
    let carter = 1.08;
    let permeance = mag_thick / (physical_gap * carter).max(0.4);
    let rotor_steel_ok = design.manufacturing.rotor_back_iron_thickness_mm >= 1.5;
    let flux_derate = if rotor_steel_ok { 1.0 } else { 0.42 };
    // Peak airgap radial flux density ~0.68..0.82 T for N52SH surface PM outrunner
    let airgap_flux_b_t = (1.44 * permeance / (permeance + 1.08) * 0.72 * flux_derate).clamp(0.20, 0.95);

    // Core flux density checks (Tesla): fractional-slot tooth collects at most 1 pole flux
    let k_stack = 0.95_f32;
    let pole_pitch_mm = std::f32::consts::TAU * r_out / (2.0 * p as f32);
    let pole_arc_alpha = 0.82_f32;
    let effective_flux_span = tooth_pitch.min(pole_pitch_mm * 1.08) * pole_arc_alpha;
    let tooth_flux_b_t = match &m.stator_topology {
        StatorTopology::Slotless { .. } => airgap_flux_b_t,
        _ => (airgap_flux_b_t * effective_flux_span / (tooth_w * k_stack)).clamp(0.1, 3.2),
    };
    let stator_yoke_flux_b_t =
        (airgap_flux_b_t * pole_arc_alpha * pole_pitch_mm / (2.0 * h_yoke * k_stack))
            .clamp(0.1, 3.2);
    let rotor_back_iron_t = design.manufacturing.rotor_back_iron_thickness_mm.max(0.8);
    let rotor_yoke_flux_b_t =
        (airgap_flux_b_t * pole_arc_alpha * pole_pitch_mm / (2.0 * rotor_back_iron_t))
            .clamp(0.1, 3.5);

    // Parallel paths & Turns/Coil coupling to target Kv
    let parallel_paths = m.winding_parallel_paths.max(1).min(q / 3);
    let coils_per_phase = (q / 3).max(1);
    let series_coils = (coils_per_phase as f32 / parallel_paths as f32).max(1.0);
    let rg_m = r_out * 1e-3;
    let l_m = l_stk * 1e-3;

    // 3-phase torque constant per turn: Kt = (3/2) * kw * (2 * series_coils) * B_gap * R_g * L_stk * N_t
    let kt_per_turn = kw * 2.0 * series_coils * airgap_flux_b_t * rg_m * l_m * 1.5;
    let turns_per_coil = if m.turns_per_coil > 0 {
        m.turns_per_coil
    } else {
        let target_kt = m.kt_nm_per_a();
        (target_kt / kt_per_turn.max(1e-5)).round().clamp(3.0, 90.0) as u32
    };

    let derived_kt = (kt_per_turn * turns_per_coil as f32).max(0.01);
    let derived_kv = (60.0 / (std::f32::consts::TAU * derived_kt)).clamp(15.0, 500.0);

    // Fit optimal wire gauge + strands_in_hand inside half-slot (double layer: 2 coil sides per slot)
    let fill_target = match &m.stator_topology {
        StatorTopology::SlottedConcentrated { slot_fill_factor } => slot_fill_factor.clamp(0.30, 0.65),
        _ => 0.42,
    };
    let cu_area_avail_per_coil = 0.5 * single_slot_area * fill_target;
    let cu_area_per_turn_target = cu_area_avail_per_coil / (turns_per_coil as f32);

    // Prefer 1..12 parallel hand-windable strands; fallback to finest stocked enamel wire (AWG 30)
    let smallest_wire = &AWG_WIRE_TABLE[AWG_WIRE_TABLE.len() - 1];
    let mut best_wire: &'static AwgWireSpec = smallest_wire;
    let mut best_strands = 1u32;
    let mut best_err = f32::INFINITY;
    for w in AWG_WIRE_TABLE {
        if w.enamel_od_mm > (tooth_pitch - tooth_w) * 0.62 {
            continue;
        }
        let max_s = (cu_area_per_turn_target / w.area_mm2).floor().clamp(1.0, 12.0) as u32;
        for s in 1..=max_s {
            let a_tot = w.area_mm2 * s as f32;
            let err = (cu_area_per_turn_target - a_tot).abs();
            if err < best_err && a_tot <= cu_area_per_turn_target * 1.12 {
                best_err = err;
                best_wire = w;
                best_strands = s;
            }
        }
    }

    let cu_area_actual_turn = best_wire.area_mm2 * best_strands as f32;
    let actual_copper_fill = ((2.0 * turns_per_coil as f32 * cu_area_actual_turn) / single_slot_area.max(1.0))
        .clamp(0.02, 0.99);

    // Mean Turn Length & Copper Resistance (scaled to Y parallel circuits)
    let ovh = m.stator_topology.axial_overhang_mm();
    let mlt_mm = match &m.stator_topology {
        StatorTopology::SlottedConcentrated { .. } => 2.0 * l_stk + 2.0 * tooth_w + 2.4 * ovh,
        StatorTopology::DistributedWound { coil_pitch_slots, .. } => {
            2.0 * l_stk + 2.0 * (*coil_pitch_slots as f32 * tooth_pitch) + 2.0 * ovh
        }
        StatorTopology::ToroidalWound { yoke_thickness_mm, radial_build_mm } => {
            2.0 * l_stk + 2.0 * yoke_thickness_mm + 4.0 * radial_build_mm
        }
        StatorTopology::Slotless { .. } => 2.0 * l_stk + 3.2 * ovh,
    };

    let wire_len_per_coil_m = (mlt_mm * 1e-3) * turns_per_coil as f32;
    let wire_length_total_m = wire_len_per_coil_m * q as f32 * best_strands as f32;
    let r_coil_20c = wire_len_per_coil_m * (best_wire.ohm_per_m_20c / best_strands as f32);
    // Single phase = `series_coils` in series, `parallel_paths` in parallel + 0.008 ohm lead/termination
    let derived_phase_r_20c_ohm =
        ((r_coil_20c * series_coils / parallel_paths as f32) + 0.008).clamp(0.012, 2.0);
    let temp_scale = 1.0 + 0.00393 * (m.winding_max_temp_c - 20.0).max(0.0);
    let derived_phase_r_hot_ohm = derived_phase_r_20c_ohm * temp_scale;

    // Phase inductance estimate: L_ph ~ series_coils * N_t^2 * permeance * l_stk / parallel_paths
    let slot_permeance = 2.6e-6_f32 * (l_stk * 1e-3);
    let derived_inductance_uh =
        ((series_coils / parallel_paths as f32) * (turns_per_coil as f32).powi(2) * slot_permeance * 1e6)
            .clamp(12.0, 2500.0);

    // Thermal resistance R_th from housing outer surface & material conductivity
    let housing_od_approx = (m.stator_od_mm + 20.0) * 1e-3;
    let total_len_approx = (l_stk + 35.0) * 1e-3;
    let ext_area_m2 = std::f32::consts::PI * housing_od_approx * total_len_approx
        + 2.0 * std::f32::consts::PI * (0.5 * housing_od_approx).powi(2);
    let mat_k_bonus = match design.housing_material {
        MaterialPreset::Aluminum7075 | MaterialPreset::Steel4140 => 1.0,
        MaterialPreset::CarbonNylonPA12 => 2.1,
        MaterialPreset::Petg => 2.6,
    };
    let thermal_r_c_per_w = ((1.0 / (22.0 * ext_area_m2.max(0.01)) + 0.45) * mat_k_bonus).clamp(0.45, 7.5);
    let cu_vol_cm3 = (wire_length_total_m * 100.0) * (best_wire.area_mm2 * 0.01);
    let cu_mass_g = cu_vol_cm3 * 8.96;
    let stator_mass_g = 0.5 * cu_mass_g + 45.0; // core + copper heat sink mass
    let thermal_c_j_per_c = (cu_mass_g * 0.385 + stator_mass_g * 0.45).clamp(15.0, 220.0);

    // Max continuous phase current at 40C ambient -> winding_max_temp_c
    let delta_t = (m.winding_max_temp_c - 40.0).max(20.0);
    let cont_current_thermal_a =
        (delta_t / (1.5 * derived_phase_r_hot_ohm * thermal_r_c_per_w)).sqrt().clamp(2.0, 90.0);

    EmagAnalysis {
        winding_factor_kw: kw,
        parallel_paths,
        turns_per_coil,
        wire_spec: best_wire,
        strands_in_hand: best_strands,
        actual_copper_fill,
        slot_area_mm2: single_slot_area,
        mean_turn_length_mm: mlt_mm,
        wire_length_total_m,
        airgap_flux_b_t,
        tooth_flux_b_t,
        stator_yoke_flux_b_t,
        rotor_yoke_flux_b_t,
        derived_kv_rpm_per_v: derived_kv,
        derived_kt_nm_per_a: derived_kt,
        derived_phase_r_20c_ohm,
        derived_phase_r_hot_ohm,
        derived_inductance_uh,
        thermal_r_c_per_w,
        thermal_c_j_per_c,
        cont_current_thermal_a,
    }
}

/// Target system specifications for automatic actuator synthesis (`Specs -> Production Actuator`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetRequirements {
    pub cont_torque_nm: f32,
    pub peak_torque_nm: f32,
    pub max_output_rpm: f32,
    pub bus_voltage_v: f32,
    pub max_od_mm: f32,
    pub gearbox_kind: GearboxKind,
    pub fab_process: FabricationProcess,
    pub motor_source: MotorSourceMode,
    pub housing_material: MaterialPreset,
    pub gear_material: MaterialPreset,
    #[serde(default = "default_carrier_material")]
    pub carrier_material: MaterialPreset,
}

fn default_carrier_material() -> MaterialPreset {
    MaterialPreset::Aluminum7075
}

impl Default for TargetRequirements {
    fn default() -> Self {
        Self {
            cont_torque_nm: 12.0,
            peak_torque_nm: 34.0,
            max_output_rpm: 300.0,
            bus_voltage_v: 36.0,
            max_od_mm: 100.0,
            gearbox_kind: GearboxKind::Planetary,
            fab_process: FabricationProcess::Cnc3AxisAndEdm,
            motor_source: MotorSourceMode::CustomLaminationDxf,
            housing_material: MaterialPreset::Aluminum7075,
            gear_material: MaterialPreset::Steel4140,
            carrier_material: MaterialPreset::Aluminum7075,
        }
    }
}

/// Synthesize a complete, COTS-snapped, physics-coupled `ActuatorDesign` from performance specs.
pub fn synthesize_from_requirements(req: &TargetRequirements) -> ActuatorDesign {
    let target_od = req.max_od_mm.clamp(60.0, 145.0);
    let ratios: &[u32] = match req.gearbox_kind {
        GearboxKind::Planetary => &[5, 6, 7, 8, 9, 10],
        GearboxKind::Cycloidal => &[9, 11, 13, 15, 19, 25],
    };

    let mut best: Option<(f32, ActuatorDesign)> = None;

    for &ratio in ratios {
        let est_bell_od = (target_od - 16.0).clamp(40.0, 120.0);
        let stator_od = (est_bell_od - 10.0).clamp(36.0, 108.0);
        let (slot_count, pole_pairs) = if stator_od < 62.0 {
            (24, 14)
        } else if stator_od < 96.0 {
            (36, 21)
        } else {
            (48, 22)
        };

        // Required motor speed (with 12% BEMF/IR voltage margin at max load)
        let req_motor_rpm = (req.max_output_rpm * ratio as f32).max(200.0);
        let target_kv = (req_motor_rpm / (req.bus_voltage_v * 0.88).max(6.0)).clamp(30.0, 320.0);

        for &stack_h in &[10.0_f32, 12.0, 15.0, 18.0, 22.0, 26.0] {
            for &par_paths in &[1u32, 2] {
                if par_paths == 2 && slot_count < 24 {
                    continue;
                }
                let gb = match req.gearbox_kind {
                    GearboxKind::Planetary => {
                        let (zs, zp, zr, np) = planetary_ratio_tuple(ratio);
                        let mod_mm = ((est_bell_od + 2.5) / (zr as f32 + 2.9)).clamp(0.5, 1.8);
                        GearboxSpec::Planetary(super::params::PlanetaryGearboxParams {
                            module_mm: mod_mm,
                            pressure_angle_deg: 20.0,
                            helix_angle_deg: 0.0,
                            sun_teeth: zs,
                            planet_teeth: zp,
                            ring_teeth: zr,
                            auto_sync_ring_teeth: true,
                            num_planets: np,
                            face_width_mm: (req.peak_torque_nm * 0.25).clamp(8.0, 18.0),
                            backlash_mm: 0.05,
                            profile_shift_sun: 0.20,
                            profile_shift_planet: 0.0,
                            sun_bore_mm: 6.0,
                            planet_bore_mm: 16.0,
                        })
                    }
                    GearboxKind::Cycloidal => GearboxSpec::default_cycloidal_for_envelope(ratio, est_bell_od),
                };

                let mut cand = ActuatorDesign {
                    name: format!(
                        "QDD-{:.0}V-R{}-T{:.0}",
                        req.bus_voltage_v, ratio, req.peak_torque_nm
                    ),
                    description: format!(
                        "Synthesized for {:.1} Nm cont / {:.1} Nm peak @ {:.0} RPM ({:.0}V)",
                        req.cont_torque_nm, req.peak_torque_nm, req.max_output_rpm, req.bus_voltage_v
                    ),
                    gearbox: gb,
                    motor: MotorParams {
                        stator_od_mm: stator_od,
                        stator_id_mm: (stator_od * 0.62).clamp(16.0, stator_od - 10.0),
                        stator_height_mm: stack_h,
                        slot_count,
                        pole_pairs,
                        stator_topology: StatorTopology::SlottedConcentrated { slot_fill_factor: 0.48 },
                        turns_per_coil: 12,
                        winding_parallel_paths: par_paths,
                        auto_sync_emag: true,
                        kv_rpm_per_v: target_kv,
                        phase_resistance_ohm: 0.09,
                        phase_inductance_uh: 140.0,
                        bus_voltage_v: req.bus_voltage_v,
                        cont_current_a: 18.0,
                        peak_current_a: 45.0,
                        winding_max_temp_c: 125.0,
                        thermal_resistance_c_per_w: 1.6,
                        thermal_capacitance_j_per_c: 45.0,
                    },
                    housing: HousingParams::default(),
                    gear_material: req.gear_material,
                    housing_material: req.housing_material,
                    carrier_material: req.carrier_material,
                    manufacturing: ManufacturingParams {
                        engineering_mode: EngineeringMode::CotsSnapped,
                        fabrication_process: req.fab_process,
                        motor_source: req.motor_source.clone(),
                        ..ManufacturingParams::default()
                    },
                };

                cand.apply_fabrication_process(req.fab_process);
                cand.scale_to_outer_diameter(target_od);
                cand.snap_to_cots();
                if let MotorSourceMode::FramelessCotsKit { ref kit_sku } = req.motor_source {
                    cand.apply_frameless_kit(kit_sku);
                }
                // Solve exact turns_per_coil for target_kv on scaled stator
                cand.motor.turns_per_coil = 0;
                let em0 = analyze_stator_emag(&cand);
                cand.motor.turns_per_coil = em0.turns_per_coil;
                cand.sync_emag_parameters();

                let req_motor_peak_t = req.peak_torque_nm / (ratio as f32 * 0.90);
                cand.motor.peak_current_a =
                    (req_motor_peak_t / cand.motor.kt_nm_per_a().max(0.01)).clamp(8.0, 120.0);
                cand.snap_gearbox_to_valid();
                cand.sync_emag_parameters();

                let rep = super::validate::validate_design(&cand);
                if rep.has_errors() {
                    continue;
                }

                let em = analyze_stator_emag(&cand);
                let cont_out_t = em.cont_current_thermal_a * cand.motor.kt_nm_per_a() * ratio as f32 * 0.90;
                let no_load_out_rpm = (em.derived_kv_rpm_per_v * req.bus_voltage_v) / ratio as f32;
                if cont_out_t < req.cont_torque_nm * 0.85 || no_load_out_rpm < req.max_output_rpm * 0.85 {
                    continue;
                }

                // Prefer lighter, cooler, well-matched OD and lower copper loss
                let od_pen = (rep.dims.housing_od_mm - target_od).abs() * 2.5;
                let speed_pen = (no_load_out_rpm - req.max_output_rpm * 1.12).abs() * 0.05;
                let mass_cost = rep.mass.total_mass_g * 0.2;
                let sat_pen = (em.tooth_flux_b_t - 1.55).max(0.0) * 400.0;
                let cost = od_pen + speed_pen + mass_cost + sat_pen;
                if best.as_ref().is_none_or(|(c, _)| cost < *c) {
                    best = Some((cost, cand));
                }
            }
        }
    }

    best.map(|(_, d)| d).unwrap_or_else(|| {
        let mut fallback = super::presets::DesignPreset::Qdd36R8.build();
        fallback.motor.bus_voltage_v = req.bus_voltage_v;
        fallback.scale_to_outer_diameter(target_od);
        fallback.sync_emag_parameters();
        fallback
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::design::{DesignPreset, validate_design};

    #[test]
    fn coupled_turns_and_parallel_paths_scale_emag_physics() {
        let mut d = DesignPreset::Qdd36R8.build();
        d.motor.auto_sync_emag = true;
        d.motor.winding_parallel_paths = 1;
        d.motor.turns_per_coil = 10;
        let e10 = analyze_stator_emag(&d);

        d.motor.turns_per_coil = 20;
        let e20 = analyze_stator_emag(&d);
        assert!(
            (e10.derived_kv_rpm_per_v / e20.derived_kv_rpm_per_v - 2.0).abs() < 0.05,
            "Doubling turns should halve Kv: {} vs {}",
            e10.derived_kv_rpm_per_v,
            e20.derived_kv_rpm_per_v
        );
        assert!(e20.derived_phase_r_20c_ohm > e10.derived_phase_r_20c_ohm * 2.0);
        assert!(e20.derived_inductance_uh > e10.derived_inductance_uh * 3.2);

        d.motor.winding_parallel_paths = 2;
        let e20_2y = analyze_stator_emag(&d);
        assert!(
            (e20_2y.derived_kv_rpm_per_v / e20.derived_kv_rpm_per_v - 2.0).abs() < 0.05,
            "2Y parallel connection should double Kv"
        );
        assert!(e20_2y.derived_phase_r_20c_ohm < e20.derived_phase_r_20c_ohm * 0.4);
    }

    #[test]
    fn synthesize_from_requirements_meets_targets() {
        for (kind, cont_t, peak_t, rpm, v_bus, od_mm) in [
            (GearboxKind::Planetary, 10.0, 28.0, 260.0, 36.0, 98.0),
            (GearboxKind::Cycloidal, 14.0, 38.0, 140.0, 48.0, 108.0),
        ] {
            let req = TargetRequirements {
                cont_torque_nm: cont_t,
                peak_torque_nm: peak_t,
                max_output_rpm: rpm,
                bus_voltage_v: v_bus,
                max_od_mm: od_mm,
                gearbox_kind: kind,
                ..TargetRequirements::default()
            };
            let design = synthesize_from_requirements(&req);
            let rep = validate_design(&design);
            assert!(
                !rep.has_errors(),
                "Synthesized {:?} had errors: {:?}",
                kind,
                rep.issues
            );
            assert!(
                (rep.dims.housing_od_mm - od_mm).abs() <= 8.0,
                "OD {:.1} deviated from target {od_mm}",
                rep.dims.housing_od_mm
            );
            let perf = crate::sim::analyze_performance(&design, 25.0);
            assert!(
                perf.cont_output_torque_nm >= cont_t * 0.85,
                "Cont torque {:.1} < target {cont_t}",
                perf.cont_output_torque_nm
            );
            assert!(
                perf.no_load_output_rpm >= rpm * 0.85,
                "Speed {:.1} < target {rpm}",
                perf.no_load_output_rpm
            );
        }
    }
}
