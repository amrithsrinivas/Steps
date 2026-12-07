//! Versioned `.steps.json` project serialization (with legacy unversioned fallback and load-time
//! finite/bounds sanitization) and Markdown specification export.

#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::design::{
    ActuatorDesign, GearboxSpec, StatorTopology, ValidationReport, validate_design,
};
use crate::sim::{PerformanceSummary, analyze_performance_with_report};

pub const PROJECT_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, Serialize, Deserialize)]
struct ProjectEnvelope {
    schema_version: u32,
    design: ActuatorDesign,
}

#[derive(Debug, Deserialize)]
#[serde(untagged)]
enum ProjectFileWire {
    Versioned(Box<ProjectEnvelope>),
    Legacy(Box<ActuatorDesign>),
}

/// Sanitize loaded floating-point parameters so NaN/Inf/out-of-range values from hand-edited JSON
/// cannot panic CAD builders or destabilize ODE solvers.
fn sanitize_loaded_design(design: &mut ActuatorDesign) {
    let clamp_finite = |v: &mut f32, lo: f32, hi: f32, fallback: f32| {
        if !v.is_finite() {
            *v = fallback;
        } else {
            *v = v.clamp(lo, hi);
        }
    };

    match &mut design.gearbox {
        GearboxSpec::Planetary(g) => {
            clamp_finite(&mut g.module_mm, 0.3, 3.0, 0.8);
            clamp_finite(&mut g.pressure_angle_deg, 14.5, 30.0, 20.0);
            clamp_finite(&mut g.helix_angle_deg, 0.0, 30.0, 0.0);
            clamp_finite(&mut g.face_width_mm, 2.0, 40.0, 10.0);
            clamp_finite(&mut g.backlash_mm, 0.0, 0.5, 0.06);
            clamp_finite(&mut g.profile_shift_sun, -0.5, 0.8, 0.2);
            clamp_finite(&mut g.profile_shift_planet, -0.5, 0.8, 0.0);
            clamp_finite(&mut g.sun_bore_mm, 2.0, 40.0, 6.0);
            clamp_finite(&mut g.planet_bore_mm, 3.0, 50.0, 16.0);
            g.sun_teeth = g.sun_teeth.clamp(6, 60);
            g.planet_teeth = g.planet_teeth.clamp(6, 90);
            g.num_planets = g.num_planets.clamp(1, 8);
        }
        GearboxSpec::Cycloidal(c) => {
            c.num_lobes = c.num_lobes.clamp(5, 60);
            c.disc_count = c.disc_count.clamp(1, 2);
            c.output_pin_count = c.output_pin_count.clamp(3, 12);
            clamp_finite(&mut c.pin_circle_radius_mm, 12.0, 120.0, 38.5);
            clamp_finite(&mut c.roller_radius_mm, 0.5, 10.0, 2.0);
            clamp_finite(&mut c.eccentricity_mm, 0.15, 6.0, 1.25);
            clamp_finite(&mut c.disc_thickness_mm, 2.0, 20.0, 5.0);
            clamp_finite(&mut c.backlash_mm, 0.0, 0.5, 0.04);
            clamp_finite(&mut c.input_bore_mm, 2.0, 30.0, 6.0);
            clamp_finite(&mut c.cam_bearing_od_mm, 6.0, 60.0, 15.0);
            clamp_finite(&mut c.output_pin_circle_mm, 12.0, 140.0, 48.0);
            clamp_finite(&mut c.output_pin_dia_mm, 1.5, 16.0, 5.0);
        }
    }

    let m = &mut design.motor;
    m.slot_count = m.slot_count.clamp(6, 72);
    m.pole_pairs = m.pole_pairs.clamp(2, 42);
    clamp_finite(&mut m.stator_od_mm, 24.0, 160.0, 72.0);
    clamp_finite(
        &mut m.stator_id_mm,
        8.0,
        (m.stator_od_mm - 6.0).max(8.0),
        46.0,
    );
    clamp_finite(&mut m.stator_height_mm, 4.0, 50.0, 12.0);
    match &mut m.stator_topology {
        StatorTopology::SlottedConcentrated { slot_fill_factor } => {
            clamp_finite(slot_fill_factor, 0.15, 0.75, 0.48);
        }
        StatorTopology::DistributedWound {
            coil_pitch_slots,
            end_turn_overhang_mm,
            layers,
        } => {
            *coil_pitch_slots = (*coil_pitch_slots).clamp(1, (m.slot_count / 2).max(2));
            clamp_finite(end_turn_overhang_mm, 1.0, 20.0, 4.5);
            *layers = (*layers).clamp(1, 2);
        }
        StatorTopology::ToroidalWound {
            yoke_thickness_mm,
            radial_build_mm,
        } => {
            clamp_finite(yoke_thickness_mm, 1.5, 25.0, 5.5);
            clamp_finite(radial_build_mm, 0.8, 15.0, 2.8);
        }
        StatorTopology::Slotless {
            winding_thickness_mm,
            end_turn_overhang_mm,
        } => {
            clamp_finite(winding_thickness_mm, 1.0, 15.0, 3.0);
            clamp_finite(end_turn_overhang_mm, 1.0, 20.0, 4.0);
        }
    }
    clamp_finite(&mut m.kv_rpm_per_v, 10.0, 1000.0, 100.0);
    clamp_finite(&mut m.phase_resistance_ohm, 0.005, 10.0, 0.09);
    clamp_finite(&mut m.phase_inductance_uh, 5.0, 10_000.0, 140.0);
    clamp_finite(&mut m.bus_voltage_v, 6.0, 120.0, 36.0);
    clamp_finite(&mut m.cont_current_a, 0.5, 200.0, 18.0);
    clamp_finite(&mut m.peak_current_a, m.cont_current_a, 400.0, 45.0);
    clamp_finite(&mut m.winding_max_temp_c, 60.0, 200.0, 120.0);
    clamp_finite(&mut m.thermal_resistance_c_per_w, 0.1, 15.0, 1.65);
    clamp_finite(&mut m.thermal_capacitance_j_per_c, 5.0, 500.0, 42.0);

    let h = &mut design.housing;
    h.mounting_bolt_count = h.mounting_bolt_count.clamp(3, 12);
    h.output_bolt_count = h.output_bolt_count.clamp(3, 12);
    clamp_finite(&mut h.output_bolt_circle_mm, 10.0, 180.0, 38.0);
    clamp_finite(&mut h.wall_thickness_mm, 2.0, 20.0, 5.5);
    clamp_finite(&mut h.flange_thickness_mm, 2.0, 20.0, 5.0);
    clamp_finite(&mut h.axial_clearance_mm, 0.2, 6.0, 1.2);
    clamp_finite(&mut h.cutaway_arc_deg, 90.0, 330.0, 225.0);
    clamp_finite(&mut h.endbell_od_mm, 0.0, 210.0, 0.0);

    let mfg = &mut design.manufacturing;
    clamp_finite(&mut mfg.rotor_back_iron_thickness_mm, 0.6, 5.0, 2.0);
    clamp_finite(&mut mfg.load_moment_arm_mm, 25.0, 1000.0, 150.0);
    clamp_finite(&mut mfg.xy_contour_comp_mm, -0.5, 0.5, 0.0);
    clamp_finite(&mut mfg.hole_expansion_comp_mm, -0.5, 1.0, 0.0);
    clamp_finite(&mut mfg.encoder_magnet_dia_mm, 3.0, 16.0, 6.0);
    clamp_finite(&mut mfg.encoder_magnet_thickness_mm, 0.8, 5.0, 2.5);

    design.sync_derived();
    design.sync_emag_parameters();
}

/// Serialize parametric actuator design wrapped in a schema-versioned JSON envelope.
pub fn serialize_project_json_bytes(design: &ActuatorDesign) -> Result<Vec<u8>, String> {
    let env = ProjectEnvelope {
        schema_version: PROJECT_SCHEMA_VERSION,
        design: design.clone(),
    };
    serde_json::to_vec_pretty(&env).map_err(|e| format!("Failed to serialize design: {e}"))
}

/// Parse parametric actuator design from either versioned `{ "schema_version": 1, "design": ... }`
/// or legacy unversioned `.steps.json` bytes, sanitizing bounds and synchronizing derived fields.
pub fn parse_project_json_bytes(bytes: &[u8]) -> Result<ActuatorDesign, String> {
    let wire: ProjectFileWire =
        serde_json::from_slice(bytes).map_err(|e| format!("Invalid .steps.json format: {e}"))?;
    let mut design = match wire {
        ProjectFileWire::Versioned(env) => {
            if env.schema_version == 0 || env.schema_version > PROJECT_SCHEMA_VERSION {
                return Err(format!(
                    "Unsupported .steps.json schema_version {} (supported: 1..={})",
                    env.schema_version, PROJECT_SCHEMA_VERSION
                ));
            }
            env.design
        }
        ProjectFileWire::Legacy(d) => *d,
    };
    sanitize_loaded_design(&mut design);
    Ok(design)
}

/// Save parametric actuator design to a `.steps.json` file (native desktop).
#[cfg(not(target_arch = "wasm32"))]
pub fn save_project_json(design: &ActuatorDesign, path: &Path) -> Result<(), String> {
    let bytes = serialize_project_json_bytes(design)?;
    std::fs::write(path, bytes).map_err(|e| format!("Failed to write {}: {e}", path.display()))
}

/// Load parametric actuator design from a `.steps.json` file (native desktop).
#[cfg(not(target_arch = "wasm32"))]
pub fn load_project_json(path: &Path) -> Result<ActuatorDesign, String> {
    let bytes =
        std::fs::read(path).map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
    parse_project_json_bytes(&bytes)
}

/// Format an engineering spec sheet & BOM summary in Markdown.
pub fn format_spec_markdown(design: &ActuatorDesign) -> String {
    let report = validate_design(design);
    let perf = analyze_performance_with_report(design, &report, 25.0);
    format_spec_markdown_with_report(design, &report, &perf)
}

/// Zero-redundant-validation Markdown spec sheet reusing cached `ValidationReport` & `PerformanceSummary`.
pub fn format_spec_markdown_with_report(
    design: &ActuatorDesign,
    report: &ValidationReport,
    perf: &PerformanceSummary,
) -> String {
    let m = &design.motor;
    let gearbox_block = match &design.gearbox {
        GearboxSpec::Planetary(g) => format!(
            "## Gearbox (Planetary Involute)\n\
             - Reduction Ratio: **{:.2}:1** (Sun {}, Planet {} x {}, Ring {})\n\
             - Module: {:.2} mm | Pressure Angle: {:.1} deg | Helix: {:.1} deg\n\
             - Face Width: {:.1} mm | Backlash: {:.3} mm\n\
             - Planet Tip Clearance: {:.2} mm",
            perf.gear_ratio,
            g.sun_teeth,
            g.planet_teeth,
            g.num_planets,
            g.ring_teeth,
            g.module_mm,
            g.pressure_angle_deg,
            g.helix_angle_deg,
            g.face_width_mm,
            g.backlash_mm,
            report.dims.planet_tip_clearance_mm,
        ),
        GearboxSpec::Cycloidal(c) => format!(
            "## Gearbox (Cycloidal Drive)\n\
             - Reduction Ratio: **{:.2}:1** ({} lobes, {} ring pins, {} balanced disc(s))\n\
             - Pin Circle Radius: {:.2} mm | Roller Radius: {:.2} mm | Eccentricity: {:.2} mm\n\
             - Disc Thickness: {:.1} mm | Output Pins: {} x {:.1} mm @ {:.1} mm BCD\n\
             - Ring Pin Clearance: {:.2} mm",
            perf.gear_ratio,
            c.num_lobes,
            c.pin_count,
            c.disc_count,
            c.pin_circle_radius_mm,
            c.roller_radius_mm,
            c.eccentricity_mm,
            c.disc_thickness_mm,
            c.output_pin_count,
            c.output_pin_dia_mm,
            c.output_pin_circle_mm,
            report.dims.planet_tip_clearance_mm,
        ),
    };

    format!(
        "# {} — Actuator Specification\n\n{}\n\n\
        {}\n\n\
        ## Motor & Performance ({:.1} V Bus, {})\n\
        - Stator: {:.1} mm OD x {:.1} mm ID x {:.1} mm H ({}N{}P, k_w={:.3})\n\
        - Kv: {:.1} RPM/V | Kt (motor): {:.4} Nm/A | Kt (output): {:.3} Nm/A\n\
        - Predicted Continuous Stall Torque (copper-only thermal model): **{:.2} Nm** @ {:.1} A\n\
        - Configured Continuous Current: {:.1} A | Predicted Winding Temperature at Configured Current: {:.1} C ({:.1} C ambient, {:.1} C winding limit)\n\
        - Peak Output Torque: **{:.2} Nm** @ {:.1} A\n\
        - No-Load Speed: **{:.1} RPM** ({:.1} rad/s)\n\
        - Estimated Efficiency: {:.1}% | {}: {:.2}x\n\n\
        ## Envelope & Mass\n\
        - Outer Diameter: **{:.1} mm** | Axial Length: **{:.1} mm**\n\
        - Estimated Total Mass: **{:.0} g**\n\
        - Reflected Inertia: **{:.4} kg*m^2**\n",
        design.name,
        design.description,
        gearbox_block,
        m.bus_voltage_v,
        m.stator_topology.kind().label(),
        m.stator_od_mm,
        m.stator_id_mm,
        m.stator_height_mm,
        m.slot_count,
        m.pole_pairs * 2,
        perf.winding_factor,
        m.kv_rpm_per_v,
        perf.kt_motor_nm_per_a,
        perf.kt_output_nm_per_a,
        perf.cont_output_torque_nm,
        perf.continuous_rating_current_a,
        m.cont_current_a,
        perf.steady_state_temp_c,
        perf.ambient_temp_c,
        m.winding_max_temp_c,
        perf.peak_output_torque_nm,
        m.peak_current_a,
        perf.no_load_output_rpm,
        perf.no_load_output_rad_s,
        perf.gearbox_efficiency * 100.0,
        perf.stress_metric_short,
        perf.tooth_safety_factor,
        report.dims.housing_od_mm,
        report.dims.total_length_mm,
        report.mass.total_mass_g,
        report.mass.reflected_inertia_kg_m2,
    )
}
