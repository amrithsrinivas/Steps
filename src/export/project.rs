use std::path::Path;

use crate::design::{ActuatorDesign, GearboxSpec, validate_design};
use crate::sim::analyze_performance;

/// Serialize parametric actuator design to pretty JSON bytes.
pub fn serialize_project_json_bytes(design: &ActuatorDesign) -> Result<Vec<u8>, String> {
    serde_json::to_vec_pretty(design).map_err(|e| format!("Failed to serialize design: {e}"))
}

/// Parse parametric actuator design from UTF-8 JSON bytes and synchronize derived dimensions.
pub fn parse_project_json_bytes(bytes: &[u8]) -> Result<ActuatorDesign, String> {
    let mut design: ActuatorDesign = serde_json::from_slice(bytes)
        .map_err(|e| format!("Invalid .steps.json format: {e}"))?;
    design.sync_derived();
    Ok(design)
}

/// Save parametric actuator design to a `.steps.json` file (native desktop).
pub fn save_project_json(design: &ActuatorDesign, path: &Path) -> Result<(), String> {
    let bytes = serialize_project_json_bytes(design)?;
    std::fs::write(path, bytes).map_err(|e| format!("Failed to write {}: {e}", path.display()))
}

/// Load parametric actuator design from a `.steps.json` file (native desktop).
pub fn load_project_json(path: &Path) -> Result<ActuatorDesign, String> {
    let bytes =
        std::fs::read(path).map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
    parse_project_json_bytes(&bytes)
}

/// Format an engineering spec sheet & BOM summary in Markdown.
pub fn format_spec_markdown(design: &ActuatorDesign) -> String {
    let report = validate_design(design);
    let perf = analyze_performance(design, 25.0);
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
        - Continuous Output Torque: **{:.2} Nm** @ {:.1} A (Steady Temp: {:.1} C)\n\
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
        m.cont_current_a,
        perf.steady_state_temp_c,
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
