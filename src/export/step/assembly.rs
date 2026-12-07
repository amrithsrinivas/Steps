//! Per-part and full multi-body assembly STEP AP214 export orchestration.

#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;

use crate::design::{ActuatorDesign, GearboxSpec, ValidationReport, validate_design};
use crate::geometry::{
    CadContour2D, ExtrudedCadPart, GeneratedAssembly, GeneratedPart, PartCadSpec, PartRole,
    cycloidal_disc_cad_part,
};
use crate::sim::solve_assembly_kinematics;

use super::writer::{StepWriter, escape_step};

fn sanitize_filename_stem(name: &str) -> String {
    let s: String = name
        .to_lowercase()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.trim_matches('_').is_empty() {
        "actuator".to_string()
    } else {
        s
    }
}

fn export_cad_spec_step_string(
    design: &ActuatorDesign,
    part_label: &str,
    stem: &str,
    spec: &PartCadSpec,
) -> Result<String, String> {
    if spec.is_empty() {
        return Err(format!("Part {part_label} has empty solid list"));
    }
    let filename = format!("{stem}.step");
    let mut writer = StepWriter::new(&format!("{} - {}", design.name, part_label), &filename);
    let solids = writer.emit_cad_spec_solids(spec);
    writer.bind_product_shape(stem, &solids);
    Ok(writer.finish())
}

/// Export a single custom-manufactured CAD part to ISO 10303-21 AP214 `.step` text.
pub fn export_part_step_string(
    design: &ActuatorDesign,
    part: &GeneratedPart,
) -> Result<String, String> {
    let spec = part.cad_spec.as_ref().ok_or_else(|| {
        format!(
            "Part {} has no parametric CAD spec for STEP export",
            part.name
        )
    })?;
    export_cad_spec_step_string(design, &part.name, part.role.file_stem(), spec)
}

/// Stream each custom-manufactured STEP part and `<name>_assembly.step` directly into a sink
/// one file at a time (avoiding peak RAM accumulation across all STEP buffers in ZIP exports).
pub fn stream_step_entries_with_report<F>(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    rep: &ValidationReport,
    mut sink: F,
) -> Result<(), String>
where
    F: FnMut(&str, &str) -> Result<(), String>,
{
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        if let Some(ref spec) = part.cad_spec
            && !spec.is_empty()
        {
            let txt = export_part_step_string(design, part)?;
            let name = format!("{}.step", part.role.file_stem());
            sink(&name, &txt)?;
        }
        // Export standalone STEP for sub-parts carrying their own CAD spec (e.g. Cycloidal Disc B)
        for (idx, sub) in part.submeshes.iter().enumerate() {
            if let Some(ref sub_spec) = sub.cad_spec
                && !sub_spec.is_empty()
            {
                let stem = format!("{}_{}", part.role.file_stem(), idx + 2);
                let txt = export_cad_spec_step_string(design, &sub.label, &stem, sub_spec)?;
                let name = format!("{stem}.step");
                sink(&name, &txt)?;
            }
        }
    }

    let asm_txt = build_assembly_step_string(design, asm, rep);
    let asm_filename = format!("{}_assembly.step", sanitize_filename_stem(&design.name));
    sink(&asm_filename, &asm_txt)
}

/// Export all custom-manufactured parts (including standalone sub-parts like Cycloidal Disc B)
/// plus a positioned assembly-level `<name>_assembly.step`, reusing a precomputed `ValidationReport`.
pub fn collect_step_entries_with_report(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    rep: &ValidationReport,
) -> Result<Vec<(String, String)>, String> {
    let mut out = Vec::new();
    stream_step_entries_with_report(design, asm, rep, |name, txt| {
        out.push((name.to_string(), txt.to_string()));
        Ok(())
    })?;
    Ok(out)
}

/// Export all custom-manufactured parts plus `<name>_assembly.step`.
pub fn collect_step_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<(String, String)>, String> {
    let rep = validate_design(design);
    collect_step_entries_with_report(design, asm, &rep)
}

fn build_assembly_step_string(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    rep: &ValidationReport,
) -> String {
    let asm_filename = format!("{}_assembly.step", sanitize_filename_stem(&design.name));
    let mut writer = StepWriter::new(&format!("{} Full Assembly", design.name), &asm_filename);
    let asm_prod_ctx = writer.prod_ctx_id;
    let asm_pd_ctx = writer.prod_def_ctx_id;
    let ctx = writer.ctx_id;
    let esc_name = escape_step(&design.name);

    let top_prod = writer.emit_fmt(format_args!(
        "PRODUCT('{esc_name}','{esc_name}','',(#{asm_prod_ctx}))"
    ));
    let top_pdf = writer.emit_fmt(format_args!(
        "PRODUCT_DEFINITION_FORMATION('','',#{top_prod})"
    ));
    let top_pd = writer.emit_fmt(format_args!(
        "PRODUCT_DEFINITION('assembly','',#{top_pdf},#{asm_pd_ctx})"
    ));
    let top_pds = writer.emit_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{top_pd})"));
    let top_ax = writer.axis2([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let top_shape_rep = writer.emit_fmt(format_args!(
        "SHAPE_REPRESENTATION('{esc_name}',(#{top_ax}),#{ctx})"
    ));
    writer.emit_fmt(format_args!(
        "SHAPE_DEFINITION_REPRESENTATION(#{top_pds},#{top_shape_rep})"
    ));

    let cots = &rep.cots;
    let env = &rep.envelope;
    let kin_pose = solve_assembly_kinematics(design, 0.0);

    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let Some(ref spec) = part.cad_spec else {
            continue;
        };
        if spec.is_empty() {
            continue;
        }
        let solids = writer.emit_cad_spec_solids(spec);
        let (child_pd, child_rep, child_ax) =
            writer.bind_product_shape(part.role.file_stem(), &solids);

        if part.role == PartRole::PlanetGear {
            match &design.gearbox {
                GearboxSpec::Planetary(g) => {
                    let np = g.num_planets.max(1);
                    let orbit_r = g.carrier_orbit_radius_mm() as f64;
                    for k in 0..np {
                        let (px, py, spin) = match kin_pose.orbiting_elements.get(k as usize) {
                            Some(elem) => (
                                elem.x_mm as f64,
                                elem.y_mm as f64,
                                elem.world_spin_rad as f64,
                            ),
                            None => {
                                let a = std::f64::consts::TAU * (k as f64) / (np as f64);
                                (orbit_r * a.cos(), orbit_r * a.sin(), a)
                            }
                        };
                        writer.place_instance(
                            &format!("planet_{}", k + 1),
                            &format!("Planet Gear {}", k + 1),
                            (top_pd, top_shape_rep),
                            (child_pd, child_rep, child_ax),
                            (
                                [px, py, 0.0],
                                [0.0, 0.0, 1.0],
                                [spin.cos(), spin.sin(), 0.0],
                            ),
                        );
                    }
                }
                GearboxSpec::Cycloidal(c) => {
                    let disc_n = c.disc_count.clamp(1, 2);
                    let disc_t = c.disc_thickness_mm.max(2.5);
                    let disc_gap = c.disc_spacing_mm();
                    let ecc = c.eccentricity_mm as f64;
                    writer.place_instance(
                        "cycloidal_disc_a",
                        "Cycloidal Disc A (0 deg)",
                        (top_pd, top_shape_rep),
                        (child_pd, child_rep, child_ax),
                        ([ecc, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                    );
                    if disc_n == 2 {
                        let disc_b_solids = if let Some(sub_spec) = part
                            .submeshes
                            .first()
                            .and_then(|s| s.cad_spec.as_ref())
                            .filter(|s| !s.is_empty())
                        {
                            writer.emit_cad_spec_solids(sub_spec)
                        } else {
                            let disc_b_cad = cycloidal_disc_cad_part(
                                design,
                                c,
                                cots,
                                1.0,
                                disc_t + disc_gap,
                                2.0 * disc_t + disc_gap,
                                "CycloidalDisc_B",
                            );
                            vec![writer.emit_extruded_solid(&disc_b_cad)]
                        };
                        let (db_pd, db_rep, db_ax) =
                            writer.bind_product_shape("cycloidal_disc_b", &disc_b_solids);
                        // Disc B's CAD spec already sits at its axial Z range [disc_t + disc_gap, ...];
                        // translate strictly in XY by (-ecc, 0, 0).
                        writer.place_instance(
                            "cycloidal_disc_b",
                            "Cycloidal Disc B (180 deg)",
                            (top_pd, top_shape_rep),
                            (db_pd, db_rep, db_ax),
                            ([-ecc, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                        );
                    }
                }
            }
        } else {
            writer.place_instance(
                part.role.file_stem(),
                &part.name,
                (top_pd, top_shape_rep),
                (child_pd, child_rep, child_ax),
                ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            );
        }
    }

    // Positioned COTS Main Output Bearing & Rotor Bearing from ActuatorEnvelope
    let out_brg_part = ExtrudedCadPart {
        name: format!("COTS_{}", cots.main_output_bearing.sku),
        z0_mm: env.z_out_brg_bot as f64,
        z1_mm: env.z_out_brg_top as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(
            0.0,
            0.0,
            (0.5 * cots.main_output_bearing.od_mm) as f64,
            48,
            "COTS",
        ),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            (0.5 * cots.main_output_bearing.bore_mm) as f64,
            48,
            "COTS",
        )],
        circular_holes: Vec::new(),
    };
    let ob_solid = writer.emit_extruded_solid(&out_brg_part);
    let (ob_pd, ob_rep, ob_ax) =
        writer.bind_product_shape(cots.main_output_bearing.sku, &[ob_solid]);
    writer.place_instance(
        "cots_main_output_bearing",
        cots.main_output_bearing.sku,
        (top_pd, top_shape_rep),
        (ob_pd, ob_rep, ob_ax),
        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
    );

    let rear_brg_part = ExtrudedCadPart {
        name: format!("COTS_{}", cots.rotor_bearing.sku),
        z0_mm: env.z_rear_brg_0 as f64,
        z1_mm: env.z_rear_brg_1 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(
            0.0,
            0.0,
            (0.5 * cots.rotor_bearing.od_mm) as f64,
            36,
            "COTS",
        ),
        inner_loops: vec![CadContour2D::circle(
            0.0,
            0.0,
            (0.5 * cots.rotor_bearing.bore_mm) as f64,
            36,
            "COTS",
        )],
        circular_holes: Vec::new(),
    };
    let rb_solid = writer.emit_extruded_solid(&rear_brg_part);
    let (rb_pd, rb_rep, rb_ax) = writer.bind_product_shape(cots.rotor_bearing.sku, &[rb_solid]);
    writer.place_instance(
        "cots_rotor_bearing",
        cots.rotor_bearing.sku,
        (top_pd, top_shape_rep),
        (rb_pd, rb_rep, rb_ax),
        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
    );

    // Positioned COTS planet/cam bearings, carrier/output pins & cycloidal ring roller pins
    let z_carrier_top = env.z_out_brg_top.max(env.z_carrier_top) as f64;
    match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let brg_w = cots
                .planet_or_cam_bearing
                .width_mm
                .min(g.face_width_mm)
                .max(2.0) as f64;
            let zb0 = 0.5 * (g.face_width_mm as f64 - brg_w);
            let pb_part = ExtrudedCadPart {
                name: format!("COTS_{}", cots.planet_or_cam_bearing.sku),
                z0_mm: zb0,
                z1_mm: zb0 + brg_w,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(
                    0.0,
                    0.0,
                    (0.5 * cots.planet_or_cam_bearing.od_mm) as f64,
                    32,
                    "COTS",
                ),
                inner_loops: vec![CadContour2D::circle(
                    0.0,
                    0.0,
                    (0.5 * cots.planet_or_cam_bearing.bore_mm) as f64,
                    32,
                    "COTS",
                )],
                circular_holes: Vec::new(),
            };
            let pb_solid = writer.emit_extruded_solid(&pb_part);
            let (pb_pd, pb_rep, pb_ax) =
                writer.bind_product_shape(cots.planet_or_cam_bearing.sku, &[pb_solid]);

            let pin_part = ExtrudedCadPart {
                name: format!(
                    "COTS_DIN6325_{:.0}mm",
                    cots.planet_or_output_pin.diameter_mm
                ),
                z0_mm: -0.45,
                z1_mm: z_carrier_top + cots.planet_pin_eclip.thickness_mm as f64 + 0.30,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(
                    0.0,
                    0.0,
                    (0.5 * cots.planet_or_output_pin.diameter_mm) as f64,
                    24,
                    "COTS",
                ),
                inner_loops: Vec::new(),
                circular_holes: Vec::new(),
            };
            let pin_solid = writer.emit_extruded_solid(&pin_part);
            let (pn_pd, pn_rep, pn_ax) = writer.bind_product_shape(&pin_part.name, &[pin_solid]);

            let orbit_r = g.carrier_orbit_radius_mm() as f64;
            let np = g.num_planets.max(1);
            for k in 0..np {
                let a = std::f64::consts::TAU * (k as f64) / (np as f64);
                let px = orbit_r * a.cos();
                let py = orbit_r * a.sin();
                writer.place_instance(
                    &format!("cots_planet_brg_{}", k + 1),
                    cots.planet_or_cam_bearing.sku,
                    (top_pd, top_shape_rep),
                    (pb_pd, pb_rep, pb_ax),
                    ([px, py, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
                writer.place_instance(
                    &format!("cots_carrier_pin_{}", k + 1),
                    &pin_part.name,
                    (top_pd, top_shape_rep),
                    (pn_pd, pn_rep, pn_ax),
                    ([px, py, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
            }
        }
        GearboxSpec::Cycloidal(c) => {
            // COTS / Custom-Unconstrained Eccentric Cam Bearing(s) & Output Pins via shared fit helper
            let (cam_od_mm, cam_journal_mm, actual_pin_d) = design.resolved_cycloidal_fit(c, cots);
            let disc_n = c.disc_count.clamp(1, 2);
            let disc_t = c.disc_thickness_mm.max(2.5) as f64;
            let disc_gap = c.disc_spacing_mm() as f64;
            let ecc = c.eccentricity_mm as f64;
            let cb_part = ExtrudedCadPart {
                name: format!("COTS_{}", cots.planet_or_cam_bearing.sku),
                z0_mm: 0.1,
                z1_mm: (disc_t - 0.1).max(1.5),
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, (0.5 * cam_od_mm) as f64, 36, "COTS"),
                inner_loops: vec![CadContour2D::circle(
                    0.0,
                    0.0,
                    (0.5 * cam_journal_mm) as f64,
                    36,
                    "COTS",
                )],
                circular_holes: Vec::new(),
            };
            let cb_solid = writer.emit_extruded_solid(&cb_part);
            let (cb_pd, cb_rep, cb_ax) =
                writer.bind_product_shape(cots.planet_or_cam_bearing.sku, &[cb_solid]);
            for k in 0..disc_n {
                let sign = if k == 0 { 1.0 } else { -1.0 };
                let z_off = (k as f64) * (disc_t + disc_gap);
                writer.place_instance(
                    &format!("cots_cam_brg_{}", k + 1),
                    cots.planet_or_cam_bearing.sku,
                    (top_pd, top_shape_rep),
                    (cb_pd, cb_rep, cb_ax),
                    ([sign * ecc, 0.0, z_off], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
            }

            // COTS Outer Ring DIN 5402 Needle Rollers
            let roller_r = if design.manufacturing.engineering_mode
                == crate::design::EngineeringMode::CotsSnapped
            {
                0.5 * cots.cycloidal_ring_roller.diameter_mm as f64
            } else {
                c.roller_radius_mm as f64
            };
            let roller_z_mid = 0.5 * (env.z_gear_bot + env.z_gear_top) as f64;
            let roller_half_len = (0.5 * cots.cycloidal_ring_roller_length_mm as f64)
                .min(0.5 * (env.z_gear_top - env.z_gear_bot) as f64 - 0.05)
                .max(0.4);
            let roller_part = ExtrudedCadPart {
                name: format!(
                    "COTS_DIN5402_D{:.1}x{:.1}",
                    roller_r * 2.0,
                    roller_half_len * 2.0
                ),
                z0_mm: roller_z_mid - roller_half_len,
                z1_mm: roller_z_mid + roller_half_len,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, roller_r, 24, "COTS"),
                inner_loops: Vec::new(),
                circular_holes: Vec::new(),
            };
            let roller_solid = writer.emit_extruded_solid(&roller_part);
            let (rl_pd, rl_rep, rl_ax) =
                writer.bind_product_shape(&roller_part.name, &[roller_solid]);
            let rp = c.pin_circle_radius_mm as f64;
            let n_ring = c.pin_count.max(6);
            for j in 0..n_ring {
                let a = std::f64::consts::TAU * (j as f64) / (n_ring as f64);
                writer.place_instance(
                    &format!("cots_ring_roller_{}", j + 1),
                    &roller_part.name,
                    (top_pd, top_shape_rep),
                    (rl_pd, rl_rep, rl_ax),
                    (
                        [rp * a.cos(), rp * a.sin(), 0.0],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                    ),
                );
            }

            // COTS Output Drive Pins
            let pin_part = ExtrudedCadPart {
                name: format!("COTS_DIN6325_{:.1}mm", actual_pin_d),
                z0_mm: 0.15,
                z1_mm: z_carrier_top - 0.15,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, (0.5 * actual_pin_d) as f64, 24, "COTS"),
                inner_loops: Vec::new(),
                circular_holes: Vec::new(),
            };
            let pin_solid = writer.emit_extruded_solid(&pin_part);
            let (pn_pd, pn_rep, pn_ax) = writer.bind_product_shape(&pin_part.name, &[pin_solid]);
            let out_r = 0.5 * c.output_pin_circle_mm as f64;
            let n_out = c.output_pin_count.clamp(3, 12);
            for k in 0..n_out {
                let a = std::f64::consts::TAU * (k as f64) / (n_out as f64);
                writer.place_instance(
                    &format!("cots_output_pin_{}", k + 1),
                    &pin_part.name,
                    (top_pd, top_shape_rep),
                    (pn_pd, pn_rep, pn_ax),
                    (
                        [out_r * a.cos(), out_r * a.sin(), 0.0],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                    ),
                );
            }
        }
    }

    writer.finish()
}

#[cfg(not(target_arch = "wasm32"))]
pub fn export_all_steps(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    dir: &Path,
) -> Result<(), String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create STEP dir {}: {e}", dir.display()))?;
    for (name, txt) in collect_step_entries(design, asm)? {
        let p = dir.join(name);
        std::fs::write(&p, txt).map_err(|e| format!("Failed to write {}: {e}", p.display()))?;
    }
    Ok(())
}
