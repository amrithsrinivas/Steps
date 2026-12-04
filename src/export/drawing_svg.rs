use std::fmt::Write;

use crate::design::{
    ActuatorDesign, GearboxSpec, PartFabMethod, ValidationReport, validate_design,
};
use crate::geometry::{
    CadBody, GeneratedAssembly, PartCadSpec, PartRole, part_fab_method_for_role,
};

/// Generate clean 2D orthographic + Section A-A engineering shop prints (SVG in mm A4 landscape)
/// for all custom-manufactured mechanical parts.
pub fn collect_svg_drawing_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Vec<(String, String)> {
    let report = validate_design(design);
    collect_svg_drawing_entries_with_report(design, asm, &report)
}

/// Zero-redundant-validation SVG shop drawing generator reusing a cached `ValidationReport`.
pub fn collect_svg_drawing_entries_with_report(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    report: &ValidationReport,
) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let has_standalone_sub = part
            .submeshes
            .iter()
            .any(|s| s.cad_spec.as_ref().is_some_and(|sp| !sp.is_empty()));
        if let Some(ref spec) = part.cad_spec
            && !spec.is_empty()
        {
            // When Disc B is emitted as its own standalone drawing (`planet_gear_2.svg`),
            // Disc A and Disc B each carry QTY: 1 so shop counts never double-order discs.
            let qty_override = if has_standalone_sub { Some(1) } else { None };
            let svg = render_part_svg(design, part.role, &part.name, spec, report, qty_override);
            out.push((format!("{}.svg", part.role.file_stem()), svg));
        }
        for (idx, sub) in part.submeshes.iter().enumerate() {
            if let Some(ref sub_spec) = sub.cad_spec
                && !sub_spec.is_empty()
            {
                let stem = format!("{}_{}", part.role.file_stem(), idx + 2);
                let svg = render_part_svg(design, part.role, &sub.label, sub_spec, report, Some(1));
                out.push((format!("{stem}.svg"), svg));
            }
        }
    }
    out
}

fn part_qty(design: &ActuatorDesign, role: PartRole) -> u32 {
    match role {
        PartRole::PlanetGear => match &design.gearbox {
            GearboxSpec::Planetary(g) => g.num_planets.max(1),
            GearboxSpec::Cycloidal(c) => c.disc_count.clamp(1, 2),
        },
        _ => 1,
    }
}

fn part_material_label(design: &ActuatorDesign, role: PartRole) -> &'static str {
    let m = match role {
        PartRole::SunGear | PartRole::PlanetGear | PartRole::RingGearInsert => design.gear_material,
        PartRole::PlanetCarrier => design.carrier_material,
        PartRole::RotorBell => {
            if design.manufacturing.motor_source.is_frameless_kit() {
                return "Aluminum 7075-T6";
            }
            return "4140/1018 Steel Flux Ring + 7075-T6";
        }
        _ => design.housing_material,
    };
    m.label()
}

fn part_process_label(design: &ActuatorDesign, role: PartRole) -> &'static str {
    let pm = design.manufacturing.effective_part_processes();
    let m = match role {
        PartRole::RingHousing => pm.ring_housing,
        PartRole::RingGearInsert => pm.ring_insert,
        PartRole::PlanetCarrier => pm.planet_carrier,
        PartRole::SunGear => pm.sun_or_cam,
        PartRole::PlanetGear => pm.planet_or_disc,
        PartRole::RotorBell => pm.rotor_bell,
        PartRole::RearEndbell => pm.rear_endbell,
        _ => PartFabMethod::CncMillTurn,
    };
    m.label()
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

fn render_part_svg(
    design: &ActuatorDesign,
    role: PartRole,
    part_title: &str,
    spec: &PartCadSpec,
    report: &crate::design::ValidationReport,
    qty_override: Option<u32>,
) -> String {
    let qty = qty_override.unwrap_or_else(|| part_qty(design, role));
    let mat_label = part_material_label(design, role);
    let fab_method = part_fab_method_for_role(design, role).unwrap_or(PartFabMethod::CncMillTurn);
    let process_label = part_process_label(design, role);
    let is_printed = fab_method == PartFabMethod::Print3D;
    let is_gear_tooth_part = matches!(role, PartRole::SunGear | PartRole::PlanetGear);
    let ra_note = if is_printed {
        "Process: Additive 3D Print | Ream Critical Bores to Nominal Per tolerances.csv"
    } else {
        match role {
            PartRole::RingHousing
            | PartRole::PlanetCarrier
            | PartRole::RotorBell
            | PartRole::RearEndbell => "General: Ra 1.6 um | Bearing Seats H7/J7/h6: Ra 0.8 um",
            PartRole::RingGearInsert => {
                "General: Ra 1.6 um | Internal Flanks & Dowel Bores H7: Ra 0.8 um"
            }
            PartRole::PlanetGear => "General: Ra 1.6 um | Flanks & Bearing Bores N7: Ra 0.8 um",
            PartRole::SunGear => "General: Ra 1.6 um | Input H7 / Coupler Dowel H7: Ra 0.8 um",
            _ => "General: Ra 3.2 um",
        }
    };
    let od_tol_callout = if is_printed {
        "±0.15 [AS-PRINTED / POST-REAM BORES]"
    } else if is_gear_tooth_part {
        "REF OD [GEAR TIP DIA — SEE DXF/STEP]"
    } else {
        "±0.02 [H7/h6 DATUM -A-]"
    };
    let mut svg = String::with_capacity(8192);
    let _ = writeln!(
        svg,
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 297 210" width="297mm" height="210mm" style="background:#ffffff;font-family:monospace,sans-serif">"#
    );
    let _ = writeln!(
        svg,
        r##"<defs>
  <pattern id="hatch" width="3" height="3" patternTransform="rotate(45 0 0)" patternUnits="userSpaceOnUse">
    <line x1="0" y1="0" x2="0" y2="3" stroke="#555" stroke-width="0.35"/>
  </pattern>
</defs>"##
    );

    // Sheet border
    let _ = writeln!(
        svg,
        r##"<rect x="8" y="8" width="281" height="194" fill="none" stroke="#111" stroke-width="0.6"/>"##
    );

    // Determine exact bounding extents for Top XY and Section RZ views (NEVER clamp dimension values!)
    let mut max_r = 0.0_f64;
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut holes_xy: Vec<(f64, f64, f64)> = Vec::new();
    let mut sec_polygons: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut plan_loops: Vec<(Vec<[f64; 2]>, bool)> = Vec::new(); // (pts, is_outer)

    let contour_max_r = |c: &crate::geometry::CadContour2D| -> f64 {
        c.exact_circle
            .map(|(cen, r)| cen[0].hypot(cen[1]) + r)
            .unwrap_or_else(|| {
                c.points_mm
                    .iter()
                    .map(|p| p[0].hypot(p[1]))
                    .fold(0.0_f64, f64::max)
            })
    };
    let contour_mean_r = |c: &crate::geometry::CadContour2D| -> f64 {
        c.exact_circle.map(|(_, r)| r).unwrap_or_else(|| {
            if c.points_mm.is_empty() {
                0.0
            } else {
                c.points_mm.iter().map(|p| p[0].hypot(p[1])).sum::<f64>()
                    / (c.points_mm.len() as f64)
            }
        })
    };

    match &spec.body {
        CadBody::UnifiedRevolved(uni) => {
            let mut min_bore_r = f64::INFINITY;
            for &[r, z] in &uni.rz_profile_mm {
                let ra = r.abs();
                max_r = max_r.max(ra);
                if ra > 0.2 {
                    min_bore_r = min_bore_r.min(ra);
                }
                z_min = z_min.min(z);
                z_max = z_max.max(z);
            }
            sec_polygons.push(uni.rz_profile_mm.clone());
            let mirror: Vec<[f64; 2]> = uni.rz_profile_mm.iter().map(|&[r, z]| [-r, z]).collect();
            sec_polygons.push(mirror);
            plan_loops.push((circle_pts(0.0, 0.0, max_r, 72), true));
            if min_bore_r.is_finite() && min_bore_r < max_r - 0.2 {
                plan_loops.push((circle_pts(0.0, 0.0, min_bore_r, 48), false));
            }
            for ex in &uni.extra_extrusions {
                let ex_out_r = contour_max_r(&ex.outer);
                let ex_in_r = ex.inner_loops.first().map(contour_mean_r).unwrap_or(0.0);
                z_min = z_min.min(ex.z0_mm);
                z_max = z_max.max(ex.z1_mm);
                if ex_out_r > ex_in_r + 0.05 {
                    sec_polygons.push(vec![
                        [ex_in_r, ex.z0_mm],
                        [ex_out_r, ex.z0_mm],
                        [ex_out_r, ex.z1_mm],
                        [ex_in_r, ex.z1_mm],
                    ]);
                    sec_polygons.push(vec![
                        [-ex_out_r, ex.z0_mm],
                        [-ex_in_r, ex.z0_mm],
                        [-ex_in_r, ex.z1_mm],
                        [-ex_out_r, ex.z1_mm],
                    ]);
                }
                for il in &ex.inner_loops {
                    plan_loops.push((il.points_mm.clone(), false));
                }
            }
            for h in &uni.holes {
                holes_xy.push((h.cx_mm, h.cy_mm, h.cb_r_mm.unwrap_or(h.through_r_mm)));
            }
            for b in &uni.bosses {
                holes_xy.push((b.cx_mm, b.cy_mm, b.outer_r_mm));
            }
        }
        CadBody::StackedExtrusions(st) => {
            for l in &st.layers {
                z_min = z_min.min(l.z0_mm);
                z_max = z_max.max(l.z1_mm);
                let lr_out = l
                    .outer
                    .exact_circle
                    .map(|(_, r)| r)
                    .unwrap_or_else(|| contour_max_r(&l.outer));
                let cx = l.outer.exact_circle.map(|(c, _)| c[0]).unwrap_or(0.0);
                let lr_in = l.inner_loops.first().map(contour_mean_r).unwrap_or(0.0);
                max_r = max_r.max(lr_out + cx.abs());
                sec_polygons.push(vec![
                    [lr_in, l.z0_mm],
                    [cx + lr_out, l.z0_mm],
                    [cx + lr_out, l.z1_mm],
                    [lr_in, l.z1_mm],
                ]);
                sec_polygons.push(vec![
                    [cx - lr_out, l.z0_mm],
                    [-lr_in, l.z0_mm],
                    [-lr_in, l.z1_mm],
                    [cx - lr_out, l.z1_mm],
                ]);
                plan_loops.push((l.outer.points_mm.clone(), true));
                for il in &l.inner_loops {
                    plan_loops.push((il.points_mm.clone(), false));
                }
                for h in &l.circular_holes {
                    holes_xy.push((h.cx_mm, h.cy_mm, h.cb_r_mm_or()));
                }
            }
        }
        CadBody::Extrusions(exts) => {
            if let Some(ex) = exts.first() {
                z_min = ex.z0_mm;
                z_max = ex.z1_mm;
                let lr_out = contour_max_r(&ex.outer);
                max_r = max_r.max(lr_out);
                // Compute true inner-loop section radius (mean radius for toothed/scalloped inner contours)
                let lr_in = ex.inner_loops.first().map(contour_mean_r).unwrap_or(0.0);
                sec_polygons.push(vec![
                    [lr_in, z_min],
                    [lr_out, z_min],
                    [lr_out, z_max],
                    [lr_in, z_max],
                ]);
                sec_polygons.push(vec![
                    [-lr_out, z_min],
                    [-lr_in, z_min],
                    [-lr_in, z_max],
                    [-lr_out, z_max],
                ]);
                plan_loops.push((ex.outer.points_mm.clone(), true));
                for il in &ex.inner_loops {
                    plan_loops.push((il.points_mm.clone(), false));
                }
                for h in &ex.circular_holes {
                    holes_xy.push((h.cx_mm, h.cy_mm, h.cb_r_mm_or()));
                }
            }
        }
        CadBody::Revolutions(revs) => {
            for rev in revs {
                for &[r, z] in &rev.rz_profile_mm {
                    max_r = max_r.max(r.abs());
                    z_min = z_min.min(z);
                    z_max = z_max.max(z);
                }
                sec_polygons.push(rev.rz_profile_mm.clone());
                let mirror: Vec<[f64; 2]> =
                    rev.rz_profile_mm.iter().map(|&[r, z]| [-r, z]).collect();
                sec_polygons.push(mirror);
            }
            if max_r > 0.0 {
                plan_loops.push((circle_pts(0.0, 0.0, max_r, 72), true));
            }
        }
        CadBody::Empty => {}
    }

    if !z_min.is_finite() || !z_max.is_finite() {
        z_min = 0.0;
        z_max = 10.0;
    }
    let true_z_span = (z_max - z_min).max(0.01);
    let true_od = max_r * 2.0;

    // Top View Box (left: cx=78, cy=88, radius fit ~ 54 mm)
    let top_cx = 78.0_f64;
    let top_cy = 88.0_f64;
    let top_scale = (52.0 / max_r.max(2.0)).min(4.0);
    let _ = writeln!(
        svg,
        r##"<text x="16" y="18" font-size="3.6" font-weight="bold" fill="#111">TOP VIEW (XY) — SCALE {:.2}:1</text>"##,
        top_scale
    );
    // Axis crosshairs
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#999" stroke-width="0.25" stroke-dasharray="3,1.5,0.8,1.5"/>"##,
        top_cx - 56.0,
        top_cy,
        top_cx + 56.0,
        top_cy
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#999" stroke-width="0.25" stroke-dasharray="3,1.5,0.8,1.5"/>"##,
        top_cx,
        top_cy - 56.0,
        top_cx,
        top_cy + 56.0
    );

    for (pts, is_outer) in &plan_loops {
        if pts.len() < 3 {
            continue;
        }
        let d: String = pts
            .iter()
            .enumerate()
            .map(|(i, p)| {
                format!(
                    "{}{:.2},{:.2}",
                    if i == 0 { "M" } else { "L" },
                    top_cx + p[0] * top_scale,
                    top_cy - p[1] * top_scale
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
        let sw = if *is_outer { 0.45 } else { 0.35 };
        let _ = writeln!(
            svg,
            r##"<path d="{d} Z" fill="none" stroke="#111" stroke-width="{sw}"/>"##
        );
    }
    for &(hx, hy, hr) in &holes_xy {
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="none" stroke="#111" stroke-width="0.3"/>"##,
            top_cx + hx * top_scale,
            top_cy - hy * top_scale,
            (hr * top_scale).max(0.4)
        );
    }

    // OD dimension line above Top View (uses TRUE un-clamped OD!)
    let r_scaled = max_r * top_scale;
    let dim_y = top_cy - r_scaled - 6.0;
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0055aa" stroke-width="0.3"/>"##,
        top_cx - r_scaled,
        dim_y,
        top_cx + r_scaled,
        dim_y
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.2}" y="{:.2}" font-size="3.2" text-anchor="middle" fill="#0055aa">Ø{:.2} {}</text>"##,
        top_cx,
        dim_y - 1.5,
        true_od,
        od_tol_callout
    );

    // Section A-A View (right: x=212, y=88, clamped cleanly inside x=289 border)
    let sec_cx = 212.0_f64;
    let sec_cy = 88.0_f64;
    let z_mid = 0.5 * (z_min + z_max);
    let sec_scale = (40.0 / max_r.max(2.0))
        .min(95.0 / true_z_span.max(1.5))
        .min(3.5);
    let _ = writeln!(
        svg,
        r##"<text x="155" y="18" font-size="3.6" font-weight="bold" fill="#111">SECTION A-A (AXIAL RZ) — SCALE {:.2}:1</text>"##,
        sec_scale
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="25" x2="{:.2}" y2="152" stroke="#999" stroke-width="0.25" stroke-dasharray="3,1.5,0.8,1.5"/>"##,
        sec_cx, sec_cx
    );
    for poly in &sec_polygons {
        if poly.len() < 3 {
            continue;
        }
        let d: String = poly
            .iter()
            .enumerate()
            .map(|(i, &[r, z])| {
                format!(
                    "{}{:.2},{:.2}",
                    if i == 0 { "M" } else { "L" },
                    sec_cx + r * sec_scale,
                    sec_cy - (z - z_mid) * sec_scale
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
        let _ = writeln!(
            svg,
            r##"<path d="{d} Z" fill="url(#hatch)" stroke="#111" stroke-width="0.4"/>"##
        );
    }

    let sec_len_y0 = sec_cy - (z_max - z_mid) * sec_scale;
    let sec_len_y1 = sec_cy - (z_min - z_mid) * sec_scale;
    let dim_x = (sec_cx + max_r * sec_scale + 5.0).min(266.0);
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0055aa" stroke-width="0.3"/>"##,
        dim_x, sec_len_y0, dim_x, sec_len_y1
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.2}" y="{:.2}" font-size="3.0" fill="#0055aa">{:.2} mm</text>"##,
        dim_x + 1.5,
        sec_cy + 1.0,
        true_z_span
    );

    // Engineering Title Block (bottom: y=166..202)
    let _ = writeln!(
        svg,
        r##"<rect x="8" y="166" width="281" height="36" fill="#fafafa" stroke="#111" stroke-width="0.5"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<line x1="150" y1="166" x2="150" y2="202" stroke="#111" stroke-width="0.4"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<text x="12" y="173" font-size="4.2" font-weight="bold" fill="#111">{} — {} (QTY: {})</text>"##,
        xml_escape(&design.name),
        xml_escape(part_title),
        qty
    );
    let _ = writeln!(
        svg,
        r##"<text x="12" y="180" font-size="3.1" fill="#222">Material: {} | Process: {}</text>"##,
        xml_escape(mat_label),
        xml_escape(process_label)
    );
    let _ = writeln!(
        svg,
        r##"<text x="12" y="187" font-size="3.0" fill="#333">{}</text>"##,
        xml_escape(ra_note)
    );
    let _ = writeln!(
        svg,
        r##"<text x="12" y="194" font-size="2.8" fill="#555">Standard: ISO 2768-mK | Projection: Third Angle (Units: mm) | Bearing Ref: {} / {}</text>"##,
        xml_escape(report.cots.main_output_bearing.sku),
        xml_escape(report.cots.rotor_bearing.sku)
    );
    if is_printed {
        let _ = writeln!(
            svg,
            r##"<text x="155" y="174" font-size="3.0" fill="#111">PRINT &amp; POST-PROCESS NOTES:</text>
<text x="155" y="180" font-size="2.7" fill="#333">1. As-printed general tolerance ±0.15 mm; ream bearing/pin bores.</text>
<text x="155" y="186" font-size="2.7" fill="#333">2. Apply XY contour/hole comp from STL/3MF export per tolerances.csv.</text>
<text x="155" y="192" font-size="2.7" fill="#333">3. Install brass heat-set inserts squarely prior to final assembly.</text>
<text x="155" y="198" font-size="2.7" fill="#333">4. Exported by Steps Parametric Actuator Studio (DWG Rev A).</text>"##
        );
    } else {
        let _ = writeln!(
            svg,
            r##"<text x="155" y="174" font-size="3.0" fill="#111">GD&amp;T NOTES:</text>
<text x="155" y="180" font-size="2.7" fill="#333">1. Concentricity of H7 bearing seats to Datum -A-: 0.015 mm.</text>
<text x="155" y="186" font-size="2.7" fill="#333">2. Perpendicularity of flange face to Bore Axis -A-: 0.02 mm.</text>
<text x="155" y="192" font-size="2.7" fill="#333">3. Deburr all sharp edges 0.15x45 deg; tap/ream per BOM.csv.</text>
<text x="155" y="198" font-size="2.7" fill="#333">4. Exported by Steps Parametric Actuator Studio (DWG Rev A).</text>"##
        );
    }

    let _ = writeln!(svg, "</svg>");
    svg
}

trait HoleExtent {
    fn cb_r_mm_or(&self) -> f64;
}

impl HoleExtent for crate::geometry::HoleFeature2D {
    fn cb_r_mm_or(&self) -> f64 {
        self.counterbore_radius_mm.unwrap_or(self.radius_mm)
    }
}

fn circle_pts(cx: f64, cy: f64, r: f64, n: usize) -> Vec<[f64; 2]> {
    (0..n)
        .map(|k| {
            let a = std::f64::consts::TAU * (k as f64) / (n as f64);
            [cx + r * a.cos(), cy + r * a.sin()]
        })
        .collect()
}
