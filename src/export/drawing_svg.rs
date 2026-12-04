use std::fmt::Write;

use crate::design::{ActuatorDesign, GearboxSpec, PartFabMethod, validate_design};
use crate::geometry::{GeneratedAssembly, GeneratedPart, PartCadSpec, PartRole};

/// Generate clean 2D orthographic + Section A-A engineering shop prints (SVG in mm A4 landscape)
/// for all custom-manufactured mechanical parts.
pub fn collect_svg_drawing_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Vec<(String, String)> {
    let report = validate_design(design);
    let mut out = Vec::new();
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
        let svg = render_part_svg(design, part, spec, &report);
        out.push((format!("{}.svg", part.role.file_stem()), svg));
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
    part: &GeneratedPart,
    spec: &PartCadSpec,
    report: &crate::design::ValidationReport,
) -> String {
    let qty = part_qty(design, part.role);
    let mat_label = part_material_label(design, part.role);
    let process_label = part_process_label(design, part.role);
    let ra_note = match part.role {
        PartRole::RingHousing
        | PartRole::PlanetCarrier
        | PartRole::RotorBell
        | PartRole::RearEndbell => "General: Ra 1.6 um | Bearing Seats H7/J7/h6: Ra 0.8 um",
        PartRole::RingGearInsert | PartRole::PlanetGear => {
            "General: Ra 1.6 um | Flanks & Bearing Bores N7: Ra 0.8 um"
        }
        PartRole::SunGear => "General: Ra 1.6 um | Input H7 / Coupler Dowel H7: Ra 0.8 um",
        _ => "General: Ra 3.2 um",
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

    // Determine bounding extents for Top XY and Section RZ views
    let mut max_r = 10.0_f64;
    let mut z_min = 0.0_f64;
    let mut z_max = 10.0_f64;
    let mut holes_xy: Vec<(f64, f64, f64)> = Vec::new();
    let mut sec_polygons: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut plan_loops: Vec<(Vec<[f64; 2]>, bool)> = Vec::new(); // (pts, is_outer)

    if let Some(ref uni) = spec.unified_revolved {
        z_min = f64::INFINITY;
        z_max = f64::NEG_INFINITY;
        for &[r, z] in &uni.rz_profile_mm {
            max_r = max_r.max(r.abs());
            z_min = z_min.min(z);
            z_max = z_max.max(z);
        }
        sec_polygons.push(uni.rz_profile_mm.clone());
        let mirror: Vec<[f64; 2]> = uni.rz_profile_mm.iter().map(|&[r, z]| [-r, z]).collect();
        sec_polygons.push(mirror);
        plan_loops.push((circle_pts(0.0, 0.0, max_r, 72), true));
        for h in &uni.holes {
            holes_xy.push((h.cx_mm, h.cy_mm, h.cb_r_mm.unwrap_or(h.through_r_mm)));
        }
        for b in &uni.bosses {
            holes_xy.push((b.cx_mm, b.cy_mm, b.outer_r_mm));
        }
    } else if let Some(ref st) = spec.stacked_solid {
        z_min = f64::INFINITY;
        z_max = f64::NEG_INFINITY;
        for l in &st.layers {
            z_min = z_min.min(l.z0_mm);
            z_max = z_max.max(l.z1_mm);
            let lr_out = l
                .outer
                .exact_circle
                .map(|(_, r)| r)
                .unwrap_or_else(|| l.outer.points_mm.iter().map(|p| p[0].hypot(p[1])).fold(1.0, f64::max));
            let cx = l.outer.exact_circle.map(|(c, _)| c[0]).unwrap_or(0.0);
            let lr_in = l
                .inner_loops
                .first()
                .and_then(|lp| lp.exact_circle.map(|(_, r)| r))
                .unwrap_or(1.5);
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
    } else if let Some(ex) = spec.extrusions.first() {
        z_min = ex.z0_mm;
        z_max = ex.z1_mm;
        let lr_out = ex
            .outer
            .exact_circle
            .map(|(_, r)| r)
            .unwrap_or_else(|| ex.outer.points_mm.iter().map(|p| p[0].hypot(p[1])).fold(1.0, f64::max));
        max_r = max_r.max(lr_out);
        let lr_in = ex
            .inner_loops
            .first()
            .and_then(|lp| lp.exact_circle.map(|(_, r)| r))
            .unwrap_or(lr_out * 0.65);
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

    if !z_min.is_finite() || !z_max.is_finite() {
        z_min = 0.0;
        z_max = 10.0;
    }

    // Top View Box (left: cx=78, cy=88, radius fit ~ 54 mm)
    let top_cx = 78.0_f64;
    let top_cy = 88.0_f64;
    let top_scale = (52.0 / max_r.max(5.0)).min(2.2);
    let _ = writeln!(
        svg,
        r##"<text x="16" y="18" font-size="3.6" font-weight="bold" fill="#111">TOP VIEW (XY) — SCALE {:.2}:1</text>"##,
        top_scale
    );
    // Axis crosshairs
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#999" stroke-width="0.25" stroke-dasharray="3,1.5,0.8,1.5"/>"##,
        top_cx - 56.0, top_cy, top_cx + 56.0, top_cy
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#999" stroke-width="0.25" stroke-dasharray="3,1.5,0.8,1.5"/>"##,
        top_cx, top_cy - 56.0, top_cx, top_cy + 56.0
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

    // OD dimension line above Top View
    let r_scaled = max_r * top_scale;
    let dim_y = top_cy - r_scaled - 6.0;
    let _ = writeln!(
        svg,
        r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0055aa" stroke-width="0.3"/>"##,
        top_cx - r_scaled, dim_y, top_cx + r_scaled, dim_y
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.2}" y="{:.2}" font-size="3.2" text-anchor="middle" fill="#0055aa">Ø{:.2} ±0.02 [H7/h6 DATUM -A-]</text>"##,
        top_cx,
        dim_y - 1.5,
        max_r * 2.0
    );

    // Section A-A View (right: x=212, y=88, clamped cleanly inside x=289 border)
    let sec_cx = 212.0_f64;
    let sec_cy = 88.0_f64;
    let z_span = (z_max - z_min).max(3.0);
    let z_mid = 0.5 * (z_min + z_max);
    let sec_scale = (40.0 / max_r.max(5.0)).min(95.0 / z_span).min(2.1);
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
        z_span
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
        xml_escape(&part.name),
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
    let _ = writeln!(
        svg,
        r##"<text x="155" y="174" font-size="3.0" fill="#111">GD&amp;T NOTES:</text>
<text x="155" y="180" font-size="2.7" fill="#333">1. Concentricity of H7 bearing seats to Datum -A-: 0.015 mm.</text>
<text x="155" y="186" font-size="2.7" fill="#333">2. Perpendicularity of flange face to Bore Axis -A-: 0.02 mm.</text>
<text x="155" y="192" font-size="2.7" fill="#333">3. Deburr all sharp edges 0.15x45 deg; tap/ream per BOM.csv.</text>
<text x="155" y="198" font-size="2.7" fill="#333">4. Exported by Steps Parametric Actuator Studio (DWG Rev A).</text>"##
    );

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
