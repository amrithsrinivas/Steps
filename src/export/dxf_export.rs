use std::io::Cursor;

use dxf::entities::{Circle, Entity, EntityType, LwPolyline, Text};
use dxf::enums::{AcadVersion, Units};
use dxf::tables::Layer;
use dxf::{Drawing, LwPolylineVertex};

use crate::geometry::{CadContour2D, DxfDrawingSpec, GeneratedAssembly};

fn ensure_layers(drawing: &mut Drawing) {
    let layers = [
        ("CUT_OUTER", 7),
        ("CUT_HOLES", 1),
        ("BORE_H7_FINISH", 5),
        ("KEEP_OUT", 3),
        ("ANNOTATION", 2),
    ];
    for (name, color_idx) in layers {
        if drawing.layers().all(|l| l.name != name) {
            let mut layer = Layer {
                name: name.to_string(),
                ..Default::default()
            };
            layer.color = dxf::Color::from_index(color_idx);
            drawing.add_layer(layer);
        }
    }
}

fn add_contour(drawing: &mut Drawing, contour: &CadContour2D) {
    if let Some(([cx, cy], r)) = contour.exact_circle {
        let circle = Circle::new(dxf::Point::new(cx, cy, 0.0), r);
        let mut ent = Entity::new(EntityType::Circle(circle));
        ent.common.layer = contour.layer.to_string();
        drawing.add_entity(ent);
        return;
    }

    if contour.points_mm.len() < 3 {
        return;
    }
    let mut poly = LwPolyline::default();
    for &[x, y] in &contour.points_mm {
        poly.vertices.push(LwPolylineVertex {
            x,
            y,
            ..Default::default()
        });
    }
    poly.set_is_closed(true);
    let mut ent = Entity::new(EntityType::LwPolyline(poly));
    ent.common.layer = contour.layer.to_string();
    drawing.add_entity(ent);
}

/// Encode a single 2D `DxfDrawingSpec` to R2010 millimeter DXF bytes.
pub fn encode_dxf_bytes(spec: &DxfDrawingSpec) -> Result<Vec<u8>, String> {
    let mut drawing = Drawing::new();
    drawing.header.version = AcadVersion::R2010;
    drawing.header.default_drawing_units = Units::Millimeters;
    ensure_layers(&mut drawing);

    for oc in &spec.outer_contours {
        add_contour(&mut drawing, oc);
    }
    for ic in &spec.inner_contours {
        add_contour(&mut drawing, ic);
    }
    for &(cx, cy, r, layer) in &spec.hole_circles {
        let circle = Circle::new(dxf::Point::new(cx, cy, 0.0), r);
        let mut ent = Entity::new(EntityType::Circle(circle));
        ent.common.layer = layer.to_string();
        drawing.add_entity(ent);
    }

    // Add concise CAD title block annotation outside part bounds
    let max_r = spec
        .outer_contours
        .iter()
        .flat_map(|c| c.points_mm.iter().map(|p| p[0].hypot(p[1])))
        .fold(45.0_f64, f64::max);
    let mut y_cursor = -max_r - 8.0;
    for line in std::iter::once(&spec.title).chain(spec.notes.iter()) {
        let txt = Text {
            value: line.clone(),
            location: dxf::Point::new(-max_r, y_cursor, 0.0),
            text_height: 2.5,
            ..Default::default()
        };
        let mut ent = Entity::new(EntityType::Text(txt));
        ent.common.layer = "ANNOTATION".to_string();
        drawing.add_entity(ent);
        y_cursor -= 4.0;
    }

    let mut cur = Cursor::new(Vec::new());
    drawing
        .save(&mut cur)
        .map_err(|e| format!("Failed to write DXF {}: {e}", spec.file_stem))?;
    Ok(cur.into_inner())
}

/// Collect all Wire-EDM gear profiles, stamping lamination sheets, and mechanical PCB outlines
/// as `(filename.dxf, dxf_bytes)`, including sub-part DXFs (e.g., Cycloidal Disc B).
pub fn collect_dxf_entries(asm: &GeneratedAssembly) -> Result<Vec<(String, Vec<u8>)>, String> {
    let mut out = Vec::new();
    for part in &asm.parts {
        if let Some(ref spec) = part.cad_spec {
            for dxf_spec in &spec.dxf_drawings {
                let bytes = encode_dxf_bytes(dxf_spec)?;
                out.push((format!("{}.dxf", dxf_spec.file_stem), bytes));
            }
        }
        for sub in &part.submeshes {
            if let Some(ref spec) = sub.cad_spec {
                for dxf_spec in &spec.dxf_drawings {
                    let bytes = encode_dxf_bytes(dxf_spec)?;
                    out.push((format!("{}.dxf", dxf_spec.file_stem), bytes));
                }
            }
        }
    }
    Ok(out)
}
