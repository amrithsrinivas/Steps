use std::io::Cursor;
use std::path::{Path, PathBuf};

use glam::Vec3;
use stl_io::{Normal, Triangle, Vertex};

use crate::design::ActuatorDesign;
use crate::geometry::{GeneratedAssembly, GeneratedPart, PartRole, TriMesh};
use crate::sim::{OrbitingElementPose, solve_assembly_kinematics};

fn to_stl_triangles(mesh: &TriMesh) -> Vec<Triangle> {
    let mut tris = Vec::with_capacity(mesh.indices.len());
    for tri in &mesh.indices {
        let p0 = Vec3::from_array(mesh.positions[tri[0] as usize]);
        let p1 = Vec3::from_array(mesh.positions[tri[1] as usize]);
        let p2 = Vec3::from_array(mesh.positions[tri[2] as usize]);
        let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
        tris.push(Triangle {
            normal: Normal::new([n.x, n.y, n.z]),
            vertices: [
                Vertex::new([p0.x, p0.y, p0.z]),
                Vertex::new([p1.x, p1.y, p1.z]),
                Vertex::new([p2.x, p2.y, p2.z]),
            ],
        });
    }
    tris
}

fn encode_stl_bytes(mesh: &TriMesh) -> Result<Vec<u8>, String> {
    let tris = to_stl_triangles(mesh);
    let mut cursor = Cursor::new(Vec::with_capacity(84 + tris.len() * 50));
    stl_io::write_stl(&mut cursor, tris.iter())
        .map_err(|e| format!("Failed to encode binary STL: {e}"))?;
    Ok(cursor.into_inner())
}

fn transform_mesh_xy_spin(src: &TriMesh, elem: &OrbitingElementPose) -> TriMesh {
    let (s, c) = elem.world_spin_rad.sin_cos();
    let mut rotated = src.clone();
    for v in &mut rotated.positions {
        let x = v[0] * c - v[1] * s + elem.x_mm;
        let y = v[0] * s + v[1] * c + elem.y_mm;
        v[0] = x;
        v[1] = y;
    }
    rotated
}

fn build_combined_mesh(design: &ActuatorDesign, asm: &GeneratedAssembly) -> TriMesh {
    let mut combined = TriMesh::empty();
    let pose = solve_assembly_kinematics(design, 0.0);
    for part in &asm.parts {
        if part.role == PartRole::PlanetGear {
            if part.submeshes.is_empty() {
                for p in &pose.orbiting_elements {
                    let xf = transform_mesh_xy_spin(&part.mesh, p);
                    combined.append_translated(&xf, [0.0, 0.0, 0.0]);
                }
            } else {
                if let Some(p0) = pose.orbiting_elements.first() {
                    let xf = transform_mesh_xy_spin(&part.mesh, p0);
                    combined.append_translated(&xf, [0.0, 0.0, 0.0]);
                }
                for (sub, p) in part.submeshes.iter().zip(pose.orbiting_elements.iter().skip(1)) {
                    let xf = transform_mesh_xy_spin(&sub.mesh, p);
                    combined.append_translated(&xf, [0.0, 0.0, 0.0]);
                }
            }
        } else if part.role == PartRole::Bearings {
            combined.append_translated(&part.mesh, [0.0, 0.0, 0.0]);
            for (sub, p) in part.submeshes.iter().zip(pose.orbiting_elements.iter()) {
                let xf = transform_mesh_xy_spin(&sub.mesh, p);
                combined.append_translated(&xf, [0.0, 0.0, 0.0]);
            }
        } else {
            combined.append_translated(&part.mesh, [0.0, 0.0, 0.0]);
            for sub in &part.submeshes {
                combined.append_translated(&sub.mesh, [0.0, 0.0, 0.0]);
            }
        }
    }
    combined
}

fn translate_to_build_plate(mesh: &mut TriMesh) {
    let min_z = mesh
        .positions
        .iter()
        .map(|p| p[2])
        .fold(f32::INFINITY, f32::min);
    if min_z.is_finite() && min_z.abs() > 1e-4 {
        for p in &mut mesh.positions {
            p[2] -= min_z;
        }
    }
}

fn export_mesh_for_part(design: &ActuatorDesign, part: &GeneratedPart, compensated: bool) -> TriMesh {
    let mut m = if compensated
        && let Some(ref cad) = part.cad_spec
        && !cad.is_empty()
        && (design.manufacturing.xy_contour_comp_mm.abs() > 1e-5
            || design.manufacturing.hole_expansion_comp_mm.abs() > 1e-5)
    {
        cad.build_compensated_mesh(
            design.manufacturing.xy_contour_comp_mm,
            design.manufacturing.hole_expansion_comp_mm,
        )
    } else {
        part.mesh.clone()
    };
    translate_to_build_plate(&mut m);
    m
}

/// Generate named `(filename, binary_stl_bytes)` entries for all printable parts + full assembly.
/// Applies XY shrinkage / hole-expansion compensation when `design.manufacturing.fabrication_process.is_printed()`.
pub fn collect_stl_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<(String, Vec<u8>)>, String> {
    let apply_comp = design.manufacturing.fabrication_process.is_printed();
    let mut entries = Vec::new();
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let mesh = export_mesh_for_part(design, part, apply_comp);
        let bytes = encode_stl_bytes(&mesh)?;
        entries.push((format!("{}.stl", part.role.file_stem()), bytes));
        if part.role == PartRole::PlanetGear {
            for (idx, sub) in part.submeshes.iter().enumerate() {
                let mut sub_mesh = if apply_comp
                    && (design.manufacturing.xy_contour_comp_mm.abs() > 1e-5
                        || design.manufacturing.hole_expansion_comp_mm.abs() > 1e-5)
                    && let crate::design::GearboxSpec::Cycloidal(ref c) = design.gearbox
                {
                    let rep = crate::design::validate_design(design);
                    let disc_t = c.disc_thickness_mm.max(2.5);
                    let z0 = disc_t + c.disc_spacing_mm();
                    let disc_b = crate::geometry::cycloidal_disc_cad_part(
                        c,
                        &rep.cots,
                        1.0,
                        z0,
                        z0 + disc_t,
                        "CycloidalDisc_B",
                    );
                    disc_b.to_tri_mesh(
                        design.manufacturing.xy_contour_comp_mm as f64,
                        design.manufacturing.hole_expansion_comp_mm as f64,
                    )
                } else {
                    sub.mesh.clone()
                };
                translate_to_build_plate(&mut sub_mesh);
                let s_bytes = encode_stl_bytes(&sub_mesh)?;
                entries.push((format!("{}_{}.stl", part.role.file_stem(), idx + 2), s_bytes));
            }
        }
    }
    let combined = build_combined_mesh(design, asm);
    entries.push(("full_assembly.stl".to_string(), encode_stl_bytes(&combined)?));
    Ok(entries)
}

/// Export a single part mesh as a binary STL file (millimeters, Z-up).
pub fn export_part_stl(part: &GeneratedPart, path: &Path) -> Result<(), String> {
    let bytes = encode_stl_bytes(&part.mesh)?;
    std::fs::write(path, bytes).map_err(|e| format!("Failed to write STL {}: {e}", path.display()))
}

/// Export all printable parts as individual binary STLs plus an assembled STL into `dir`.
pub fn export_all_stls(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    dir: &Path,
) -> Result<Vec<PathBuf>, String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create export directory {}: {e}", dir.display()))?;

    let entries = collect_stl_entries(design, asm)?;
    let mut written = Vec::with_capacity(entries.len());
    for (name, bytes) in entries {
        let path = dir.join(name);
        std::fs::write(&path, bytes)
            .map_err(|e| format!("Failed to write {}: {e}", path.display()))?;
        written.push(path);
    }
    Ok(written)
}
