use std::io::Cursor;
#[cfg(not(target_arch = "wasm32"))]
use std::path::{Path, PathBuf};

use glam::Vec3;
use stl_io::{Normal, Triangle, Vertex};

use crate::design::{ActuatorDesign, PartFabMethod, ValidationReport};
use crate::geometry::{
    GeneratedAssembly, GeneratedPart, PartCadSpec, PartRole, TriMesh, part_fab_method_for_role,
};
use crate::sim::{OrbitingElementPose, analyze_performance_with_report, solve_assembly_kinematics};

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
            for sub in &part.submeshes {
                if let Some(orb_idx) = sub.orbit_index
                    && let Some(p) = pose.orbiting_elements.get(orb_idx as usize)
                {
                    let xf = transform_mesh_xy_spin(&sub.mesh, p);
                    combined.append_translated(&xf, [0.0, 0.0, 0.0]);
                } else {
                    combined.append_translated(&sub.mesh, [0.0, 0.0, 0.0]);
                }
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

/// Returns true if `role` is manufactured via 3D printing (`PartFabMethod::Print3D`) and
/// has non-zero XY contour or hole-expansion compensation configured.
pub(crate) fn should_compensate_role(design: &ActuatorDesign, role: PartRole) -> bool {
    let is_printed_part = part_fab_method_for_role(design, role) == Some(PartFabMethod::Print3D);
    is_printed_part
        && (design.manufacturing.xy_contour_comp_mm.abs() > 1e-5
            || design.manufacturing.hole_expansion_comp_mm.abs() > 1e-5)
}

pub(crate) fn compensated_mesh_or_clone(
    design: &ActuatorDesign,
    role: PartRole,
    cad_spec: Option<&PartCadSpec>,
    fallback_mesh: &TriMesh,
) -> TriMesh {
    if should_compensate_role(design, role)
        && let Some(cad) = cad_spec
        && !cad.is_empty()
    {
        cad.build_compensated_mesh(
            design.manufacturing.xy_contour_comp_mm,
            design.manufacturing.hole_expansion_comp_mm,
        )
    } else {
        fallback_mesh.clone()
    }
}

fn export_mesh_for_part(design: &ActuatorDesign, part: &GeneratedPart) -> TriMesh {
    let mut m = compensated_mesh_or_clone(design, part.role, part.cad_spec.as_ref(), &part.mesh);
    translate_to_build_plate(&mut m);
    m
}

/// Generate named `(filename, binary_stl_bytes)` entries for all printable parts + full assembly.
/// Applies XY shrinkage / hole-expansion compensation **per-part** strictly when that part's
/// effective fabrication route is `PartFabMethod::Print3D` (never compensating CNC/EDM metal parts).
pub fn collect_stl_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<(String, Vec<u8>)>, String> {
    let mut entries = Vec::new();
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let mesh = export_mesh_for_part(design, part);
        let bytes = encode_stl_bytes(&mesh)?;
        entries.push((format!("{}.stl", part.role.file_stem()), bytes));
        if part.role == PartRole::PlanetGear {
            for (idx, sub) in part.submeshes.iter().enumerate() {
                let mut sub_mesh =
                    compensated_mesh_or_clone(design, part.role, sub.cad_spec.as_ref(), &sub.mesh);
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

/// Stream STL entries directly into a callback/writer one part at a time to bound peak RAM.
pub(crate) fn stream_stl_entries<F>(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    mut write_entry: F,
) -> Result<(), String>
where
    F: FnMut(&str, &[u8]) -> Result<(), String>,
{
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let mesh = export_mesh_for_part(design, part);
        let bytes = encode_stl_bytes(&mesh)?;
        write_entry(&format!("{}.stl", part.role.file_stem()), &bytes)?;
        if part.role == PartRole::PlanetGear {
            for (idx, sub) in part.submeshes.iter().enumerate() {
                let mut sub_mesh =
                    compensated_mesh_or_clone(design, part.role, sub.cad_spec.as_ref(), &sub.mesh);
                translate_to_build_plate(&mut sub_mesh);
                let s_bytes = encode_stl_bytes(&sub_mesh)?;
                write_entry(&format!("{}_{}.stl", part.role.file_stem(), idx + 2), &s_bytes)?;
            }
        }
    }
    let combined = build_combined_mesh(design, asm);
    let combined_bytes = encode_stl_bytes(&combined)?;
    write_entry("full_assembly.stl", &combined_bytes)?;
    Ok(())
}

/// Bundle all compensated binary STLs and `SPEC_SUMMARY.md` into an in-memory `.zip` archive (for web/WASM).
pub fn export_stl_pack_zip_bytes(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    report: &ValidationReport,
) -> Result<(usize, Vec<u8>), String> {
    use std::io::Write;
    use zip::write::SimpleFileOptions;
    use zip::{CompressionMethod, ZipWriter};

    let mut zip = ZipWriter::new(Cursor::new(Vec::with_capacity(256 * 1024)));
    let deflated = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
    let mut file_count = 0usize;
    stream_stl_entries(design, asm, |name, bytes| {
        zip.start_file(name, deflated)
            .map_err(|e| format!("ZIP STL error: {e}"))?;
        zip.write_all(bytes)
            .map_err(|e| format!("ZIP write error: {e}"))?;
        file_count += 1;
        Ok(())
    })?;
    let perf = analyze_performance_with_report(design, report, 25.0);
    let spec_md = super::project::format_spec_markdown_with_report(design, report, &perf);
    zip.start_file("SPEC_SUMMARY.md", deflated)
        .map_err(|e| format!("ZIP spec error: {e}"))?;
    zip.write_all(spec_md.as_bytes())
        .map_err(|e| format!("ZIP write error: {e}"))?;
    let finished = zip
        .finish()
        .map_err(|e| format!("Failed to finalize STL ZIP: {e}"))?;
    Ok((file_count, finished.into_inner()))
}

/// Export a single part mesh as a binary STL file (millimeters, Z-up).
#[cfg(not(target_arch = "wasm32"))]
pub fn export_part_stl(part: &GeneratedPart, path: &Path) -> Result<(), String> {
    let bytes = encode_stl_bytes(&part.mesh)?;
    std::fs::write(path, bytes).map_err(|e| format!("Failed to write STL {}: {e}", path.display()))
}

/// Export all printable parts as individual binary STLs plus an assembled STL into `dir`.
#[cfg(not(target_arch = "wasm32"))]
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
