use std::io::Cursor;
#[cfg(not(target_arch = "wasm32"))]
use std::path::Path;

use threemf::model::{
    Base, BaseMaterials, Build, Item, Mesh, Metadata, Model, Object, Resources, Triangle,
    Triangles, Unit, Vertex, Vertices,
};

use crate::design::ActuatorDesign;
use crate::geometry::{GeneratedAssembly, PartRole, TriMesh};
use crate::sim::{OrbitingElementPose, solve_assembly_kinematics};

use super::stl::compensated_mesh_or_clone;

fn to_3mf_mesh(mesh: &TriMesh) -> Mesh {
    let vertex = mesh
        .positions
        .iter()
        .map(|p| Vertex {
            x: p[0] as f64,
            y: p[1] as f64,
            z: p[2] as f64,
        })
        .collect();
    let triangle = mesh
        .indices
        .iter()
        .map(|t| Triangle {
            v1: t[0] as usize,
            v2: t[1] as usize,
            v3: t[2] as usize,
        })
        .collect();
    Mesh {
        vertices: Vertices { vertex },
        triangles: Triangles { triangle },
    }
}

fn pose_to_3mf_matrix(p: &OrbitingElementPose) -> [f64; 12] {
    let (s, c) = p.world_spin_rad.sin_cos();
    [
        c as f64,
        s as f64,
        0.0,
        -s as f64,
        c as f64,
        0.0,
        0.0,
        0.0,
        1.0,
        p.x_mm as f64,
        p.y_mm as f64,
        0.0,
    ]
}

/// Encode the full actuator assembly as an in-memory multi-object 3MF file (millimeters, Z-up).
pub fn export_assembly_3mf_bytes(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<u8>, String> {
    let mut objects = Vec::new();
    let mut items = Vec::new();
    let mut base_entries = Vec::new();

    let pose = solve_assembly_kinematics(design, 0.0);

    for (idx, part) in asm.parts.iter().enumerate() {
        let obj_id = idx + 2; // id=1 reserved for basematerials resource
        base_entries.push(Base {
            name: part.name.clone(),
            displaycolor: part.hex_color.clone(),
        });

        let mesh_to_export =
            compensated_mesh_or_clone(design, part.role, part.cad_spec.as_ref(), &part.mesh);
        objects.push(Object {
            id: obj_id,
            partnumber: Some(part.role.file_stem().to_string()),
            name: Some(part.name.clone()),
            pid: Some(1),
            pindex: Some(idx),
            mesh: Some(to_3mf_mesh(&mesh_to_export)),
            components: None,
        });

        if part.role == PartRole::PlanetGear {
            if part.submeshes.is_empty() {
                for p in &pose.orbiting_elements {
                    items.push(Item {
                        objectid: obj_id,
                        transform: Some(pose_to_3mf_matrix(p)),
                        partnumber: Some(format!("element_{}", p.index + 1)),
                    });
                }
            } else {
                let xf = pose.orbiting_elements.first().map(pose_to_3mf_matrix);
                items.push(Item {
                    objectid: obj_id,
                    transform: xf,
                    partnumber: Some("element_1".to_string()),
                });
            }
        } else {
            items.push(Item {
                objectid: obj_id,
                transform: None,
                partnumber: Some(part.role.file_stem().to_string()),
            });
        }
    }

    let mut next_id = asm.parts.len() + 2;
    for part in &asm.parts {
        for sub in &part.submeshes {
            let p_idx = base_entries.len();
            base_entries.push(Base {
                name: format!("{} — {}", part.name, sub.label),
                displaycolor: sub.hex_color.clone(),
            });
            let sub_mesh =
                compensated_mesh_or_clone(design, part.role, sub.cad_spec.as_ref(), &sub.mesh);
            objects.push(Object {
                id: next_id,
                partnumber: Some(format!("{}_{}", part.role.file_stem(), next_id)),
                name: Some(format!("{} — {}", part.name, sub.label)),
                pid: Some(1),
                pindex: Some(p_idx),
                mesh: Some(to_3mf_mesh(&sub_mesh)),
                components: None,
            });
            let transform = sub
                .orbit_index
                .and_then(|idx| pose.orbiting_elements.get(idx as usize))
                .map(pose_to_3mf_matrix);
            items.push(Item {
                objectid: next_id,
                transform,
                partnumber: Some(format!("{}_{}", part.role.file_stem(), next_id)),
            });
            next_id += 1;
        }
    }

    let model = Model {
        unit: Unit::Millimeter,
        metadata: vec![
            Metadata {
                name: "Title".to_string(),
                value: Some(design.name.clone()),
            },
            Metadata {
                name: "Application".to_string(),
                value: Some("Steps Robotic Actuator Studio".to_string()),
            },
        ],
        resources: Resources {
            object: objects,
            basematerials: Some(vec![BaseMaterials {
                id: 1,
                base: base_entries,
            }]),
        },
        build: Build { item: items },
        ..Default::default()
    };

    let mut cursor = Cursor::new(Vec::new());
    threemf::write(&mut cursor, model)
        .map_err(|e| format!("Failed to encode 3MF assembly: {e}"))?;
    Ok(cursor.into_inner())
}

/// Export the full actuator assembly as a multi-object 3MF file on disk (native desktop).
#[cfg(not(target_arch = "wasm32"))]
pub fn export_assembly_3mf(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    path: &Path,
) -> Result<(), String> {
    let bytes = export_assembly_3mf_bytes(design, asm)?;
    std::fs::write(path, bytes).map_err(|e| format!("Failed to write 3MF {}: {e}", path.display()))
}
