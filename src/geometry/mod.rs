//! Parametric CAD geometry builders, B-Rep specs, and watertight triangle-mesh primitives.
//!
//! ## Coordinate & Unit Boundary
//! All geometry inside `src/geometry/` is built in **millimeters, right-handed Z-up** (`+Z` points
//! toward the output carrier flange, `-Z` toward the rear endbell).
//! When uploading to Bevy (`TriMesh::to_bevy_mesh`), vertices are converted via the rigid transform
//! `(x, y, z)_CAD_mm -> (x, z, -y)_Bevy_m * 0.001` ($\det = +1$, mapping `+Z_CAD -> +Y_Bevy`).

pub mod brep;
pub mod extrude;
pub mod gearbox;
pub mod involute;
pub mod motor;
pub mod parts;
pub mod pcb;
pub mod tri_mesh;

pub use brep::{
    AxialBossSpec, AxialHoleSpec, CadBody, CadContour2D, DxfDrawingSpec, ExtrudedCadPart,
    HoleFeature2D, PartCadSpec, RevolvedCadPart, StackedExtrusionsSolid, UnifiedRevolvedPart,
};
pub use gearbox::{cycloidal_disc_cad_part, front_circlip_groove_r};
pub use motor::rotor_keep_hub_radius_mm;
pub use parts::{
    BuildOptions, GeneratedAssembly, GeneratedPart, PartRole, PbrSurface, SubMesh, build_assembly,
    build_assembly_with_report, material_pbr_and_hex, part_fab_method_for_role,
};
pub use tri_mesh::{MeshDiagnostics, MeshError, TriMesh};
