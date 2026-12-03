pub mod extrude;
pub mod involute;
pub mod parts;
pub mod tri_mesh;

pub use parts::{
    GeneratedAssembly, GeneratedPart, PartRole, build_assembly, build_single_magnet_pole,
};
pub use tri_mesh::{MeshDiagnostics, MeshError, TriMesh};
