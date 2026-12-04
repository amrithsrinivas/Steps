pub mod extrude;
pub mod gearbox;
pub mod involute;
pub mod motor;
pub mod parts;
pub mod pcb;
pub mod tri_mesh;

pub use motor::build_single_magnet_pole;
pub use parts::{GeneratedAssembly, GeneratedPart, PartRole, PbrSurface, SubMesh, build_assembly};
pub use tri_mesh::{MeshDiagnostics, MeshError, TriMesh};
