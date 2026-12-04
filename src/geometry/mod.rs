pub mod brep;
pub mod extrude;
pub mod gearbox;
pub mod involute;
pub mod motor;
pub mod parts;
pub mod pcb;
pub mod tri_mesh;

pub use brep::{
    AxialBossSpec, AxialHoleSpec, CadContour2D, DxfDrawingSpec, ExtrudedCadPart, HoleFeature2D,
    PartCadSpec, RevolvedCadPart, StackedExtrusionsSolid, UnifiedRevolvedPart,
};
pub use gearbox::cycloidal_disc_cad_part;
pub use motor::{build_single_magnet_pole, magnet_array_envelope_mm, rotor_bearing_z_bounds};
pub use parts::{GeneratedAssembly, GeneratedPart, PartRole, PbrSurface, SubMesh, build_assembly};
pub use tri_mesh::{MeshDiagnostics, MeshError, TriMesh};
