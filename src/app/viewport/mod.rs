//! 3D viewport scene setup, CAD mesh synchronization, animation/camera, and CPU picking.
//!
//! ## Coordinate Convention
//! CAD geometry is converted from `(x, y, z)_CAD_mm` to `(x, z, -y)_Bevy_m * 0.001` (`+Z_CAD -> +Y_Bevy`),
//! so axial rotation around CAD `+Z` maps to `Quat::from_rotation_y(angle_rad)` and axial explosion
//! offsets map directly along `+Y`.

mod animate;
mod picking;
mod scene;

pub use animate::{
    draw_reference_grid, enforce_landscape_window_constraints, manage_power_mode,
    orbit_camera_system, step_simulation_and_animate,
};
pub use picking::{PickCacheKey, hover_part_picking_system, viewport_cursor_world_ray};
pub use scene::{rebuild_assembly_meshes, setup_scene, sync_material_overrides};
