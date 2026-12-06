//! Bevy + `bevy_egui` application shell and system schedule.
//!
//! ## Update System Ordering Invariants
//! Systems run in strict chained order every frame:
//! `enforce_landscape_window_constraints` -> `rebuild_assembly_meshes` -> `sync_material_overrides`
//! -> `step_simulation_and_animate` -> `orbit_camera_system` -> `hover_part_picking_system`
//! -> `draw_reference_grid`.
//! `manage_power_mode` runs in `PostUpdate` after `EguiPostUpdateSet::EndPass` so UI clicks,
//! X-ray/material toggles, and slider-release refinements wake `WinitSettings` on the same frame.

pub mod io;
pub mod material;
pub mod state;
pub mod theme;
pub mod ui;
pub mod viewport;
pub mod widgets;

use bevy::asset::AssetMetaCheck;
use bevy::prelude::*;
use bevy::window::{PresentMode, WindowResizeConstraints};
use bevy::winit::WinitSettings;
use bevy_egui::{
    EguiContexts, EguiPlugin, EguiPostUpdateSet, EguiPrimaryContextPass, EguiStartupSet,
};

use io::IoChannel;
use state::{
    DEFAULT_WINDOW_HEIGHT, DEFAULT_WINDOW_WIDTH, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH, StudioState,
    UiViewportRect,
};
use theme::install_fonts_and_theme;
use ui::studio_ui_system;
use viewport::{
    draw_reference_grid, enforce_landscape_window_constraints, hover_part_picking_system,
    manage_power_mode, orbit_camera_system, rebuild_assembly_meshes, setup_scene,
    step_simulation_and_animate, sync_material_overrides,
};

fn configure_egui_theme_startup(
    mut contexts: EguiContexts,
    mut studio: ResMut<StudioState>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    install_fonts_and_theme(ctx);
    studio.theme_installed = true;
    Ok(())
}

pub fn run() {
    let mut app = App::new();
    app
        // Warm Chalk #F4F3EE background matching the Teenage Engineering instrument canvas
        .insert_resource(ClearColor(Color::srgb(0.957, 0.953, 0.933)))
        .insert_resource(WinitSettings::desktop_app())
        .init_resource::<StudioState>()
        .init_resource::<UiViewportRect>()
        .init_resource::<IoChannel>()
        .add_plugins(
            DefaultPlugins
                .set(AssetPlugin {
                    meta_check: AssetMetaCheck::Never,
                    ..default()
                })
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "STEPS: The Actuator Design Studio".to_string(),
                        resolution: (DEFAULT_WINDOW_WIDTH as u32, DEFAULT_WINDOW_HEIGHT as u32)
                            .into(),
                        resize_constraints: WindowResizeConstraints {
                            min_width: MIN_WINDOW_WIDTH,
                            min_height: MIN_WINDOW_HEIGHT,
                            ..default()
                        },
                        present_mode: PresentMode::AutoVsync,
                        ..default()
                    }),
                    ..default()
                }),
        )
        .add_plugins(EguiPlugin::default());
    material::register_section_cut_material(&mut app);
    app.add_systems(Startup, setup_scene.before(EguiStartupSet::InitContexts))
        .add_systems(
            Startup,
            configure_egui_theme_startup.after(EguiStartupSet::InitContexts),
        )
        .add_systems(EguiPrimaryContextPass, studio_ui_system)
        .add_systems(
            Update,
            (
                enforce_landscape_window_constraints,
                rebuild_assembly_meshes,
                sync_material_overrides,
                step_simulation_and_animate,
                orbit_camera_system,
                hover_part_picking_system,
                draw_reference_grid,
            )
                .chain(),
        )
        .add_systems(
            PostUpdate,
            manage_power_mode.after(EguiPostUpdateSet::EndPass),
        )
        .run();
}
