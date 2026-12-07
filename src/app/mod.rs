//! Bevy + `bevy_egui` application shell and system schedule.
//!
//! ## Update System Ordering Invariants
//! Systems run in strict chained order every frame:
//! `enforce_landscape_window_constraints` -> `rebuild_assembly_meshes` -> `sync_material_overrides`
//! -> `step_simulation_and_animate` -> `orbit_camera_system` -> `hover_part_picking_system`
//! -> `draw_reference_grid`.
//! `manage_power_mode` and `sync_hover_outline_system` run in `PostUpdate` after
//! `EguiPostUpdateSet::EndPass` so UI clicks, viewport rect updates, X-ray/material toggles,
//! hover silhouettes, and slider-release refinements stay in sync on the same frame.

pub mod io;
pub mod material;
pub mod state;
pub mod theme;
pub mod ui;
pub mod viewport;
pub mod widgets;

use bevy::asset::AssetMetaCheck;
use bevy::camera::CameraUpdateSystems;
use bevy::prelude::*;
use bevy::transform::TransformSystems;
use bevy::window::PresentMode;
#[cfg(not(target_arch = "wasm32"))]
use bevy::window::WindowResizeConstraints;
#[cfg(not(target_arch = "wasm32"))]
use bevy::winit::WinitSettings;
#[cfg(target_arch = "wasm32")]
use bevy::render::{Render, RenderApp, RenderSystems};
use bevy_egui::{
    EguiContexts, EguiPlugin, EguiPostUpdateSet, EguiPrimaryContextPass, EguiStartupSet,
};

use io::IoChannel;
#[cfg(not(target_arch = "wasm32"))]
use state::{MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH};
use state::{DEFAULT_WINDOW_HEIGHT, DEFAULT_WINDOW_WIDTH, StudioState, UiViewportRect};
use theme::install_fonts_and_theme;
use ui::studio_ui_system;
#[cfg(not(target_arch = "wasm32"))]
use viewport::{enforce_landscape_window_constraints, manage_power_mode};
#[cfg(target_arch = "wasm32")]
use viewport::{check_web_render_pipelines_ready, notify_web_loading_complete};
use viewport::{
    draw_reference_grid, hover_part_picking_system, orbit_camera_system, rebuild_assembly_meshes,
    setup_scene, step_simulation_and_animate, sync_hover_outline_system, sync_material_overrides,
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
    #[cfg(target_arch = "wasm32")]
    console_error_panic_hook::set_once();

    #[cfg_attr(target_arch = "wasm32", allow(unused_mut))]
    let mut primary_window = Window {
        title: "STEPS: The Actuator Design Studio".to_string(),
        resolution: (DEFAULT_WINDOW_WIDTH as u32, DEFAULT_WINDOW_HEIGHT as u32).into(),
        present_mode: PresentMode::AutoVsync,
        fit_canvas_to_parent: cfg!(target_arch = "wasm32"),
        canvas: if cfg!(target_arch = "wasm32") {
            Some("#steps-canvas".to_string())
        } else {
            None
        },
        ..default()
    };
    #[cfg(not(target_arch = "wasm32"))]
    {
        primary_window.resize_constraints = WindowResizeConstraints {
            min_width: MIN_WINDOW_WIDTH,
            min_height: MIN_WINDOW_HEIGHT,
            ..default()
        };
    }

    let mut app = App::new();
    app
        // Warm Chalk #F4F3EE background matching the Teenage Engineering instrument canvas
        .insert_resource(ClearColor(Color::srgb(0.957, 0.953, 0.933)));
    #[cfg(not(target_arch = "wasm32"))]
    app.insert_resource(WinitSettings::desktop_app());

    app.init_resource::<StudioState>()
        .init_resource::<UiViewportRect>()
        .init_resource::<IoChannel>()
        .add_plugins(
            DefaultPlugins
                .set(AssetPlugin {
                    meta_check: AssetMetaCheck::Never,
                    ..default()
                })
                .set(WindowPlugin {
                    primary_window: Some(primary_window),
                    ..default()
                }),
        )
        .add_plugins(EguiPlugin::default());
    material::register_section_cut_material(&mut app);
    material::register_outline_materials(&mut app);
    app.add_systems(Startup, setup_scene.before(EguiStartupSet::InitContexts))
        .add_systems(
            Startup,
            configure_egui_theme_startup.after(EguiStartupSet::InitContexts),
        )
        .add_systems(EguiPrimaryContextPass, studio_ui_system)
        .add_systems(
            Update,
            (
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
            sync_hover_outline_system
                .after(EguiPostUpdateSet::EndPass)
                .before(CameraUpdateSystems)
                .before(TransformSystems::Propagate),
        );
    #[cfg(not(target_arch = "wasm32"))]
    app.add_systems(
        Update,
        enforce_landscape_window_constraints.before(rebuild_assembly_meshes),
    )
    .add_systems(
        PostUpdate,
        manage_power_mode.after(EguiPostUpdateSet::EndPass),
    );
    #[cfg(target_arch = "wasm32")]
    {
        app.add_systems(PostUpdate, notify_web_loading_complete);
        if let Some(render_app) = app.get_sub_app_mut(RenderApp) {
            render_app.add_systems(
                Render,
                check_web_render_pipelines_ready.in_set(RenderSystems::Render),
            );
        }
    }

    app.run();
}
