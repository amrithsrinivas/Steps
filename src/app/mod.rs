pub mod io;
pub mod material;
pub mod state;
pub mod theme;
pub mod ui;
pub mod viewport;
pub mod widgets;

use bevy::asset::AssetMetaCheck;
use bevy::pbr::MaterialPlugin;
use bevy::prelude::*;
use bevy::window::{PresentMode, WindowResizeConstraints};
use bevy::winit::WinitSettings;
use bevy_egui::{EguiContexts, EguiPlugin, EguiPrimaryContextPass, EguiStartupSet};

use io::IoChannel;
use material::{ActuatorMaterial, SURFACE_SHADER_HANDLE};
use state::{
    DEFAULT_WINDOW_HEIGHT, DEFAULT_WINDOW_WIDTH, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH, StudioState,
    UiViewportRect,
};
use theme::install_fonts_and_theme;
use ui::studio_ui_system;
use viewport::{
    draw_reference_grid, enforce_landscape_window_constraints, manage_power_mode,
    orbit_camera_system, rebuild_assembly_meshes, setup_scene, step_simulation_and_animate,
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

fn register_embedded_shaders(mut shaders: ResMut<Assets<Shader>>) {
    let _ = shaders.insert(
        &SURFACE_SHADER_HANDLE,
        Shader::from_wgsl(
            include_str!("surface_shader.wgsl"),
            "app/surface_shader.wgsl",
        ),
    );
}

pub fn run() {
    App::new()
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
                        title: "STEPS — Actuator Design Studio".to_string(),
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
        .add_plugins(MaterialPlugin::<ActuatorMaterial>::default())
        .add_plugins(EguiPlugin::default())
        .add_systems(
            Startup,
            (
                register_embedded_shaders,
                setup_scene.before(EguiStartupSet::InitContexts),
            ),
        )
        .add_systems(Startup, configure_egui_theme_startup.after(EguiStartupSet::InitContexts))
        .add_systems(EguiPrimaryContextPass, studio_ui_system)
        .add_systems(
            Update,
            (
                enforce_landscape_window_constraints,
                rebuild_assembly_meshes,
                step_simulation_and_animate,
                orbit_camera_system,
                draw_reference_grid,
                manage_power_mode,
            )
                .chain(),
        )
        .run();
}
