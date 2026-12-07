//! Studio UI orchestration split across 5 panel-aligned modules:
//! `header`, `left_panel`, `right_panel`, `stage_hud`, and `mod` (caches + system glue).

mod header;
mod left_panel;
mod right_panel;
mod stage_hud;

use bevy::camera::Viewport;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui};
use egui::{LayerId, Ui, UiBuilder};

use super::io::{IoChannel, IoEvent};
use super::state::{
    CameraRig, HoveredPartHit, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH, StudioState, UiViewportRect,
    WorldCamera,
};
use super::theme::{font_sans_bold, install_fonts_and_theme};

pub use right_panel::{LiveScopeCache, TorquePlotCache, decimate_minmax_series};

#[derive(Default, Clone, Copy)]
pub(super) struct UiEditFlags {
    pub analysis_changed: bool,
    pub material_changed: bool,
    pub mesh_changed: bool,
}

impl UiEditFlags {
    #[inline]
    pub fn mark_geometry(&mut self) {
        self.analysis_changed = true;
        self.mesh_changed = true;
    }

    #[inline]
    pub fn mark_analysis_only(&mut self) {
        self.analysis_changed = true;
    }
}

#[allow(clippy::too_many_arguments)]
pub fn studio_ui_system(
    mut contexts: EguiContexts,
    mut studio: ResMut<StudioState>,
    io_channel: Res<IoChannel>,
    mut ui_rect: ResMut<UiViewportRect>,
    mut cam_q: Query<(&mut Camera, &mut CameraRig), With<WorldCamera>>,
    mut window: Single<&mut Window, With<PrimaryWindow>>,
    mut brand_icon: Local<Option<egui::TextureHandle>>,
    mut torque_cache: Local<TorquePlotCache>,
    mut scope_cache: Local<LiveScopeCache>,
    mut fonts_ready_cached: Local<bool>,
    mut last_hover_fmt: Local<(Option<HoveredPartHit>, u64)>,
) -> Result {
    for ev in io_channel.drain_events() {
        match ev {
            IoEvent::Working(msg) => {
                studio.loading_message = Some(msg);
            }
            IoEvent::LoadedDesign { design, source } => {
                studio.export_in_flight = false;
                studio.load_design(*design, None);
                studio.status_banner = Some((format!("Loaded {source}"), false));
            }
            IoEvent::Done { message, is_error } => {
                studio.export_in_flight = false;
                studio.loading_message = None;
                studio.status_banner = Some((message, is_error));
            }
            IoEvent::Cancelled => {
                studio.export_in_flight = false;
                studio.loading_message = None;
            }
        }
    }

    let ctx = contexts.ctx_mut()?;
    if !studio.theme_installed {
        install_fonts_and_theme(ctx);
        studio.theme_installed = true;
    }
    if !*fonts_ready_cached {
        let ready = ctx.fonts(|f| f.families().contains(&font_sans_bold(12.0).family));
        if !ready {
            return Ok(());
        }
        *fonts_ready_cached = true;
    }

    let screen_rect = ctx.viewport_rect();
    if screen_rect.width() < MIN_WINDOW_WIDTH - 20.0
        || screen_rect.height() < MIN_WINDOW_HEIGHT - 20.0
        || screen_rect.width() < screen_rect.height()
    {
        if let Ok((mut camera, _)) = cam_q.single_mut()
            && camera.is_active
        {
            camera.is_active = false;
        }
        ui_rect.logical_rect = egui::Rect::NOTHING;
        ui_rect.egui_capturing_pointer = true;
        stage_hud::render_window_constraint_guard(ctx, screen_rect, &mut window);
        return Ok(());
    }

    // Format hovered part card ONLY when raw raycast hit or design revision changes
    let cur_hover_key = (studio.hovered_hit, studio.design_rev);
    if *last_hover_fmt != cur_hover_key {
        *last_hover_fmt = cur_hover_key;
        studio.hovered_part = studio
            .hovered_hit
            .map(|hit| stage_hud::describe_hovered_part(&studio, hit));
    }

    let mut viewport_ui = Ui::new(
        ctx.clone(),
        "steps_workspace".into(),
        UiBuilder::new()
            .layer_id(LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );

    let mut flags = UiEditFlags::default();
    let bounds = studio.assembly_bounds();

    // 1. Top Instrument Header
    header::render_top_header(
        ctx,
        &mut viewport_ui,
        &mut studio,
        &io_channel,
        &mut cam_q,
        &mut brand_icon,
        bounds,
        &mut flags,
    );

    // 2. Left Faceplate (Config / Parts / Advanced)
    left_panel::render_left_panel(&mut viewport_ui, &mut studio, &mut flags);

    // 3. Right Faceplate (Simulation / Testbench / Plots / Spec Table)
    right_panel::render_right_panel(
        &mut viewport_ui,
        &mut studio,
        &mut torque_cache,
        &mut scope_cache,
    );

    // 4. Central Hero Readout Strip
    stage_hud::render_hero_readout_strip(&mut viewport_ui, &studio);

    // Track continuous slider drags so `rebuild_assembly_meshes` can coalesce heavy rebuilds
    studio.interactive_drag =
        ctx.input(|i| i.pointer.primary_down()) && ctx.egui_is_using_pointer();

    flush_ui_edit_flags(&mut studio, &mut flags);

    // Exact remaining unobstructed 3D stage rect
    let stage_rect = viewport_ui.available_rect_before_wrap();
    ui_rect.logical_rect = stage_rect;
    ui_rect.egui_capturing_pointer = ctx.egui_is_using_pointer() || ctx.any_popup_open();

    // Update Bevy Camera3d viewport ONLY when active flag or physical rect actually changes
    let scale = window.scale_factor();
    let phys_w = window.physical_width().max(1);
    let phys_h = window.physical_height().max(1);
    if let Ok((mut camera, _)) = cam_q.single_mut() {
        let x0 = ((stage_rect.min.x * scale).round().max(0.0) as u32).min(phys_w - 1);
        let y0 = ((stage_rect.min.y * scale).round().max(0.0) as u32).min(phys_h - 1);
        let x1 = ((stage_rect.max.x * scale).round().max(0.0) as u32).clamp(x0, phys_w);
        let y1 = ((stage_rect.max.y * scale).round().max(0.0) as u32).clamp(y0, phys_h);
        let w = x1.saturating_sub(x0);
        let h = y1.saturating_sub(y0);
        if w >= 2 && h >= 2 {
            let next_pos = UVec2::new(x0, y0);
            let next_size = UVec2::new(w, h);
            let vp_changed = camera
                .viewport
                .as_ref()
                .is_none_or(|vp| vp.physical_position != next_pos || vp.physical_size != next_size);
            if !camera.is_active {
                camera.is_active = true;
            }
            if vp_changed {
                camera.viewport = Some(Viewport {
                    physical_position: next_pos,
                    physical_size: next_size,
                    ..default()
                });
            }
        } else if camera.is_active {
            camera.is_active = false;
        }
    }

    // 5. Stage Overlays (outline toggle, validation/autofix card, controls hint, hover card, loading indicator)
    stage_hud::render_stage_overlays(ctx, stage_rect, &mut studio, &mut flags);
    flush_ui_edit_flags(&mut studio, &mut flags);
    ui_rect.egui_capturing_pointer = ctx.egui_is_using_pointer() || ctx.any_popup_open();

    Ok(())
}

fn flush_ui_edit_flags(studio: &mut StudioState, flags: &mut UiEditFlags) {
    if flags.analysis_changed {
        studio.active_preset = None;
        if studio.reset_transition.take().is_some() {
            studio.testbench.reset();
            studio.visual_elec_phase = 0.0;
            studio.visual_magnet_angle = 0.0;
        }
        studio.refresh_analysis();
    }
    if flags.mesh_changed {
        studio.mesh_dirty = true;
    } else if flags.material_changed {
        studio.material_dirty = true;
    }
    *flags = UiEditFlags::default();
}
