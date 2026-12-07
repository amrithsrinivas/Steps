//! Top instrument header bar: brand wordmark, presets, project I/O, exports, view toggles, and camera snaps.

use bevy::prelude::*;
use bevy_egui::egui;
use egui::{Color32, RichText, Stroke, Ui, Vec2};

use crate::design::DesignPreset;

#[cfg(not(target_arch = "wasm32"))]
use super::super::io::{begin_export, begin_save_project};
use super::super::io::{IoChannel, begin_open_project};
#[cfg(not(target_arch = "wasm32"))]
use super::super::state::ExportKind;
use super::super::state::{AssemblyBoundsM, CameraRig, StudioState, WorldCamera};
use super::super::theme::{font_mono_semibold, font_sans_bold, font_sans_medium, palette};
use super::super::widgets::{ButtonTone, key_button};
use super::UiEditFlags;

#[allow(clippy::too_many_arguments)]
pub(super) fn render_top_header(
    ctx: &egui::Context,
    viewport_ui: &mut Ui,
    studio: &mut StudioState,
    io_channel: &IoChannel,
    cam_q: &mut Query<(&mut Camera, &mut CameraRig), With<WorldCamera>>,
    brand_icon: &mut Option<egui::TextureHandle>,
    bounds: AssemblyBoundsM,
    flags: &mut UiEditFlags,
) {
    egui::Panel::top("te_header")
        .frame(
            egui::Frame::NONE
                .fill(palette::PAPER_SURFACE)
                .stroke(Stroke::new(1.0, palette::BORDER))
                .inner_margin(egui::Margin::symmetric(12, 6)),
        )
        .show(viewport_ui, |ui| {
            ui.spacing_mut().interact_size.y = 28.0;
            let header_w = ui.available_width().max(200.0);
            ui.allocate_ui_with_layout(
                Vec2::new(header_w, 34.0),
                egui::Layout::left_to_right(egui::Align::Center).with_main_wrap(true),
                |ui| {
                    let icon_tex = brand_icon.get_or_insert_with(|| {
                        let rgba = include_bytes!("../../../assets/icon/steps_header_96x96.rgba");
                        let img = egui::ColorImage::from_rgba_unmultiplied([96, 96], rgba);
                        ctx.load_texture("steps_brand_icon", img, egui::TextureOptions::LINEAR)
                    });
                    let title_galley = ui.painter().layout_no_wrap(
                        "STEPS".to_string(),
                        font_sans_bold(24.0),
                        palette::CARBON_TEXT,
                    );
                    let icon_sz = 34.0;
                    let brand_w = icon_sz + 7.0 + title_galley.size().x;
                    let (brand_rect, _) =
                        ui.allocate_exact_size(Vec2::new(brand_w, icon_sz), egui::Sense::hover());
                    if ui.is_rect_visible(brand_rect) {
                        let p = ui.painter();
                        let icon_rect =
                            egui::Rect::from_min_size(brand_rect.min, Vec2::splat(icon_sz));
                        p.image(
                            icon_tex.id(),
                            icon_rect,
                            egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                            Color32::WHITE,
                        );
                        p.galley(
                            egui::pos2(
                                brand_rect.min.x + icon_sz + 7.0,
                                brand_rect.center().y - 0.5 * title_galley.size().y - 1.0,
                            ),
                            title_galley,
                            palette::CARBON_TEXT,
                        );
                    }

                    ui.add_space(6.0);
                    let preset_label = studio
                        .active_preset
                        .map(|p| p.label())
                        .unwrap_or("Custom Configuration");
                    egui::ComboBox::from_id_salt("preset_combo")
                        .selected_text(preset_label)
                        .show_ui(ui, |ui| {
                            for p in DesignPreset::ALL {
                                if ui
                                    .selectable_label(studio.active_preset == Some(p), p.label())
                                    .clicked()
                                {
                                    studio.load_design(p.build(), Some(p));
                                }
                            }
                        });

                    ui.add_space(4.0);
                    if key_button(ui, "OPEN", ButtonTone::Neutral, Vec2::new(54.0, 28.0)).clicked()
                    {
                        begin_open_project(studio, io_channel);
                    }
                    #[cfg(not(target_arch = "wasm32"))]
                    {
                        if key_button(ui, "SAVE", ButtonTone::Neutral, Vec2::new(54.0, 28.0))
                            .clicked()
                        {
                            begin_save_project(studio, io_channel);
                        }

                        ui.add_space(4.0);
                        if key_button(
                            ui,
                            "MFG PACK (.ZIP)",
                            ButtonTone::PrimaryOrange,
                            Vec2::new(108.0, 28.0),
                        )
                        .on_hover_text("Export complete fabrication package: AP214 STEP, R2010 DXF, Compensated STL, 3MF, COTS BOM CSV, Tolerances CSV, Assembly Guide")
                        .clicked()
                        {
                            begin_export(ExportKind::ManufacturingPack, studio, io_channel);
                        }
                        if key_button(ui, "3MF", ButtonTone::Neutral, Vec2::new(42.0, 28.0))
                            .on_hover_text("Export multi-material 3MF assembly")
                            .clicked()
                        {
                            begin_export(ExportKind::ThreeMf, studio, io_channel);
                        }
                        if key_button(ui, "STLS", ButtonTone::Neutral, Vec2::new(46.0, 28.0))
                            .on_hover_text("Export print-compensated binary STLs")
                            .clicked()
                        {
                            begin_export(ExportKind::StlPack, studio, io_channel);
                        }
                    }

                    ui.add_space(6.0);
                    let cut_tone = if studio.cutaway {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, "CUTAWAY", cut_tone, Vec2::new(72.0, 28.0)).clicked() {
                        studio.cutaway = !studio.cutaway;
                        flags.mesh_changed = true;
                    }
                    let xray_tone = if studio.xray_housing {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, "X-RAY", xray_tone, Vec2::new(58.0, 28.0)).clicked() {
                        studio.xray_housing = !studio.xray_housing;
                        // X-ray only mutates shell materials & NotShadowCaster — ZERO mesh rebuild!
                        flags.material_changed = true;
                    }
                    let grid_tone = if studio.show_grid {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, "GRID", grid_tone, Vec2::new(48.0, 28.0)).clicked() {
                        studio.show_grid = !studio.show_grid;
                    }

                    if let Ok((_, mut rig)) = cam_q.single_mut() {
                        ui.add_space(4.0);
                        if key_button(ui, "ISO", ButtonTone::Neutral, Vec2::new(38.0, 28.0))
                            .clicked()
                        {
                            rig.snap_iso(bounds);
                        }
                        if key_button(ui, "FRONT", ButtonTone::Neutral, Vec2::new(50.0, 28.0))
                            .clicked()
                        {
                            rig.snap_front(bounds);
                        }
                        if key_button(ui, "TOP", ButtonTone::Neutral, Vec2::new(40.0, 28.0))
                            .clicked()
                        {
                            rig.snap_top(bounds);
                        }
                        if key_button(ui, "SIDE", ButtonTone::Neutral, Vec2::new(44.0, 28.0))
                            .clicked()
                        {
                            rig.snap_side(bounds);
                        }
                        if key_button(ui, "FIT", ButtonTone::Neutral, Vec2::new(38.0, 28.0))
                            .on_hover_text("Frame model (F)")
                            .clicked()
                        {
                            rig.fit_view(bounds);
                        }
                    }
                },
            );

            let mut dismiss_banner = false;
            if let Some((msg, is_err)) = &studio.status_banner {
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    let (tag, col) = if *is_err {
                        ("[ERR]", palette::SIGNAL_RED_DARK)
                    } else {
                        ("[OK]", palette::SAGE_GREEN_DARK)
                    };
                    ui.label(RichText::new(tag).font(font_mono_semibold(11.0)).color(col));
                    ui.label(RichText::new(msg).font(font_sans_medium(12.0)).color(col));
                    if ui.small_button("Dismiss").clicked() {
                        dismiss_banner = true;
                    }
                });
            }
            if dismiss_banner {
                studio.status_banner = None;
            }
        });
}
