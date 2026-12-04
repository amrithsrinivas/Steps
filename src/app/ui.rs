use std::collections::VecDeque;

use bevy::camera::Viewport;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, CornerRadius, LayerId, RichText, Stroke, Ui, UiBuilder, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};

use crate::design::{
    BuildStyle, DesignPreset, EngineeringMode, FRAMELESS_MOTOR_KITS, FabricationProcess,
    GearboxKind, GearboxSpec, IssueSeverity, MaterialPreset, MotorSourceMode, PartFabMethod,
    StatorKind, StatorTopology, ThreadPrep, effective_thread_prep, synthesize_from_requirements,
};
use crate::geometry::PartRole;
use crate::sim::{SimSample, TestbenchMode};

#[derive(Default)]
pub struct TorquePlotCache {
    rev: u64,
    peak: Vec<[f64; 2]>,
    cont: Vec<[f64; 2]>,
}

fn decimate_minmax_series(
    history: &VecDeque<SimSample>,
    max_buckets: usize,
    extract: fn(&SimSample) -> f64,
) -> Vec<[f64; 2]> {
    let n = history.len();
    if n <= max_buckets * 2 {
        return history.iter().map(|s| [s.time_s, extract(s)]).collect();
    }
    let mut out = Vec::with_capacity(max_buckets * 2);
    for b in 0..max_buckets {
        let start = b * n / max_buckets;
        let end = ((b + 1) * n / max_buckets).max(start + 1);
        let mut min_i = start;
        let mut max_i = start;
        let mut min_v = extract(&history[start]);
        let mut max_v = min_v;
        for (i, sample) in history.iter().enumerate().take(end).skip(start + 1) {
            let v = extract(sample);
            if v < min_v {
                min_v = v;
                min_i = i;
            }
            if v > max_v {
                max_v = v;
                max_i = i;
            }
        }
        if min_i <= max_i {
            out.push([history[min_i].time_s, min_v]);
            if max_i != min_i {
                out.push([history[max_i].time_s, max_v]);
            }
        } else {
            out.push([history[max_i].time_s, max_v]);
            out.push([history[min_i].time_s, min_v]);
        }
    }
    out
}

use super::io::{IoChannel, IoEvent, begin_export, begin_open_project, begin_save_project};
use super::state::{
    CameraRig, DEFAULT_WINDOW_HEIGHT, DEFAULT_WINDOW_WIDTH, ExportKind, LeftTab, MIN_WINDOW_HEIGHT,
    MIN_WINDOW_WIDTH, PlotTab, StudioState, UiViewportRect, WorldCamera, compute_assembly_bounds_m,
};
use super::theme::{
    font_mono_medium, font_mono_regular, font_mono_semibold, font_sans_bold, font_sans_medium,
    font_sans_regular, install_fonts_and_theme, palette,
};
use super::widgets::{
    ButtonTone, collapsible_section_header, component_table_row, hero_readout_strip, int_stepper,
    key_button, param_control, section_header, thin_track_slider,
};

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
    let fonts_ready = ctx.fonts(|f| {
        f.families()
            .contains(&egui::FontFamily::Name("sans_bold".into()))
    });
    if !fonts_ready {
        return Ok(());
    }

    let screen_rect = ctx.viewport_rect();
    if screen_rect.width() < MIN_WINDOW_WIDTH - 20.0
        || screen_rect.height() < MIN_WINDOW_HEIGHT - 20.0
        || screen_rect.width() < screen_rect.height()
    {
        if let Ok((mut camera, _)) = cam_q.single_mut() {
            camera.is_active = false;
        }
        ui_rect.logical_rect = egui::Rect::NOTHING;
        ui_rect.egui_capturing_pointer = true;
        render_window_constraint_guard(ctx, screen_rect, &mut window);
        return Ok(());
    }

    let mut viewport_ui = Ui::new(
        ctx.clone(),
        "steps_workspace".into(),
        UiBuilder::new()
            .layer_id(LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );

    let mut design_changed = false;
    let mut mesh_rebuild_needed = false;
    let bounds = compute_assembly_bounds_m(&studio.design, studio.explode_factor);

    // =========================================================================
    // 1. TOP INSTRUMENT HEADER
    // =========================================================================
    egui::Panel::top("te_header")
        .frame(
            egui::Frame::NONE
                .fill(palette::PAPER_SURFACE)
                .stroke(Stroke::new(1.0, palette::BORDER))
                .inner_margin(egui::Margin::symmetric(12, 6)),
        )
        .show(&mut viewport_ui, |ui| {
            ui.spacing_mut().interact_size.y = 28.0;
            let header_w = ui.available_width().max(200.0);
            ui.allocate_ui_with_layout(
                Vec2::new(header_w, 34.0),
                egui::Layout::left_to_right(egui::Align::Center).with_main_wrap(true),
                |ui| {
                    // Brand cluster: 34x34 BLDC stator app icon + optically centered STEPS wordmark
                    let icon_tex = brand_icon.get_or_insert_with(|| {
                        let rgba = include_bytes!("../../assets/icon/steps_header_96x96.rgba");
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
                        let icon_rect = egui::Rect::from_min_size(
                            brand_rect.min,
                            Vec2::splat(icon_sz),
                        );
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
                if key_button(ui, "OPEN", ButtonTone::Neutral, Vec2::new(54.0, 28.0)).clicked() {
                    begin_open_project(&mut studio, &io_channel);
                }
                if key_button(ui, "SAVE", ButtonTone::Neutral, Vec2::new(54.0, 28.0)).clicked() {
                    begin_save_project(&mut studio, &io_channel);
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
                    begin_export(ExportKind::ManufacturingPack, &mut studio, &io_channel);
                }
                if key_button(ui, "3MF", ButtonTone::Neutral, Vec2::new(42.0, 28.0))
                    .on_hover_text("Export multi-material 3MF assembly")
                    .clicked()
                {
                    begin_export(ExportKind::ThreeMf, &mut studio, &io_channel);
                }
                if key_button(ui, "STLS", ButtonTone::Neutral, Vec2::new(46.0, 28.0))
                    .on_hover_text("Export print-compensated binary STLs")
                    .clicked()
                {
                    begin_export(ExportKind::StlPack, &mut studio, &io_channel);
                }

                ui.add_space(6.0);
                let cut_tone = if studio.cutaway {
                    ButtonTone::SelectedDark
                } else {
                    ButtonTone::Neutral
                };
                if key_button(ui, "CUTAWAY", cut_tone, Vec2::new(72.0, 28.0)).clicked() {
                    studio.cutaway = !studio.cutaway;
                    mesh_rebuild_needed = true;
                }
                let xray_tone = if studio.xray_housing {
                    ButtonTone::SelectedDark
                } else {
                    ButtonTone::Neutral
                };
                if key_button(ui, "X-RAY", xray_tone, Vec2::new(58.0, 28.0)).clicked() {
                    studio.xray_housing = !studio.xray_housing;
                    mesh_rebuild_needed = true;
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
                    if key_button(ui, "ISO", ButtonTone::Neutral, Vec2::new(38.0, 28.0)).clicked() {
                        rig.snap_iso(bounds);
                    }
                    if key_button(ui, "FRONT", ButtonTone::Neutral, Vec2::new(50.0, 28.0)).clicked() {
                        rig.snap_front(bounds);
                    }
                    if key_button(ui, "TOP", ButtonTone::Neutral, Vec2::new(40.0, 28.0)).clicked() {
                        rig.snap_top(bounds);
                    }
                    if key_button(ui, "SIDE", ButtonTone::Neutral, Vec2::new(44.0, 28.0)).clicked() {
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

    // =========================================================================
    // 2. LEFT FACEPLATE (RESIZABLE, NO OUTER SCROLLBAR, TABBED: CONFIG | COMPONENTS)
    // =========================================================================
    egui::Panel::left("left_faceplate")
        .default_size(296.0)
        .min_size(260.0)
        .max_size(420.0)
        .resizable(true)
        .frame(
            egui::Frame::NONE
                .fill(palette::CHALK_BG)
                .stroke(Stroke::new(1.0, palette::BORDER))
                .inner_margin(egui::Margin::symmetric(12, 10)),
        )
        .show(&mut viewport_ui, |ui| {
            // Segmented tab switch: CONFIG | ADVANCED | PARTS
            let tab_w = ((ui.available_width() - 8.0) / 3.0).floor().max(64.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for (tab, lbl) in [
                    (LeftTab::Config, "CONFIG"),
                    (LeftTab::Components, "PARTS"),
                    (LeftTab::Advanced, "ADVANCED"),
                ] {
                    let tone = if studio.left_tab == tab {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, lbl, tone, Vec2::new(tab_w, 28.0)).clicked() {
                        studio.left_tab = tab;
                    }
                }
            });
            ui.add_space(4.0);

            egui::ScrollArea::vertical()
                .id_salt("left_faceplate_scroll")
                .auto_shrink([false, false])
                .show(ui, |ui| match studio.left_tab {
                LeftTab::Config => {
                    section_header(ui, "CONFIGURATION");
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("MODEL ID")
                                .font(font_mono_regular(10.5))
                                .color(palette::GRAPHITE_TEXT),
                        );
                        if ui
                            .add(
                                egui::TextEdit::singleline(&mut studio.design.name)
                                    .font(font_mono_medium(12.5))
                                    .desired_width(ui.available_width()),
                            )
                            .changed()
                        {
                            studio.active_preset = None;
                        }
                    });
                    ui.add_space(4.0);

                    design_changed |= render_readiness_card(ui, &mut studio);

                    let synth_summary = format!(
                        "{:.0}Nm / {:.0}RPM @ {:.0}V",
                        studio.synth_req.cont_torque_nm,
                        studio.synth_req.max_output_rpm,
                        studio.synth_req.bus_voltage_v
                    );
                    if collapsible_section_header(
                        ui,
                        "cfg_synth_req",
                        "SPEC SYNTHESIZER",
                        &synth_summary,
                        &mut studio.synth_open,
                    ) {
                        param_control(
                            ui,
                            "Cont Torque",
                            &mut studio.synth_req.cont_torque_nm,
                            2.0..=60.0,
                            1.0,
                            "Nm",
                            1,
                        );
                        param_control(
                            ui,
                            "Peak Torque",
                            &mut studio.synth_req.peak_torque_nm,
                            5.0..=140.0,
                            2.0,
                            "Nm",
                            1,
                        );
                        param_control(
                            ui,
                            "Max RPM",
                            &mut studio.synth_req.max_output_rpm,
                            30.0..=900.0,
                            15.0,
                            "RPM",
                            0,
                        );
                        param_control(
                            ui,
                            "Bus Voltage",
                            &mut studio.synth_req.bus_voltage_v,
                            12.0..=60.0,
                            4.0,
                            "V",
                            0,
                        );
                        param_control(
                            ui,
                            "Max OD",
                            &mut studio.synth_req.max_od_mm,
                            60.0..=145.0,
                            2.0,
                            "mm",
                            0,
                        );
                        ui.add_space(3.0);
                        let synth_w = ui.available_width().max(120.0);
                        if key_button(
                            ui,
                            "SYNTHESIZE ACTUATOR FROM SPECS",
                            ButtonTone::SelectedDark,
                            Vec2::new(synth_w, 26.0),
                        )
                        .clicked()
                        {
                            let mut req = studio.synth_req.clone();
                            req.gearbox_kind = studio.design.gearbox.kind();
                            req.fab_process = studio.design.manufacturing.fabrication_process;
                            req.motor_source = studio.design.manufacturing.motor_source.clone();
                            req.housing_material = studio.design.housing_material;
                            req.gear_material = studio.design.gear_material;
                            req.carrier_material = studio.design.carrier_material;
                            let synth_design = synthesize_from_requirements(&req);
                            studio.load_design(synth_design, None);
                            studio.status_banner = Some((
                                format!("Synthesized {}", studio.design.name),
                                false,
                            ));
                        }
                        ui.add_space(4.0);
                    }

                    section_header(ui, "GEOMETRY & SCALE");
                    let gb_kind = studio.design.gearbox.kind();
                    let gb_btn_w = ((ui.available_width() - 4.0) * 0.5).floor().max(80.0);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        for kind in GearboxKind::ALL {
                            let tone = if gb_kind == kind {
                                ButtonTone::SelectedDark
                            } else {
                                ButtonTone::Neutral
                            };
                            if key_button(ui, kind.short_tag(), tone, Vec2::new(gb_btn_w, 24.0))
                                .clicked()
                                && gb_kind != kind
                            {
                                studio.design.set_gearbox_kind(kind);
                                design_changed = true;
                            }
                        }
                    });
                    ui.add_space(3.0);

                    let curr_stator = studio.design.motor.stator_topology.kind();
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Stator")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        egui::ComboBox::from_id_salt("cfg_stator_combo")
                            .width(ui.available_width())
                            .selected_text(curr_stator.label())
                            .show_ui(ui, |ui| {
                                for sk in StatorKind::ALL {
                                    if ui.selectable_label(curr_stator == sk, sk.label()).clicked()
                                        && curr_stator != sk
                                    {
                                        studio.design.set_stator_kind(sk);
                                        design_changed = true;
                                    }
                                }
                            });
                    });
                    ui.add_space(3.0);

                    let mut od_mm = studio.validation.dims.housing_od_mm;
                    if param_control(ui, "Outer Diameter", &mut od_mm, 58.0..=145.0, 2.0, "mm", 1) {
                        studio.design.scale_to_outer_diameter(od_mm);
                        design_changed = true;
                    }
                    let (eb_min, eb_max) = studio.design.endbell_od_bounds(
                        studio.validation.dims.housing_od_mm,
                        &studio.validation.cots,
                    );
                    let mut eb_od_mm = studio.validation.dims.endbell_od_mm.clamp(eb_min, eb_max);
                    let eb_is_auto = studio.design.housing.endbell_od_mm <= 0.5;
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Endbell Diameter")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if !eb_is_auto
                                && key_button(ui, "AUTO", ButtonTone::Neutral, Vec2::new(40.0, 18.0))
                                    .on_hover_text("Reset rear endbell flush with barrel mounting collar")
                                    .clicked()
                            {
                                studio.design.housing.endbell_od_mm = 0.0;
                                design_changed = true;
                            }
                            ui.label(
                                RichText::new(if eb_is_auto {
                                    format!("{eb_od_mm:.1} mm (Auto)")
                                } else {
                                    format!("{eb_od_mm:.1} mm")
                                })
                                .font(font_mono_medium(11.0))
                                .color(palette::CARBON_TEXT),
                            );
                        });
                    });
                    if thin_track_slider(ui, &mut eb_od_mm, eb_min..=eb_max) {
                        studio.design.housing.endbell_od_mm = (eb_od_mm * 2.0).round() * 0.5;
                        design_changed = true;
                    }
                    ui.label(
                        RichText::new(format!(
                            "Envelope: {:.1} OD x {:.1} mm L  |  Clear: {:.2} mm",
                            studio.validation.dims.housing_od_mm,
                            studio.validation.dims.total_length_mm,
                            studio.validation.dims.planet_tip_clearance_mm
                        ))
                        .font(font_mono_regular(10.5))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.add_space(4.0);

                    let red_title = match studio.design.gearbox.kind() {
                        GearboxKind::Planetary => "Gear Reduction (Planetary)",
                        GearboxKind::Cycloidal => "Gear Reduction (Cycloidal)",
                    };
                    ui.label(
                        RichText::new(red_title)
                            .font(font_sans_medium(12.0))
                            .color(palette::CARBON_TEXT),
                    );
                    let curr_ratio = studio.design.gearbox.gear_ratio().round() as u32;
                    let ratio_steps: &[u32] = match studio.design.gearbox.kind() {
                        GearboxKind::Planetary => &[5, 6, 7, 8, 9, 10],
                        GearboxKind::Cycloidal => &[9, 13, 15, 19, 23, 29],
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = Vec2::new(4.0, 4.0);
                        for &r in ratio_steps {
                            let tone = if curr_ratio == r {
                                ButtonTone::SelectedDark
                            } else {
                                ButtonTone::Neutral
                            };
                            if key_button(ui, &format!("{r}:1"), tone, Vec2::new(38.0, 26.0))
                                .clicked()
                            {
                                studio.design.set_gear_ratio_step(r);
                                design_changed = true;
                            }
                        }
                    });
                    let gb_readout = match &studio.design.gearbox {
                        GearboxSpec::Planetary(g) => format!(
                            "Teeth Zs/Zp/Zr: {}/{}/{}  ({} planets)",
                            g.sun_teeth, g.planet_teeth, g.ring_teeth, g.num_planets
                        ),
                        GearboxSpec::Cycloidal(c) => format!(
                            "Lobes/Pins: {}/{}  ({} disc, e={:.2} mm)",
                            c.num_lobes, c.pin_count, c.disc_count, c.eccentricity_mm
                        ),
                    };
                    ui.label(
                        RichText::new(gb_readout)
                            .font(font_mono_regular(10.5))
                            .color(palette::GRAPHITE_TEXT),
                    );

                    section_header(ui, "POWER & MATERIALS");
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Bus Supply")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            for v in [48.0_f32, 36.0, 24.0] {
                                let active = (studio.design.motor.bus_voltage_v - v).abs() < 0.5;
                                let tone = if active {
                                    ButtonTone::SelectedDark
                                } else {
                                    ButtonTone::Neutral
                                };
                                if key_button(ui, &format!("{v:.0}V"), tone, Vec2::new(38.0, 24.0))
                                    .clicked()
                                {
                                    studio.design.motor.bus_voltage_v = v;
                                    design_changed = true;
                                }
                            }
                        });
                    });
                    design_changed |= param_control(
                        ui,
                        "Supply Voltage",
                        &mut studio.design.motor.bus_voltage_v,
                        12.0..=60.0,
                        1.0,
                        "V",
                        1,
                    );

                    let mut speed_bias =
                        ((studio.design.motor.kv_rpm_per_v - 55.0) / 145.0).clamp(0.0, 1.0);
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Torque <-> Speed Bias")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(
                                RichText::new(format!("{:.0} Kv", studio.design.motor.kv_rpm_per_v))
                                    .font(font_mono_medium(11.0))
                                    .color(palette::ELECTRIC_BLUE_DARK),
                            );
                        });
                    });
                    if thin_track_slider(ui, &mut speed_bias, 0.0..=1.0) {
                        studio.design.motor.kv_rpm_per_v = 55.0 + speed_bias * 145.0;
                        if studio.design.motor.auto_sync_emag {
                            studio.design.motor.turns_per_coil = 0;
                            let em = crate::design::analyze_stator_emag(&studio.design);
                            studio.design.motor.turns_per_coil = em.turns_per_coil;
                        }
                        design_changed = true;
                    }

                    let mut style = studio.design.build_style();
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Build")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        egui::ComboBox::from_id_salt("build_style_combo")
                            .width(ui.available_width())
                            .selected_text(style.label())
                            .show_ui(ui, |ui| {
                                for s in BuildStyle::ALL {
                                    if ui.selectable_label(style == s, s.label()).clicked() {
                                        style = s;
                                        studio.design.apply_build_style(s);
                                        design_changed = true;
                                    }
                                }
                            });
                    });

                    section_header(ui, "MANUFACTURING & COTS");
                    let eng_mode = studio.design.manufacturing.engineering_mode;
                    let eng_w = ((ui.available_width() - 4.0) * 0.5).floor().max(80.0);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        for mode in EngineeringMode::ALL {
                            let tone = if eng_mode == mode {
                                ButtonTone::SelectedDark
                            } else {
                                ButtonTone::Neutral
                            };
                            if key_button(ui, mode.short_tag(), tone, Vec2::new(eng_w, 24.0))
                                .on_hover_text(mode.label())
                                .clicked()
                                && eng_mode != mode
                            {
                                studio.design.manufacturing.engineering_mode = mode;
                                if mode == EngineeringMode::CotsSnapped {
                                    studio.design.snap_to_cots();
                                }
                                design_changed = true;
                            }
                        }
                    });
                    ui.add_space(3.0);

                    let fab_now = studio.design.manufacturing.fabrication_process;
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Process")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        egui::ComboBox::from_id_salt("cfg_fab_process")
                            .width(ui.available_width())
                            .selected_text(fab_now.label())
                            .show_ui(ui, |ui| {
                                for proc in FabricationProcess::ALL {
                                    if ui.selectable_label(fab_now == proc, proc.label()).clicked()
                                        && fab_now != proc
                                    {
                                        studio.design.apply_fabrication_process(proc);
                                        design_changed = true;
                                    }
                                }
                            });
                    });
                    ui.add_space(2.0);

                    let src_label = studio.design.manufacturing.motor_source.label();
                    let is_frameless = studio.design.manufacturing.motor_source.is_frameless_kit();
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Motor")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        egui::ComboBox::from_id_salt("cfg_motor_source")
                            .width(ui.available_width())
                            .selected_text(src_label)
                            .show_ui(ui, |ui| {
                                if ui
                                    .selectable_label(!is_frameless, "Stator Lamination DXF + Magnets")
                                    .clicked()
                                    && is_frameless
                                {
                                    studio.design.manufacturing.motor_source =
                                        MotorSourceMode::CustomLaminationDxf;
                                    design_changed = true;
                                }
                                for kit in FRAMELESS_MOTOR_KITS {
                                    let sel = matches!(
                                        &studio.design.manufacturing.motor_source,
                                        MotorSourceMode::FramelessCotsKit { kit_sku } if kit_sku == kit.sku
                                    );
                                    let opt = format!(
                                        "{} ({:.0}x{:.0}mm, {:.0}Kv)",
                                        kit.sku, kit.od_mm, kit.height_mm, kit.kv_rpm_per_v
                                    );
                                    if ui.selectable_label(sel, opt).clicked() && !sel {
                                        studio.design.apply_frameless_kit(kit.sku);
                                        design_changed = true;
                                    }
                                }
                            });
                    });
                    let cots_snap = &studio.validation.cots;
                    ui.label(
                        RichText::new(format!(
                            "COTS: {} | {} | {} | {} | {} | L10h {:.0}h",
                            cots_snap.main_output_bearing.sku,
                            cots_snap.rotor_bearing.sku,
                            cots_snap.planet_or_cam_bearing.sku,
                            cots_snap.housing_bolt.label,
                            cots_snap.output_lip_seal.sku,
                            studio.validation.bearing_l10h_hours,
                        ))
                        .font(font_mono_regular(10.0))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.label(
                        RichText::new(format!(
                            "EM/SF: AWG{}x{} ({}T {}Y) | Bt={:.2}T | PinSF={:.1}x",
                            studio.validation.emag.wire_spec.awg,
                            studio.validation.emag.strands_in_hand,
                            studio.validation.emag.turns_per_coil,
                            studio.validation.emag.parallel_paths,
                            studio.validation.emag.tooth_flux_b_t,
                            studio.validation.pin_shear_sf,
                        ))
                        .font(font_mono_regular(10.0))
                        .color(palette::ELECTRIC_BLUE_DARK),
                    );

                }
                LeftTab::Advanced => {
                    design_changed |= render_readiness_card(ui, &mut studio);

                    let mut gb_kind_adv = studio.design.gearbox.kind();
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("Gearbox")
                                .font(font_sans_medium(12.0))
                                .color(palette::CARBON_TEXT),
                        );
                        egui::ComboBox::from_id_salt("adv_gb_kind_combo")
                            .width(ui.available_width())
                            .selected_text(gb_kind_adv.label())
                            .show_ui(ui, |ui| {
                                for k in GearboxKind::ALL {
                                    if ui.selectable_label(gb_kind_adv == k, k.label()).clicked()
                                        && gb_kind_adv != k
                                    {
                                        gb_kind_adv = k;
                                        studio.design.set_gearbox_kind(k);
                                        design_changed = true;
                                    }
                                }
                            });
                    });
                    ui.add_space(2.0);

                    let mut sync_cycloidal_bcd: Option<f32> = None;
                    let studio_ref = &mut *studio;
                    match &mut studio_ref.design.gearbox {
                        GearboxSpec::Planetary(g) => {
                            let teeth_sum = format!(
                                "{}/{}/{} · {}p",
                                g.sun_teeth, g.planet_teeth, g.ring_teeth, g.num_planets
                            );
                            if collapsible_section_header(
                                ui,
                                "adv_teeth",
                                "GEARBOX TEETH",
                                &teeth_sum,
                                &mut studio_ref.advanced_open.teeth,
                            ) {
                                design_changed |=
                                    int_stepper(ui, "Sun Teeth (Z_s)", &mut g.sun_teeth, 10..=32);
                                design_changed |=
                                    int_stepper(ui, "Planet Teeth (Z_p)", &mut g.planet_teeth, 16..=72);
                                design_changed |= ui
                                    .checkbox(
                                        &mut g.auto_sync_ring_teeth,
                                        "Auto-sync Ring Z_r = Z_s + 2 Z_p",
                                    )
                                    .changed();
                                if !g.auto_sync_ring_teeth {
                                    design_changed |=
                                        int_stepper(ui, "Ring Teeth (Z_r)", &mut g.ring_teeth, 48..=160);
                                }
                                design_changed |=
                                    int_stepper(ui, "Planet Count (N_p)", &mut g.num_planets, 2..=6);
                            }

                            let prof_sum = format!(
                                "{:.2}m · {:.0}mm · {:.0}°",
                                g.module_mm, g.face_width_mm, g.helix_angle_deg
                            );
                            if collapsible_section_header(
                                ui,
                                "adv_profile",
                                "TOOTH PROFILE",
                                &prof_sum,
                                &mut studio_ref.advanced_open.profile,
                            ) {
                                design_changed |= param_control(
                                    ui,
                                    "Module",
                                    &mut g.module_mm,
                                    0.4..=1.8,
                                    0.05,
                                    "mm",
                                    2,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Face Width",
                                    &mut g.face_width_mm,
                                    4.0..=28.0,
                                    0.5,
                                    "mm",
                                    1,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Helix Angle",
                                    &mut g.helix_angle_deg,
                                    0.0..=22.0,
                                    1.0,
                                    "deg",
                                    1,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Backlash",
                                    &mut g.backlash_mm,
                                    0.0..=0.25,
                                    0.01,
                                    "mm",
                                    2,
                                );
                            }
                        }
                        GearboxSpec::Cycloidal(c) => {
                            let cyc_sum = format!(
                                "{}L/{}P · {}d · {:.2}e",
                                c.num_lobes, c.pin_count, c.disc_count, c.eccentricity_mm
                            );
                            if collapsible_section_header(
                                ui,
                                "adv_teeth",
                                "CYCLOIDAL STAGE",
                                &cyc_sum,
                                &mut studio_ref.advanced_open.teeth,
                            ) {
                                design_changed |=
                                    int_stepper(ui, "Cycloid Lobes (N)", &mut c.num_lobes, 6..=36);
                                design_changed |= ui
                                    .checkbox(&mut c.auto_sync_pins, "Auto-sync Ring Pins = N + 1")
                                    .changed();
                                if !c.auto_sync_pins {
                                    design_changed |=
                                        int_stepper(ui, "Ring Pins", &mut c.pin_count, 7..=40);
                                }
                                design_changed |=
                                    int_stepper(ui, "Balanced Discs", &mut c.disc_count, 1..=2);
                                design_changed |=
                                    int_stepper(ui, "Output Pins", &mut c.output_pin_count, 4..=10);
                            }

                            let cyc_prof_sum = format!(
                                "Rp{:.0} · r{:.1} · e{:.2}",
                                c.pin_circle_radius_mm, c.roller_radius_mm, c.eccentricity_mm
                            );
                            if collapsible_section_header(
                                ui,
                                "adv_profile",
                                "CYCLOID PROFILE",
                                &cyc_prof_sum,
                                &mut studio_ref.advanced_open.profile,
                            ) {
                                design_changed |= param_control(
                                    ui,
                                    "Pin Circle R_p",
                                    &mut c.pin_circle_radius_mm,
                                    22.0..=68.0,
                                    0.5,
                                    "mm",
                                    1,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Roller Radius",
                                    &mut c.roller_radius_mm,
                                    1.0..=3.8,
                                    0.1,
                                    "mm",
                                    2,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Eccentricity",
                                    &mut c.eccentricity_mm,
                                    0.4..=3.0,
                                    0.05,
                                    "mm",
                                    2,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Disc Thickness",
                                    &mut c.disc_thickness_mm,
                                    2.8..=12.0,
                                    0.5,
                                    "mm",
                                    1,
                                );
                                if param_control(
                                    ui,
                                    "Output BCD",
                                    &mut c.output_pin_circle_mm,
                                    22.0..=78.0,
                                    1.0,
                                    "mm",
                                    1,
                                ) {
                                    sync_cycloidal_bcd = Some(c.output_pin_circle_mm);
                                    design_changed = true;
                                }
                            }
                        }
                    }
                    if let Some(bcd) = sync_cycloidal_bcd {
                        studio.design.housing.output_bolt_circle_mm = bcd;
                    }

                    let motor_sum = format!(
                        "{} · {:.0}/{:.0}A",
                        studio.design.motor.stator_topology.kind().short_tag(),
                        studio.design.motor.cont_current_a,
                        studio.design.motor.peak_current_a,
                    );
                    if collapsible_section_header(
                        ui,
                        "adv_motor",
                        "STATOR & MOTOR",
                        &motor_sum,
                        &mut studio.advanced_open.motor,
                    ) {
                        let sk_now = studio.design.motor.stator_topology.kind();
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("Winding")
                                    .font(font_sans_medium(12.0))
                                    .color(palette::CARBON_TEXT),
                            );
                            egui::ComboBox::from_id_salt("adv_stator_combo")
                                .width(ui.available_width())
                                .selected_text(sk_now.label())
                                .show_ui(ui, |ui| {
                                    for sk in StatorKind::ALL {
                                        if ui.selectable_label(sk_now == sk, sk.label()).clicked()
                                            && sk_now != sk
                                        {
                                            studio.design.set_stator_kind(sk);
                                            design_changed = true;
                                        }
                                    }
                                });
                        });
                        let m = &mut studio.design.motor;
                        design_changed |= int_stepper(ui, "Slots / Coils", &mut m.slot_count, 9..=54);
                        match &mut m.stator_topology {
                            StatorTopology::SlottedConcentrated { slot_fill_factor } => {
                                design_changed |= param_control(
                                    ui,
                                    "Slot Fill",
                                    slot_fill_factor,
                                    0.32..=0.68,
                                    0.02,
                                    "",
                                    2,
                                );
                            }
                            StatorTopology::DistributedWound {
                                coil_pitch_slots,
                                end_turn_overhang_mm,
                                ..
                            } => {
                                let max_p = (m.slot_count / 2).max(2);
                                design_changed |=
                                    int_stepper(ui, "Coil Pitch (slots)", coil_pitch_slots, 2..=max_p);
                                design_changed |= param_control(
                                    ui,
                                    "End Overhang",
                                    end_turn_overhang_mm,
                                    2.0..=8.5,
                                    0.2,
                                    "mm",
                                    1,
                                );
                            }
                            StatorTopology::ToroidalWound {
                                yoke_thickness_mm,
                                radial_build_mm,
                            } => {
                                design_changed |= param_control(
                                    ui,
                                    "Yoke Thickness",
                                    yoke_thickness_mm,
                                    2.5..=11.0,
                                    0.2,
                                    "mm",
                                    1,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "Wire Build",
                                    radial_build_mm,
                                    1.2..=4.0,
                                    0.1,
                                    "mm",
                                    1,
                                );
                            }
                            StatorTopology::Slotless {
                                winding_thickness_mm,
                                end_turn_overhang_mm,
                            } => {
                                design_changed |= param_control(
                                    ui,
                                    "Winding Thick",
                                    winding_thickness_mm,
                                    1.4..=4.8,
                                    0.2,
                                    "mm",
                                    1,
                                );
                                design_changed |= param_control(
                                    ui,
                                    "End Overhang",
                                    end_turn_overhang_mm,
                                    1.6..=7.5,
                                    0.2,
                                    "mm",
                                    1,
                                );
                            }
                        }
                        if param_control(
                            ui,
                            "Cont Current",
                            &mut m.cont_current_a,
                            5.0..=50.0,
                            1.0,
                            "A",
                            1,
                        ) {
                            m.auto_sync_emag = false;
                            design_changed = true;
                        }
                        design_changed |= param_control(
                            ui,
                            "Peak Current",
                            &mut m.peak_current_a,
                            10.0..=110.0,
                            1.0,
                            "A",
                            1,
                        );
                        if param_control(
                            ui,
                            "Phase R",
                            &mut m.phase_resistance_ohm,
                            0.02..=0.40,
                            0.01,
                            "Ohm",
                            3,
                        ) {
                            m.auto_sync_emag = false;
                            design_changed = true;
                        }
                        design_changed |= ui
                            .checkbox(
                                &mut m.auto_sync_emag,
                                "Couple Winding -> Kv / R_ph / L_ph / Thermal",
                            )
                            .changed();
                        let turns_ch =
                            int_stepper(ui, "Turns / Tooth", &mut m.turns_per_coil, 3..=72);
                        let par_ch = int_stepper(
                            ui,
                            "Parallel Paths (1Y/2Y)",
                            &mut m.winding_parallel_paths,
                            1..=2,
                        );
                        if turns_ch || par_ch {
                            m.auto_sync_emag = true;
                            design_changed = true;
                        }
                        ui.label(
                            RichText::new(format!(
                                "AWG {} x{} | {:.1}m Cu | Fill {:.0}% | kw={:.3} | Bt={:.2}T",
                                studio.validation.emag.wire_spec.awg,
                                studio.validation.emag.strands_in_hand,
                                studio.validation.emag.wire_length_total_m,
                                studio.validation.emag.actual_copper_fill * 100.0,
                                studio.validation.emag.winding_factor_kw,
                                studio.validation.emag.tooth_flux_b_t,
                            ))
                            .font(font_mono_regular(10.0))
                            .color(palette::GRAPHITE_TEXT),
                        );
                    }

                    let mfg_sum = format!(
                        "{} · {}",
                        studio.design.manufacturing.fabrication_process.short_tag(),
                        effective_thread_prep(&studio.design).label(),
                    );
                    if collapsible_section_header(
                        ui,
                        "adv_mfg",
                        "MANUFACTURING & DFM",
                        &mfg_sum,
                        &mut studio.advanced_open.mfg,
                    ) {
                        design_changed |= ui
                            .checkbox(
                                &mut studio.design.manufacturing.split_ring_housing,
                                "Split Ring Gear Insert (Wire-EDM / CNC)",
                            )
                            .changed();

                        let prep_now = studio.design.manufacturing.thread_prep;
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new("Threads")
                                    .font(font_sans_medium(12.0))
                                    .color(palette::CARBON_TEXT),
                            );
                            egui::ComboBox::from_id_salt("adv_thread_prep")
                                .width(ui.available_width())
                                .selected_text(prep_now.label())
                                .show_ui(ui, |ui| {
                                    for tp in ThreadPrep::ALL {
                                        if ui.selectable_label(prep_now == tp, tp.label()).clicked()
                                        {
                                            studio.design.manufacturing.thread_prep = tp;
                                            design_changed = true;
                                        }
                                    }
                                });
                        });

                        design_changed |= param_control(
                            ui,
                            "STL Contour Comp",
                            &mut studio.design.manufacturing.xy_contour_comp_mm,
                            -0.25..=0.25,
                            0.01,
                            "mm",
                            2,
                        );
                        design_changed |= param_control(
                            ui,
                            "STL Hole Exp",
                            &mut studio.design.manufacturing.hole_expansion_comp_mm,
                            0.0..=0.40,
                            0.02,
                            "mm",
                            2,
                        );
                        design_changed |= param_control(
                            ui,
                            "Encoder Mag OD",
                            &mut studio.design.manufacturing.encoder_magnet_dia_mm,
                            4.0..=10.0,
                            0.5,
                            "mm",
                            1,
                        );
                        design_changed |= ui
                            .checkbox(
                                &mut studio.design.manufacturing.use_standard_block_magnets,
                                "Standard Commodity N52SH Block Magnets",
                            )
                            .changed();
                        design_changed |= param_control(
                            ui,
                            "Rotor Back-Iron",
                            &mut studio.design.manufacturing.rotor_back_iron_thickness_mm,
                            1.0..=3.8,
                            0.1,
                            "mm",
                            1,
                        );
                        design_changed |= param_control(
                            ui,
                            "Load Moment Arm",
                            &mut studio.design.manufacturing.load_moment_arm_mm,
                            30.0..=450.0,
                            10.0,
                            "mm",
                            0,
                        );

                        ui.add_space(3.0);
                        ui.label(
                            RichText::new("PER-PART PROCESS ROUTES")
                                .font(font_mono_semibold(10.0))
                                .color(palette::GRAPHITE_TEXT),
                        );
                        let mut proc_row = |id_tag: &str, lbl: &str, field: &mut PartFabMethod| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    RichText::new(lbl)
                                        .font(font_sans_medium(11.0))
                                        .color(palette::CARBON_TEXT),
                                );
                                egui::ComboBox::from_id_salt(id_tag)
                                    .width(ui.available_width())
                                    .selected_text(field.short_tag())
                                    .show_ui(ui, |ui| {
                                        for m in PartFabMethod::ALL {
                                            if ui.selectable_label(*field == m, m.label()).clicked() {
                                                *field = m;
                                                design_changed = true;
                                            }
                                        }
                                    });
                            });
                        };
                        let pm = studio.design.manufacturing.part_processes_mut();
                        proc_row("proc_hb", "Housing Barrel", &mut pm.ring_housing);
                        proc_row("proc_ri", "Ring Insert", &mut pm.ring_insert);
                        proc_row("proc_car", "Output Carrier", &mut pm.planet_carrier);
                        proc_row("proc_sun", "Sun / Cam", &mut pm.sun_or_cam);
                        proc_row("proc_pl", "Planets / Discs", &mut pm.planet_or_disc);
                        proc_row("proc_rb", "Rotor Bell", &mut pm.rotor_bell);
                        proc_row("proc_eb", "Rear Endbell", &mut pm.rear_endbell);
                    }

                    let mat_sum = format!(
                        "{}/{}/{}",
                        studio.design.gear_material.summary_tag(),
                        studio.design.housing_material.summary_tag(),
                        studio.design.carrier_material.summary_tag(),
                    );
                    if collapsible_section_header(
                        ui,
                        "adv_materials",
                        "MATERIALS",
                        &mat_sum,
                        &mut studio.advanced_open.materials,
                    ) {
                        material_dropdown_row(
                            ui,
                            "Gears",
                            &mut studio.design.gear_material,
                            &mut design_changed,
                        );
                        material_dropdown_row(
                            ui,
                            "Housing",
                            &mut studio.design.housing_material,
                            &mut design_changed,
                        );
                        material_dropdown_row(
                            ui,
                            "Carrier",
                            &mut studio.design.carrier_material,
                            &mut design_changed,
                        );
                    }
                }
                LeftTab::Components => {
                    section_header(ui, "VIEW PRESETS");
                    let btn_w = ((ui.available_width() - 8.0) / 3.0).floor().max(64.0);
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        if key_button(ui, "ALL ON", ButtonTone::Neutral, Vec2::new(btn_w, 26.0))
                            .clicked()
                        {
                            studio.hidden_parts.clear();
                        }
                        if key_button(
                            ui,
                            "INTERNALS",
                            ButtonTone::Neutral,
                            Vec2::new(btn_w, 26.0),
                        )
                        .on_hover_text("Hide outer housing, ring insert, rotor bell, and rear endbell")
                        .clicked()
                        {
                            studio.hidden_parts.clear();
                            studio.set_part_visible(PartRole::RingHousing, false);
                            studio.set_part_visible(PartRole::RingGearInsert, false);
                            studio.set_part_visible(PartRole::RotorBell, false);
                            studio.set_part_visible(PartRole::RearEndbell, false);
                        }
                        if key_button(
                            ui,
                            "DRIVE PCB",
                            ButtonTone::Neutral,
                            Vec2::new(btn_w, 26.0),
                        )
                        .on_hover_text("Isolate stator, windings, and FOC driver board")
                        .clicked()
                        {
                            for r in PartRole::ALL {
                                let keep = matches!(
                                    r,
                                    PartRole::DriverBoard
                                        | PartRole::StatorCore
                                        | PartRole::CopperWindings
                                );
                                studio.set_part_visible(r, keep);
                            }
                        }
                    });

                    section_header(ui, "COMPONENT LAYERS");
                    egui::Frame::NONE
                        .fill(palette::PAPER_SURFACE)
                        .stroke(Stroke::new(1.0, palette::BORDER))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(egui::Margin::symmetric(2, 4))
                        .show(ui, |ui| {
                            let hdr_w = ui.available_width().max(150.0);
                            let (h_rect, _) =
                                ui.allocate_exact_size(Vec2::new(hdr_w, 20.0), egui::Sense::hover());
                            if ui.is_rect_visible(h_rect) {
                                let p = ui.painter();
                                p.text(
                                    egui::pos2(h_rect.min.x + 24.0, h_rect.center().y),
                                    egui::Align2::LEFT_CENTER,
                                    "PART",
                                    font_mono_semibold(9.5),
                                    palette::GRAPHITE_TEXT,
                                );
                                p.text(
                                    egui::pos2(h_rect.max.x - 52.0, h_rect.center().y),
                                    egui::Align2::RIGHT_CENTER,
                                    "MASS",
                                    font_mono_semibold(9.5),
                                    palette::GRAPHITE_TEXT,
                                );
                                p.text(
                                    egui::pos2(h_rect.max.x - 8.0, h_rect.center().y),
                                    egui::Align2::RIGHT_CENTER,
                                    "VIS",
                                    font_mono_semibold(9.5),
                                    palette::GRAPHITE_TEXT,
                                );
                                p.line_segment(
                                    [
                                        egui::pos2(h_rect.min.x + 6.0, h_rect.max.y),
                                        egui::pos2(h_rect.max.x - 6.0, h_rect.max.y),
                                    ],
                                    Stroke::new(1.0, palette::BORDER),
                                );
                            }

                            let active_roles: Vec<PartRole> = PartRole::ALL
                                .iter()
                                .copied()
                                .filter(|&r| {
                                    r != PartRole::RingGearInsert
                                        || studio.design.manufacturing.split_ring_housing
                                })
                                .collect();
                            let count = active_roles.len();
                            for (idx, role) in active_roles.iter().copied().enumerate() {
                                let mut vis = studio.is_part_visible(role);
                                let mass_g = studio.part_mass_g(role);
                                if component_table_row(
                                    ui,
                                    role,
                                    role.display_name_for(&studio.design),
                                    role.swatch_rgb(),
                                    mass_g,
                                    &mut vis,
                                    idx + 1 < count,
                                ) {
                                    studio.set_part_visible(role, vis);
                                }
                            }
                        });

                    ui.add_space(6.0);
                    let visible_count = PartRole::ALL
                        .iter()
                        .filter(|&&r| {
                            (r != PartRole::RingGearInsert
                                || studio.design.manufacturing.split_ring_housing)
                                && studio.is_part_visible(r)
                        })
                        .count();
                    let active_total = if studio.design.manufacturing.split_ring_housing {
                        PartRole::ALL.len()
                    } else {
                        PartRole::ALL.len() - 1
                    };
                    ui.label(
                        RichText::new(format!(
                            "Showing {visible_count}/{active_total} layers  |  Total: {:.0} g",
                            studio.validation.mass.total_mass_g
                        ))
                        .font(font_mono_regular(10.5))
                        .color(palette::GRAPHITE_TEXT),
                    );

                    section_header(ui, "SOURCED COTS HARDWARE");
                    let cots_b = &studio.validation.cots;
                    egui::Frame::NONE
                        .fill(palette::PAPER_SURFACE)
                        .stroke(Stroke::new(1.0, palette::BORDER))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(egui::Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            let lines = [
                                ("Output Brg", cots_b.main_output_bearing.sku.to_string()),
                                ("Rotor Brg", cots_b.rotor_bearing.sku.to_string()),
                                (
                                    "Planet/Cam Brg",
                                    format!(
                                        "{} x{}",
                                        cots_b.planet_or_cam_bearing.sku,
                                        cots_b.planet_or_cam_bearing_count
                                    ),
                                ),
                                (
                                    "Screws (H/R/O)",
                                    format!(
                                        "{}/{}/{} DIN 912",
                                        cots_b.housing_bolt.label,
                                        cots_b.ring_bolt.label,
                                        cots_b.output_bolt.label
                                    ),
                                ),
                                (
                                    "Drive Pins",
                                    format!(
                                        "DIN 6325 Ø{:.1}x{:.0}",
                                        cots_b.planet_or_output_pin.diameter_mm,
                                        cots_b.planet_or_output_pin_length_mm
                                    ),
                                ),
                                (
                                    "Circlips",
                                    format!(
                                        "{} + {}",
                                        cots_b.housing_bore_circlip.sku,
                                        cots_b.rotor_shaft_circlip.sku
                                    ),
                                ),
                                (
                                    "Motor",
                                    if let Some(kit) = cots_b.frameless_kit {
                                        kit.sku.to_string()
                                    } else {
                                        format!(
                                            "AWG {} ~{}T/slot",
                                            cots_b.recommended_awg, cots_b.recommended_turns_per_coil
                                        )
                                    },
                                ),
                            ];
                            for (k, v) in lines {
                                ui.horizontal(|ui| {
                                    ui.label(
                                        RichText::new(k)
                                            .font(font_sans_medium(11.0))
                                            .color(palette::GRAPHITE_TEXT),
                                    );
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            ui.label(
                                                RichText::new(v)
                                                    .font(font_mono_medium(10.5))
                                                    .color(palette::CARBON_TEXT),
                                            );
                                        },
                                    );
                                });
                            }
                        });
                }
            });
        });

    // =========================================================================
    // 3. RIGHT FACEPLATE: SIMULATION, TESTBENCH & SCIENTIFIC PLOTS (NO SCROLLBAR)
    // =========================================================================
    egui::Panel::right("right_faceplate")
        .default_size(348.0)
        .min_size(300.0)
        .max_size(460.0)
        .resizable(true)
        .frame(
            egui::Frame::NONE
                .fill(palette::CHALK_BG)
                .stroke(Stroke::new(1.0, palette::BORDER))
                .inner_margin(egui::Margin::symmetric(12, 10)),
        )
        .show(&mut viewport_ui, |ui| {
            let panel_h = ui.available_height();
            let compact_v = panel_h < 700.0;
            let gap_v = if compact_v { 2.0 } else { 4.0 };
            let avail_w = ui.available_width().max(240.0);

            section_header(ui, "SIMULATION");

            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let (run_lbl, run_tone) = if studio.testbench.playing {
                    ("PAUSE", ButtonTone::SelectedDark)
                } else {
                    ("RUN SIM", ButtonTone::PrimaryOrange)
                };
                let run_w = ((avail_w - 4.0) * 0.56).floor();
                let reset_w = (avail_w - 4.0 - run_w).max(60.0);
                let btn_h = if compact_v { 28.0 } else { 30.0 };
                if key_button(ui, run_lbl, run_tone, Vec2::new(run_w, btn_h)).clicked() {
                    studio.testbench.playing = !studio.testbench.playing;
                }
                if key_button(ui, "RESET", ButtonTone::Neutral, Vec2::new(reset_w, btn_h)).clicked()
                {
                    studio.begin_smooth_reset();
                }
            });

            ui.add_space(gap_v);
            let mut explode_pct = studio.explode_factor * 100.0;
            if param_control(ui, "Explode View", &mut explode_pct, 0.0..=100.0, 5.0, "%", 0) {
                studio.explode_factor = (explode_pct / 100.0).clamp(0.0, 1.0);
            }

            ui.add_space(gap_v);
            ui.label(
                RichText::new("Test Mode")
                    .font(font_sans_medium(12.0))
                    .color(palette::CARBON_TEXT),
            );
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let mode_w = ((avail_w - 12.0) / 4.0).floor().max(48.0);
                let modes = [
                    (TestbenchMode::KinematicPreview, "SPIN"),
                    (TestbenchMode::StepResponse, "STEP"),
                    (TestbenchMode::SineTracking, "SINE"),
                    (TestbenchMode::TorquePulse, "PULSE"),
                ];
                for (mode, lbl) in modes {
                    let tone = if studio.testbench.mode == mode {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, lbl, tone, Vec2::new(mode_w, 25.0)).clicked() {
                        studio.testbench.mode = mode;
                    }
                }
            });

            ui.add_space(gap_v);
            match studio.testbench.mode {
                TestbenchMode::KinematicPreview => {
                    param_control(
                        ui,
                        "Command Speed",
                        &mut studio.testbench.preview_output_rpm,
                        -150.0..=150.0,
                        5.0,
                        "RPM",
                        0,
                    );
                }
                TestbenchMode::StepResponse => {
                    param_control(
                        ui,
                        "Target Angle",
                        &mut studio.testbench.target_angle_deg,
                        -180.0..=180.0,
                        15.0,
                        "deg",
                        0,
                    );
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        let step_w = ((avail_w - 8.0) / 3.0).floor().max(48.0);
                        for deg in [-90.0_f32, 0.0, 90.0] {
                            if key_button(
                                ui,
                                &format!("{deg:+.0}°"),
                                ButtonTone::Neutral,
                                Vec2::new(step_w, 23.0),
                            )
                            .clicked()
                            {
                                studio.testbench.target_angle_deg = deg;
                            }
                        }
                    });
                }
                TestbenchMode::SineTracking => {
                    param_control(
                        ui,
                        "Amplitude",
                        &mut studio.testbench.sine_amp_deg,
                        10.0..=180.0,
                        10.0,
                        "deg",
                        0,
                    );
                    param_control(
                        ui,
                        "Frequency",
                        &mut studio.testbench.sine_freq_hz,
                        0.1..=4.0,
                        0.2,
                        "Hz",
                        1,
                    );
                }
                TestbenchMode::TorquePulse => {
                    let max_i = studio.design.motor.peak_current_a;
                    param_control(
                        ui,
                        "Pulse Current",
                        &mut studio.testbench.pulse_current_a,
                        -max_i..=max_i,
                        2.0,
                        "A",
                        1,
                    );
                }
            }

            param_control(
                ui,
                "External Load",
                &mut studio.testbench.load_torque_nm,
                -20.0..=20.0,
                1.0,
                "Nm",
                1,
            );

            // Compact live thermal threshold meter
            let max_t = studio.design.motor.winding_max_temp_c;
            let curr_t = studio.testbench.winding_temp_c;
            let t_frac = ((curr_t - 20.0) / (max_t - 20.0).max(10.0)).clamp(0.0, 1.0);
            ui.add_space(gap_v);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("WINDING TEMP")
                        .font(font_mono_regular(10.0))
                        .color(palette::GRAPHITE_TEXT),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let temp_col = if t_frac > 0.85 {
                        palette::SIGNAL_RED_DARK
                    } else {
                        palette::CARBON_TEXT
                    };
                    ui.label(
                        RichText::new(format!("{curr_t:.1} / {max_t:.0} C"))
                            .font(font_mono_semibold(11.0))
                            .color(temp_col),
                    );
                });
            });
            let (bar_rect, _) =
                ui.allocate_exact_size(Vec2::new(avail_w, 7.0), egui::Sense::hover());
            ui.painter()
                .rect_filled(bar_rect, 2, palette::PUTTY_SURFACE);
            let fill_rect = egui::Rect::from_min_size(
                bar_rect.min,
                Vec2::new(bar_rect.width() * t_frac, bar_rect.height()),
            );
            let bar_col = if t_frac > 0.85 {
                palette::SIGNAL_RED
            } else if t_frac > 0.65 {
                palette::SIGNAL_ORANGE
            } else {
                palette::SAGE_GREEN
            };
            ui.painter().rect_filled(fill_rect, 2, bar_col);
            ui.painter().rect_stroke(
                bar_rect,
                2,
                Stroke::new(1.0, palette::BORDER),
                egui::StrokeKind::Inside,
            );

            section_header(ui, "INSTRUMENT ANALYSIS");
            let tab_w = ((avail_w - 8.0) / 3.0).floor().max(64.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for (tab, lbl) in [
                    (PlotTab::TorqueSpeed, "TORQUE-SPEED"),
                    (PlotTab::LiveScope, "LIVE SCOPE"),
                    (PlotTab::SpecTable, "SPEC & BOM"),
                ] {
                    let tone = if studio.selected_plot_tab == tab {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, lbl, tone, Vec2::new(tab_w, 26.0)).clicked() {
                        studio.selected_plot_tab = tab;
                    }
                }
            });
            ui.add_space(5.0);

            let out_rpm = studio.testbench.output_vel_rad_s * 60.0 / std::f32::consts::TAU;
            let content_h = ui.available_height().max(160.0);
            match studio.selected_plot_tab {
                PlotTab::TorqueSpeed => {
                    if torque_cache.rev != studio.design_rev {
                        torque_cache.rev = studio.design_rev;
                        torque_cache.peak = studio
                            .performance
                            .torque_speed_curve
                            .iter()
                            .map(|p| [p.output_rpm as f64, p.peak_torque_nm as f64])
                            .collect();
                        torque_cache.cont = studio
                            .performance
                            .torque_speed_curve
                            .iter()
                            .map(|p| [p.output_rpm as f64, p.cont_torque_nm as f64])
                            .collect();
                    }
                    let peak_pts = PlotPoints::from(torque_cache.peak.clone());
                    let cont_pts = PlotPoints::from(torque_cache.cont.clone());
                    let op_pt = Points::new(
                        "Live Point",
                        vec![[
                            out_rpm.abs() as f64,
                            studio.testbench.output_torque_nm.abs() as f64,
                        ]],
                    )
                    .color(palette::CARBON_TEXT)
                    .radius(5.0);

                    let plot_h = (content_h - 16.0).clamp(140.0, 440.0);
                    egui::Frame::NONE
                        .fill(palette::PAPER_SURFACE)
                        .stroke(Stroke::new(1.0, palette::BORDER))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(egui::Margin::same(6))
                        .show(ui, |ui| {
                            Plot::new("te_torque_speed")
                                .height(plot_h)
                                .x_axis_label("Output Speed (RPM)")
                                .y_axis_label("Output Torque (Nm)")
                                .legend(Legend::default())
                                .show(ui, |plot_ui| {
                                    plot_ui.line(
                                        Line::new("Peak Limit", peak_pts)
                                            .color(palette::SIGNAL_ORANGE)
                                            .width(2.0),
                                    );
                                    plot_ui.line(
                                        Line::new("Continuous", cont_pts)
                                            .color(palette::ELECTRIC_BLUE)
                                            .width(2.0),
                                    );
                                    plot_ui.points(op_pt);
                                });
                        });
                }
                PlotTab::LiveScope => {
                    let target_pts = PlotPoints::from(decimate_minmax_series(
                        &studio.testbench.history,
                        120,
                        |s| s.target_deg,
                    ));
                    let actual_pts = PlotPoints::from(decimate_minmax_series(
                        &studio.testbench.history,
                        120,
                        |s| s.output_deg,
                    ));
                    let torque_pts = PlotPoints::from(decimate_minmax_series(
                        &studio.testbench.history,
                        120,
                        |s| s.torque_nm,
                    ));
                    let temp_pts = PlotPoints::from(decimate_minmax_series(
                        &studio.testbench.history,
                        120,
                        |s| s.temp_c,
                    ));

                    let scope_h = ((content_h - 22.0) * 0.5).clamp(72.0, 220.0);
                    egui::Frame::NONE
                        .fill(palette::PAPER_SURFACE)
                        .stroke(Stroke::new(1.0, palette::BORDER))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(egui::Margin::same(6))
                        .show(ui, |ui| {
                            Plot::new("te_angle_scope")
                                .height(scope_h)
                                .y_axis_label("Angle (deg)")
                                .legend(Legend::default())
                                .show(ui, |plot_ui| {
                                    plot_ui.line(
                                        Line::new("Target", target_pts)
                                            .color(palette::GRAPHITE_TEXT)
                                            .width(1.5),
                                    );
                                    plot_ui.line(
                                        Line::new("Actual", actual_pts)
                                            .color(palette::SIGNAL_ORANGE)
                                            .width(2.0),
                                    );
                                });

                            ui.add_space(4.0);
                            Plot::new("te_torque_temp_scope")
                                .height(scope_h)
                                .x_axis_label("Time (s)")
                                .y_axis_label("Nm / C")
                                .legend(Legend::default())
                                .show(ui, |plot_ui| {
                                    plot_ui.line(
                                        Line::new("Torque (Nm)", torque_pts)
                                            .color(palette::ELECTRIC_BLUE)
                                            .width(2.0),
                                    );
                                    plot_ui.line(
                                        Line::new("Temp (C)", temp_pts)
                                            .color(palette::SIGNAL_RED)
                                            .width(1.8),
                                    );
                                });
                        });
                }
                PlotTab::SpecTable => {
                    render_bom_spec_table(ui, &studio);
                }
            }
        });

    // =========================================================================
    // 4. CENTRAL HERO INSTRUMENT READOUT STRIP (SPANS ONLY THE 3D STAGE)
    // =========================================================================
    egui::Panel::top("hero_readouts")
        .frame(
            egui::Frame::NONE
                .fill(palette::CHALK_BG)
                .inner_margin(egui::Margin::symmetric(10, 6)),
        )
        .show(&mut viewport_ui, |ui| {
            let perf = &studio.performance;
            let out_rpm = studio.testbench.output_vel_rad_s * 60.0 / std::f32::consts::TAU;

            let bays = [
                (
                    "PEAK TORQUE",
                    format!("{:.1}", perf.peak_output_torque_nm),
                    "Nm".to_string(),
                    palette::INSTRUMENT_YELLOW,
                ),
                (
                    "CONT TORQUE",
                    format!("{:.1}", perf.cont_output_torque_nm),
                    "Nm".to_string(),
                    palette::INSTRUMENT_YELLOW,
                ),
                (
                    "MAX SPEED",
                    format!("{:.0}", perf.no_load_output_rpm),
                    "RPM".to_string(),
                    palette::ELECTRIC_BLUE,
                ),
                (
                    "LIVE TORQUE",
                    format!("{:+.1}", studio.testbench.output_torque_nm),
                    "Nm".to_string(),
                    palette::SIGNAL_ORANGE,
                ),
                (
                    "LIVE SPEED",
                    format!("{:.0}", out_rpm.abs()),
                    "RPM".to_string(),
                    palette::ELECTRIC_BLUE,
                ),
                (
                    "EFF / MASS",
                    format!("{:.0}%", perf.gearbox_efficiency * 100.0),
                    format!("{:.0}g", studio.validation.mass.total_mass_g),
                    palette::SAGE_GREEN,
                ),
            ];
            hero_readout_strip(ui, &bays);
        });

    if design_changed {
        studio.active_preset = None;
        studio.reset_transition = None;
        studio.refresh_analysis();
        studio.mesh_dirty = true;
    } else if mesh_rebuild_needed {
        studio.mesh_dirty = true;
    }

    // Exact remaining unobstructed 3D stage rect
    let stage_rect = viewport_ui.available_rect_before_wrap();
    ui_rect.logical_rect = stage_rect;
    ui_rect.egui_capturing_pointer = ctx.egui_is_using_pointer() || ctx.any_popup_open();

    // Update Bevy Camera3d viewport strictly within physical swapchain bounds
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
            camera.is_active = true;
            camera.viewport = Some(Viewport {
                physical_position: UVec2::new(x0, y0),
                physical_size: UVec2::new(w, h),
                ..default()
            });
        } else {
            camera.is_active = false;
        }
    }

    // Subtle CAD interaction hint badge on the bottom-left of the 3D stage
    let controls_resp = egui::Area::new(egui::Id::new("viewport_controls_hint"))
        .pivot(egui::Align2::LEFT_BOTTOM)
        .fixed_pos(egui::pos2(stage_rect.min.x + 12.0, stage_rect.max.y - 10.0))
        .order(egui::Order::Middle)
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(0xFC, 0xFB, 0xF7, 220))
                .stroke(Stroke::new(1.0, palette::BORDER))
                .corner_radius(CornerRadius::same(3))
                .inner_margin(egui::Margin::symmetric(8, 4))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new("DRAG: ORBIT 360°  |  RIGHT / SHIFT-DRAG: PAN  |  SCROLL: ZOOM  |  F: FIT")
                            .font(font_mono_regular(10.0))
                            .color(palette::GRAPHITE_TEXT),
                    );
                });
        });

    // Subtle aesthetic hovered-part card stacked cleanly above the bottom-left keyboard controls pill
    if !studio.testbench.playing
        && studio.reset_transition.is_none()
        && let Some(ref info) = studio.hovered_part
        && stage_rect.width() > 220.0
        && stage_rect.height() > 130.0
    {
        let card_w = 264.0_f32.min((stage_rect.width() - 24.0).max(180.0));
        let card_bottom_y = (controls_resp.response.rect.min.y - 6.0).min(stage_rect.max.y - 36.0);
        let rgb = info.role.swatch_rgb();
        let sw_col = Color32::from_rgb(
            (rgb[0] * 255.0) as u8,
            (rgb[1] * 255.0) as u8,
            (rgb[2] * 255.0) as u8,
        );
        egui::Area::new(egui::Id::new("viewport_hover_part_inspector"))
            .pivot(egui::Align2::LEFT_BOTTOM)
            .fixed_pos(egui::pos2(stage_rect.min.x + 12.0, card_bottom_y))
            .order(egui::Order::Middle)
            .interactable(false)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(Color32::from_rgba_unmultiplied(0xFC, 0xFB, 0xF7, 224))
                    .stroke(Stroke::new(1.0, palette::BORDER))
                    .corner_radius(CornerRadius::same(3))
                    .inner_margin(egui::Margin::symmetric(10, 7))
                    .show(ui, |ui| {
                        ui.set_width(card_w - 20.0);
                        ui.horizontal(|ui| {
                            let (sw_rect, _) =
                                ui.allocate_exact_size(Vec2::splat(8.0), egui::Sense::hover());
                            ui.painter().rect_filled(sw_rect, CornerRadius::same(1), sw_col);
                            ui.label(
                                RichText::new(info.title.to_uppercase())
                                    .font(font_mono_semibold(10.0))
                                    .color(palette::CARBON_TEXT),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(format!("{:.1} G", info.mass_g))
                                        .font(font_mono_semibold(10.0))
                                        .color(palette::ELECTRIC_BLUE_DARK),
                                );
                            });
                        });
                        ui.add_space(4.0);
                        let (rule_rect, _) = ui.allocate_exact_size(
                            Vec2::new(card_w - 20.0, 1.0),
                            egui::Sense::hover(),
                        );
                        ui.painter().rect_filled(
                            rule_rect,
                            0,
                            Color32::from_rgba_unmultiplied(0xB8, 0xB3, 0xA8, 120),
                        );
                        ui.add_space(4.0);
                        if !info.subtitle.is_empty() {
                            ui.label(
                                RichText::new(&info.subtitle)
                                    .font(font_mono_regular(10.0))
                                    .color(palette::GRAPHITE_TEXT),
                            );
                            ui.add_space(3.0);
                        }
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(&info.material_or_sku)
                                    .font(font_mono_regular(10.0))
                                    .color(palette::GRAPHITE_TEXT),
                            );
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(
                                    RichText::new(&info.fab_route)
                                        .font(font_mono_semibold(10.0))
                                        .color(palette::SIGNAL_ORANGE),
                                );
                            });
                        });
                    });
            });
    }

    // Loading overlay in the center of the 3D stage while building meshes or exporting
    let show_loading = studio.loading_frames > 0 || studio.export_in_flight;
    if let Some(msg) = &studio.loading_message
        && show_loading
    {
        let center = stage_rect.center();
        egui::Area::new(egui::Id::new("cad_loading_overlay"))
            .fixed_pos(egui::pos2(center.x - 150.0, center.y - 34.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                egui::Frame::NONE
                    .fill(palette::PAPER_SURFACE)
                    .stroke(Stroke::new(1.5, palette::CARBON_TEXT))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(egui::Margin::symmetric(16, 12))
                    .show(ui, |ui| {
                        ui.set_min_size(Vec2::new(300.0, 48.0));
                        ui.horizontal(|ui| {
                            ui.add(egui::Spinner::new().size(18.0).color(palette::SIGNAL_ORANGE));
                            ui.add_space(10.0);
                            ui.label(
                                RichText::new(msg)
                                    .font(font_mono_semibold(12.0))
                                    .color(palette::CARBON_TEXT),
                            );
                        });
                    });
            });
    }

    Ok(())
}

fn render_readiness_card(ui: &mut Ui, studio: &mut StudioState) -> bool {
    if studio.validation.is_clean() {
        egui::Frame::NONE
            .fill(Color32::from_rgb(0xEB, 0xF3, 0xEC))
            .stroke(Stroke::new(1.0, palette::SAGE_GREEN))
            .corner_radius(CornerRadius::same(3))
            .inner_margin(egui::Margin::symmetric(8, 4))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.label(
                    RichText::new(format!(
                        "[OK] DFM READY ({})",
                        studio.design.manufacturing.fabrication_process.short_tag()
                    ))
                    .font(font_mono_semibold(10.5))
                    .color(palette::SAGE_GREEN),
                );
            });
        ui.add_space(4.0);
        return false;
    }
    let mut fixed = false;
    let has_err = studio.validation.has_errors();
    let (badge_txt, border_col, bg_col, text_col, btn_tone) = if has_err {
        (
            "[!] CONSTRAINT ERROR",
            palette::SIGNAL_RED,
            Color32::from_rgb(0xFB, 0xEC, 0xEB),
            palette::SIGNAL_RED_DARK,
            ButtonTone::PrimaryOrange,
        )
    } else {
        (
            "[~] DESIGN WARNING",
            palette::INSTRUMENT_YELLOW,
            Color32::from_rgb(0xFC, 0xF6, 0xE1),
            palette::INSTRUMENT_YELLOW_TEXT,
            ButtonTone::SelectedDark,
        )
    };
    egui::Frame::NONE
        .fill(bg_col)
        .stroke(Stroke::new(1.0, border_col))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(egui::Margin::symmetric(8, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(badge_txt)
                        .font(font_mono_semibold(10.5))
                        .color(text_col),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if key_button(ui, "AUTO-FIX", btn_tone, Vec2::new(68.0, 20.0))
                        .on_hover_text(
                            "Adjust gear teeth and coupled clearances to the nearest valid allowed values",
                        )
                        .clicked()
                    {
                        studio.design.snap_gearbox_to_valid();
                        fixed = true;
                    }
                });
            });
            ui.add_space(2.0);
            for issue in &studio.validation.issues {
                let col = match issue.severity {
                    IssueSeverity::Error => palette::SIGNAL_RED_DARK,
                    IssueSeverity::Warning => palette::INSTRUMENT_YELLOW_TEXT,
                };
                ui.label(
                    RichText::new(format!("- {}", issue.title))
                        .font(font_sans_medium(11.5))
                        .color(col),
                );
                ui.label(
                    RichText::new(&issue.detail)
                        .font(font_sans_regular(11.0))
                        .color(palette::GRAPHITE_TEXT),
                );
            }
        });
    fixed
}

fn render_bom_spec_table(ui: &mut Ui, studio: &StudioState) {
    let total_g = studio.validation.mass.total_mass_g.max(1.0);
    let perf = &studio.performance;
    let dims = &studio.validation.dims;
    let avail_h = ui.available_height().max(220.0);
    let active_roles: Vec<PartRole> = PartRole::ALL
        .iter()
        .copied()
        .filter(|&r| {
            r != PartRole::RingGearInsert || studio.design.manufacturing.split_ring_housing
        })
        .collect();
    let rows_count = active_roles.len() as f32;

    // Fit all 12 BOM rows + header + footer inside available height without scrolling
    let header_h = 18.0;
    let footer_h = 74.0;
    let overhead_h = header_h + footer_h + 26.0;
    let row_h = ((avail_h - overhead_h) / rows_count).clamp(14.5, 29.0);
    let compact = row_h < 19.0;
    let name_font = if compact { 10.5 } else { 11.5 };
    let num_font = if compact { 10.0 } else { 11.0 };

    egui::Frame::NONE
        .fill(palette::PAPER_SURFACE)
        .stroke(Stroke::new(1.0, palette::BORDER))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(egui::Margin::symmetric(8, 6))
        .show(ui, |ui| {
            let table_w = ui.available_width().max(220.0);
            ui.set_width(table_w);

            // Full-width table header
            let (h_rect, _) =
                ui.allocate_exact_size(Vec2::new(table_w, header_h), egui::Sense::hover());
            if ui.is_rect_visible(h_rect) {
                let p = ui.painter();
                p.text(
                    egui::pos2(h_rect.min.x + 16.0, h_rect.center().y),
                    egui::Align2::LEFT_CENTER,
                    "COMPONENT",
                    font_mono_semibold(9.0),
                    palette::GRAPHITE_TEXT,
                );
                p.text(
                    egui::pos2(h_rect.max.x - 52.0, h_rect.center().y),
                    egui::Align2::RIGHT_CENTER,
                    "MASS",
                    font_mono_semibold(9.0),
                    palette::GRAPHITE_TEXT,
                );
                p.text(
                    egui::pos2(h_rect.max.x - 4.0, h_rect.center().y),
                    egui::Align2::RIGHT_CENTER,
                    "SHARE",
                    font_mono_semibold(9.0),
                    palette::GRAPHITE_TEXT,
                );
                p.line_segment(
                    [
                        egui::pos2(h_rect.min.x, h_rect.max.y),
                        egui::pos2(h_rect.max.x, h_rect.max.y),
                    ],
                    Stroke::new(1.0, palette::BORDER),
                );
            }

            // Full-width striped component rows with swatch + proportional micro-bar + aligned mono numbers
            let bar_w = ((table_w - 200.0) * 0.35).clamp(18.0, 56.0);
            for (idx, role) in active_roles.iter().copied().enumerate() {
                let m_g = studio.part_mass_g(role);
                let frac = (m_g / total_g).clamp(0.0, 1.0);
                let (r_rect, _) =
                    ui.allocate_exact_size(Vec2::new(table_w, row_h), egui::Sense::hover());
                if ui.is_rect_visible(r_rect) {
                    let p = ui.painter();
                    if idx % 2 == 1 {
                        p.rect_filled(r_rect, 2, palette::CHALK_BG);
                    }

                    let rgb = role.swatch_rgb();
                    let sw_col = Color32::from_rgb(
                        (rgb[0] * 255.0) as u8,
                        (rgb[1] * 255.0) as u8,
                        (rgb[2] * 255.0) as u8,
                    );
                    let sw_size = if compact { 6.5 } else { 7.5 };
                    let sw_rect = egui::Rect::from_center_size(
                        egui::pos2(r_rect.min.x + 7.0, r_rect.center().y),
                        Vec2::splat(sw_size),
                    );
                    p.rect_filled(sw_rect, 1, sw_col);

                    let share_x = r_rect.max.x - 4.0;
                    let mass_x = r_rect.max.x - 52.0;
                    let bar_x0 = mass_x - 54.0 - bar_w;

                    let clip = egui::Rect::from_min_max(
                        egui::pos2(r_rect.min.x + 16.0, r_rect.min.y),
                        egui::pos2((bar_x0 - 6.0).max(r_rect.min.x + 40.0), r_rect.max.y),
                    );
                    p.with_clip_rect(clip).text(
                        egui::pos2(r_rect.min.x + 16.0, r_rect.center().y),
                        egui::Align2::LEFT_CENTER,
                        role.display_name_for(&studio.design),
                        font_sans_regular(name_font),
                        palette::CARBON_TEXT,
                    );

                    if bar_x0 > r_rect.min.x + 86.0 {
                        let bar_bg = egui::Rect::from_min_size(
                            egui::pos2(bar_x0, r_rect.center().y - 2.0),
                            Vec2::new(bar_w, 4.0),
                        );
                        p.rect_filled(bar_bg, 1, palette::PUTTY_SURFACE);
                        let bar_fg = egui::Rect::from_min_size(
                            bar_bg.min,
                            Vec2::new((bar_w * frac * 3.2).min(bar_w), 4.0),
                        );
                        p.rect_filled(bar_fg, 1, sw_col);
                    }

                    p.text(
                        egui::pos2(mass_x, r_rect.center().y),
                        egui::Align2::RIGHT_CENTER,
                        format!("{m_g:.1} g"),
                        font_mono_regular(num_font),
                        palette::CARBON_TEXT,
                    );
                    p.text(
                        egui::pos2(share_x, r_rect.center().y),
                        egui::Align2::RIGHT_CENTER,
                        format!("{:.1}%", frac * 100.0),
                        font_mono_regular(num_font - 0.5),
                        palette::GRAPHITE_TEXT,
                    );
                }
            }

            ui.add_space(4.0);
            let div = ui.available_rect_before_wrap();
            ui.painter().rect_filled(
                egui::Rect::from_min_size(div.min, Vec2::new(table_w, 1.0)),
                0,
                palette::BORDER,
            );
            ui.add_space(4.0);

            let footer_font = if table_w < 310.0 { 9.5 } else { 10.5 };
            let col_w = (table_w - 8.0) * 0.5;
            egui::Grid::new("bom_spec_footer")
                .num_columns(2)
                .min_col_width(col_w)
                .spacing([8.0, 2.0])
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(format!("KT(OUT): {:.3} Nm/A", perf.kt_output_nm_per_a))
                            .font(font_mono_regular(footer_font))
                            .color(palette::CARBON_TEXT),
                    );
                    ui.label(
                        RichText::new(format!(
                            "{}: {:.2}x",
                            perf.stress_metric_short, perf.tooth_safety_factor
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::CARBON_TEXT),
                    );
                    ui.end_row();

                    ui.label(
                        RichText::new(format!(
                            "J_REFL: {:.4} kgm2",
                            studio.validation.mass.reflected_inertia_kg_m2
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.label(
                        RichText::new(format!("STEADY T: {:.0} C", perf.steady_state_temp_c))
                            .font(font_mono_regular(footer_font))
                            .color(palette::GRAPHITE_TEXT),
                    );
                    ui.end_row();

                    ui.label(
                        RichText::new(format!(
                            "SIZE: {:.0}x{:.0} mm",
                            dims.housing_od_mm, dims.total_length_mm
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.label(
                        RichText::new(format!("TOTAL: {:.0} g", total_g))
                            .font(font_mono_semibold(footer_font))
                            .color(palette::CARBON_TEXT),
                    );
                    ui.end_row();

                    ui.label(
                        RichText::new(format!(
                            "BEARING L10h: {:.0}h",
                            studio.validation.bearing_l10h_hours
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.label(
                        RichText::new(format!(
                            "PIN/MOM SF: {:.1} / {:.1}x",
                            studio.validation.pin_shear_sf, studio.validation.moment_safety_factor
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.end_row();

                    ui.label(
                        RichText::new(format!(
                            "WIND: AWG{}x{} ({}T)",
                            studio.validation.emag.wire_spec.awg,
                            studio.validation.emag.strands_in_hand,
                            studio.validation.emag.turns_per_coil
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::ELECTRIC_BLUE_DARK),
                    );
                    ui.label(
                        RichText::new(format!(
                            "B_tooth: {:.2} T (kw {:.2})",
                            studio.validation.emag.tooth_flux_b_t,
                            studio.validation.emag.winding_factor_kw
                        ))
                        .font(font_mono_regular(footer_font))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.end_row();
                });
        });
}

fn render_window_constraint_guard(
    ctx: &egui::Context,
    screen_rect: egui::Rect,
    window: &mut Window,
) {
    ctx.layer_painter(LayerId::new(
        egui::Order::Middle,
        egui::Id::new("window_guard_bg"),
    ))
    .rect_filled(screen_rect, 0, palette::CHALK_BG);

    let card_w = (screen_rect.width() - 32.0).clamp(240.0, 420.0);
    egui::Area::new(egui::Id::new("window_constraint_guard"))
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .order(egui::Order::Foreground)
        .show(ctx, |ui| {
            ui.set_width(card_w);
            egui::Frame::NONE
                .fill(palette::PAPER_SURFACE)
                .stroke(Stroke::new(1.5, palette::CARBON_TEXT))
                .corner_radius(CornerRadius::same(4))
                .inner_margin(egui::Margin::symmetric(18, 16))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let (dot, _) =
                            ui.allocate_exact_size(Vec2::new(10.0, 14.0), egui::Sense::hover());
                        ui.painter().rect_filled(
                            egui::Rect::from_center_size(dot.center(), Vec2::splat(9.0)),
                            2,
                            palette::SIGNAL_ORANGE,
                        );
                        ui.label(
                            RichText::new("LANDSCAPE WORKSPACE REQUIRED")
                                .font(font_sans_bold(15.0))
                                .color(palette::CARBON_TEXT),
                        );
                    });
                    ui.add_space(6.0);
                    ui.label(
                        RichText::new(format!(
                            "Current: {:.0} x {:.0} px\nMinimum: {:.0} x {:.0} px (landscape W > H)",
                            screen_rect.width(),
                            screen_rect.height(),
                            MIN_WINDOW_WIDTH,
                            MIN_WINDOW_HEIGHT
                        ))
                        .font(font_mono_regular(11.5))
                        .color(palette::GRAPHITE_TEXT),
                    );
                    ui.add_space(12.0);
                    if key_button(
                        ui,
                        "RESTORE 1480x920",
                        ButtonTone::PrimaryOrange,
                        Vec2::new(150.0, 30.0),
                    )
                    .clicked()
                    {
                        window
                            .resolution
                            .set(DEFAULT_WINDOW_WIDTH, DEFAULT_WINDOW_HEIGHT);
                    }
                });
        });
}

fn material_dropdown_row(
    ui: &mut Ui,
    label: &str,
    current: &mut MaterialPreset,
    changed: &mut bool,
) {
    let avail_w = ui.available_width().max(180.0);
    let label_w = (avail_w * 0.25).clamp(52.0, 74.0);
    let combo_w = (avail_w - label_w - 6.0).max(110.0);

    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 0.0;
        ui.add_sized(
            [label_w, 24.0],
            egui::Label::new(
                RichText::new(label)
                    .font(font_sans_medium(12.0))
                    .color(palette::CARBON_TEXT),
            ),
        );
        ui.add_space(6.0);
        egui::ComboBox::from_id_salt(("adv_material_combo", label))
            .width(combo_w)
            .selected_text(current.label())
            .show_ui(ui, |ui| {
                for mat in MaterialPreset::ALL {
                    let option_text = format!("{}  —  {}", mat.label(), mat.role_hint());
                    let resp = ui.selectable_label(*current == mat, option_text).on_hover_text(
                        format!(
                            "Density: {:.2} g/cm³  ·  Max Tooth Stress: {:.0} MPa",
                            mat.density_g_cm3(),
                            mat.allowable_bending_mpa()
                        ),
                    );
                    if resp.clicked() && *current != mat {
                        *current = mat;
                        *changed = true;
                    }
                }
            });
    });
    ui.add_space(2.0);
}
