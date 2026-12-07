//! 3D stage HUD overlays: hero readout strip, hovered-part inspector formatting & card,
//! CAD controls hint, loading spinner, and minimum-window landscape guard.

use bevy::prelude::*;
use bevy_egui::egui;
use egui::{Color32, CornerRadius, LayerId, RichText, Stroke, Ui, Vec2};

use crate::design::{GearboxSpec, IssueSeverity, MotorSourceMode, effective_thread_prep};
use crate::geometry::PartRole;

use super::UiEditFlags;
use super::super::state::{
    DEFAULT_WINDOW_HEIGHT, DEFAULT_WINDOW_WIDTH, HoveredPartHit, HoveredPartInfo,
    MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH, StudioState,
};
use super::super::theme::{
    font_mono_regular, font_mono_semibold, font_sans_bold, font_sans_medium, font_sans_regular,
    palette,
};
use super::super::widgets::{ButtonTone, compact_key_button, hero_readout_strip, key_button};

pub(super) fn render_hero_readout_strip(viewport_ui: &mut Ui, studio: &StudioState) {
    egui::Panel::top("hero_readouts")
        .frame(
            egui::Frame::NONE
                .fill(palette::CHALK_BG)
                .inner_margin(egui::Margin::symmetric(10, 6)),
        )
        .show(viewport_ui, |ui| {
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
}

pub(super) fn render_stage_overlays(
    ctx: &egui::Context,
    stage_rect: egui::Rect,
    studio: &mut StudioState,
    flags: &mut UiEditFlags,
) {
    if !studio.testbench.playing
        && studio.reset_transition.is_none()
        && stage_rect.width() > 140.0
        && stage_rect.height() > 60.0
    {
        egui::Area::new(egui::Id::new("viewport_outline_toggle"))
            .pivot(egui::Align2::LEFT_TOP)
            .fixed_pos(egui::pos2(stage_rect.min.x + 12.0, stage_rect.min.y + 8.0))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                let outline_tone = if studio.show_outline {
                    ButtonTone::SelectedDark
                } else {
                    ButtonTone::Neutral
                };
                if key_button(ui, "OUTLINE", outline_tone, Vec2::new(66.0, 24.0))
                    .on_hover_text("Toggle component hover outline (info card stays active)")
                    .clicked()
                {
                    studio.show_outline = !studio.show_outline;
                }
            });
    }

    if stage_rect.width() > 260.0 && stage_rect.height() > 80.0 {
        egui::Area::new(egui::Id::new("viewport_validation_dialogue"))
            .pivot(egui::Align2::RIGHT_TOP)
            .fixed_pos(egui::pos2(stage_rect.max.x - 12.0, stage_rect.min.y + 8.0))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                if render_validation_overlay(ui, stage_rect, studio) {
                    flags.mark_geometry();
                }
            });
    }
    let mut controls_bottom_y = stage_rect.max.y - 10.0;
    let mut dismiss_banner = false;
    if let Some((msg, is_err)) = &studio.status_banner
        && stage_rect.width() > 220.0
        && stage_rect.height() > 90.0
    {
        let banner_max_w = (stage_rect.width() - 24.0).clamp(180.0, 560.0);
        let banner_resp = egui::Area::new(egui::Id::new("viewport_status_banner"))
            .pivot(egui::Align2::LEFT_BOTTOM)
            .fixed_pos(egui::pos2(stage_rect.min.x + 12.0, stage_rect.max.y - 10.0))
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                ui.set_max_width(banner_max_w);
                let (tag, col, border_col) = if *is_err {
                    ("[ERR]", palette::SIGNAL_RED_DARK, palette::SIGNAL_RED)
                } else {
                    ("[OK]", palette::SAGE_GREEN_DARK, palette::BORDER)
                };
                egui::Frame::NONE
                    .fill(Color32::from_rgba_unmultiplied(0xFC, 0xFB, 0xF7, 224))
                    .stroke(Stroke::new(1.0, border_col))
                    .corner_radius(CornerRadius::same(3))
                    .inner_margin(egui::Margin::symmetric(8, 4))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(tag)
                                    .font(font_mono_semibold(10.0))
                                    .color(col),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if compact_key_button(
                                        ui,
                                        "DISMISS",
                                        ButtonTone::Neutral,
                                        Vec2::new(48.0, 17.0),
                                    )
                                    .clicked()
                                    {
                                        dismiss_banner = true;
                                    }
                                    ui.add_space(4.0);
                                    ui.add(
                                        egui::Label::new(
                                            RichText::new(msg)
                                                .font(font_mono_regular(10.0))
                                                .color(palette::GRAPHITE_TEXT),
                                        )
                                        .wrap(),
                                    );
                                },
                            );
                        });
                    });
            });
        controls_bottom_y = (banner_resp.response.rect.min.y - 5.0).min(stage_rect.max.y - 34.0);
    }
    if dismiss_banner {
        studio.status_banner = None;
    }

    let controls_resp = egui::Area::new(egui::Id::new("viewport_controls_hint"))
        .pivot(egui::Align2::LEFT_BOTTOM)
        .fixed_pos(egui::pos2(stage_rect.min.x + 12.0, controls_bottom_y))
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
                        RichText::new(
                            "DRAG: ORBIT 360°  |  RIGHT / SHIFT-DRAG: PAN  |  SCROLL: ZOOM  |  F: FIT",
                        )
                        .font(font_mono_regular(10.0))
                        .color(palette::GRAPHITE_TEXT),
                    );
                });
        });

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
                            ui.painter()
                                .rect_filled(sw_rect, CornerRadius::same(1), sw_col);
                            ui.label(
                                RichText::new(info.title.to_uppercase())
                                    .font(font_mono_semibold(10.0))
                                    .color(palette::CARBON_TEXT),
                            );
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(format!("{:.1} G", info.mass_g))
                                            .font(font_mono_semibold(10.0))
                                            .color(palette::ELECTRIC_BLUE_DARK),
                                    );
                                },
                            );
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
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    ui.label(
                                        RichText::new(&info.fab_route)
                                            .font(font_mono_semibold(10.0))
                                            .color(palette::SIGNAL_ORANGE),
                                    );
                                },
                            );
                        });
                    });
            });
    }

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
                            ui.add(
                                egui::Spinner::new()
                                    .size(18.0)
                                    .color(palette::SIGNAL_ORANGE),
                            );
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
}

/// Format BOM/AWG/material metadata for the currently hovered 3D component (lives in UI layer,
/// keeping `viewport::picking` free of UI string formatting).
pub(super) fn describe_hovered_part(studio: &StudioState, hit: HoveredPartHit) -> HoveredPartInfo {
    let d = &studio.design;
    let rep = &studio.validation;
    let cots = &rep.cots;
    let pm = d.manufacturing.effective_part_processes();
    let role = hit.role;
    let mut title = role.display_name_for(d).to_string();
    let mut subtitle = String::new();

    match role {
        PartRole::PlanetGear => {
            if let Some(idx) = hit.planet_index {
                match &d.gearbox {
                    GearboxSpec::Planetary(g) => {
                        title = format!("Planet Gear #{}", idx + 1);
                        subtitle = format!(
                            "{}T m{:.2} | Bore Ø{:.1} N7",
                            g.planet_teeth, g.module_mm, g.planet_bore_mm
                        );
                    }
                    GearboxSpec::Cycloidal(c) => {
                        let tag = if idx == 0 { "A (0°)" } else { "B (180°)" };
                        title = format!("Cycloidal Disc {tag}");
                        subtitle = format!("{} lobes | e={:.2} mm", c.num_lobes, c.eccentricity_mm);
                    }
                }
            }
        }
        PartRole::SunGear => match &d.gearbox {
            GearboxSpec::Planetary(g) => {
                subtitle = format!(
                    "{}T m{:.2} | Bore Ø{:.1} H7",
                    g.sun_teeth, g.module_mm, g.sun_bore_mm
                );
            }
            GearboxSpec::Cycloidal(c) => {
                subtitle = format!(
                    "Dual eccentric e={:.2} mm | Bore Ø{:.1}",
                    c.eccentricity_mm, c.input_bore_mm
                );
            }
        },
        PartRole::RingHousing => {
            subtitle = format!(
                "OD {:.1} x ID {:.1} mm",
                rep.dims.housing_od_mm, rep.dims.housing_id_mm
            );
        }
        PartRole::RingGearInsert => match &d.gearbox {
            GearboxSpec::Planetary(g) => {
                subtitle = format!("{}T internal | Split nested sleeve", g.ring_teeth);
            }
            GearboxSpec::Cycloidal(c) => {
                subtitle = format!("{} pins @ R{:.1} mm", c.pin_count, c.pin_circle_radius_mm);
            }
        },
        PartRole::PlanetCarrier => {
            subtitle = format!(
                "h6 Ø{:.1} mm | {}x output bolts",
                cots.main_output_bearing.bore_mm, d.housing.output_bolt_count
            );
        }
        PartRole::RearEndbell => {
            subtitle = format!(
                "Flange Ø{:.1} mm | Seat Ø{:.1} H7",
                rep.dims.endbell_od_mm, cots.rotor_bearing.od_mm
            );
        }
        PartRole::RotorBell => {
            subtitle = format!(
                "Bell Ø{:.1} mm | Back-iron {:.1} mm",
                rep.dims.rotor_bell_od_mm, d.manufacturing.rotor_back_iron_thickness_mm
            );
        }
        PartRole::MagnetPoles => {
            subtitle = format!("{} N52SH poles (Alt N/S)", d.motor.pole_pairs * 2);
        }
        PartRole::CopperWindings => {
            let ph = match hit.winding_phase {
                Some(0) => "Phase U",
                Some(1) => "Phase V",
                Some(2) => "Phase W",
                _ => "3-Phase Copper",
            };
            subtitle = format!(
                "{ph} | AWG {}x{} ({}T {}Y)",
                rep.emag.wire_spec.awg,
                rep.emag.strands_in_hand,
                rep.emag.turns_per_coil,
                rep.emag.parallel_paths
            );
        }
        PartRole::StatorCore => {
            subtitle = format!(
                "{} slots | OD {:.1} mm",
                d.motor.slot_count, d.motor.stator_od_mm
            );
        }
        PartRole::Bearings => {
            subtitle = format!(
                "{} / {}",
                cots.main_output_bearing.sku, cots.rotor_bearing.sku
            );
        }
        PartRole::Fasteners => {
            subtitle = format!(
                "{} / DIN 6325 Ø{:.1} / {}",
                cots.housing_bolt.label,
                cots.planet_or_output_pin.diameter_mm,
                cots.housing_bore_circlip.sku
            );
        }
        PartRole::DriverBoard => {
            subtitle = format!("{:.0}V Annular FOC PCBA + Hall Enc", d.motor.bus_voltage_v);
        }
    }

    let (material_or_sku, fab_route) = match role {
        PartRole::SunGear => (
            d.gear_material.label().to_string(),
            pm.sun_or_cam.short_tag().to_string(),
        ),
        PartRole::PlanetGear => (
            d.gear_material.label().to_string(),
            pm.planet_or_disc.short_tag().to_string(),
        ),
        PartRole::RingGearInsert => (
            d.gear_material.label().to_string(),
            pm.ring_insert.short_tag().to_string(),
        ),
        PartRole::RingHousing => (
            d.housing_material.label().to_string(),
            pm.ring_housing.short_tag().to_string(),
        ),
        PartRole::PlanetCarrier => (
            d.carrier_material.label().to_string(),
            pm.planet_carrier.short_tag().to_string(),
        ),
        PartRole::RotorBell => (
            "Steel / Al 7075".to_string(),
            pm.rotor_bell.short_tag().to_string(),
        ),
        PartRole::RearEndbell => (
            d.housing_material.label().to_string(),
            pm.rear_endbell.short_tag().to_string(),
        ),
        PartRole::StatorCore => (
            match &d.manufacturing.motor_source {
                MotorSourceMode::FramelessCotsKit { kit_sku } => kit_sku.clone(),
                MotorSourceMode::CustomLaminationDxf => "M19 / M250-35A Steel".to_string(),
            },
            if d.manufacturing.motor_source.is_frameless_kit() {
                "BUY COTS Kit".to_string()
            } else {
                "Laser / Stamp 0.2mm".to_string()
            },
        ),
        PartRole::CopperWindings => ("AWG Enamel Cu".to_string(), "Wound Coils".to_string()),
        PartRole::MagnetPoles => (
            if d.manufacturing.use_standard_block_magnets
                && !d.manufacturing.motor_source.is_frameless_kit()
            {
                cots.rotor_block_magnet.sku.to_string()
            } else {
                "N52SH Arcs".to_string()
            },
            "BUY Commodity".to_string(),
        ),
        PartRole::Bearings => (
            cots.main_output_bearing.sku.to_string(),
            "BUY COTS".to_string(),
        ),
        PartRole::Fasteners => (
            format!("{} / {}", cots.housing_bolt.label, cots.output_bolt.label),
            effective_thread_prep(d).label().to_string(),
        ),
        PartRole::DriverBoard => ("FR4 4-Layer PCBA".to_string(), "Electronics".to_string()),
    };

    HoveredPartInfo {
        role,
        title,
        subtitle,
        material_or_sku,
        fab_route,
        mass_g: studio.part_mass_g(role),
    }
}

pub(super) fn render_window_constraint_guard(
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

fn render_validation_overlay(ui: &mut Ui, stage_rect: egui::Rect, studio: &mut StudioState) -> bool {
    if studio.validation.is_clean() {
        egui::Frame::NONE
            .fill(Color32::from_rgba_unmultiplied(0xEB, 0xF3, 0xEC, 228))
            .stroke(Stroke::new(1.0, palette::SAGE_GREEN))
            .corner_radius(CornerRadius::same(3))
            .inner_margin(egui::Margin::symmetric(7, 3))
            .show(ui, |ui| {
                ui.label(
                    RichText::new(format!(
                        "[OK] DFM READY ({})",
                        studio.design.manufacturing.fabrication_process.short_tag()
                    ))
                    .font(font_mono_semibold(9.5))
                    .color(palette::SAGE_GREEN),
                );
            });
        return false;
    }

    let mut fixed = false;
    let has_err = studio.validation.has_errors();
    let (badge_txt, border_col, bg_col, text_col, btn_tone) = if has_err {
        (
            "[!] CONSTRAINT ERROR",
            palette::SIGNAL_RED,
            Color32::from_rgba_unmultiplied(0xFB, 0xEC, 0xEB, 236),
            palette::SIGNAL_RED_DARK,
            ButtonTone::PrimaryOrange,
        )
    } else {
        (
            "[~] DESIGN WARNING",
            palette::INSTRUMENT_YELLOW,
            Color32::from_rgba_unmultiplied(0xFC, 0xF6, 0xE1, 236),
            palette::INSTRUMENT_YELLOW_TEXT,
            ButtonTone::SelectedDark,
        )
    };
    let card_w = (stage_rect.width() - 104.0).clamp(195.0, 266.0);
    let has_det = studio.design.has_deterministic_issues(&studio.validation);
    let mut chosen_action: Option<crate::design::FixActionId> = None;

    egui::Frame::NONE
        .fill(bg_col)
        .stroke(Stroke::new(1.0, border_col))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(egui::Margin::symmetric(8, 5))
        .show(ui, |ui| {
            ui.set_width(card_w);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(badge_txt)
                        .font(font_mono_semibold(9.5))
                        .color(text_col),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let (hdr_lbl, hdr_tip, hdr_w) = if has_det {
                        (
                            "AUTO-FIX",
                            "Fix unambiguous issues cleanly while leaving multi-choice trade-offs below for you to pick",
                            58.0,
                        )
                    } else {
                        (
                            "USE DEFAULTS",
                            "Apply recommended default fixes for all remaining multi-choice issues",
                            78.0,
                        )
                    };
                    if compact_key_button(ui, hdr_lbl, btn_tone, Vec2::new(hdr_w, 17.0))
                        .on_hover_text(hdr_tip)
                        .clicked()
                    {
                        if has_det {
                            studio.design.auto_fix_deterministic();
                        } else {
                            studio.design.snap_gearbox_to_valid();
                        }
                        fixed = true;
                    }
                });
            });
            ui.add_space(2.0);
            for (idx, issue) in studio.validation.issues.iter().enumerate() {
                let col = match issue.severity {
                    IssueSeverity::Error => palette::SIGNAL_RED_DARK,
                    IssueSeverity::Warning => palette::INSTRUMENT_YELLOW_TEXT,
                };
                ui.label(
                    RichText::new(format!("- {}", issue.title))
                        .font(font_sans_medium(10.0))
                        .color(col),
                );
                ui.label(
                    RichText::new(&issue.detail)
                        .font(font_sans_regular(9.5))
                        .color(palette::GRAPHITE_TEXT),
                );
                let opts = studio.design.fix_options_for_issue(issue);
                if !opts.is_empty() {
                    ui.add_space(2.0);
                    ui.push_id(("stage_issue_fix_opts", idx), |ui| {
                        ui.horizontal_wrapped(|ui| {
                            ui.spacing_mut().item_spacing = Vec2::new(3.0, 3.0);
                            for opt in &opts {
                                let tone = if opts.len() > 1 && opt.is_recommended_default {
                                    ButtonTone::SelectedDark
                                } else {
                                    ButtonTone::Neutral
                                };
                                if compact_key_button(ui, &opt.label, tone, Vec2::new(36.0, 17.0))
                                    .on_hover_text(&opt.tooltip)
                                    .clicked()
                                {
                                    chosen_action = Some(opt.id);
                                }
                            }
                        });
                    });
                }
                if idx + 1 < studio.validation.issues.len() {
                    ui.add_space(2.0);
                }
            }
        });

    if let Some(action) = chosen_action {
        studio.design.apply_fix_action(action);
        fixed = true;
    }
    fixed
}
