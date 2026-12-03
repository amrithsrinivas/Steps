use std::ops::RangeInclusive;

use bevy_egui::egui::{self, Color32, CornerRadius, Rect, Response, RichText, Sense, Stroke, Ui, Vec2};

use super::theme::{
    font_mono_medium, font_mono_regular, font_mono_semibold, font_sans_bold, font_sans_medium,
    palette,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButtonTone {
    PrimaryOrange,
    Neutral,
    SelectedDark,
}

/// Tactile hardware-inspired key button with 1px border and subtle bottom-edge shadow.
pub fn key_button(
    ui: &mut Ui,
    label: &str,
    tone: ButtonTone,
    min_size: Vec2,
) -> Response {
    let desired = Vec2::new(
        min_size.x.max(label.len() as f32 * 7.2 + 18.0),
        min_size.y.max(28.0),
    );
    let (rect, resp) = ui.allocate_exact_size(desired, Sense::click());

    if ui.is_rect_visible(rect) {
        let pressed = resp.is_pointer_button_down_on();
        let hovered = resp.hovered();

        let (fill, text_col, border_col, edge_col) = match tone {
            ButtonTone::PrimaryOrange => (
                if pressed {
                    palette::SIGNAL_ORANGE_DARK
                } else if hovered {
                    Color32::from_rgb(0xFF, 0x70, 0x42)
                } else {
                    palette::SIGNAL_ORANGE
                },
                palette::PAPER_SURFACE,
                palette::SIGNAL_ORANGE_DARK,
                Color32::from_rgb(0xB8, 0x35, 0x0C),
            ),
            ButtonTone::SelectedDark => (
                palette::CARBON_TEXT,
                palette::PAPER_SURFACE,
                palette::CARBON_TEXT,
                Color32::from_rgb(0x10, 0x10, 0x10),
            ),
            ButtonTone::Neutral => (
                if pressed {
                    palette::PUTTY_SURFACE
                } else if hovered {
                    palette::CHALK_BG
                } else {
                    palette::PAPER_SURFACE
                },
                palette::CARBON_TEXT,
                if hovered {
                    palette::CARBON_TEXT
                } else {
                    palette::BORDER_STRONG
                },
                palette::BORDER_STRONG,
            ),
        };

        let y_shift = if pressed { 1.0 } else { 0.0 };
        let draw_rect = rect.translate(Vec2::new(0.0, y_shift));

        // Restrained 2px tactile bottom edge when unpressed
        if !pressed {
            let shadow_rect = Rect::from_min_max(
                egui::pos2(rect.min.x, rect.max.y - 2.0),
                egui::pos2(rect.max.x, rect.max.y + 1.5),
            );
            ui.painter()
                .rect_filled(shadow_rect, CornerRadius::same(3), edge_col);
        }

        ui.painter()
            .rect_filled(draw_rect, CornerRadius::same(3), fill);
        ui.painter().rect_stroke(
            draw_rect,
            CornerRadius::same(3),
            Stroke::new(1.0, border_col),
            egui::StrokeKind::Inside,
        );

        ui.painter().text(
            draw_rect.center(),
            egui::Align2::CENTER_CENTER,
            label,
            font_sans_medium(12.0),
            text_col,
        );
    }

    resp
}

/// Hardware faceplate section divider with clean title and hairline rule.
pub fn section_header(ui: &mut Ui, title: &str) {
    ui.add_space(6.0);
    ui.label(
        RichText::new(title)
            .font(font_sans_bold(12.5))
            .color(palette::CARBON_TEXT),
    );
    let rect = ui.available_rect_before_wrap();
    let line_rect = Rect::from_min_size(rect.min, Vec2::new(rect.width(), 1.0));
    ui.painter().rect_filled(line_rect, 0, palette::BORDER);
    ui.add_space(5.0);
}

/// Clickable collapsible faceplate section header with geometric disclosure triangle and compact summary.
pub fn collapsible_section_header(
    ui: &mut Ui,
    id_salt: &str,
    title: &str,
    summary: &str,
    open: &mut bool,
) -> bool {
    ui.add_space(4.0);
    let avail_w = ui.available_width().max(120.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(avail_w, 24.0), Sense::click());
    let resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    if resp.clicked() {
        *open = !*open;
    }

    if ui.is_rect_visible(rect) {
        let p = ui.painter();
        let hovered = resp.hovered();

        // Geometric disclosure triangle
        let cx = rect.min.x + 5.0;
        let cy = rect.center().y - 1.0;
        let tri = if *open {
            vec![
                egui::pos2(cx - 3.5, cy - 2.0),
                egui::pos2(cx + 3.5, cy - 2.0),
                egui::pos2(cx, cy + 3.0),
            ]
        } else {
            vec![
                egui::pos2(cx - 2.0, cy - 3.5),
                egui::pos2(cx + 3.0, cy),
                egui::pos2(cx - 2.0, cy + 3.5),
            ]
        };
        let accent = if hovered {
            palette::SIGNAL_ORANGE
        } else {
            palette::CARBON_TEXT
        };
        p.add(egui::Shape::convex_polygon(tri, accent, Stroke::NONE));

        let title_galley = p.layout_no_wrap(
            title.to_string(),
            font_sans_bold(12.0),
            palette::CARBON_TEXT,
        );
        let title_x = rect.min.x + 14.0;
        let title_end_x = title_x + title_galley.size().x;
        p.galley(
            egui::pos2(title_x, rect.center().y - 0.5 * title_galley.size().y - 1.0),
            title_galley,
            palette::CARBON_TEXT,
        );

        if !*open && !summary.is_empty() {
            let sum_max_w = (rect.max.x - title_end_x - 8.0).max(0.0);
            if sum_max_w >= 36.0 {
                let mut sum_font = 10.0;
                let mut sum_galley = p.layout_no_wrap(
                    summary.to_string(),
                    font_mono_regular(sum_font),
                    palette::GRAPHITE_TEXT,
                );
                if sum_galley.size().x > sum_max_w {
                    sum_font = (sum_font * (sum_max_w / sum_galley.size().x)).clamp(8.0, 10.0);
                    sum_galley = p.layout_no_wrap(
                        summary.to_string(),
                        font_mono_regular(sum_font),
                        palette::GRAPHITE_TEXT,
                    );
                }
                if sum_galley.size().x <= sum_max_w + 1.0 {
                    p.galley(
                        egui::pos2(
                            rect.max.x - sum_galley.size().x,
                            rect.center().y - 0.5 * sum_galley.size().y - 1.0,
                        ),
                        sum_galley,
                        palette::GRAPHITE_TEXT,
                    );
                }
            }
        }

        let rule_col = if hovered {
            palette::BORDER_STRONG
        } else {
            palette::BORDER
        };
        p.line_segment(
            [
                egui::pos2(rect.min.x, rect.max.y - 1.0),
                egui::pos2(rect.max.x, rect.max.y - 1.0),
            ],
            Stroke::new(1.0, rule_col),
        );
    }

    let _ = id_salt;
    ui.add_space(3.0);
    *open
}

/// Restrained, proportionally scaling Teenage Engineering telemetry strip (`1x6` normally, `3x2` if center bay is ultra-narrow).
pub fn hero_readout_strip(ui: &mut Ui, bays: &[(&str, String, String, Color32)]) {
    let total_w = ui.available_width().max(220.0);
    let cols = if total_w < 440.0 && bays.len() >= 4 {
        bays.len().div_ceil(2)
    } else {
        bays.len().max(1)
    };
    let rows = bays.len().div_ceil(cols);
    let col_w = ((total_w - 2.0) / cols as f32).floor().max(64.0);

    // Smooth scale factor `t` across [76px .. 168px] column width
    let t = ((col_w - 76.0) / 92.0).clamp(0.0, 1.0);
    let pad_x = 7.0 + 5.0 * t;
    let row_h = 44.0 + 8.0 * t;
    let lbl_size = 8.0 + 1.0 * t;
    let val_size = 14.0 + 4.5 * t;
    let unit_size = 9.0 + 1.5 * t;

    let strip_bg = Color32::from_rgb(0xF8, 0xF7, 0xF2);

    egui::Frame::NONE
        .fill(strip_bg)
        .stroke(Stroke::new(1.0, palette::BORDER))
        .corner_radius(CornerRadius::same(4))
        .inner_margin(egui::Margin::symmetric(0, 0))
        .show(ui, |ui| {
            ui.set_width(total_w);
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing = Vec2::ZERO;
                for r in 0..rows {
                    let row_start = r * cols;
                    let row_end = ((r + 1) * cols).min(bays.len());
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 0.0;
                        for (c_idx, (label, value, unit, accent)) in
                            bays[row_start..row_end].iter().enumerate()
                        {
                            let (cell_rect, _) =
                                ui.allocate_exact_size(Vec2::new(col_w, row_h), Sense::hover());

                            if ui.is_rect_visible(cell_rect) {
                                let p = ui.painter();
                                let inner_w = (cell_rect.width() - pad_x * 2.0).max(20.0);
                                let left_x = cell_rect.min.x + pad_x;

                                // Subtle 4px category pip inline with muted label
                                let pip_size = 4.0 + 1.0 * t;
                                let pip_y = cell_rect.min.y + 9.0 + 1.5 * t;
                                p.rect_filled(
                                    Rect::from_min_size(
                                        egui::pos2(left_x, pip_y),
                                        Vec2::splat(pip_size),
                                    ),
                                    1,
                                    *accent,
                                );

                                // Shrink label gently if column is ultra-tight so text never clips
                                let lbl_max_w = (inner_w - pip_size - 5.0).max(16.0);
                                let mut eff_lbl = lbl_size;
                                let mut lbl_galley = p.layout_no_wrap(
                                    (*label).to_string(),
                                    font_mono_regular(eff_lbl),
                                    palette::GRAPHITE_TEXT,
                                );
                                if lbl_galley.size().x > lbl_max_w {
                                    eff_lbl = (eff_lbl * (lbl_max_w / lbl_galley.size().x))
                                        .clamp(6.8, lbl_size);
                                    lbl_galley = p.layout_no_wrap(
                                        (*label).to_string(),
                                        font_mono_regular(eff_lbl),
                                        palette::GRAPHITE_TEXT,
                                    );
                                }
                                let lbl_y = pip_y + 0.5 * pip_size - 0.5 * lbl_galley.size().y;
                                p.galley(
                                    egui::pos2(left_x + pip_size + 5.0, lbl_y),
                                    lbl_galley,
                                    palette::GRAPHITE_TEXT,
                                );

                                // Value + unit auto-fitted inside `inner_w` so units never vanish on resize
                                let mut eff_val = val_size;
                                let mut eff_unit = unit_size;
                                let gap = 3.0 + 1.5 * t;
                                let mut val_galley = p.layout_no_wrap(
                                    value.clone(),
                                    font_mono_semibold(eff_val),
                                    palette::CARBON_TEXT,
                                );
                                let mut unit_galley = p.layout_no_wrap(
                                    unit.clone(),
                                    font_mono_medium(eff_unit),
                                    palette::GRAPHITE_TEXT,
                                );
                                let needed_w =
                                    val_galley.size().x + gap + unit_galley.size().x;
                                if needed_w > inner_w {
                                    let ratio = (inner_w / needed_w).clamp(0.65, 1.0);
                                    eff_val = (eff_val * ratio).max(10.5);
                                    eff_unit = (eff_unit * ratio).max(8.0);
                                    val_galley = p.layout_no_wrap(
                                        value.clone(),
                                        font_mono_semibold(eff_val),
                                        palette::CARBON_TEXT,
                                    );
                                    unit_galley = p.layout_no_wrap(
                                        unit.clone(),
                                        font_mono_medium(eff_unit),
                                        palette::GRAPHITE_TEXT,
                                    );
                                }

                                let val_h = val_galley.size().y;
                                let unit_h = unit_galley.size().y;
                                let val_y = (cell_rect.max.y - 7.0 - 2.0 * t - val_h)
                                    .max(pip_y + pip_size + 3.0);
                                let val_pos = egui::pos2(left_x, val_y);
                                let unit_x = val_pos.x + val_galley.size().x + gap;
                                p.galley(val_pos, val_galley, palette::CARBON_TEXT);

                                if unit_x + unit_galley.size().x <= cell_rect.max.x - 3.0 {
                                    let unit_y = val_y + (val_h - unit_h) * 0.72;
                                    p.galley(
                                        egui::pos2(unit_x, unit_y),
                                        unit_galley,
                                        palette::GRAPHITE_TEXT,
                                    );
                                }

                                // 1px vertical hairline divider between columns
                                if c_idx + 1 < cols {
                                    let dx = cell_rect.max.x;
                                    p.line_segment(
                                        [
                                            egui::pos2(dx, cell_rect.min.y + 7.0),
                                            egui::pos2(dx, cell_rect.max.y - 7.0),
                                        ],
                                        Stroke::new(1.0, palette::BORDER),
                                    );
                                }
                            }
                        }
                    });

                    // Horizontal hairline divider in 2-row compact mode
                    if r + 1 < rows {
                        let rect = ui.available_rect_before_wrap();
                        ui.painter().line_segment(
                            [
                                egui::pos2(rect.min.x + 8.0, rect.min.y),
                                egui::pos2(rect.max.x - 8.0, rect.min.y),
                            ],
                            Stroke::new(1.0, palette::BORDER),
                        );
                    }
                }
            });
        });
}

/// Hardware-style parameter control: label, precision IBM Plex Mono input, `-` / `+` steppers, and thin-track slider.
pub fn param_control(
    ui: &mut Ui,
    label: &str,
    value: &mut f32,
    range: RangeInclusive<f32>,
    step: f32,
    unit: &str,
    decimals: usize,
) -> bool {
    let mut changed = false;
    let min_v = *range.start();
    let max_v = *range.end();

    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.horizontal(|ui| {
            ui.label(
                RichText::new(label)
                    .font(font_sans_medium(12.0))
                    .color(palette::CARBON_TEXT),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if !unit.is_empty() {
                    ui.label(
                        RichText::new(unit)
                            .font(font_mono_regular(10.5))
                            .color(palette::GRAPHITE_TEXT),
                    );
                }
                if ui
                    .add_sized([20.0, 20.0], egui::Button::new(RichText::new("+").font(font_mono_semibold(12.0))))
                    .clicked()
                {
                    *value = (*value + step).clamp(min_v, max_v);
                    changed = true;
                }
                let dv = egui::DragValue::new(value)
                    .range(range.clone())
                    .speed(step * 0.25)
                    .fixed_decimals(decimals)
                    .custom_formatter(|n, _| format!("{n:.decimals$}"));
                if ui.add_sized([54.0, 20.0], dv).changed() {
                    changed = true;
                }
                if ui
                    .add_sized([20.0, 20.0], egui::Button::new(RichText::new("-").font(font_mono_semibold(12.0))))
                    .clicked()
                {
                    *value = (*value - step).clamp(min_v, max_v);
                    changed = true;
                }
            });
        });

        changed |= thin_track_slider(ui, value, range);
    });

    changed
}

/// Compact hardware-style integer stepper row (`label`, `-`, `IBM Plex Mono` value, `+`).
pub fn int_stepper(
    ui: &mut Ui,
    label: &str,
    value: &mut u32,
    range: RangeInclusive<u32>,
) -> bool {
    let mut changed = false;
    let min_v = *range.start();
    let max_v = *range.end();

    ui.horizontal(|ui| {
        ui.label(
            RichText::new(label)
                .font(font_sans_medium(12.0))
                .color(palette::CARBON_TEXT),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui
                .add_sized(
                    [22.0, 22.0],
                    egui::Button::new(RichText::new("+").font(font_mono_semibold(12.0))),
                )
                .clicked()
            {
                *value = (*value + 1).min(max_v);
                changed = true;
            }
            let dv = egui::DragValue::new(value).range(range.clone()).speed(0.2);
            if ui.add_sized([46.0, 22.0], dv).changed() {
                changed = true;
            }
            if ui
                .add_sized(
                    [22.0, 22.0],
                    egui::Button::new(RichText::new("-").font(font_mono_semibold(12.0))),
                )
                .clicked()
            {
                *value = value.saturating_sub(1).max(min_v);
                changed = true;
            }
        });
    });

    changed
}

/// Custom thin-track geometric slider with rectangular handle and subtle tick marks.
pub fn thin_track_slider(
    ui: &mut Ui,
    value: &mut f32,
    range: RangeInclusive<f32>,
) -> bool {
    let width = ui.available_width().max(80.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 18.0), Sense::click_and_drag());
    let mut changed = false;

    let min_v = *range.start();
    let max_v = *range.end();
    let span = (max_v - min_v).max(1e-6);

    if (resp.dragged() || resp.clicked())
        && let Some(pos) = resp.interact_pointer_pos()
    {
        let pad = 6.0;
        let t = ((pos.x - (rect.min.x + pad)) / (rect.width() - 2.0 * pad).max(1.0)).clamp(0.0, 1.0);
        let new_val = min_v + t * span;
        if (new_val - *value).abs() > 1e-6 {
            *value = new_val;
            changed = true;
        }
    }

    if ui.is_rect_visible(rect) {
        let pad = 6.0;
        let track_x0 = rect.min.x + pad;
        let track_x1 = rect.max.x - pad;
        let cy = rect.center().y;

        // Tick marks (quarters)
        for i in 0..=4 {
            let tx = track_x0 + (track_x1 - track_x0) * (i as f32 / 4.0);
            ui.painter().line_segment(
                [egui::pos2(tx, cy - 5.0), egui::pos2(tx, cy + 5.0)],
                Stroke::new(1.0, palette::BORDER),
            );
        }

        // Base track
        let track_rect = Rect::from_min_max(
            egui::pos2(track_x0, cy - 1.5),
            egui::pos2(track_x1, cy + 1.5),
        );
        ui.painter()
            .rect_filled(track_rect, 1, palette::PUTTY_SURFACE);
        ui.painter().rect_stroke(
            track_rect,
            1,
            Stroke::new(1.0, palette::BORDER),
            egui::StrokeKind::Outside,
        );

        let frac = ((*value - min_v) / span).clamp(0.0, 1.0);
        let hx = track_x0 + (track_x1 - track_x0) * frac;

        // Active fill bar
        let active_rect = Rect::from_min_max(
            egui::pos2(track_x0, cy - 1.5),
            egui::pos2(hx, cy + 1.5),
        );
        ui.painter()
            .rect_filled(active_rect, 1, palette::SIGNAL_ORANGE);

        // Distinct rectangular handle
        let handle_rect = Rect::from_center_size(egui::pos2(hx, cy), Vec2::new(10.0, 14.0));
        let handle_fill = if resp.dragged() {
            palette::SIGNAL_ORANGE
        } else {
            palette::PAPER_SURFACE
        };
        let handle_border = if resp.hovered() || resp.dragged() {
            palette::CARBON_TEXT
        } else {
            palette::BORDER_STRONG
        };
        ui.painter()
            .rect_filled(handle_rect, CornerRadius::same(2), handle_fill);
        ui.painter().rect_stroke(
            handle_rect,
            CornerRadius::same(2),
            Stroke::new(1.2, handle_border),
            egui::StrokeKind::Inside,
        );
    }

    changed
}

/// Fluidly animated Teenage Engineering rectangular slide toggle switch (`34 x 18 px`).
pub fn te_switch(
    ui: &mut Ui,
    id_source: impl std::hash::Hash + std::fmt::Debug,
    value: &mut bool,
) -> bool {
    let id = ui.make_persistent_id(id_source);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(34.0, 18.0), Sense::click());
    let mut changed = false;
    if resp.clicked() {
        *value = !*value;
        changed = true;
    }

    // Smooth ~130ms animation between OFF (0.0) and ON (1.0)
    let t = ui.ctx().animate_bool_responsive(id, *value);

    if ui.is_rect_visible(rect) {
        let p = ui.painter();
        let track_fill = Color32::from_rgb(
            (0xE5 as f32 + (0x24 as f32 - 0xE5 as f32) * t) as u8,
            (0xE3 as f32 + (0x24 as f32 - 0xE3 as f32) * t) as u8,
            (0xDB as f32 + (0x24 as f32 - 0xDB as f32) * t) as u8,
        );
        let border_col = if resp.hovered() {
            palette::CARBON_TEXT
        } else {
            palette::BORDER_STRONG
        };

        p.rect_filled(rect, CornerRadius::same(3), track_fill);
        p.rect_stroke(
            rect,
            CornerRadius::same(3),
            Stroke::new(1.0, border_col),
            egui::StrokeKind::Inside,
        );

        // Sliding rectangular knob
        let knob_w = 13.0;
        let knob_h = 12.0;
        let travel = rect.width() - knob_w - 6.0;
        let knob_x = rect.min.x + 3.0 + travel * t;
        let knob_rect = Rect::from_min_size(
            egui::pos2(knob_x, rect.center().y - knob_h * 0.5),
            Vec2::new(knob_w, knob_h),
        );

        p.rect_filled(knob_rect, CornerRadius::same(2), palette::PAPER_SURFACE);
        p.rect_stroke(
            knob_rect,
            CornerRadius::same(2),
            Stroke::new(1.0, palette::BORDER_STRONG),
            egui::StrokeKind::Inside,
        );

        // Tiny orange LED dot on the knob when active
        if t > 0.5 {
            p.rect_filled(
                Rect::from_center_size(knob_rect.center(), Vec2::splat(3.0)),
                1,
                palette::SIGNAL_ORANGE,
            );
        }
    }

    changed
}

/// Cohesive tabular component visibility row rendered inside a single Paper module (matches SPEC & BOM).
pub fn component_table_row(
    ui: &mut Ui,
    id_source: impl std::hash::Hash + std::fmt::Debug,
    label: &str,
    swatch_rgb: [f32; 3],
    mass_g: f32,
    visible: &mut bool,
    show_divider: bool,
) -> bool {
    let swatch = Color32::from_rgb(
        (swatch_rgb[0] * 255.0) as u8,
        (swatch_rgb[1] * 255.0) as u8,
        (swatch_rgb[2] * 255.0) as u8,
    );

    let row_w = ui.available_width().max(150.0);
    let (rect, _) = ui.allocate_exact_size(Vec2::new(row_w, 30.0), Sense::hover());
    let mut changed = false;

    if ui.is_rect_visible(rect) {
        let p = ui.painter();

        // Subtle swatch square
        let sw_rect = Rect::from_center_size(
            egui::pos2(rect.min.x + 12.0, rect.center().y),
            Vec2::splat(9.0),
        );
        p.rect_filled(sw_rect, 2, swatch);

        // Slide switch placed strictly inside right edge of the row
        let sw_w = 34.0;
        let sw_h = 18.0;
        let switch_rect = Rect::from_min_size(
            egui::pos2(rect.max.x - sw_w - 8.0, rect.center().y - sw_h * 0.5),
            Vec2::new(sw_w, sw_h),
        );

        // Mass readout aligned cleanly left of the switch
        let mass_x = switch_rect.min.x - 10.0;
        p.text(
            egui::pos2(mass_x, rect.center().y),
            egui::Align2::RIGHT_CENTER,
            format!("{mass_g:.0} g"),
            font_mono_regular(10.5),
            palette::GRAPHITE_TEXT,
        );

        // Component label clipped cleanly before mass column
        let name_col = if *visible {
            palette::CARBON_TEXT
        } else {
            palette::GRAPHITE_TEXT
        };
        let label_clip = Rect::from_min_max(
            egui::pos2(rect.min.x + 24.0, rect.min.y),
            egui::pos2((mass_x - 42.0).max(rect.min.x + 40.0), rect.max.y),
        );
        p.with_clip_rect(label_clip).text(
            egui::pos2(rect.min.x + 24.0, rect.center().y),
            egui::Align2::LEFT_CENTER,
            label,
            font_sans_medium(11.5),
            name_col,
        );

        if show_divider {
            p.line_segment(
                [
                    egui::pos2(rect.min.x + 8.0, rect.max.y),
                    egui::pos2(rect.max.x - 8.0, rect.max.y),
                ],
                Stroke::new(1.0, palette::PUTTY_SURFACE),
            );
        }

        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(switch_rect));
        if te_switch(&mut child, id_source, visible) {
            changed = true;
        }
    }

    changed
}
