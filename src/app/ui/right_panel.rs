//! Right faceplate panel: simulation controls, thermal meter, cached Torque-Speed & LiveScope
//! scientific plots, and compact Spec & BOM table.

use std::collections::VecDeque;

use bevy_egui::egui;
use egui::{Color32, CornerRadius, RichText, Stroke, Ui, Vec2};
use egui_plot::{Legend, Line, Plot, PlotPoint, PlotPoints, Points};

use crate::geometry::PartRole;
use crate::sim::{SimSample, TestbenchMode};

use super::super::state::{PlotTab, StudioState};
use super::super::theme::{
    font_mono_regular, font_mono_semibold, font_sans_medium, font_sans_regular, palette,
};
use super::super::widgets::{ButtonTone, key_button, param_control, section_header};

#[derive(Default)]
pub struct TorquePlotCache {
    rev: u64,
    peak: Vec<PlotPoint>,
    cont: Vec<PlotPoint>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum ScopeChannel {
    #[default]
    Speed,
    Torque,
    Thermal,
}

/// Cached decimated `LiveScope` plot series keyed on `(history.len(), latest_sample_time_bits)`
/// so paused frames perform zero decimation or heap allocations, and live updates reuse buffers in place.
#[derive(Default)]
pub struct LiveScopeCache {
    history_len: usize,
    last_sample_time_bits: u64,
    scope_channel: ScopeChannel,
    target: Vec<PlotPoint>,
    actual: Vec<PlotPoint>,
    speed: Vec<PlotPoint>,
    torque: Vec<PlotPoint>,
    temp: Vec<PlotPoint>,
    current: Vec<PlotPoint>,
}

fn decimate_minmax_into(
    history: &VecDeque<SimSample>,
    max_buckets: usize,
    extract: fn(&SimSample) -> f64,
    out: &mut Vec<PlotPoint>,
) {
    out.clear();
    let n = history.len();
    if max_buckets == 0 || n == 0 {
        return;
    }
    if n <= max_buckets * 2 {
        out.extend(history.iter().map(|s| PlotPoint::new(s.time_s, extract(s))));
        return;
    }
    out.reserve(max_buckets * 2);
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
            out.push(PlotPoint::new(history[min_i].time_s, min_v));
            if max_i != min_i {
                out.push(PlotPoint::new(history[max_i].time_s, max_v));
            }
        } else {
            out.push(PlotPoint::new(history[max_i].time_s, max_v));
            out.push(PlotPoint::new(history[min_i].time_s, min_v));
        }
    }
}

/// Min-max envelope decimation preserving spikes and extrema within `<= 2 * max_buckets` points.
pub fn decimate_minmax_series(
    history: &VecDeque<SimSample>,
    max_buckets: usize,
    extract: fn(&SimSample) -> f64,
) -> Vec<[f64; 2]> {
    let mut tmp = Vec::with_capacity((max_buckets * 2).min(history.len()));
    decimate_minmax_into(history, max_buckets, extract, &mut tmp);
    tmp.into_iter().map(|p| [p.x, p.y]).collect()
}

pub(super) fn render_right_panel(
    viewport_ui: &mut Ui,
    studio: &mut StudioState,
    torque_cache: &mut TorquePlotCache,
    scope_cache: &mut LiveScopeCache,
) {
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
        .show(viewport_ui, |ui| {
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
            if param_control(
                ui,
                "Explode View",
                &mut explode_pct,
                0.0..=100.0,
                5.0,
                "%",
                0,
            ) {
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
                        studio.testbench.set_mode(mode, &studio.performance);
                    }
                }
            });

            ui.add_space(gap_v);
            match studio.testbench.mode {
                TestbenchMode::KinematicPreview => {
                    let max_rpm = studio.performance.no_load_output_rpm.max(5.0);
                    if param_control(
                        ui,
                        "Command Speed",
                        &mut studio.testbench.preview_output_rpm,
                        -max_rpm..=max_rpm,
                        5.0,
                        "RPM",
                        0,
                    ) {
                        studio.testbench.preview_output_rpm =
                            studio.testbench.preview_output_rpm.clamp(-max_rpm, max_rpm);
                    }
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
                    let wf = std::f32::consts::TAU * studio.testbench.sine_freq_hz;
                    let peak_cmd_vel = studio.testbench.sine_amp_deg.to_radians() * wf;
                    let peak_cmd_rpm = peak_cmd_vel * 60.0 / std::f32::consts::TAU;
                    let j_tot = (studio.validation.mass.reflected_inertia_kg_m2
                        + studio.testbench.load_inertia_kg_m2)
                        .max(1e-4);
                    let peak_ff_nm = j_tot * peak_cmd_vel * wf;
                    let over_speed = peak_cmd_rpm > studio.performance.no_load_output_rpm;
                    let over_torque = peak_ff_nm > studio.performance.peak_output_torque_nm;
                    let (msg, col) = if over_speed || over_torque {
                        (
                            format!(
                                "Cmd {:.0} RPM / {:.1} Nm exceeds rated {:.0} RPM / {:.1} Nm",
                                peak_cmd_rpm,
                                peak_ff_nm,
                                studio.performance.no_load_output_rpm,
                                studio.performance.peak_output_torque_nm
                            ),
                            palette::SIGNAL_ORANGE_DARK,
                        )
                    } else {
                        (
                            format!(
                                "Peak cmd: {peak_cmd_rpm:.0} / {:.0} RPM  |  {peak_ff_nm:.1} Nm",
                                studio.performance.no_load_output_rpm
                            ),
                            palette::GRAPHITE_TEXT,
                        )
                    };
                    ui.label(RichText::new(msg).font(font_mono_regular(10.0)).color(col));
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

            let max_load_nm = (studio.performance.peak_output_torque_nm * 0.95).max(1.0);
            param_control(
                ui,
                "External Load",
                &mut studio.testbench.load_torque_nm,
                -max_load_nm..=max_load_nm,
                1.0,
                "Nm",
                1,
            );
            if studio.testbench.load_torque_nm.abs() > studio.performance.cont_output_torque_nm {
                ui.label(
                    RichText::new(format!(
                        "Above continuous rating ({:.1} Nm) — speed- & thermal-governed",
                        studio.performance.cont_output_torque_nm
                    ))
                    .font(font_mono_regular(10.0))
                    .color(palette::SIGNAL_ORANGE_DARK),
                );
            }
            if matches!(
                studio.testbench.mode,
                TestbenchMode::StepResponse | TestbenchMode::SineTracking
            ) {
                egui::CollapsingHeader::new(
                    RichText::new("Controller & Load Inertia")
                        .font(font_sans_medium(11.0))
                        .color(palette::GRAPHITE_TEXT),
                )
                .default_open(false)
                .show(ui, |ui| {
                    if param_control(
                        ui,
                        "Load Inertia",
                        &mut studio.testbench.load_inertia_kg_m2,
                        0.0..=0.25,
                        0.005,
                        "kg·m²",
                        3,
                    ) && studio.testbench.auto_tune_gains
                    {
                        studio
                            .testbench
                            .tune_gains_for_design(&studio.validation, &studio.performance);
                    }
                    if param_control(
                        ui,
                        "Kp",
                        &mut studio.testbench.kp_nm_per_rad,
                        1.0..=500.0,
                        2.0,
                        "Nm/rad",
                        1,
                    ) {
                        studio.testbench.auto_tune_gains = false;
                    }
                    if param_control(
                        ui,
                        "Kd",
                        &mut studio.testbench.kd_nm_per_rad_s,
                        0.05..=40.0,
                        0.2,
                        "Nm·s/rad",
                        2,
                    ) {
                        studio.testbench.auto_tune_gains = false;
                    }
                    if param_control(
                        ui,
                        "Ki",
                        &mut studio.testbench.ki_nm_per_rad,
                        0.0..=200.0,
                        1.0,
                        "Nm/rad",
                        1,
                    ) {
                        studio.testbench.auto_tune_gains = false;
                    }
                    let auto_tone = if studio.testbench.auto_tune_gains {
                        ButtonTone::SelectedDark
                    } else {
                        ButtonTone::Neutral
                    };
                    if key_button(ui, "AUTO GAINS", auto_tone, Vec2::new(96.0, 22.0)).clicked() {
                        studio.testbench.auto_tune_gains = true;
                        studio
                            .testbench
                            .tune_gains_for_design(&studio.validation, &studio.performance);
                    }
                });
            }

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
                            .map(|p| PlotPoint::new(p.output_rpm as f64, p.peak_torque_nm as f64))
                            .collect();
                        torque_cache.cont = studio
                            .performance
                            .torque_speed_curve
                            .iter()
                            .map(|p| PlotPoint::new(p.output_rpm as f64, p.cont_torque_nm as f64))
                            .collect();
                    }
                    let peak_pts = PlotPoints::from(torque_cache.peak.as_slice());
                    let cont_pts = PlotPoints::from(torque_cache.cont.as_slice());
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
                    let h_len = studio.testbench.history.len();
                    let last_t_bits = studio
                        .testbench
                        .history
                        .back()
                        .map(|s| s.time_s.to_bits())
                        .unwrap_or(0);
                    if scope_cache.history_len != h_len
                        || scope_cache.last_sample_time_bits != last_t_bits
                    {
                        scope_cache.history_len = h_len;
                        scope_cache.last_sample_time_bits = last_t_bits;
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.target_deg,
                            &mut scope_cache.target,
                        );
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.output_deg,
                            &mut scope_cache.actual,
                        );
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.output_rpm,
                            &mut scope_cache.speed,
                        );
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.torque_nm,
                            &mut scope_cache.torque,
                        );
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.temp_c,
                            &mut scope_cache.temp,
                        );
                        decimate_minmax_into(
                            &studio.testbench.history,
                            120,
                            |s| s.current_a,
                            &mut scope_cache.current,
                        );
                    }
                    let target_pts = PlotPoints::from(scope_cache.target.as_slice());
                    let actual_pts = PlotPoints::from(scope_cache.actual.as_slice());

                    let scope_h = ((content_h - 46.0) * 0.5).clamp(68.0, 210.0);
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
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 4.0;
                                let ch_w = ((avail_w - 24.0) / 3.0).floor().max(54.0);
                                for (ch, lbl) in [
                                    (ScopeChannel::Speed, "SPEED"),
                                    (ScopeChannel::Torque, "TORQUE"),
                                    (ScopeChannel::Thermal, "TEMP & A"),
                                ] {
                                    let tone = if scope_cache.scope_channel == ch {
                                        ButtonTone::SelectedDark
                                    } else {
                                        ButtonTone::Neutral
                                    };
                                    if key_button(ui, lbl, tone, Vec2::new(ch_w, 20.0)).clicked() {
                                        scope_cache.scope_channel = ch;
                                    }
                                }
                            });
                            ui.add_space(3.0);

                            let (y_lbl, plot_id) = match scope_cache.scope_channel {
                                ScopeChannel::Speed => ("RPM", "te_speed_scope"),
                                ScopeChannel::Torque => ("Torque (Nm)", "te_torque_scope"),
                                ScopeChannel::Thermal => ("C / A", "te_thermal_scope"),
                            };
                            Plot::new(plot_id)
                                .height(scope_h)
                                .x_axis_label("Time (s)")
                                .y_axis_label(y_lbl)
                                .legend(Legend::default())
                                .show(ui, |plot_ui| match scope_cache.scope_channel {
                                    ScopeChannel::Speed => {
                                        let speed_pts = PlotPoints::from(scope_cache.speed.as_slice());
                                        plot_ui.line(
                                            Line::new("Output RPM", speed_pts)
                                                .color(palette::ELECTRIC_BLUE)
                                                .width(2.0),
                                        );
                                        if let (Some(first), Some(last)) =
                                            (scope_cache.speed.first(), scope_cache.speed.last())
                                        {
                                            let rated =
                                                studio.performance.no_load_output_rpm as f64;
                                            plot_ui.line(
                                                Line::new(
                                                    "+Rated",
                                                    PlotPoints::from(vec![
                                                        [first.x, rated],
                                                        [last.x, rated],
                                                    ]),
                                                )
                                                .color(palette::SIGNAL_RED)
                                                .width(1.2),
                                            );
                                            plot_ui.line(
                                                Line::new(
                                                    "-Rated",
                                                    PlotPoints::from(vec![
                                                        [first.x, -rated],
                                                        [last.x, -rated],
                                                    ]),
                                                )
                                                .color(palette::SIGNAL_RED)
                                                .width(1.2),
                                            );
                                        }
                                    }
                                    ScopeChannel::Torque => {
                                        let torque_pts =
                                            PlotPoints::from(scope_cache.torque.as_slice());
                                        plot_ui.line(
                                            Line::new("Torque (Nm)", torque_pts)
                                                .color(palette::ELECTRIC_BLUE)
                                                .width(2.0),
                                        );
                                    }
                                    ScopeChannel::Thermal => {
                                        let temp_pts = PlotPoints::from(scope_cache.temp.as_slice());
                                        let curr_pts =
                                            PlotPoints::from(scope_cache.current.as_slice());
                                        plot_ui.line(
                                            Line::new("Temp (C)", temp_pts)
                                                .color(palette::SIGNAL_RED)
                                                .width(1.8),
                                        );
                                        plot_ui.line(
                                            Line::new("Iq (A)", curr_pts)
                                                .color(palette::SAGE_GREEN_DARK)
                                                .width(1.8),
                                        );
                                    }
                                });
                        });
                }
                PlotTab::SpecTable => {
                    render_bom_spec_table(ui, studio);
                }
            }
        });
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
                    if perf.thermal_runaway {
                        ui.label(
                            RichText::new("STEADY T: RUNAWAY!")
                                .font(font_mono_semibold(footer_font))
                                .color(palette::SIGNAL_RED_DARK),
                        );
                    } else {
                        ui.label(
                            RichText::new(format!("STEADY T: {:.0} C", perf.steady_state_temp_c))
                                .font(font_mono_regular(footer_font))
                                .color(palette::GRAPHITE_TEXT),
                        );
                    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decimate_minmax_series_preserves_extrema_and_bounds_count() {
        let mut hist = VecDeque::new();
        for i in 0..600 {
            let t = i as f64 * 0.01;
            // Inject a sharp spike at index 253 and trough at 411
            let val = if i == 253 {
                99.5
            } else if i == 411 {
                -42.25
            } else {
                (t * 2.0).sin()
            };
            hist.push_back(SimSample {
                time_s: t,
                target_deg: 0.0,
                output_deg: val,
                output_rpm: 0.0,
                torque_nm: 0.0,
                current_a: 0.0,
                temp_c: 25.0,
            });
        }
        let pts = decimate_minmax_series(&hist, 60, |s| s.output_deg);
        assert!(pts.len() <= 120);
        assert!(pts.iter().any(|p| (p[1] - 99.5).abs() < 1e-6), "Peak spike lost in decimation");
        assert!(pts.iter().any(|p| (p[1] - (-42.25)).abs() < 1e-6), "Trough lost in decimation");
        // Timestamps remain monotonically non-decreasing
        for w in pts.windows(2) {
            assert!(w[1][0] >= w[0][0]);
        }
        assert!(decimate_minmax_series(&VecDeque::new(), 60, |s| s.output_deg).is_empty());
    }
}
