//! Left faceplate panel: Config, Parts (component visibility & COTS), and Advanced engineering tabs.
//! Strictly separates geometry-mutating edits (`flags.mark_geometry()`) from electrical/thermal/offset
//! edits (`flags.mark_analysis_only()`) so non-geometric slider drags never trigger 3D CAD rebuilds.

use bevy_egui::egui;
use egui::{Color32, CornerRadius, RichText, Stroke, Ui, Vec2};

use crate::design::{
    BuildStyle, EngineeringMode, FRAMELESS_MOTOR_KITS, FabricationProcess, GearboxKind,
    GearboxSpec, IssueSeverity, MaterialPreset, MotorSourceMode, PartFabMethod, StatorKind,
    StatorTopology, ThreadPrep, effective_thread_prep, synthesize_from_requirements,
};
use crate::geometry::PartRole;

use super::super::state::{LeftTab, StudioState};
use super::super::theme::{
    font_mono_medium, font_mono_regular, font_mono_semibold, font_sans_medium, font_sans_regular,
    palette,
};
use super::super::widgets::{
    ButtonTone, collapsible_section_header, component_table_row, int_stepper, key_button,
    param_control, section_header, thin_track_slider,
};
use super::UiEditFlags;

pub(super) fn render_left_panel(
    viewport_ui: &mut Ui,
    studio: &mut StudioState,
    flags: &mut UiEditFlags,
) {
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
        .show(viewport_ui, |ui| {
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
                    LeftTab::Config => render_config_tab(ui, studio, flags),
                    LeftTab::Advanced => render_advanced_tab(ui, studio, flags),
                    LeftTab::Components => render_components_tab(ui, studio),
                });
        });
}

fn render_config_tab(ui: &mut Ui, studio: &mut StudioState, flags: &mut UiEditFlags) {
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

    if render_readiness_card(ui, studio) {
        flags.mark_geometry();
    }

    let synth_summary = format!(
        "{:.0}Nm / {:.0}RPM @ {:.0}V",
        studio.synth_req.cont_torque_nm,
        studio.synth_req.max_output_rpm,
        studio.synth_req.bus_voltage_v
    );
    if collapsible_section_header(
        ui,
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
            studio.status_banner = Some((format!("Synthesized {}", studio.design.name), false));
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
            if key_button(ui, kind.short_tag(), tone, Vec2::new(gb_btn_w, 24.0)).clicked()
                && gb_kind != kind
            {
                studio.design.set_gearbox_kind(kind);
                flags.mark_geometry();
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
                        flags.mark_geometry();
                    }
                }
            });
    });
    ui.add_space(3.0);

    let mut od_mm = studio.validation.dims.housing_od_mm;
    if param_control(ui, "Outer Diameter", &mut od_mm, 58.0..=145.0, 2.0, "mm", 1) {
        studio.design.scale_to_outer_diameter(od_mm);
        flags.mark_geometry();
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
                flags.mark_geometry();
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
        flags.mark_geometry();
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
            if key_button(ui, &format!("{r}:1"), tone, Vec2::new(38.0, 26.0)).clicked() {
                studio.design.set_gear_ratio_step(r);
                flags.mark_geometry();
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
                if key_button(ui, &format!("{v:.0}V"), tone, Vec2::new(38.0, 24.0)).clicked() {
                    studio.design.motor.bus_voltage_v = v;
                    flags.mark_analysis_only();
                }
            }
        });
    });
    if param_control(
        ui,
        "Supply Voltage",
        &mut studio.design.motor.bus_voltage_v,
        12.0..=60.0,
        1.0,
        "V",
        1,
    ) {
        flags.mark_analysis_only();
    }

    let mut speed_bias = ((studio.design.motor.kv_rpm_per_v - 55.0) / 145.0).clamp(0.0, 1.0);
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
        }
        flags.mark_analysis_only();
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
                        flags.mark_geometry();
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
                flags.mark_geometry();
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
                        flags.mark_geometry();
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
                    studio.design.manufacturing.motor_source = MotorSourceMode::CustomLaminationDxf;
                    flags.mark_geometry();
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
                        flags.mark_geometry();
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

fn render_advanced_tab(ui: &mut Ui, studio: &mut StudioState, flags: &mut UiEditFlags) {
    if render_readiness_card(ui, studio) {
        flags.mark_geometry();
    }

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
                        flags.mark_geometry();
                    }
                }
            });
    });
    ui.add_space(2.0);

    let mut sync_cycloidal_bcd: Option<f32> = None;
    let mut geom_ch = false;
    match &mut studio.design.gearbox {
        GearboxSpec::Planetary(g) => {
            let teeth_sum = format!(
                "{}/{}/{} · {}p",
                g.sun_teeth, g.planet_teeth, g.ring_teeth, g.num_planets
            );
            if collapsible_section_header(
                ui,
                "GEARBOX TEETH",
                &teeth_sum,
                &mut studio.advanced_open.teeth,
            ) {
                geom_ch |= int_stepper(ui, "Sun Teeth (Z_s)", &mut g.sun_teeth, 10..=32);
                geom_ch |= int_stepper(ui, "Planet Teeth (Z_p)", &mut g.planet_teeth, 16..=72);
                geom_ch |= ui
                    .checkbox(
                        &mut g.auto_sync_ring_teeth,
                        "Auto-sync Ring Z_r = Z_s + 2 Z_p",
                    )
                    .changed();
                if !g.auto_sync_ring_teeth {
                    geom_ch |= int_stepper(ui, "Ring Teeth (Z_r)", &mut g.ring_teeth, 48..=160);
                }
                geom_ch |= int_stepper(ui, "Planet Count (N_p)", &mut g.num_planets, 2..=6);
            }

            let prof_sum = format!(
                "{:.2}m · {:.0}mm · {:.0}°",
                g.module_mm, g.face_width_mm, g.helix_angle_deg
            );
            if collapsible_section_header(
                ui,
                "TOOTH PROFILE",
                &prof_sum,
                &mut studio.advanced_open.profile,
            ) {
                geom_ch |= param_control(ui, "Module", &mut g.module_mm, 0.4..=1.8, 0.05, "mm", 2);
                geom_ch |= param_control(
                    ui,
                    "Face Width",
                    &mut g.face_width_mm,
                    4.0..=28.0,
                    0.5,
                    "mm",
                    1,
                );
                geom_ch |= param_control(
                    ui,
                    "Helix Angle",
                    &mut g.helix_angle_deg,
                    0.0..=22.0,
                    1.0,
                    "deg",
                    1,
                );
                geom_ch |= param_control(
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
                "CYCLOIDAL STAGE",
                &cyc_sum,
                &mut studio.advanced_open.teeth,
            ) {
                geom_ch |= int_stepper(ui, "Cycloid Lobes (N)", &mut c.num_lobes, 6..=36);
                geom_ch |= ui
                    .checkbox(&mut c.auto_sync_pins, "Auto-sync Ring Pins = N + 1")
                    .changed();
                if !c.auto_sync_pins {
                    geom_ch |= int_stepper(ui, "Ring Pins", &mut c.pin_count, 7..=40);
                }
                geom_ch |= int_stepper(ui, "Balanced Discs", &mut c.disc_count, 1..=2);
                geom_ch |= int_stepper(ui, "Output Pins", &mut c.output_pin_count, 4..=10);
            }

            let cyc_prof_sum = format!(
                "Rp{:.0} · r{:.1} · e{:.2}",
                c.pin_circle_radius_mm, c.roller_radius_mm, c.eccentricity_mm
            );
            if collapsible_section_header(
                ui,
                "CYCLOID PROFILE",
                &cyc_prof_sum,
                &mut studio.advanced_open.profile,
            ) {
                geom_ch |= param_control(
                    ui,
                    "Pin Circle R_p",
                    &mut c.pin_circle_radius_mm,
                    22.0..=68.0,
                    0.5,
                    "mm",
                    1,
                );
                geom_ch |= param_control(
                    ui,
                    "Roller Radius",
                    &mut c.roller_radius_mm,
                    1.0..=3.8,
                    0.1,
                    "mm",
                    2,
                );
                geom_ch |= param_control(
                    ui,
                    "Eccentricity",
                    &mut c.eccentricity_mm,
                    0.4..=3.0,
                    0.05,
                    "mm",
                    2,
                );
                geom_ch |= param_control(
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
                    geom_ch = true;
                }
            }
        }
    }
    if let Some(bcd) = sync_cycloidal_bcd {
        studio.design.housing.output_bolt_circle_mm = bcd;
    }
    if geom_ch {
        flags.mark_geometry();
    }

    let motor_sum = format!(
        "{} · {:.0}/{:.0}A",
        studio.design.motor.stator_topology.kind().short_tag(),
        studio.design.motor.cont_current_a,
        studio.design.motor.peak_current_a,
    );
    if collapsible_section_header(
        ui,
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
                        if ui.selectable_label(sk_now == sk, sk.label()).clicked() && sk_now != sk {
                            studio.design.set_stator_kind(sk);
                            flags.mark_geometry();
                        }
                    }
                });
        });
        let m = &mut studio.design.motor;
        if int_stepper(ui, "Slots / Coils", &mut m.slot_count, 9..=54) {
            flags.mark_geometry();
        }
        match &mut m.stator_topology {
            StatorTopology::SlottedConcentrated { slot_fill_factor } => {
                // Slot fill only affects winding wire gauge / EMAG, not 3D geometry
                if param_control(ui, "Slot Fill", slot_fill_factor, 0.32..=0.68, 0.02, "", 2) {
                    flags.mark_analysis_only();
                }
            }
            StatorTopology::DistributedWound {
                coil_pitch_slots,
                end_turn_overhang_mm,
                ..
            } => {
                let max_p = (m.slot_count / 2).max(2);
                if int_stepper(ui, "Coil Pitch (slots)", coil_pitch_slots, 2..=max_p) {
                    flags.mark_geometry();
                }
                if param_control(
                    ui,
                    "End Overhang",
                    end_turn_overhang_mm,
                    2.0..=8.5,
                    0.2,
                    "mm",
                    1,
                ) {
                    flags.mark_geometry();
                }
            }
            StatorTopology::ToroidalWound {
                yoke_thickness_mm,
                radial_build_mm,
            } => {
                if param_control(
                    ui,
                    "Yoke Thickness",
                    yoke_thickness_mm,
                    2.5..=11.0,
                    0.2,
                    "mm",
                    1,
                ) {
                    flags.mark_geometry();
                }
                if param_control(ui, "Wire Build", radial_build_mm, 1.2..=4.0, 0.1, "mm", 1) {
                    flags.mark_geometry();
                }
            }
            StatorTopology::Slotless {
                winding_thickness_mm,
                end_turn_overhang_mm,
            } => {
                if param_control(
                    ui,
                    "Winding Thick",
                    winding_thickness_mm,
                    1.4..=4.8,
                    0.2,
                    "mm",
                    1,
                ) {
                    flags.mark_geometry();
                }
                if param_control(
                    ui,
                    "End Overhang",
                    end_turn_overhang_mm,
                    1.6..=7.5,
                    0.2,
                    "mm",
                    1,
                ) {
                    flags.mark_geometry();
                }
            }
        }
        // Purely electrical edits -> ZERO 3D mesh rebuild!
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
            flags.mark_analysis_only();
        }
        if param_control(
            ui,
            "Peak Current",
            &mut m.peak_current_a,
            10.0..=110.0,
            1.0,
            "A",
            1,
        ) {
            flags.mark_analysis_only();
        }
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
            flags.mark_analysis_only();
        }
        if ui
            .checkbox(
                &mut m.auto_sync_emag,
                "Couple Winding -> Kv / R_ph / L_ph / Thermal",
            )
            .changed()
        {
            flags.mark_analysis_only();
        }
        let turns_ch = int_stepper(ui, "Turns / Tooth", &mut m.turns_per_coil, 3..=72);
        let par_ch = int_stepper(
            ui,
            "Parallel Paths (1Y..3Y)",
            &mut m.winding_parallel_paths,
            1..=3,
        );
        if turns_ch || par_ch {
            m.auto_sync_emag = true;
            flags.mark_analysis_only();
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
        "MANUFACTURING & DFM",
        &mfg_sum,
        &mut studio.advanced_open.mfg,
    ) {
        if ui
            .checkbox(
                &mut studio.design.manufacturing.split_ring_housing,
                "Split Ring Gear Insert (Wire-EDM / CNC)",
            )
            .changed()
        {
            flags.mark_geometry();
        }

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
                        if ui.selectable_label(prep_now == tp, tp.label()).clicked() {
                            studio.design.manufacturing.thread_prep = tp;
                            flags.mark_geometry();
                        }
                    }
                });
        });

        // Print offsets & load moment arm only affect exports & bearing validation -> ZERO mesh rebuild!
        if param_control(
            ui,
            "STL Contour Comp",
            &mut studio.design.manufacturing.xy_contour_comp_mm,
            -0.25..=0.25,
            0.01,
            "mm",
            2,
        ) {
            flags.mark_analysis_only();
        }
        if param_control(
            ui,
            "STL Hole Exp",
            &mut studio.design.manufacturing.hole_expansion_comp_mm,
            0.0..=0.40,
            0.02,
            "mm",
            2,
        ) {
            flags.mark_analysis_only();
        }
        if param_control(
            ui,
            "Encoder Mag OD",
            &mut studio.design.manufacturing.encoder_magnet_dia_mm,
            4.0..=10.0,
            0.5,
            "mm",
            1,
        ) {
            flags.mark_geometry();
        }
        if ui
            .checkbox(
                &mut studio.design.manufacturing.use_standard_block_magnets,
                "Standard Commodity N52SH Block Magnets",
            )
            .changed()
        {
            flags.mark_geometry();
        }
        if param_control(
            ui,
            "Rotor Back-Iron",
            &mut studio.design.manufacturing.rotor_back_iron_thickness_mm,
            1.0..=3.8,
            0.1,
            "mm",
            1,
        ) {
            flags.mark_geometry();
        }
        if param_control(
            ui,
            "Load Moment Arm",
            &mut studio.design.manufacturing.load_moment_arm_mm,
            30.0..=450.0,
            10.0,
            "mm",
            0,
        ) {
            flags.mark_analysis_only();
        }

        ui.add_space(3.0);
        ui.label(
            RichText::new("PER-PART PROCESS ROUTES")
                .font(font_mono_semibold(10.0))
                .color(palette::GRAPHITE_TEXT),
        );
        let mut route_changed = false;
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
                                route_changed = true;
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
        if route_changed {
            flags.mark_analysis_only();
        }
    }

    let mat_sum = format!(
        "{}/{}/{}",
        studio.design.gear_material.summary_tag(),
        studio.design.housing_material.summary_tag(),
        studio.design.carrier_material.summary_tag(),
    );
    if collapsible_section_header(
        ui,
        "MATERIALS",
        &mat_sum,
        &mut studio.advanced_open.materials,
    ) {
        let mut mat_changed = false;
        material_dropdown_row(
            ui,
            "Gears",
            &mut studio.design.gear_material,
            &mut mat_changed,
        );
        material_dropdown_row(
            ui,
            "Housing",
            &mut studio.design.housing_material,
            &mut mat_changed,
        );
        material_dropdown_row(
            ui,
            "Carrier",
            &mut studio.design.carrier_material,
            &mut mat_changed,
        );
        if mat_changed {
            flags.analysis_changed = true;
            flags.material_changed = true;
        }
    }
}

fn render_components_tab(ui: &mut Ui, studio: &mut StudioState) {
    section_header(ui, "VIEW PRESETS");
    let btn_w = ((ui.available_width() - 8.0) / 3.0).floor().max(64.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        if key_button(ui, "ALL ON", ButtonTone::Neutral, Vec2::new(btn_w, 26.0)).clicked() {
            studio.hidden_parts.clear();
        }
        if key_button(ui, "INTERNALS", ButtonTone::Neutral, Vec2::new(btn_w, 26.0))
            .on_hover_text("Hide outer housing, ring insert, rotor bell, and rear endbell")
            .clicked()
        {
            studio.hidden_parts.clear();
            studio.set_part_visible(PartRole::RingHousing, false);
            studio.set_part_visible(PartRole::RingGearInsert, false);
            studio.set_part_visible(PartRole::RotorBell, false);
            studio.set_part_visible(PartRole::RearEndbell, false);
        }
        if key_button(ui, "DRIVE PCB", ButtonTone::Neutral, Vec2::new(btn_w, 26.0))
            .on_hover_text("Isolate stator, windings, and FOC driver board")
            .clicked()
        {
            for r in PartRole::ALL {
                let keep = matches!(
                    r,
                    PartRole::DriverBoard | PartRole::StatorCore | PartRole::CopperWindings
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
            let (h_rect, _) = ui.allocate_exact_size(Vec2::new(hdr_w, 20.0), egui::Sense::hover());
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
                    r != PartRole::RingGearInsert || studio.design.manufacturing.split_ring_housing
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
            (r != PartRole::RingGearInsert || studio.design.manufacturing.split_ring_housing)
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
                        cots_b.planet_or_cam_bearing.sku, cots_b.planet_or_cam_bearing_count
                    ),
                ),
                (
                    "Screws (H/R/O)",
                    format!(
                        "{}/{}/{} DIN 912",
                        cots_b.housing_bolt.label, cots_b.ring_bolt.label, cots_b.output_bolt.label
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
                        cots_b.housing_bore_circlip.sku, cots_b.rotor_shaft_circlip.sku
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
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(v)
                                .font(font_mono_medium(10.5))
                                .color(palette::CARBON_TEXT),
                        );
                    });
                });
            }
        });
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
                    let resp = ui
                        .selectable_label(*current == mat, option_text)
                        .on_hover_text(format!(
                            "Density: {:.2} g/cm³  ·  Max Tooth Stress: {:.0} MPa",
                            mat.density_g_cm3(),
                            mat.allowable_bending_mpa()
                        ));
                    if resp.clicked() && *current != mat {
                        *current = mat;
                        *changed = true;
                    }
                }
            });
    });
    ui.add_space(2.0);
}
