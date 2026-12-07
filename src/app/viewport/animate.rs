//! Simulation stepping, kinematic animation, orbit camera, reference grid, and power management.

#[cfg(not(target_arch = "wasm32"))]
use std::time::Duration;

use bevy::input::mouse::{AccumulatedMouseMotion, MouseScrollUnit, MouseWheel};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
#[cfg(not(target_arch = "wasm32"))]
use bevy::winit::{UpdateMode, WinitSettings};

use crate::geometry::PartRole;
use crate::sim::motor_angle_for_output_angle;

use super::super::material::ActuatorSectionMaterial;
use super::super::state::{CameraRig, PartInstance, StudioState, UiViewportRect, WorldCamera};
#[cfg(not(target_arch = "wasm32"))]
use super::super::state::{MIN_LANDSCAPE_ASPECT, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH};

pub fn step_simulation_and_animate(
    time: Res<Time>,
    mut studio: ResMut<StudioState>,
    mut last_mesh_rev: Local<u64>,
    mut prev_playing: Local<bool>,
    mut materials: ResMut<Assets<ActuatorSectionMaterial>>,
    mut parts: Query<(
        &PartInstance,
        &MeshMaterial3d<ActuatorSectionMaterial>,
        &mut Transform,
        &mut Visibility,
    )>,
) {
    let mesh_just_rebuilt = *last_mesh_rev != studio.mesh_rev;
    if mesh_just_rebuilt {
        *last_mesh_rev = studio.mesh_rev;
    }

    let dt = time.delta_secs().min(0.05);
    let playing_changed = *prev_playing != studio.testbench.playing;
    *prev_playing = studio.testbench.playing;
    let mut update_winding_colors = mesh_just_rebuilt || playing_changed;

    let pose = if let Some(mut tr) = studio.reset_transition.take() {
        update_winding_colors = true;
        tr.elapsed_s += dt;
        let ease = tr.ease();
        let remain = 1.0 - ease;

        studio.testbench.output_angle_rad = tr.start_output_angle_rad * remain;
        studio.testbench.output_vel_rad_s = tr.start_output_vel_rad_s * remain;
        studio.testbench.current_a = tr.start_current_a * remain;
        studio.testbench.output_torque_nm = tr.start_torque_nm * remain;
        studio.testbench.winding_temp_c = studio.testbench.ambient_temp_c
            + (tr.start_temp_c - studio.testbench.ambient_temp_c) * remain;
        studio.visual_magnet_angle =
            tr.start_vis_mag + (tr.target_vis_mag - tr.start_vis_mag) * ease;
        studio.visual_elec_phase = tr.start_vis_elec * remain;

        let pose = tr.sample_pose(&studio.design);
        if tr.elapsed_s >= tr.duration_s {
            studio.testbench.reset();
            studio.visual_magnet_angle = 0.0;
            studio.visual_elec_phase = 0.0;
        } else {
            studio.reset_transition = Some(tr);
        }
        pose
    } else {
        {
            let s = &mut *studio;
            s.testbench
                .step_with_summary(&s.design, &s.validation, &s.performance, dt);
        }
        let motor_omega =
            motor_angle_for_output_angle(&studio.design, studio.testbench.output_vel_rad_s);
        if studio.testbench.playing {
            update_winding_colors = true;
            let total_poles = (studio.design.motor.pole_pairs.clamp(6, 24) * 2) as f32;
            let max_vis_rotor_omega = (10.0 * std::f32::consts::TAU / total_poles).max(0.6);
            let vis_rotor_omega = motor_omega.signum() * motor_omega.abs().min(max_vis_rotor_omega);
            studio.visual_magnet_angle = (studio.visual_magnet_angle + vis_rotor_omega * dt)
                .rem_euclid(std::f32::consts::TAU);

            let raw_elec_omega = motor_omega * studio.design.motor.pole_pairs as f32;
            let vis_elec_omega = raw_elec_omega.signum() * raw_elec_omega.abs().min(8.0);
            studio.visual_elec_phase =
                (studio.visual_elec_phase + vis_elec_omega * dt).rem_euclid(std::f32::consts::TAU);
        }
        studio.testbench.current_kinematic_pose(&studio.design)
    };

    let explode = studio.explode_factor;
    let drive_amp = (studio.testbench.current_a.abs()
        / studio.design.motor.cont_current_a.max(1.0))
    .clamp(0.0, 1.0);
    let elec_angle = studio.visual_elec_phase;
    // Always lock RotorBell, Balance Collar, mounted coupler hardware, and MagnetPoles 1:1 with SunGear
    // at physical motor speed across Normal, X-Ray, and Cutaway modes.
    let magnet_rotor_angle = pose.rotor_angle_rad;

    for (inst, mat_id, mut tf, mut vis) in &mut parts {
        let visible = studio.is_part_visible(inst.role)
            && inst
                .attach_role
                .is_none_or(|host| studio.is_part_visible(host));
        let motion_role = inst.attach_role.unwrap_or(inst.role);
        let explode_y_m = motion_role.explode_z_mm() * explode * 0.001;

        let mut target_pos = Vec3::new(0.0, explode_y_m, 0.0);
        let mut target_rot = Quat::IDENTITY;

        match motion_role {
            PartRole::SunGear => {
                target_rot = Quat::from_rotation_y(pose.input_angle_rad);
            }
            PartRole::RotorBell => {
                // Spin the RotorBell (plus Balance Collar and mounted coupler bolts/pins/rear circlip)
                // cleanly in lockstep with MagnetPoles across full, X-ray, and cutaway views.
                target_rot = Quat::from_rotation_y(magnet_rotor_angle);
            }
            PartRole::MagnetPoles => {
                target_rot = Quat::from_rotation_y(magnet_rotor_angle);
            }
            PartRole::CopperWindings => {
                if update_winding_colors
                    && let Some(ph) = inst.winding_phase
                    && let Some(mut mat) = materials.get_mut(&mat_id.0)
                {
                    let phase_sin = (elec_angle - (ph as f32) * std::f32::consts::TAU / 3.0).sin();
                    let pulse = (0.5 + 0.5 * phase_sin) * drive_amp;
                    mat.base.base_color = Color::srgb(
                        0.76 + 0.24 * pulse,
                        0.33 + 0.21 * pulse,
                        0.15 + 0.04 * pulse,
                    );
                    mat.base.emissive = LinearRgba::rgb(0.38 * pulse, 0.14 * pulse, 0.02 * pulse);
                }
            }
            PartRole::PlanetGear => {
                let idx = inst.planet_index.unwrap_or(0) as usize;
                if let Some(p) = pose.orbiting_elements.get(idx) {
                    target_pos = Vec3::new(p.x_mm * 0.001, explode_y_m, -p.y_mm * 0.001);
                    target_rot = Quat::from_rotation_y(p.world_spin_rad);
                }
            }
            PartRole::PlanetCarrier => {
                target_rot = Quat::from_rotation_y(pose.output_angle_rad);
            }
            PartRole::Bearings
            | PartRole::RingHousing
            | PartRole::RingGearInsert
            | PartRole::Fasteners
            | PartRole::StatorCore
            | PartRole::DriverBoard
            | PartRole::RearEndbell => {}
        }

        if tf.as_ref().translation.distance_squared(target_pos) > 1e-10 {
            tf.translation = target_pos;
        }
        if tf.as_ref().rotation.angle_between(target_rot) > 1e-5 {
            tf.rotation = target_rot;
        }

        let target_vis = if visible {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        if *vis.as_ref() != target_vis {
            *vis = target_vis;
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn orbit_camera_system(
    time: Res<Time>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    motion: Res<AccumulatedMouseMotion>,
    mut wheel_events: MessageReader<MouseWheel>,
    ui_rect: Res<UiViewportRect>,
    studio: Res<StudioState>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut cam_q: Query<(&mut CameraRig, &mut Transform), With<WorldCamera>>,
) {
    let Ok((mut rig, mut tf)) = cam_q.single_mut() else {
        return;
    };

    let bounds = studio.assembly_bounds();
    let assembly_center = Vec3::new(0.0, bounds.center_y_m, 0.0);

    let cursor_in_viewport = window.cursor_position().is_some_and(|p| {
        ui_rect
            .logical_rect
            .contains(bevy_egui::egui::pos2(p.x, p.y))
    });
    let can_control = cursor_in_viewport && !ui_rect.egui_capturing_pointer;

    if keys.just_pressed(KeyCode::KeyF) && !ui_rect.egui_capturing_pointer {
        rig.fit_view(bounds);
    }

    if can_control {
        let shift = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
        if mouse_buttons.pressed(MouseButton::Middle)
            || (mouse_buttons.pressed(MouseButton::Left) && shift)
            || mouse_buttons.pressed(MouseButton::Right)
        {
            let right = tf.right();
            let up = tf.up();
            let scale = rig.goal_distance * 0.0016;
            rig.goal_target -= right * motion.delta.x * scale;
            rig.goal_target += up * motion.delta.y * scale;
        } else if mouse_buttons.pressed(MouseButton::Left) {
            rig.goal_yaw -= motion.delta.x * 0.008;
            rig.goal_pitch = (rig.goal_pitch + motion.delta.y * 0.008).clamp(-1.46, 1.46);
        }

        let mut zoom_delta = 0.0_f32;
        for ev in wheel_events.read() {
            zoom_delta += match ev.unit {
                MouseScrollUnit::Line => ev.y * 0.05,
                MouseScrollUnit::Pixel => ev.y * 0.0012,
            };
        }
        if zoom_delta.abs() > 1e-5 {
            let clamped = zoom_delta.clamp(-0.14, 0.14);
            rig.goal_distance *= (1.0 - clamped).clamp(0.86, 1.14);
        }
    } else {
        wheel_events.clear();
    }

    let pan_offset = rig.goal_target - assembly_center;
    let max_pan = bounds.bounding_radius_m * 0.70;
    if pan_offset.length() > max_pan {
        rig.goal_target = assembly_center + pan_offset.normalize() * max_pan;
    }

    let min_dist = bounds.bounding_radius_m * 1.38 + (rig.goal_target - assembly_center).length();
    let max_dist = (bounds.bounding_radius_m * 9.0).max(0.8);
    rig.goal_distance = rig.goal_distance.clamp(min_dist, max_dist);

    let dt = time.delta_secs().min(0.05);
    let alpha = 1.0 - (-16.0 * dt).exp();
    rig.yaw += (rig.goal_yaw - rig.yaw) * alpha;
    rig.pitch += (rig.goal_pitch - rig.pitch) * alpha;
    rig.distance = (rig.distance + (rig.goal_distance - rig.distance) * alpha).max(min_dist);
    rig.target = rig.target.lerp(rig.goal_target, alpha);

    // Guard Transform write so idle frames never trigger spurious Bevy change detection
    let next_tf = rig.compute_transform();
    if tf
        .as_ref()
        .translation
        .distance_squared(next_tf.translation)
        > 1e-10
        || !tf.as_ref().rotation.abs_diff_eq(next_tf.rotation, 1e-6)
    {
        *tf = next_tf;
    }
}

pub fn draw_reference_grid(mut gizmos: Gizmos, studio: Res<StudioState>) {
    if !studio.show_grid {
        return;
    }

    let bounds = studio.assembly_bounds();
    let y_floor = bounds.min_y_m - 0.012;
    let half = bounds.grid_half_extent_m;
    let step = (half / 5.0).max(0.015);
    let grid_color = Color::srgb(0.81, 0.80, 0.76);

    let mut offset = -half;
    while offset <= half + 1e-5 {
        gizmos.line(
            Vec3::new(offset, y_floor, -half),
            Vec3::new(offset, y_floor, half),
            grid_color,
        );
        gizmos.line(
            Vec3::new(-half, y_floor, offset),
            Vec3::new(half, y_floor, offset),
            grid_color,
        );
        offset += step;
    }

    let segs = 36;
    for i in (0..segs).step_by(2) {
        let a0 = std::f32::consts::TAU * (i as f32) / (segs as f32);
        let a1 = std::f32::consts::TAU * ((i + 1) as f32) / (segs as f32);
        let r = bounds.housing_radius_m;
        gizmos.line(
            Vec3::new(r * a0.cos(), y_floor + 0.0005, r * a0.sin()),
            Vec3::new(r * a1.cos(), y_floor + 0.0005, r * a1.sin()),
            Color::srgb(0.42, 0.42, 0.40),
        );
    }

    let corner = half * 0.88;
    let origin = Vec3::new(-corner, y_floor + 0.001, corner);
    gizmos.line(
        origin,
        origin + Vec3::X * 0.022,
        Color::srgb(1.0, 0.36, 0.16),
    );
    gizmos.line(
        origin,
        origin + Vec3::Y * 0.022,
        Color::srgb(0.20, 0.47, 0.83),
    );
    gizmos.line(
        origin,
        origin - Vec3::Z * 0.022,
        Color::srgb(0.32, 0.56, 0.38),
    );
}

#[cfg(not(target_arch = "wasm32"))]
pub fn enforce_landscape_window_constraints(mut window: Single<&mut Window, With<PrimaryWindow>>) {
    let required_min_w = MIN_WINDOW_WIDTH.max(window.height() * MIN_LANDSCAPE_ASPECT);
    if (window.resize_constraints.min_width - required_min_w).abs() > 0.5
        || (window.resize_constraints.min_height - MIN_WINDOW_HEIGHT).abs() > 0.5
    {
        window.resize_constraints.min_width = required_min_w;
        window.resize_constraints.min_height = MIN_WINDOW_HEIGHT;
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub fn manage_power_mode(
    studio: Res<StudioState>,
    cam_q: Query<&CameraRig, With<WorldCamera>>,
    mut winit_settings: ResMut<WinitSettings>,
    mut last_active: Local<Option<bool>>,
) {
    let cam_settling = cam_q.single().is_ok_and(|rig| rig.is_settling());
    let needs_active_frames = studio.testbench.playing
        || studio.reset_transition.is_some()
        || cam_settling
        || studio.mesh_dirty
        || studio.pending_mesh_refinement
        || studio.material_dirty
        || studio.loading_frames > 0
        || studio.export_in_flight;

    if *last_active == Some(needs_active_frames) {
        return;
    }
    *last_active = Some(needs_active_frames);

    if needs_active_frames {
        winit_settings.focused_mode = UpdateMode::Continuous;
        winit_settings.unfocused_mode = UpdateMode::reactive_low_power(Duration::from_secs(1));
    } else {
        *winit_settings = WinitSettings::desktop_app();
    }
}
