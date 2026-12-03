use std::time::Duration;

use bevy::camera::CameraOutputMode;
use bevy::camera::visibility::RenderLayers;
use bevy::input::mouse::{AccumulatedMouseMotion, MouseScrollUnit, MouseWheel};
use bevy::light::{CascadeShadowConfigBuilder, DirectionalLightShadowMap};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy::winit::{UpdateMode, WinitSettings};
use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext};
use wgpu_types::BlendState;

use crate::geometry::{PartRole, build_assembly, build_single_magnet_pole};

use super::material::{
    ActuatorMaterial, build_studio_env_map, make_actuator_material, surface_kind_for_part,
};
use super::state::{
    CameraRig, MIN_LANDSCAPE_ASPECT, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH, PartInstance,
    StudioState, UiViewportRect, WorldCamera, compute_assembly_bounds_m,
};

pub fn setup_scene(
    mut commands: Commands,
    mut egui_global_settings: ResMut<EguiGlobalSettings>,
    mut images: ResMut<Assets<Image>>,
) {
    egui_global_settings.auto_create_primary_context = false;

    // Single-cascade 512px shadow map focused around the ~10 cm actuator cuts shadow passes 4x
    commands.insert_resource(DirectionalLightShadowMap { size: 512 });

    // Balanced studio ambient on Chalk (#F4F3EE) paired with CPU-prefiltered studio softbox IBL
    commands.insert_resource(GlobalAmbientLight {
        color: Color::srgb(0.97, 0.96, 0.94),
        brightness: 440.0,
        affects_lightmapped_meshes: true,
    });

    let shadow_cascades = CascadeShadowConfigBuilder {
        num_cascades: 1,
        minimum_distance: 0.01,
        maximum_distance: 1.0,
        overlap_proportion: 0.0,
        ..default()
    }
    .build();

    commands.spawn((
        DirectionalLight {
            illuminance: 7_400.0,
            color: Color::srgb(1.0, 0.98, 0.95),
            shadow_maps_enabled: true,
            ..default()
        },
        shadow_cascades,
        Transform::from_xyz(0.38, 0.62, 0.42).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 3_800.0,
            color: Color::srgb(0.92, 0.95, 1.0),
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(-0.48, 0.30, 0.25).looking_at(Vec3::ZERO, Vec3::Y),
    ));

    let studio_env = build_studio_env_map(&mut images);
    let rig = CameraRig::iso();
    let cam_tf = rig.compute_transform();
    commands.spawn((
        WorldCamera,
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            near: 0.004,
            far: 15.0,
            ..default()
        }),
        Msaa::Off,
        studio_env,
        rig,
        cam_tf,
    ));

    commands.spawn((
        PrimaryEguiContext,
        Camera2d,
        RenderLayers::none(),
        Msaa::Off,
        Camera {
            order: 1,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
}

pub fn rebuild_assembly_meshes(
    mut commands: Commands,
    mut studio: ResMut<StudioState>,
    existing: Query<Entity, With<PartInstance>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ActuatorMaterial>>,
) {
    if studio.loading_frames > 1 {
        studio.loading_frames -= 1;
        return;
    }

    if !studio.mesh_dirty {
        if studio.loading_frames > 0 {
            studio.loading_frames -= 1;
            if studio.loading_frames == 0 {
                studio.loading_message = None;
            }
        }
        return;
    }
    studio.mesh_dirty = false;
    studio.mesh_rev = studio.mesh_rev.wrapping_add(1);

    for entity in &existing {
        commands.entity(entity).despawn();
    }

    let tex_on = studio.realistic_textures;
    let asm = build_assembly(&studio.design, studio.cutaway);

    for part in asm.parts {
        let (rgba, metallic, roughness) = part.pbr;
        let is_xray_target =
            studio.xray_housing && matches!(part.role, PartRole::RingHousing | PartRole::RotorBell);
        let main_kind = surface_kind_for_part(part.role, false, &studio.design);
        let sub_kind = surface_kind_for_part(part.role, true, &studio.design);

        if part.role == PartRole::PlanetGear {
            let mesh_handle = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat_handle = materials.add(make_actuator_material(
                rgba,
                metallic,
                roughness,
                false,
                main_kind,
                tex_on,
            ));
            for k in 0..studio.design.gearbox.num_planets.max(1) {
                commands.spawn((
                    PartInstance {
                        role: part.role,
                        attach_role: None,
                        planet_index: Some(k),
                        winding_phase: None,
                        magnet_pole: None,
                    },
                    Mesh3d(mesh_handle.clone()),
                    MeshMaterial3d(mat_handle.clone()),
                    Transform::default(),
                ));
            }
        } else if part.role == PartRole::CopperWindings {
            // 3 independent phase materials (U, V, W) so live 3-phase field animation works cleanly
            let m0 = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat0 = materials.add(make_actuator_material(
                rgba,
                metallic,
                roughness,
                false,
                main_kind,
                tex_on,
            ));
            commands.spawn((
                PartInstance {
                    role: PartRole::CopperWindings,
                    attach_role: None,
                    planet_index: None,
                    winding_phase: Some(0),
                    magnet_pole: None,
                },
                Mesh3d(m0),
                MeshMaterial3d(mat0),
                Transform::default(),
            ));
            for (idx, sub) in part.submeshes.into_iter().enumerate() {
                let mh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                let (s_rgba, s_met, s_rough) = sub.pbr;
                let math = materials.add(make_actuator_material(
                    s_rgba,
                    s_met,
                    s_rough,
                    false,
                    sub_kind,
                    tex_on,
                ));
                commands.spawn((
                    PartInstance {
                        role: PartRole::CopperWindings,
                        attach_role: None,
                        planet_index: None,
                        winding_phase: Some((idx + 1) as u8),
                        magnet_pole: None,
                    },
                    Mesh3d(mh),
                    MeshMaterial3d(math),
                    Transform::default(),
                ));
            }
        } else if part.role == PartRole::MagnetPoles {
            let north_mat = materials.add(make_actuator_material(
                rgba,
                metallic,
                roughness,
                false,
                main_kind,
                tex_on,
            ));
            let south_mat = if let Some(sub) = part.submeshes.first() {
                let (s_rgba, s_met, s_rough) = sub.pbr;
                materials.add(make_actuator_material(
                    s_rgba,
                    s_met,
                    s_rough,
                    false,
                    sub_kind,
                    tex_on,
                ))
            } else {
                north_mat.clone()
            };

            if studio.cutaway {
                // Individual N/S pole entities so poles spin smoothly through the cutaway bell arc
                let (pole_mesh, pole_arc_deg) = build_single_magnet_pole(&studio.design);
                let pole_handle = meshes.add(pole_mesh.to_bevy_mesh(34.0));
                let total_poles = studio.design.motor.pole_pairs.clamp(6, 24) * 2;
                for k in 0..total_poles {
                    let mat = if k % 2 == 0 {
                        north_mat.clone()
                    } else {
                        south_mat.clone()
                    };
                    commands.spawn((
                        PartInstance {
                            role: PartRole::MagnetPoles,
                            attach_role: None,
                            planet_index: None,
                            winding_phase: None,
                            magnet_pole: Some((k, total_poles, pole_arc_deg)),
                        },
                        Mesh3d(pole_handle.clone()),
                        MeshMaterial3d(mat),
                        Transform::default(),
                    ));
                }
            } else {
                // Full rotor view needs only 2 draw calls total (all North + all South poles)
                let north_mesh = meshes.add(part.mesh.to_bevy_mesh(34.0));
                commands.spawn((
                    PartInstance {
                        role: PartRole::MagnetPoles,
                        attach_role: None,
                        planet_index: None,
                        winding_phase: None,
                        magnet_pole: None,
                    },
                    Mesh3d(north_mesh),
                    MeshMaterial3d(north_mat),
                    Transform::default(),
                ));
                if let Some(sub) = part.submeshes.into_iter().next() {
                    let south_mesh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                    commands.spawn((
                        PartInstance {
                            role: PartRole::MagnetPoles,
                            attach_role: None,
                            planet_index: None,
                            winding_phase: None,
                            magnet_pole: None,
                        },
                        Mesh3d(south_mesh),
                        MeshMaterial3d(south_mat),
                        Transform::default(),
                    ));
                }
            }
        } else {
            let mesh_handle = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat_handle = materials.add(make_actuator_material(
                rgba,
                metallic,
                roughness,
                is_xray_target,
                main_kind,
                tex_on,
            ));
            let main_attach = (part.role == PartRole::Fasteners).then_some(PartRole::PlanetCarrier);
            commands.spawn((
                PartInstance {
                    role: part.role,
                    attach_role: main_attach,
                    planet_index: None,
                    winding_phase: None,
                    magnet_pole: None,
                },
                Mesh3d(mesh_handle),
                MeshMaterial3d(mat_handle),
                Transform::default(),
            ));

            for sub in part.submeshes {
                let sec_handle = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                let (s_rgba, s_met, s_rough) = sub.pbr;
                let sec_mat = materials.add(make_actuator_material(
                    s_rgba,
                    s_met,
                    s_rough,
                    false,
                    sub_kind,
                    tex_on,
                ));
                let sub_attach = (part.role == PartRole::Fasteners).then_some(PartRole::RearEndbell);
                commands.spawn((
                    PartInstance {
                        role: part.role,
                        attach_role: sub_attach,
                        planet_index: None,
                        winding_phase: None,
                        magnet_pole: None,
                    },
                    Mesh3d(sec_handle),
                    MeshMaterial3d(sec_mat),
                    Transform::default(),
                ));
            }
        }
    }

    if studio.loading_frames > 0 {
        studio.loading_frames -= 1;
        if studio.loading_frames == 0 {
            studio.loading_message = None;
        }
    }
}

pub fn step_simulation_and_animate(
    time: Res<Time>,
    mut studio: ResMut<StudioState>,
    mut prev_tex_on: Local<Option<bool>>,
    mut last_mesh_rev: Local<u64>,
    mut materials: ResMut<Assets<ActuatorMaterial>>,
    mut env_q: Query<&mut EnvironmentMapLight, With<WorldCamera>>,
    mut parts: Query<(
        &PartInstance,
        &MeshMaterial3d<ActuatorMaterial>,
        &mut Transform,
        &mut Visibility,
    )>,
) {
    let tex_changed = prev_tex_on.is_none_or(|p| p != studio.realistic_textures);
    if tex_changed {
        let target_intensity = if studio.realistic_textures { 1.0 } else { 0.0 };
        for (_, mat) in materials.iter_mut() {
            mat.extension.params.intensity = target_intensity;
        }
        if let Ok(mut env_light) = env_q.single_mut() {
            env_light.intensity = if studio.realistic_textures {
                850.0
            } else {
                260.0
            };
        }
        *prev_tex_on = Some(studio.realistic_textures);
    }
    let mesh_just_rebuilt = *last_mesh_rev != studio.mesh_rev;
    if mesh_just_rebuilt {
        *last_mesh_rev = studio.mesh_rev;
    }

    let dt = time.delta_secs().min(0.05);
    let mut update_winding_colors = mesh_just_rebuilt || tex_changed;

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
        studio.visual_magnet_angle = tr.start_vis_mag + (tr.target_vis_mag - tr.start_vis_mag) * ease;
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
        let motor_omega = studio.testbench.output_vel_rad_s * studio.design.gearbox.gear_ratio();
        if studio.testbench.playing {
            update_winding_colors = true;
            let total_poles = (studio.design.motor.pole_pairs.clamp(6, 24) * 2) as f32;
            // Max ~10 poles/sec visually (~0.17 pole pitch per 60Hz frame) -> smooth directional motion
            let max_vis_rotor_omega = (10.0 * std::f32::consts::TAU / total_poles).max(0.6);
            let vis_rotor_omega = motor_omega.signum() * motor_omega.abs().min(max_vis_rotor_omega);
            studio.visual_magnet_angle = (studio.visual_magnet_angle + vis_rotor_omega * dt)
                .rem_euclid(std::f32::consts::TAU);

            // ~1.3 Hz max smooth 3-phase traveling wave around stator coils
            let raw_elec_omega = motor_omega * studio.design.motor.pole_pairs as f32;
            let vis_elec_omega = raw_elec_omega.signum() * raw_elec_omega.abs().min(8.0);
            studio.visual_elec_phase =
                (studio.visual_elec_phase + vis_elec_omega * dt).rem_euclid(std::f32::consts::TAU);
        }
        studio.testbench.current_kinematic_pose(&studio.design)
    };

    let explode = studio.explode_factor;
    let cutaway_rad = studio.design.housing.cutaway_arc_deg.clamp(90.0, 330.0).to_radians();

    let drive_amp = (studio.testbench.current_a.abs()
        / studio.design.motor.cont_current_a.max(1.0))
    .clamp(0.45, 1.0);
    let elec_angle = studio.visual_elec_phase;
    let magnet_rotor_angle = if studio.cutaway {
        studio.visual_magnet_angle
    } else {
        pose.rotor_angle_rad
    };

    for (inst, mat_id, mut tf, mut vis) in &mut parts {
        let mut visible = studio.is_part_visible(inst.role)
            && inst.attach_role.is_none_or(|host| studio.is_part_visible(host));
        let motion_role = inst.attach_role.unwrap_or(inst.role);
        let explode_y_m = motion_role.explode_z_mm() * explode * 0.001;

        let mut target_pos = Vec3::new(0.0, explode_y_m, 0.0);
        let mut target_rot = Quat::IDENTITY;

        match motion_role {
            PartRole::SunGear => {
                target_rot = Quat::from_rotation_y(pose.sun_angle_rad);
            }
            PartRole::RotorBell => {
                if !studio.cutaway {
                    target_rot = Quat::from_rotation_y(pose.rotor_angle_rad);
                }
            }
            PartRole::MagnetPoles => {
                if let Some((k, total, pole_arc_deg)) = inst.magnet_pole {
                    let base_ang = std::f32::consts::TAU * (k as f32) / (total.max(1) as f32);
                    let ang = (base_ang + magnet_rotor_angle).rem_euclid(std::f32::consts::TAU);
                    target_rot = Quat::from_rotation_y(ang);
                    if studio.cutaway {
                        let pole_arc_rad = pole_arc_deg.to_radians();
                        visible &= ang >= 0.02 && (ang + pole_arc_rad) <= (cutaway_rad - 0.02);
                    }
                } else {
                    target_rot = Quat::from_rotation_y(pose.rotor_angle_rad);
                }
            }
            PartRole::CopperWindings => {
                if update_winding_colors
                    && let Some(ph) = inst.winding_phase
                    && let Some(mut mat) = materials.get_mut(&mat_id.0)
                {
                    // Smooth natural copper -> warm energized amber pulse (0..1)
                    let phase_sin =
                        (elec_angle - (ph as f32) * std::f32::consts::TAU / 3.0).sin();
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
                if let Some(p) = pose.planets.get(idx) {
                    target_pos = Vec3::new(p.x_mm * 0.001, explode_y_m, -p.y_mm * 0.001);
                    target_rot = Quat::from_rotation_y(p.world_spin_rad);
                }
            }
            PartRole::PlanetCarrier => {
                target_rot = Quat::from_rotation_y(pose.carrier_angle_rad);
            }
            PartRole::RingHousing
            | PartRole::Bearings
            | PartRole::Fasteners
            | PartRole::StatorCore
            | PartRole::DriverBoard
            | PartRole::RearEndbell => {}
        }

        if tf.as_ref().translation.distance_squared(target_pos) > 1e-10 {
            tf.translation = target_pos;
        }
        if !tf.as_ref().rotation.abs_diff_eq(target_rot, 1e-5) {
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

    let bounds = compute_assembly_bounds_m(&studio.design, studio.explode_factor);
    let assembly_center = Vec3::new(0.0, bounds.center_y_m, 0.0);

    let cursor_in_viewport = window
        .cursor_position()
        .is_some_and(|p| ui_rect.logical_rect.contains(bevy_egui::egui::pos2(p.x, p.y)));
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

        // Gentle, unit-normalized zoom sensitivity for both macOS trackpads and mouse wheels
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

    *tf = rig.compute_transform();
}

pub fn draw_reference_grid(mut gizmos: Gizmos, studio: Res<StudioState>) {
    if !studio.show_grid {
        return;
    }

    let bounds = compute_assembly_bounds_m(&studio.design, studio.explode_factor);
    let y_floor = bounds.min_y_m - 0.012;
    let half = bounds.grid_half_extent_m;
    let step = (half / 5.0).max(0.015);
    let grid_color = Color::srgb(0.81, 0.80, 0.76); // Neutral border #D1CFC6 on Chalk #F4F3EE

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

    // Subtle dashed outer-diameter reference circle projected onto the floor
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

    // Clean technical axis triad anchored to floor corner
    let corner = half * 0.88;
    let origin = Vec3::new(-corner, y_floor + 0.001, corner);
    gizmos.line(origin, origin + Vec3::X * 0.022, Color::srgb(1.0, 0.36, 0.16)); // X Signal Orange
    gizmos.line(origin, origin + Vec3::Y * 0.022, Color::srgb(0.20, 0.47, 0.83)); // Z(up) Electric Blue
    gizmos.line(origin, origin - Vec3::Z * 0.022, Color::srgb(0.32, 0.56, 0.38)); // Y Sage Green
}

pub fn enforce_landscape_window_constraints(mut window: Single<&mut Window, With<PrimaryWindow>>) {
    let required_min_w = MIN_WINDOW_WIDTH.max(window.height() * MIN_LANDSCAPE_ASPECT);
    if (window.resize_constraints.min_width - required_min_w).abs() > 0.5
        || (window.resize_constraints.min_height - MIN_WINDOW_HEIGHT).abs() > 0.5
    {
        window.resize_constraints.min_width = required_min_w;
        window.resize_constraints.min_height = MIN_WINDOW_HEIGHT;
    }
}

pub fn manage_power_mode(
    studio: Res<StudioState>,
    cam_q: Query<&CameraRig, With<WorldCamera>>,
    mut winit_settings: ResMut<WinitSettings>,
) {
    let cam_settling = cam_q.single().is_ok_and(|rig| rig.is_settling());
    let needs_active_frames = studio.testbench.playing
        || studio.reset_transition.is_some()
        || cam_settling
        || studio.mesh_dirty
        || studio.loading_frames > 0
        || studio.export_in_flight;

    if needs_active_frames {
        winit_settings.focused_mode = UpdateMode::Continuous;
        winit_settings.unfocused_mode = UpdateMode::reactive_low_power(Duration::from_secs(1));
    } else {
        *winit_settings = WinitSettings::desktop_app();
    }
}
