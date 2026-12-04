use std::collections::HashMap;
use std::time::Duration;

use bevy::asset::AssetId;
use bevy::camera::CameraOutputMode;
use bevy::camera::visibility::RenderLayers;
use bevy::input::mouse::{AccumulatedMouseMotion, MouseScrollUnit, MouseWheel};
use bevy::light::{CascadeShadowConfigBuilder, DirectionalLightShadowMap};
use bevy::mesh::{Indices, VertexAttributeValues};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy::winit::{UpdateMode, WinitSettings};
use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext};
use wgpu_types::BlendState;

use crate::design::{GearboxSpec, MotorSourceMode, PartFabMethod, effective_thread_prep};
use crate::geometry::{PartRole, build_assembly, build_single_magnet_pole};
use crate::sim::motor_angle_for_output_angle;

use super::material::{build_studio_env_map, make_actuator_material};
use super::state::{
    CameraRig, HoveredPartInfo, MIN_LANDSCAPE_ASPECT, MIN_WINDOW_HEIGHT, MIN_WINDOW_WIDTH,
    PartInstance, StudioState, UiViewportRect, WorldCamera, compute_assembly_bounds_m,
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
            near: 0.008,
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
    mut materials: ResMut<Assets<StandardMaterial>>,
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

    let asm = build_assembly(&studio.design, studio.cutaway);

    for part in asm.parts {
        let (mut rgba, metallic, roughness) = part.pbr;
        let xray_alpha = if studio.xray_housing {
            match part.role {
                PartRole::RingHousing => Some(0.14),
                PartRole::RearEndbell => Some(0.16),
                PartRole::RotorBell => Some(0.20),
                PartRole::RingGearInsert => Some(0.25),
                _ => None,
            }
        } else {
            None
        };
        let is_xray_target = xray_alpha.is_some();
        if let Some(a) = xray_alpha {
            rgba[3] = a;
        }

        if part.role == PartRole::PlanetGear {
            let mesh_handle = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat_handle =
                materials.add(make_actuator_material(rgba, metallic, roughness, false));
            if part.submeshes.is_empty() {
                for k in 0..studio.design.gearbox.orbit_elements_count() {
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
            } else {
                commands.spawn((
                    PartInstance {
                        role: part.role,
                        attach_role: None,
                        planet_index: Some(0),
                        winding_phase: None,
                        magnet_pole: None,
                    },
                    Mesh3d(mesh_handle),
                    MeshMaterial3d(mat_handle),
                    Transform::default(),
                ));
                for (s_idx, sub) in part.submeshes.into_iter().enumerate() {
                    let sub_mesh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                    let (s_rgba, s_met, s_rough) = sub.pbr;
                    let sub_mat =
                        materials.add(make_actuator_material(s_rgba, s_met, s_rough, false));
                    commands.spawn((
                        PartInstance {
                            role: part.role,
                            attach_role: None,
                            planet_index: Some((s_idx + 1) as u32),
                            winding_phase: None,
                            magnet_pole: None,
                        },
                        Mesh3d(sub_mesh),
                        MeshMaterial3d(sub_mat),
                        Transform::default(),
                    ));
                }
            }
        } else if part.role == PartRole::CopperWindings {
            // 3 independent phase materials (U, V, W) so live 3-phase field animation works cleanly
            let m0 = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat0 = materials.add(make_actuator_material(rgba, metallic, roughness, false));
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
                let math =
                    materials.add(make_actuator_material(s_rgba, s_met, s_rough, false));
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
            let north_mat = materials.add(make_actuator_material(rgba, metallic, roughness, false));
            let south_mat = if let Some(sub) = part.submeshes.first() {
                let (s_rgba, s_met, s_rough) = sub.pbr;
                materials.add(make_actuator_material(s_rgba, s_met, s_rough, false))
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

            for (sub_idx, sub) in part.submeshes.into_iter().enumerate() {
                let sec_handle = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                let (mut s_rgba, s_met, s_rough) = sub.pbr;
                if let Some(a) = xray_alpha {
                    s_rgba[3] = a;
                }
                let sec_mat = materials.add(make_actuator_material(
                    s_rgba,
                    s_met,
                    s_rough,
                    is_xray_target,
                ));
                let sub_attach = (part.role == PartRole::Fasteners).then_some(PartRole::RearEndbell);
                commands.spawn((
                    PartInstance {
                        role: part.role,
                        attach_role: sub_attach,
                        planet_index: (part.role == PartRole::Bearings).then_some(sub_idx as u32),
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
    mut last_mesh_rev: Local<u64>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut parts: Query<(
        &PartInstance,
        &MeshMaterial3d<StandardMaterial>,
        &mut Transform,
        &mut Visibility,
    )>,
) {
    let mesh_just_rebuilt = *last_mesh_rev != studio.mesh_rev;
    if mesh_just_rebuilt {
        *last_mesh_rev = studio.mesh_rev;
    }

    let dt = time.delta_secs().min(0.05);
    let mut update_winding_colors = mesh_just_rebuilt;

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
        let motor_omega =
            motor_angle_for_output_angle(&studio.design, studio.testbench.output_vel_rad_s);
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
    // Use anti-stroboscopic visual pole speed whenever magnets are visible through Cutaway or X-Ray
    let magnet_rotor_angle = if studio.cutaway || studio.xray_housing {
        studio.visual_magnet_angle
    } else {
        pose.rotor_angle_rad
    };

    for (inst, mat_id, mut tf, mut vis) in &mut parts {
        let visible = studio.is_part_visible(inst.role)
            && inst.attach_role.is_none_or(|host| studio.is_part_visible(host));
        let motion_role = inst.attach_role.unwrap_or(inst.role);
        let explode_y_m = motion_role.explode_z_mm() * explode * 0.001;

        let mut target_pos = Vec3::new(0.0, explode_y_m, 0.0);
        let mut target_rot = Quat::IDENTITY;

        match motion_role {
            PartRole::SunGear => {
                target_rot = Quat::from_rotation_y(pose.input_angle_rad);
            }
            PartRole::RotorBell => {
                if !studio.cutaway {
                    target_rot = Quat::from_rotation_y(magnet_rotor_angle);
                }
            }
            PartRole::MagnetPoles => {
                if let Some((k, total, _pole_arc_deg)) = inst.magnet_pole {
                    let base_ang = std::f32::consts::TAU * (k as f32) / (total.max(1) as f32);
                    let ang = (base_ang + magnet_rotor_angle).rem_euclid(std::f32::consts::TAU);
                    target_rot = Quat::from_rotation_y(ang);
                } else {
                    target_rot = Quat::from_rotation_y(magnet_rotor_angle);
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
                    mat.base_color = Color::srgb(
                        0.76 + 0.24 * pulse,
                        0.33 + 0.21 * pulse,
                        0.15 + 0.04 * pulse,
                    );
                    mat.emissive = LinearRgba::rgb(0.38 * pulse, 0.14 * pulse, 0.02 * pulse);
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
            PartRole::Bearings => {
                if let Some(idx) = inst.planet_index
                    && let Some(p) = pose.orbiting_elements.get(idx as usize)
                {
                    target_pos = Vec3::new(p.x_mm * 0.001, explode_y_m, -p.y_mm * 0.001);
                    target_rot = Quat::from_rotation_y(p.world_spin_rad);
                }
            }
            PartRole::RingHousing
            | PartRole::RingGearInsert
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
    let _ = cutaway_rad;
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

/// Raycast the 3D scene from the live mouse cursor (handling regular, cutaway, X-ray, and
/// exploded views) to identify the hovered component for the top-right Stage Inspector HUD.
#[allow(clippy::too_many_arguments)]
pub fn hover_part_picking_system(
    mut studio: ResMut<StudioState>,
    ui_rect: Res<UiViewportRect>,
    window: Single<&Window, With<PrimaryWindow>>,
    cam_q: Query<(&Transform, &Projection), With<WorldCamera>>,
    parts: Query<(&PartInstance, &Mesh3d, &Transform, &Visibility)>,
    meshes: Res<Assets<Mesh>>,
    mut aabb_cache: Local<HashMap<AssetId<Mesh>, [Vec3; 2]>>,
    mut cached_mesh_rev: Local<u64>,
) {
    if *cached_mesh_rev != studio.mesh_rev {
        aabb_cache.clear();
        *cached_mesh_rev = studio.mesh_rev;
    }

    if studio.testbench.playing || studio.reset_transition.is_some() {
        studio.hovered_part = None;
        return;
    }

    let Some(cursor) = window.cursor_position() else {
        studio.hovered_part = None;
        return;
    };
    let rect = ui_rect.logical_rect;
    if ui_rect.egui_capturing_pointer
        || rect.width() < 4.0
        || rect.height() < 4.0
        || !rect.contains(bevy_egui::egui::pos2(cursor.x, cursor.y))
    {
        studio.hovered_part = None;
        return;
    }

    let Ok((cam_tf, cam_proj)) = cam_q.single() else {
        studio.hovered_part = None;
        return;
    };
    let fov = match cam_proj {
        Projection::Perspective(p) => p.fov,
        _ => std::f32::consts::FRAC_PI_4,
    };

    let (world_orig, world_dir) = viewport_cursor_world_ray(
        Vec2::new(cursor.x, cursor.y),
        Vec2::new(rect.min.x, rect.min.y),
        Vec2::new(rect.width(), rect.height()),
        *cam_tf,
        fov,
    );

    let mut best_opaque: Option<(f32, &PartInstance)> = None;
    let mut best_xray: Option<(f32, &PartInstance)> = None;
    let mut magnet_sample_inst: Option<&PartInstance> = None;

    for (inst, mesh3d, tf, vis) in &parts {
        if *vis == Visibility::Hidden {
            continue;
        }
        if inst.role == PartRole::MagnetPoles && magnet_sample_inst.is_none() {
            magnet_sample_inst = Some(inst);
        }
        let Some(mesh) = meshes.get(&mesh3d.0) else {
            continue;
        };
        let Some(VertexAttributeValues::Float32x3(verts)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            continue;
        };
        let Some(Indices::U32(indices)) = mesh.indices() else {
            continue;
        };

        let aabb = *aabb_cache
            .entry(mesh3d.0.id())
            .or_insert_with(|| compute_mesh_aabb(verts));

        let inv_mat = tf.to_matrix().inverse();
        let local_orig = inv_mat.transform_point3(world_orig);
        let local_dir = inv_mat.transform_vector3(world_dir);
        if local_dir.length_squared() < 1e-12 {
            continue;
        }
        let local_dir = local_dir.normalize();

        if !ray_intersects_aabb(local_orig, local_dir, aabb[0], aabb[1]) {
            continue;
        }

        let is_xray_shell = studio.xray_housing
            && matches!(
                inst.role,
                PartRole::RingHousing
                    | PartRole::RingGearInsert
                    | PartRole::RotorBell
                    | PartRole::RearEndbell
            );

        let mut min_t_local = f32::INFINITY;
        for tri in indices.chunks_exact(3) {
            let p0 = Vec3::from_array(verts[tri[0] as usize]);
            let p1 = Vec3::from_array(verts[tri[1] as usize]);
            let p2 = Vec3::from_array(verts[tri[2] as usize]);
            if let Some(t) = ray_triangle_front(local_orig, local_dir, p0, p1, p2)
                && t < min_t_local
            {
                min_t_local = t;
            }
        }
        if !min_t_local.is_finite() {
            continue;
        }
        let world_hit = tf.transform_point(local_orig + local_dir * min_t_local);
        let world_t = world_hit.distance(world_orig);

        if is_xray_shell {
            if best_xray.as_ref().is_none_or(|(t, _)| world_t < *t) {
                best_xray = Some((world_t, inst));
            }
        } else if best_opaque.as_ref().is_none_or(|(t, _)| world_t < *t) {
            best_opaque = Some((world_t, inst));
        }
    }

    // Bridge inter-pole airgaps on the rotating magnet ring so hovering across spinning poles never flickers to windings behind them
    if let Some(mag_inst) = magnet_sample_inst
        && studio.is_part_visible(PartRole::MagnetPoles)
    {
        let (mag_ir, mag_ro, z_bot, z_top) = crate::geometry::magnet_array_envelope_mm(&studio.design);
        let explode_y_m = PartRole::MagnetPoles.explode_z_mm() * studio.explode_factor * 0.001;
        if let Some(t_mag) = ray_intersects_annulus_y(
            world_orig,
            world_dir,
            mag_ir * 0.001,
            mag_ro * 0.001,
            z_bot * 0.001 + explode_y_m,
            z_top * 0.001 + explode_y_m,
        ) && best_opaque.as_ref().is_none_or(|(t, _)| t_mag <= *t)
        {
            best_opaque = Some((t_mag, mag_inst));
        }
    }

    // In X-ray mode, hovering an internal opaque gear/winding/bearing through a translucent wall picks the internal part;
    // otherwise picks the closest housing/envelope hit.
    studio.hovered_part = best_opaque
        .or(best_xray)
        .map(|(_, inst)| describe_hovered_part(&studio, inst));
}

pub fn viewport_cursor_world_ray(
    cursor_xy: Vec2,
    rect_min: Vec2,
    rect_size: Vec2,
    cam_tf: Transform,
    fov_y_rad: f32,
) -> (Vec3, Vec3) {
    let w = rect_size.x.max(1.0);
    let h = rect_size.y.max(1.0);
    let ndc_x = ((cursor_xy.x - rect_min.x) / w) * 2.0 - 1.0;
    let ndc_y = 1.0 - ((cursor_xy.y - rect_min.y) / h) * 2.0;
    let half_h = (0.5 * fov_y_rad).tan();
    let half_w = half_h * (w / h);
    let local_dir = Vec3::new(ndc_x * half_w, ndc_y * half_h, -1.0).normalize();
    let world_dir = (cam_tf.rotation * local_dir).normalize();
    (cam_tf.translation, world_dir)
}

fn compute_mesh_aabb(verts: &[[f32; 3]]) -> [Vec3; 2] {
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);
    for &[x, y, z] in verts {
        let v = Vec3::new(x, y, z);
        bmin = bmin.min(v);
        bmax = bmax.max(v);
    }
    [bmin - Vec3::splat(0.0002), bmax + Vec3::splat(0.0002)]
}

fn ray_intersects_aabb(orig: Vec3, dir: Vec3, bmin: Vec3, bmax: Vec3) -> bool {
    let mut tmin = 0.0_f32;
    let mut tmax = f32::INFINITY;
    for i in 0..3 {
        if dir[i].abs() < 1e-8 {
            if orig[i] < bmin[i] || orig[i] > bmax[i] {
                return false;
            }
        } else {
            let inv = 1.0 / dir[i];
            let mut t1 = (bmin[i] - orig[i]) * inv;
            let mut t2 = (bmax[i] - orig[i]) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return false;
            }
        }
    }
    true
}

fn ray_intersects_annulus_y(
    orig: Vec3,
    dir: Vec3,
    r_in: f32,
    r_out: f32,
    y_bot: f32,
    y_top: f32,
) -> Option<f32> {
    if r_out <= r_in || y_top <= y_bot {
        return None;
    }
    let (mut t_lo, mut t_hi) = if dir.y.abs() < 1e-8 {
        if orig.y < y_bot || orig.y > y_top {
            return None;
        }
        (0.001, f32::INFINITY)
    } else {
        let mut t1 = (y_bot - orig.y) / dir.y;
        let mut t2 = (y_top - orig.y) / dir.y;
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        (t1.max(0.001), t2)
    };
    if t_lo > t_hi {
        return None;
    }

    let a = dir.x * dir.x + dir.z * dir.z;
    let r2_orig = orig.x * orig.x + orig.z * orig.z;
    if a < 1e-10 {
        return (r2_orig >= r_in * r_in && r2_orig <= r_out * r_out).then_some(t_lo);
    }

    let b = 2.0 * (orig.x * dir.x + orig.z * dir.z);
    let c_out = r2_orig - r_out * r_out;
    let disc_out = b * b - 4.0 * a * c_out;
    if disc_out < 0.0 {
        return None;
    }
    let s_out = disc_out.sqrt();
    let to0 = (-b - s_out) / (2.0 * a);
    let to1 = (-b + s_out) / (2.0 * a);
    t_lo = t_lo.max(to0);
    t_hi = t_hi.min(to1);
    if t_lo > t_hi {
        return None;
    }

    let c_in = r2_orig - r_in * r_in;
    let disc_in = b * b - 4.0 * a * c_in;
    if disc_in <= 0.0 {
        return Some(t_lo);
    }
    let s_in = disc_in.sqrt();
    let ti0 = (-b - s_in) / (2.0 * a);
    let ti1 = (-b + s_in) / (2.0 * a);
    if t_lo <= ti0 {
        Some(t_lo)
    } else if ti1 <= t_hi {
        Some(ti1.max(t_lo))
    } else {
        None
    }
}

fn ray_triangle_front(orig: Vec3, dir: Vec3, p0: Vec3, p1: Vec3, p2: Vec3) -> Option<f32> {
    let e1 = p1 - p0;
    let e2 = p2 - p0;
    let pvec = dir.cross(e2);
    let det = e1.dot(pvec);
    // Front-face cull (det > 0): matches CCW outward mesh faces and prevents open cutaway interiors from blocking internal parts
    if det <= 1e-11 {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = orig - p0;
    let u = tvec.dot(pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = tvec.cross(e1);
    let v = dir.dot(qvec) * inv_det;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(qvec) * inv_det;
    (t > 0.001).then_some(t)
}

fn describe_hovered_part(studio: &StudioState, inst: &PartInstance) -> HoveredPartInfo {
    let d = &studio.design;
    let rep = &studio.validation;
    let cots = &rep.cots;
    let pm = d.manufacturing.effective_part_processes();
    let role = inst.role;
    let mut title = role.display_name_for(d).to_string();
    let mut subtitle = String::new();

    match role {
        PartRole::PlanetGear => {
            if let Some(idx) = inst.planet_index {
                match &d.gearbox {
                    GearboxSpec::Planetary(g) => {
                        title = format!("Planet Gear #{}", idx + 1);
                        subtitle = format!("{}T m{:.2} | Bore Ø{:.1} N7", g.planet_teeth, g.module_mm, g.planet_bore_mm);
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
                subtitle = format!("{}T m{:.2} | Bore Ø{:.1} H7", g.sun_teeth, g.module_mm, g.sun_bore_mm);
            }
            GearboxSpec::Cycloidal(c) => {
                subtitle = format!("Dual eccentric e={:.2} mm | Bore Ø{:.1}", c.eccentricity_mm, c.input_bore_mm);
            }
        },
        PartRole::RingHousing => {
            subtitle = format!("OD {:.1} x ID {:.1} mm", rep.dims.housing_od_mm, rep.dims.housing_id_mm);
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
            subtitle = format!("h6 Ø{:.1} mm | {}x output bolts", cots.main_output_bearing.bore_mm, d.housing.output_bolt_count);
        }
        PartRole::RearEndbell => {
            subtitle = format!("Flange Ø{:.1} mm | Seat Ø{:.1} H7", rep.dims.endbell_od_mm, cots.rotor_bearing.od_mm);
        }
        PartRole::RotorBell => {
            subtitle = format!("Bell Ø{:.1} mm | Back-iron {:.1} mm", rep.dims.rotor_bell_od_mm, d.manufacturing.rotor_back_iron_thickness_mm);
        }
        PartRole::MagnetPoles => {
            subtitle = format!("{} N52SH poles (Alt N/S)", d.motor.pole_pairs * 2);
        }
        PartRole::CopperWindings => {
            let ph = match inst.winding_phase {
                Some(0) => "Phase U",
                Some(1) => "Phase V",
                Some(2) => "Phase W",
                _ => "3-Phase Copper",
            };
            subtitle = format!("{ph} | AWG {}x{} ({}T {}Y)", rep.emag.wire_spec.awg, rep.emag.strands_in_hand, rep.emag.turns_per_coil, rep.emag.parallel_paths);
        }
        PartRole::StatorCore => {
            subtitle = format!("{} slots | OD {:.1} mm", d.motor.slot_count, d.motor.stator_od_mm);
        }
        PartRole::Bearings => {
            subtitle = format!("{} / {}", cots.main_output_bearing.sku, cots.rotor_bearing.sku);
        }
        PartRole::Fasteners => {
            subtitle = format!("{} / DIN 6325 Ø{:.1} / {}", cots.housing_bolt.label, cots.planet_or_output_pin.diameter_mm, cots.housing_bore_circlip.sku);
        }
        PartRole::DriverBoard => {
            subtitle = format!("{:.0}V Annular FOC PCBA + Hall Enc", d.motor.bus_voltage_v);
        }
    }

    let (material_or_sku, fab_route) = match role {
        PartRole::SunGear => (d.gear_material.label().to_string(), pm.sun_or_cam.short_tag().to_string()),
        PartRole::PlanetGear => (d.gear_material.label().to_string(), pm.planet_or_disc.short_tag().to_string()),
        PartRole::RingGearInsert => (d.gear_material.label().to_string(), pm.ring_insert.short_tag().to_string()),
        PartRole::RingHousing => (d.housing_material.label().to_string(), pm.ring_housing.short_tag().to_string()),
        PartRole::PlanetCarrier => (d.carrier_material.label().to_string(), pm.planet_carrier.short_tag().to_string()),
        PartRole::RotorBell => ("Steel / Al 7075".to_string(), pm.rotor_bell.short_tag().to_string()),
        PartRole::RearEndbell => (d.housing_material.label().to_string(), pm.rear_endbell.short_tag().to_string()),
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
            if d.manufacturing.use_standard_block_magnets && !d.manufacturing.motor_source.is_frameless_kit() {
                cots.rotor_block_magnet.sku.to_string()
            } else {
                "N52SH Arcs".to_string()
            },
            "BUY Commodity".to_string(),
        ),
        PartRole::Bearings => (cots.main_output_bearing.sku.to_string(), "BUY COTS".to_string()),
        PartRole::Fasteners => (
            format!("{} / {}", cots.housing_bolt.label, cots.output_bolt.label),
            effective_thread_prep(d).label().to_string(),
        ),
        PartRole::DriverBoard => ("FR4 4-Layer PCBA".to_string(), "Electronics".to_string()),
    };

    let _ = PartFabMethod::CncMillTurn;
    HoveredPartInfo {
        role,
        title,
        subtitle,
        material_or_sku,
        fab_route,
        mass_g: studio.part_mass_g(role),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cursor_world_ray_and_front_triangle_picking_work() {
        let cam_tf = Transform::from_xyz(0.0, 0.0, 1.0).looking_at(Vec3::ZERO, Vec3::Y);
        let (orig, dir) = viewport_cursor_world_ray(
            Vec2::new(500.0, 300.0),
            Vec2::new(100.0, 100.0),
            Vec2::new(800.0, 400.0),
            cam_tf,
            std::f32::consts::FRAC_PI_4,
        );
        assert!((orig - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-5);
        assert!((dir - Vec3::NEG_Z).length() < 1e-4);

        let a = Vec3::new(-0.1, -0.1, 0.0);
        let b = Vec3::new(0.1, -0.1, 0.0);
        let c = Vec3::new(0.0, 0.1, 0.0);
        // CCW triangle facing +Z hits cleanly from +Z camera; back-facing CW triangle is culled
        let hit = ray_triangle_front(orig, dir, a, b, c);
        assert!(hit.is_some_and(|t| (t - 1.0).abs() < 1e-4));
        assert!(ray_triangle_front(orig, dir, a, c, b).is_none());

        // Hollow annulus ray hit captures magnet gap rays at r_out before stator windings inside r_in
        let ann_hit = ray_intersects_annulus_y(
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Z,
            0.030,
            0.035,
            -0.010,
            0.010,
        );
        assert!(ann_hit.is_some_and(|t| (t - 0.065).abs() < 1e-4));
        // Ray straight down the central bore (x=0, z=0) misses the annulus cleanly
        assert!(
            ray_intersects_annulus_y(
                Vec3::new(0.0, 0.05, 0.0),
                Vec3::NEG_Y,
                0.030,
                0.035,
                -0.010,
                0.010
            )
            .is_none()
        );
    }
}
