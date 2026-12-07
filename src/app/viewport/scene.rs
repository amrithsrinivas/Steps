//! GPU studio lighting setup, viewport mesh sync (with material/mesh sharing, `NotShadowCaster`,
//! `BuildOptions::VIEWPORT`, and slider-drag debouncing), and zero-rebuild X-ray/material overrides.

use std::collections::HashMap;

use bevy::camera::CameraOutputMode;
use bevy::camera::visibility::RenderLayers;
use bevy::light::{CascadeShadowConfigBuilder, DirectionalLightShadowMap, NotShadowCaster};
use bevy::prelude::*;
#[cfg(target_arch = "wasm32")]
use bevy::render::render_resource::PipelineCache;
use bevy_egui::{EguiGlobalSettings, PrimaryEguiContext};
use wgpu_types::BlendState;

#[cfg(target_arch = "wasm32")]
use std::sync::atomic::{AtomicBool, Ordering};

use crate::design::ActuatorDesign;
use crate::geometry::{
    BuildOptions, PartRole, PbrSurface, build_assembly_with_report, material_pbr_and_hex,
};

use super::super::material::{
    ActuatorSectionMaterial, OutlineCompositeMaterial, OutlineMaskMaterial, SectionCutSpec,
    build_studio_env_map, make_actuator_material,
};
use super::super::state::{CameraRig, PartInstance, StudioState, WorldCamera};

type MaterialCacheKey = ([u16; 4], u16, u16, bool, i16, bool);

fn quantize_mat_key(
    pbr: PbrSurface,
    xray: bool,
    depth_bias_steps: i16,
    section_cut_enabled: bool,
) -> MaterialCacheKey {
    let (rgba, met, rough) = pbr;
    let q = |v: f32| (v.clamp(0.0, 1.0) * 1000.0).round() as u16;
    (
        [q(rgba[0]), q(rgba[1]), q(rgba[2]), q(rgba[3])],
        q(met),
        q(rough),
        xray,
        depth_bias_steps,
        section_cut_enabled,
    )
}

fn xray_shell_alpha_and_bias(role: PartRole) -> Option<(f32, f32, i16)> {
    // Deterministic depth_bias separation across concentric shells centered at (0, 0, 0)
    match role {
        PartRole::RingHousing => Some((0.14, 0.0, 0)),
        PartRole::RearEndbell => Some((0.16, 1.0, 1)),
        PartRole::RotorBell => Some((0.20, 2.0, 2)),
        PartRole::RingGearInsert => Some((0.25, 3.0, 3)),
        _ => None,
    }
}

fn xray_depth_bias_for_step(step: i16) -> f32 {
    match step {
        0 => 0.0,
        1 => 1.0,
        2 => 2.0,
        3 => 3.0,
        4 => 2.5,
        _ => step as f32,
    }
}

fn structural_pbr_for_role(design: &ActuatorDesign, role: PartRole) -> Option<PbrSurface> {
    let preset = match role {
        PartRole::SunGear | PartRole::PlanetGear | PartRole::RingGearInsert => design.gear_material,
        PartRole::RingHousing | PartRole::RearEndbell => design.housing_material,
        PartRole::PlanetCarrier => design.carrier_material,
        _ => return None,
    };
    Some(material_pbr_and_hex(preset, role).0)
}
/// True for interior occluded subassemblies or section-clipped rotor shells that should not cast shadows.
fn is_interior_non_shadow_caster(role: PartRole, orbit_index: Option<u32>, cutaway: bool) -> bool {
    matches!(
        role,
        PartRole::DriverBoard
            | PartRole::CopperWindings
            | PartRole::MagnetPoles
            | PartRole::Fasteners
    ) || (role == PartRole::Bearings && orbit_index.is_some())
        || (cutaway && role == PartRole::RotorBell)
}

pub fn setup_scene(
    mut commands: Commands,
    mut egui_global_settings: ResMut<EguiGlobalSettings>,
    mut images: ResMut<Assets<Image>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mask_materials: ResMut<Assets<OutlineMaskMaterial>>,
    mut composite_materials: ResMut<Assets<OutlineCompositeMaterial>>,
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

    super::outline::spawn_outline_rig(
        &mut commands,
        &mut images,
        &mut meshes,
        &mut mask_materials,
        &mut composite_materials,
    );

    commands.spawn((
        PrimaryEguiContext,
        Camera2d,
        RenderLayers::none(),
        Msaa::Off,
        Camera {
            order: 2,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));
}

fn get_or_add_mat(
    mat_cache: &mut HashMap<MaterialCacheKey, Handle<ActuatorSectionMaterial>>,
    materials: &mut Assets<ActuatorSectionMaterial>,
    pbr: PbrSurface,
    xray: bool,
    bias_step: i16,
    section_cut: SectionCutSpec,
) -> Handle<ActuatorSectionMaterial> {
    // Opaque materials never apply depth_bias, so normalize bias_step to 0 to maximize sharing
    // across identical opaque PBR surfaces (e.g. RingHousing & RearEndbell).
    let effective_step = if xray { bias_step } else { 0 };
    let key = quantize_mat_key(pbr, xray, effective_step, section_cut.enabled);
    mat_cache
        .entry(key)
        .or_insert_with(|| {
            let mut mat = make_actuator_material(pbr.0, pbr.1, pbr.2, xray, section_cut);
            if xray {
                mat.base.depth_bias = xray_depth_bias_for_step(effective_step);
            }
            materials.add(mat)
        })
        .clone()
}

#[allow(clippy::too_many_arguments)]
pub fn rebuild_assembly_meshes(
    mut commands: Commands,
    time: Res<Time>,
    mut studio: ResMut<StudioState>,
    existing: Query<Entity, With<PartInstance>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<ActuatorSectionMaterial>>,
    mut drag_accum_s: Local<f32>,
) {
    if studio.loading_frames > 1 {
        studio.loading_frames -= 1;
        return;
    }

    // If user just released a drag that built with reduced interactive tessellation, refine once
    if !studio.interactive_drag && studio.pending_mesh_refinement {
        studio.mesh_dirty = true;
        studio.pending_mesh_refinement = false;
    }

    if !studio.mesh_dirty {
        *drag_accum_s = 0.0;
        if studio.loading_frames > 0 {
            studio.loading_frames -= 1;
            if studio.loading_frames == 0 {
                studio.loading_message = None;
            }
        }
        return;
    }

    // Coalesce rapid continuous slider-drag rebuilds to ~25 Hz (40 ms) using lightweight interactive slices
    if studio.interactive_drag {
        *drag_accum_s += time.delta_secs();
        if *drag_accum_s < 0.040 {
            return;
        }
        *drag_accum_s = 0.0;
        studio.pending_mesh_refinement = true;
    } else {
        *drag_accum_s = 0.0;
        studio.pending_mesh_refinement = false;
    }

    studio.mesh_dirty = false;
    studio.material_dirty = false;
    studio.mesh_rev = studio.mesh_rev.wrapping_add(1);

    for entity in &existing {
        commands.entity(entity).despawn();
    }

    let opts = if studio.interactive_drag {
        BuildOptions::VIEWPORT_INTERACTIVE
    } else {
        BuildOptions::VIEWPORT
    };
    let asm = build_assembly_with_report(&studio.design, &studio.validation, studio.cutaway, opts);
    let rotor_section_cut =
        SectionCutSpec::for_rotor(&studio.design, &studio.validation.cots, studio.cutaway);

    let mut mat_cache: HashMap<MaterialCacheKey, Handle<ActuatorSectionMaterial>> =
        HashMap::with_capacity(24);

    for part in asm.parts {
        let base_pbr = part.pbr;
        let uses_structural = structural_pbr_for_role(&studio.design, part.role).is_some();
        let xray_meta = xray_shell_alpha_and_bias(part.role);
        let xray_alpha = xray_meta.map(|(a, _, _)| a);
        let is_xray_active = studio.xray_housing && xray_alpha.is_some();
        let mut active_pbr = base_pbr;
        if let Some(a) = xray_alpha
            && studio.xray_housing
        {
            active_pbr.0[3] = a;
        }
        let bias_step = xray_meta.map(|(_, _, s)| s).unwrap_or(0);
        let part_section_cut = if part.role == PartRole::RotorBell {
            rotor_section_cut
        } else {
            SectionCutSpec::disabled()
        };

        if part.role == PartRole::PlanetGear {
            let mesh_handle = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat_handle = get_or_add_mat(
                &mut mat_cache,
                &mut materials,
                base_pbr,
                false,
                0,
                SectionCutSpec::disabled(),
            );
            if part.submeshes.is_empty() {
                for k in 0..studio.design.gearbox.orbit_elements_count() {
                    commands.spawn((
                        PartInstance {
                            role: part.role,
                            attach_role: None,
                            planet_index: Some(k),
                            winding_phase: None,
                            base_pbr,
                            uses_structural_material: uses_structural,
                            xray_alpha: None,
                            xray_bias_step: 0,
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
                        base_pbr,
                        uses_structural_material: uses_structural,
                        xray_alpha: None,
                        xray_bias_step: 0,
                    },
                    Mesh3d(mesh_handle),
                    MeshMaterial3d(mat_handle),
                    Transform::default(),
                ));
                for (s_idx, sub) in part.submeshes.into_iter().enumerate() {
                    let sub_mesh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                    let sub_mat = get_or_add_mat(
                        &mut mat_cache,
                        &mut materials,
                        sub.pbr,
                        false,
                        0,
                        SectionCutSpec::disabled(),
                    );
                    commands.spawn((
                        PartInstance {
                            role: part.role,
                            attach_role: sub.attach_role,
                            planet_index: sub.orbit_index.or(Some((s_idx + 1) as u32)),
                            winding_phase: None,
                            base_pbr: sub.pbr,
                            uses_structural_material: uses_structural,
                            xray_alpha: None,
                            xray_bias_step: 0,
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
            let mat0 = materials.add(make_actuator_material(
                base_pbr.0,
                base_pbr.1,
                base_pbr.2,
                false,
                SectionCutSpec::disabled(),
            ));
            commands.spawn((
                PartInstance {
                    role: PartRole::CopperWindings,
                    attach_role: None,
                    planet_index: None,
                    winding_phase: Some(0),
                    base_pbr,
                    uses_structural_material: false,
                    xray_alpha: None,
                    xray_bias_step: 0,
                },
                Mesh3d(m0),
                MeshMaterial3d(mat0),
                Transform::default(),
                NotShadowCaster,
            ));
            for (idx, sub) in part.submeshes.into_iter().enumerate() {
                let mh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                let math = materials.add(make_actuator_material(
                    sub.pbr.0,
                    sub.pbr.1,
                    sub.pbr.2,
                    false,
                    SectionCutSpec::disabled(),
                ));
                commands.spawn((
                    PartInstance {
                        role: PartRole::CopperWindings,
                        attach_role: None,
                        planet_index: None,
                        winding_phase: Some((idx + 1) as u8),
                        base_pbr: sub.pbr,
                        uses_structural_material: false,
                        xray_alpha: None,
                        xray_bias_step: 0,
                    },
                    Mesh3d(mh),
                    MeshMaterial3d(math),
                    Transform::default(),
                    NotShadowCaster,
                ));
            }
        } else if part.role == PartRole::MagnetPoles {
            // Always use the 2 batched North/South meshes (both full & cutaway modes: 2 draw calls instead of 12–48!)
            let north_mat = get_or_add_mat(
                &mut mat_cache,
                &mut materials,
                base_pbr,
                false,
                0,
                SectionCutSpec::disabled(),
            );
            let north_mesh = meshes.add(part.mesh.to_bevy_mesh(34.0));
            commands.spawn((
                PartInstance {
                    role: PartRole::MagnetPoles,
                    attach_role: None,
                    planet_index: None,
                    winding_phase: None,
                    base_pbr,
                    uses_structural_material: false,
                    xray_alpha: None,
                    xray_bias_step: 0,
                },
                Mesh3d(north_mesh),
                MeshMaterial3d(north_mat),
                Transform::default(),
                NotShadowCaster,
            ));
            if let Some(sub) = part.submeshes.into_iter().next() {
                let south_mat = get_or_add_mat(
                    &mut mat_cache,
                    &mut materials,
                    sub.pbr,
                    false,
                    0,
                    SectionCutSpec::disabled(),
                );
                let south_mesh = meshes.add(sub.mesh.to_bevy_mesh(34.0));
                commands.spawn((
                    PartInstance {
                        role: PartRole::MagnetPoles,
                        attach_role: None,
                        planet_index: None,
                        winding_phase: None,
                        base_pbr: sub.pbr,
                        uses_structural_material: false,
                        xray_alpha: None,
                        xray_bias_step: 0,
                    },
                    Mesh3d(south_mesh),
                    MeshMaterial3d(south_mat),
                    Transform::default(),
                    NotShadowCaster,
                ));
            }
        } else {
            let mesh_handle = meshes.add(part.mesh.to_bevy_mesh(34.0));
            let mat_handle = get_or_add_mat(
                &mut mat_cache,
                &mut materials,
                active_pbr,
                is_xray_active,
                bias_step,
                part_section_cut,
            );
            let main_attach = (part.role == PartRole::Fasteners).then_some(PartRole::PlanetCarrier);
            let no_shadow =
                is_xray_active || is_interior_non_shadow_caster(part.role, None, studio.cutaway);
            let mut entity_cmd = commands.spawn((
                PartInstance {
                    role: part.role,
                    attach_role: main_attach,
                    planet_index: None,
                    winding_phase: None,
                    base_pbr,
                    uses_structural_material: uses_structural,
                    xray_alpha,
                    xray_bias_step: bias_step,
                },
                Mesh3d(mesh_handle),
                MeshMaterial3d(mat_handle),
                Transform::default(),
            ));
            if no_shadow {
                entity_cmd.insert(NotShadowCaster);
            }

            // Share a single Handle<Mesh> across identical planetary orbiting bearings
            let mut shared_planet_brg_mesh: Option<Handle<Mesh>> = None;
            let is_planetary_bearings = part.role == PartRole::Bearings
                && matches!(
                    studio.design.gearbox,
                    crate::design::GearboxSpec::Planetary(_)
                );

            for sub in part.submeshes {
                let sec_handle = if is_planetary_bearings && sub.orbit_index.is_some() {
                    shared_planet_brg_mesh
                        .get_or_insert_with(|| meshes.add(sub.mesh.to_bevy_mesh(34.0)))
                        .clone()
                } else {
                    meshes.add(sub.mesh.to_bevy_mesh(34.0))
                };
                let sub_base_pbr = sub.pbr;
                // Only submeshes explicitly tagged `xray_shell` (e.g. RotorBell's Balance Retaining Collar)
                // turn translucent in X-ray mode; steel COTS rollers/fasteners stay crisp and opaque.
                let sub_xray_alpha = if sub.xray_shell { xray_alpha } else { None };
                let sub_bias_step = if sub.xray_shell { 4 } else { 0 };
                let sub_xray_active = studio.xray_housing && sub_xray_alpha.is_some();
                let mut sub_active_pbr = sub_base_pbr;
                if let Some(a) = sub_xray_alpha
                    && studio.xray_housing
                {
                    sub_active_pbr.0[3] = a;
                }
                let sub_section_cut = if sub.xray_shell {
                    part_section_cut
                } else {
                    SectionCutSpec::disabled()
                };
                let sec_mat = get_or_add_mat(
                    &mut mat_cache,
                    &mut materials,
                    sub_active_pbr,
                    sub_xray_active,
                    sub_bias_step,
                    sub_section_cut,
                );
                let sub_no_shadow = sub_xray_active
                    || is_interior_non_shadow_caster(part.role, sub.orbit_index, studio.cutaway);
                let mut sub_cmd = commands.spawn((
                    PartInstance {
                        role: part.role,
                        attach_role: sub.attach_role,
                        planet_index: sub.orbit_index,
                        winding_phase: None,
                        base_pbr: sub_base_pbr,
                        uses_structural_material: false,
                        xray_alpha: sub_xray_alpha,
                        xray_bias_step: sub_bias_step,
                    },
                    Mesh3d(sec_handle),
                    MeshMaterial3d(sec_mat),
                    Transform::default(),
                ));
                if sub_no_shadow {
                    sub_cmd.insert(NotShadowCaster);
                }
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

/// Fast in-place material & X-ray synchronization with ZERO mesh rebuilds:
/// refreshes structural PBR presets (`MATERIALS` dropdowns), toggles X-ray translucency,
/// and updates `NotShadowCaster` when `studio.material_dirty` is set.
pub fn sync_material_overrides(
    mut commands: Commands,
    mut studio: ResMut<StudioState>,
    mut materials: ResMut<Assets<ActuatorSectionMaterial>>,
    mut query: Query<(
        Entity,
        &mut PartInstance,
        &mut MeshMaterial3d<ActuatorSectionMaterial>,
    )>,
) {
    if !studio.material_dirty {
        return;
    }
    studio.material_dirty = false;

    let rotor_section_cut =
        SectionCutSpec::for_rotor(&studio.design, &studio.validation.cots, studio.cutaway);
    let mut mat_cache: HashMap<MaterialCacheKey, Handle<ActuatorSectionMaterial>> =
        HashMap::with_capacity(16);

    for (entity, mut inst, mut mat_handle) in &mut query {
        let mut needs_swap = inst.xray_alpha.is_some();
        if inst.uses_structural_material
            && let Some(fresh_pbr) = structural_pbr_for_role(&studio.design, inst.role)
            && inst.base_pbr != fresh_pbr
        {
            inst.base_pbr = fresh_pbr;
            needs_swap = true;
        }
        if !needs_swap {
            continue;
        }

        let is_xray = studio.xray_housing && inst.xray_alpha.is_some();
        let mut pbr = inst.base_pbr;
        if is_xray && let Some(alpha) = inst.xray_alpha {
            pbr.0[3] = alpha;
        }
        let section_cut = if inst.role == PartRole::RotorBell {
            rotor_section_cut
        } else {
            SectionCutSpec::disabled()
        };
        let next_handle = get_or_add_mat(
            &mut mat_cache,
            &mut materials,
            pbr,
            is_xray,
            inst.xray_bias_step,
            section_cut,
        );
        mat_handle.0 = next_handle;

        if inst.xray_alpha.is_some() {
            if is_xray {
                commands.entity(entity).insert(NotShadowCaster);
            } else if !is_interior_non_shadow_caster(inst.role, inst.planet_index, studio.cutaway)
            {
                commands.entity(entity).remove::<NotShadowCaster>();
            }
        }
    }
}

#[cfg(target_arch = "wasm32")]
static WEB_MESHES_BUILT: AtomicBool = AtomicBool::new(false);
#[cfg(target_arch = "wasm32")]
static WEB_RENDER_READY: AtomicBool = AtomicBool::new(false);

#[cfg(target_arch = "wasm32")]
mod web_bridge {
    use wasm_bindgen::prelude::*;

    #[wasm_bindgen(inline_js = "
        export function steps_set_status(msg) {
            if (window.__stepsSetStatus) window.__stepsSetStatus(msg);
        }
        export function steps_mark_ready() {
            if (window.__stepsReady) window.__stepsReady();
        }
    ")]
    extern "C" {
        pub fn steps_set_status(msg: &str);
        pub fn steps_mark_ready();
    }
}

#[cfg(target_arch = "wasm32")]
pub fn check_web_render_pipelines_ready(
    cache: Res<PipelineCache>,
    mut settled_frames: Local<u32>,
    mut total_frames_after_mesh: Local<u32>,
) {
    if !WEB_MESHES_BUILT.load(Ordering::Relaxed) || WEB_RENDER_READY.load(Ordering::Relaxed) {
        return;
    }
    *total_frames_after_mesh += 1;
    let waiting = cache.waiting_pipelines().next().is_some();
    let has_any = cache.pipelines().next().is_some();
    if !waiting && has_any {
        *settled_frames += 1;
    } else {
        *settled_frames = 0;
    }
    if *settled_frames >= 3 || *total_frames_after_mesh >= 120 {
        WEB_RENDER_READY.store(true, Ordering::Relaxed);
    }
}

#[cfg(target_arch = "wasm32")]
pub fn notify_web_loading_complete(
    studio: Res<StudioState>,
    cam_q: Query<&Camera, With<WorldCamera>>,
    mut announced_mesh_phase: Local<bool>,
    mut finished: Local<bool>,
) {
    if *finished {
        return;
    }
    let stage_ready = studio.theme_installed
        && studio.mesh_rev >= 1
        && studio.loading_frames == 0
        && cam_q
            .single()
            .is_ok_and(|c| c.is_active && c.viewport.is_some());
    if stage_ready && !*announced_mesh_phase {
        *announced_mesh_phase = true;
        WEB_MESHES_BUILT.store(true, Ordering::Relaxed);
        web_bridge::steps_set_status("Compiling WebGPU Shaders & PBR Lighting...");
    }
    if WEB_RENDER_READY.load(Ordering::Relaxed) {
        *finished = true;
        web_bridge::steps_mark_ready();
    }
}
