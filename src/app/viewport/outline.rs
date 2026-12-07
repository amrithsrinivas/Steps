//! Screen-space silhouette mask + neon CAD hover outline when paused/idle.

use bevy::camera::visibility::RenderLayers;
use bevy::camera::{CameraOutputMode, RenderTarget, Viewport};
use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy::render::render_resource::{Extent3d, TextureFormat};
use bevy::sprite_render::MeshMaterial2d;
use bevy::window::PrimaryWindow;
use wgpu_types::BlendState;

use crate::geometry::PartRole;

use super::super::material::{
    ActuatorSectionMaterial, OutlineCompositeMaterial, OutlineCompositeUniform,
    OutlineMaskMaterial, SectionCutSpec,
};
use super::super::state::{HoveredPartHit, PartInstance, StudioState, WorldCamera};

/// Layer 1 isolates selected component silhouette mirrors for `OutlineMaskCamera`.
const OUTLINE_MASK_LAYER: usize = 1;
/// Layer 2 isolates the 2D composite quad for `OutlineOverlayCamera`.
const OUTLINE_OVERLAY_LAYER: usize = 2;
/// Base outline stroke thickness in logical pixels (scaled cleanly by window DPI).
const OUTLINE_RADIUS_LOGICAL_PX: f32 = 2.0;
/// Deep magenta (`#AD146B`) CAD hover highlight color for strong contrast on Warm Chalk.
const OUTLINE_COLOR_SRGB: Color = Color::srgba(0.678, 0.078, 0.420, 0.96);

#[derive(Component)]
pub struct OutlineMaskCamera;

#[derive(Component)]
pub struct OutlineOverlayCamera;

#[derive(Component)]
pub struct OutlineOverlayQuad;

#[derive(Component)]
pub struct OutlineMirror {
    pub source: Entity,
}

#[derive(Resource)]
pub struct OutlineRig {
    pub mask_image: Handle<Image>,
    pub composite_mat: Handle<OutlineCompositeMaterial>,
    pub mask_mat_solid: Handle<OutlineMaskMaterial>,
    pub mask_mat_section: Handle<OutlineMaskMaterial>,
    last_section_vec: Vec4,
    last_mask_size: UVec2,
    last_selection: Option<OutlineSelectionKey>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct OutlineSelectionKey {
    hit: HoveredPartHit,
    mesh_rev: u64,
    cutaway: bool,
}

type OutlineWorldCamQuery<'w, 's> = Query<
    'w,
    's,
    (&'static Camera, &'static Transform, &'static Projection),
    (
        With<WorldCamera>,
        Without<OutlineMaskCamera>,
        Without<OutlineOverlayCamera>,
        Without<PartInstance>,
        Without<OutlineMirror>,
    ),
>;

type OutlineMaskCamQuery<'w, 's> = Query<
    'w,
    's,
    (&'static mut Camera, &'static mut Transform, &'static mut Projection),
    (
        With<OutlineMaskCamera>,
        Without<WorldCamera>,
        Without<OutlineOverlayCamera>,
        Without<PartInstance>,
        Without<OutlineMirror>,
    ),
>;

type OutlineOverlayCamQuery<'w, 's> = Query<
    'w,
    's,
    &'static mut Camera,
    (
        With<OutlineOverlayCamera>,
        Without<WorldCamera>,
        Without<OutlineMaskCamera>,
        Without<PartInstance>,
        Without<OutlineMirror>,
    ),
>;

type OutlinePartQuery<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        &'static PartInstance,
        &'static Mesh3d,
        &'static MeshMaterial3d<ActuatorSectionMaterial>,
        &'static Transform,
        &'static Visibility,
    ),
    (
        With<PartInstance>,
        Without<WorldCamera>,
        Without<OutlineMaskCamera>,
        Without<OutlineOverlayCamera>,
        Without<OutlineMirror>,
    ),
>;

type OutlineMirrorQuery<'w, 's> = Query<
    'w,
    's,
    (
        Entity,
        &'static OutlineMirror,
        &'static mut Transform,
        &'static mut Visibility,
    ),
    (
        With<OutlineMirror>,
        Without<PartInstance>,
        Without<WorldCamera>,
        Without<OutlineMaskCamera>,
        Without<OutlineOverlayCamera>,
    ),
>;

/// Spawn the offscreen silhouette mask camera (`order: -1`) and fullscreen composite overlay
/// (`order: 1`, strictly between `WorldCamera` at `0` and `PrimaryEguiContext` at `2`).
pub fn spawn_outline_rig(
    commands: &mut Commands,
    images: &mut Assets<Image>,
    meshes: &mut Assets<Mesh>,
    mask_materials: &mut Assets<OutlineMaskMaterial>,
    composite_materials: &mut Assets<OutlineCompositeMaterial>,
) {
    let init_size = UVec2::new(64, 64);
    let mask_image = images.add(Image::new_target_texture(
        init_size.x,
        init_size.y,
        TextureFormat::Rgba8Unorm,
        None,
    ));

    let mask_mat_solid = mask_materials.add(OutlineMaskMaterial {
        section_cut: SectionCutSpec::disabled().to_vec4(),
    });
    let mask_mat_section = mask_materials.add(OutlineMaskMaterial {
        section_cut: SectionCutSpec::disabled().to_vec4(),
    });

    let composite_mat = composite_materials.add(OutlineCompositeMaterial {
        uniform: OutlineCompositeUniform {
            params: Vec4::new(0.0, 0.0, OUTLINE_RADIUS_LOGICAL_PX, 0.0),
            color: OUTLINE_COLOR_SRGB.to_linear(),
        },
        mask_texture: mask_image.clone(),
    });

    commands.insert_resource(OutlineRig {
        mask_image: mask_image.clone(),
        composite_mat: composite_mat.clone(),
        mask_mat_solid,
        mask_mat_section,
        last_section_vec: Vec4::ZERO,
        last_mask_size: init_size,
        last_selection: None,
    });

    commands.spawn((
        OutlineMaskCamera,
        Camera3d::default(),
        Projection::Perspective(PerspectiveProjection {
            near: 0.008,
            far: 15.0,
            ..default()
        }),
        RenderLayers::layer(OUTLINE_MASK_LAYER),
        Msaa::Off,
        Tonemapping::None,
        RenderTarget::Image(mask_image.into()),
        Camera {
            order: -1,
            is_active: false,
            clear_color: ClearColorConfig::Custom(Color::BLACK),
            ..default()
        },
        Transform::default(),
    ));

    commands.spawn((
        OutlineOverlayCamera,
        Camera2d,
        RenderLayers::layer(OUTLINE_OVERLAY_LAYER),
        Msaa::Off,
        Tonemapping::None,
        Camera {
            order: 1,
            is_active: false,
            output_mode: CameraOutputMode::Write {
                blend_state: Some(BlendState::ALPHA_BLENDING),
                clear_color: ClearColorConfig::None,
            },
            clear_color: ClearColorConfig::Custom(Color::NONE),
            ..default()
        },
    ));

    commands.spawn((
        OutlineOverlayQuad,
        Mesh2d(meshes.add(Rectangle::new(100_000.0, 100_000.0))),
        MeshMaterial2d(composite_mat),
        RenderLayers::layer(OUTLINE_OVERLAY_LAYER),
        Transform::default(),
    ));
}

/// Group instances to match the component info card in `stage_hud::describe_hovered_part`.
pub fn hovered_hit_matches_instance(inst: &PartInstance, hit: HoveredPartHit) -> bool {
    if inst.role != hit.role {
        return false;
    }
    match hit.role {
        PartRole::PlanetGear => inst.planet_index == hit.planet_index,
        PartRole::CopperWindings => inst.winding_phase == hit.winding_phase,
        _ => true,
    }
}

fn deactivate_outline(
    commands: &mut Commands,
    rig: &mut OutlineRig,
    mask_cam: &mut Camera,
    overlay_cam: &mut Camera,
    mirror_q: &OutlineMirrorQuery<'_, '_>,
) {
    if mask_cam.is_active {
        mask_cam.is_active = false;
    }
    if overlay_cam.is_active {
        overlay_cam.is_active = false;
    }
    if rig.last_selection.is_some() {
        for (entity, _, _, _) in mirror_q.iter() {
            commands.entity(entity).despawn();
        }
        rig.last_selection = None;
    }
}

#[allow(clippy::too_many_arguments)]
pub fn sync_hover_outline_system(
    mut commands: Commands,
    studio: Res<StudioState>,
    mut rig: ResMut<OutlineRig>,
    window: Single<&Window, With<PrimaryWindow>>,
    world_cam_q: OutlineWorldCamQuery<'_, '_>,
    mut mask_cam_q: OutlineMaskCamQuery<'_, '_>,
    mut overlay_cam_q: OutlineOverlayCamQuery<'_, '_>,
    part_q: OutlinePartQuery<'_, '_>,
    mut mirror_q: OutlineMirrorQuery<'_, '_>,
    src_materials: Res<Assets<ActuatorSectionMaterial>>,
    mut mask_materials: ResMut<Assets<OutlineMaskMaterial>>,
    mut composite_materials: ResMut<Assets<OutlineCompositeMaterial>>,
    mut images: ResMut<Assets<Image>>,
) {
    let Ok((mut mask_cam, mut mask_tf, mut mask_proj)) = mask_cam_q.single_mut() else {
        return;
    };
    let Ok(mut overlay_cam) = overlay_cam_q.single_mut() else {
        return;
    };
    let Ok((world_cam, world_tf, world_proj)) = world_cam_q.single() else {
        deactivate_outline(
            &mut commands,
            &mut rig,
            &mut mask_cam,
            &mut overlay_cam,
            &mirror_q,
        );
        return;
    };

    // Only highlight when enabled, inactive/paused, world camera is active, and a part is hovered.
    let active_hit = if studio.show_outline
        && !studio.testbench.playing
        && studio.reset_transition.is_none()
        && world_cam.is_active
    {
        studio.hovered_hit
    } else {
        None
    };

    let (Some(hit), Some(world_vp)) = (active_hit, world_cam.viewport.as_ref()) else {
        deactivate_outline(
            &mut commands,
            &mut rig,
            &mut mask_cam,
            &mut overlay_cam,
            &mirror_q,
        );
        return;
    };

    if world_vp.physical_size.x < 2 || world_vp.physical_size.y < 2 {
        deactivate_outline(
            &mut commands,
            &mut rig,
            &mut mask_cam,
            &mut overlay_cam,
            &mirror_q,
        );
        return;
    }

    // 1. Keep offscreen mask target dimensions matched 1:1 with the 3D stage physical viewport.
    if rig.last_mask_size != world_vp.physical_size {
        if let Some(mut img) = images.get_mut(&rig.mask_image) {
            img.resize(Extent3d {
                width: world_vp.physical_size.x,
                height: world_vp.physical_size.y,
                depth_or_array_layers: 1,
            });
        }
        rig.last_mask_size = world_vp.physical_size;
    }

    // 2. Keep overlay uniform viewport origin + DPI-scaled thickness up to date.
    let radius_px = (OUTLINE_RADIUS_LOGICAL_PX * window.scale_factor()).clamp(1.5, 6.0);
    let next_params = Vec4::new(
        world_vp.physical_position.x as f32,
        world_vp.physical_position.y as f32,
        radius_px,
        0.0,
    );
    if let Some(mut comp) = composite_materials.get_mut(&rig.composite_mat)
        && comp.uniform.params != next_params
    {
        comp.uniform.params = next_params;
    }

    // 3. Keep cutaway section-cut parameters in sync with the active RotorBell material.
    let section_spec = SectionCutSpec::for_rotor(&studio.design, &studio.validation.cots, studio.cutaway);
    let section_vec = section_spec.to_vec4();
    if rig.last_section_vec != section_vec {
        if let Some(mut m) = mask_materials.get_mut(&rig.mask_mat_section) {
            m.section_cut = section_vec;
        }
        rig.last_section_vec = section_vec;
    }

    // 4. Mirror WorldCamera transform/projection onto OutlineMaskCamera & viewport onto Overlay.
    *mask_tf = *world_tf;
    *mask_proj = world_proj.clone();
    mask_cam.viewport = None;
    mask_cam.is_active = true;

    let overlay_vp_changed = overlay_cam.viewport.as_ref().is_none_or(|vp| {
        vp.physical_position != world_vp.physical_position
            || vp.physical_size != world_vp.physical_size
    });
    if overlay_vp_changed {
        overlay_cam.viewport = Some(Viewport {
            physical_position: world_vp.physical_position,
            physical_size: world_vp.physical_size,
            ..default()
        });
    }
    overlay_cam.is_active = true;

    // 5. Rebuild mirror entities on selection/mesh/cutaway change, otherwise sync transforms in-place.
    let selection_key = OutlineSelectionKey {
        hit,
        mesh_rev: studio.mesh_rev,
        cutaway: studio.cutaway,
    };
    if rig.last_selection != Some(selection_key) {
        for (entity, _, _, _) in mirror_q.iter() {
            commands.entity(entity).despawn();
        }
        for (src_entity, inst, mesh3d, mat3d, tf, vis) in part_q.iter() {
            if !hovered_hit_matches_instance(inst, hit) {
                continue;
            }
            let uses_section = src_materials
                .get(&mat3d.0)
                .is_some_and(|m| m.extension.params.x > 0.5);
            let mask_mat = if uses_section {
                rig.mask_mat_section.clone()
            } else {
                rig.mask_mat_solid.clone()
            };
            commands.spawn((
                OutlineMirror { source: src_entity },
                Mesh3d(mesh3d.0.clone()),
                MeshMaterial3d(mask_mat),
                RenderLayers::layer(OUTLINE_MASK_LAYER),
                NotShadowCaster,
                *tf,
                *vis,
            ));
        }
        rig.last_selection = Some(selection_key);
    } else {
        for (mirror_entity, mirror, mut tf, mut vis) in mirror_q.iter_mut() {
            if let Ok((_, _, _, _, src_tf, src_vis)) = part_q.get(mirror.source) {
                if *tf != *src_tf {
                    *tf = *src_tf;
                }
                if *vis != *src_vis {
                    *vis = *src_vis;
                }
            } else {
                commands.entity(mirror_entity).despawn();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dummy_inst(
        role: PartRole,
        planet_index: Option<u32>,
        winding_phase: Option<u8>,
    ) -> PartInstance {
        PartInstance {
            role,
            attach_role: None,
            planet_index,
            winding_phase,
            base_pbr: ([0.5, 0.5, 0.5, 1.0], 0.5, 0.5),
            uses_structural_material: false,
            xray_alpha: None,
            xray_bias_step: 0,
        }
    }

    #[test]
    fn planet_gear_outline_matches_individual_index() {
        let hit = HoveredPartHit {
            role: PartRole::PlanetGear,
            planet_index: Some(1),
            winding_phase: None,
        };
        assert!(!hovered_hit_matches_instance(
            &dummy_inst(PartRole::PlanetGear, Some(0), None),
            hit
        ));
        assert!(hovered_hit_matches_instance(
            &dummy_inst(PartRole::PlanetGear, Some(1), None),
            hit
        ));
        assert!(!hovered_hit_matches_instance(
            &dummy_inst(PartRole::SunGear, None, None),
            hit
        ));
    }

    #[test]
    fn copper_windings_outline_matches_phase() {
        let hit = HoveredPartHit {
            role: PartRole::CopperWindings,
            planet_index: None,
            winding_phase: Some(2),
        };
        assert!(hovered_hit_matches_instance(
            &dummy_inst(PartRole::CopperWindings, None, Some(2)),
            hit
        ));
        assert!(!hovered_hit_matches_instance(
            &dummy_inst(PartRole::CopperWindings, None, Some(0)),
            hit
        ));
    }

    #[test]
    fn composite_parts_outline_all_submeshes_together() {
        let mag_hit = HoveredPartHit {
            role: PartRole::MagnetPoles,
            planet_index: None,
            winding_phase: None,
        };
        assert!(hovered_hit_matches_instance(
            &dummy_inst(PartRole::MagnetPoles, None, None),
            mag_hit
        ));

        let rotor_hit = HoveredPartHit {
            role: PartRole::RotorBell,
            planet_index: None,
            winding_phase: None,
        };
        assert!(hovered_hit_matches_instance(
            &dummy_inst(PartRole::RotorBell, None, None),
            rotor_hit
        ));
    }

    #[test]
    fn outline_system_has_no_ecs_query_conflicts() {
        let mut world = World::new();
        world.init_resource::<StudioState>();
        world.init_resource::<Assets<Image>>();
        world.init_resource::<Assets<Mesh>>();
        world.init_resource::<Assets<ActuatorSectionMaterial>>();
        world.init_resource::<Assets<OutlineMaskMaterial>>();
        world.init_resource::<Assets<OutlineCompositeMaterial>>();
        world.spawn((Window::default(), PrimaryWindow));

        let mut setup = Schedule::default();
        setup.add_systems(
            |mut commands: Commands,
             mut images: ResMut<Assets<Image>>,
             mut meshes: ResMut<Assets<Mesh>>,
             mut mask_mats: ResMut<Assets<OutlineMaskMaterial>>,
             mut comp_mats: ResMut<Assets<OutlineCompositeMaterial>>| {
                spawn_outline_rig(
                    &mut commands,
                    &mut images,
                    &mut meshes,
                    &mut mask_mats,
                    &mut comp_mats,
                );
            },
        );
        setup.run(&mut world);

        let mut schedule = Schedule::default();
        schedule.add_systems(sync_hover_outline_system);
        schedule
            .initialize(&mut world)
            .expect("sync_hover_outline_system must satisfy Bevy query disjointness");
        schedule.run(&mut world);
    }
}
