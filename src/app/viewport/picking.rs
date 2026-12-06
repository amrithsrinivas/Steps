//! CPU ray-mesh hover picking with dirty-state early exit, rigid inverse transforms,
//! front-to-back AABB `tmin` sorting/pruning, and full `Indices::U16` + `Indices::U32` support.

use std::collections::HashMap;

use bevy::asset::AssetId;
use bevy::mesh::{Indices, VertexAttributeValues};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;

use crate::geometry::PartRole;

use super::super::material::SectionCutSpec;
use super::super::state::{HoveredPartHit, PartInstance, StudioState, UiViewportRect, WorldCamera};

#[derive(Clone, Copy, PartialEq)]
pub struct PickCacheKey {
    cursor: Vec2,
    rect_min_bits: [u32; 2],
    rect_size_bits: [u32; 2],
    fov_bits: u32,
    cam_pos: Vec3,
    cam_rot: Quat,
    explode_bits: u32,
    mesh_rev: u64,
    hidden_mask: u32,
    xray: bool,
    cutaway: bool,
}

const CHUNK_TRIS: usize = 64;

/// Cached broadphase + optional 64-triangle chunk AABBs for large meshes (`> 256` triangles).
pub struct MeshPickBounds {
    aabb: [Vec3; 2],
    chunk_aabbs: Vec<[Vec3; 2]>,
}

fn build_mesh_pick_bounds(verts: &[[f32; 3]], indices: &Indices) -> MeshPickBounds {
    let aabb = compute_mesh_aabb(verts);
    let n_tris = match indices {
        Indices::U16(v) => v.len() / 3,
        Indices::U32(v) => v.len() / 3,
    };
    if n_tris <= 256 {
        return MeshPickBounds {
            aabb,
            chunk_aabbs: Vec::new(),
        };
    }
    let n_chunks = n_tris.div_ceil(CHUNK_TRIS);
    let mut chunk_aabbs = Vec::with_capacity(n_chunks);
    match indices {
        Indices::U16(idx16) => {
            for chunk in idx16.chunks(CHUNK_TRIS * 3) {
                let mut bmin = Vec3::splat(f32::INFINITY);
                let mut bmax = Vec3::splat(f32::NEG_INFINITY);
                for &vi in chunk {
                    let v = Vec3::from_array(verts[vi as usize]);
                    bmin = bmin.min(v);
                    bmax = bmax.max(v);
                }
                chunk_aabbs.push([bmin - Vec3::splat(0.0002), bmax + Vec3::splat(0.0002)]);
            }
        }
        Indices::U32(idx32) => {
            for chunk in idx32.chunks(CHUNK_TRIS * 3) {
                let mut bmin = Vec3::splat(f32::INFINITY);
                let mut bmax = Vec3::splat(f32::NEG_INFINITY);
                for &vi in chunk {
                    let v = Vec3::from_array(verts[vi as usize]);
                    bmin = bmin.min(v);
                    bmax = bmax.max(v);
                }
                chunk_aabbs.push([bmin - Vec3::splat(0.0002), bmax + Vec3::splat(0.0002)]);
            }
        }
    }
    MeshPickBounds { aabb, chunk_aabbs }
}

fn hidden_parts_bitmask(studio: &StudioState) -> u32 {
    let mut mask = 0u32;
    for (i, role) in PartRole::ALL.iter().enumerate() {
        if !studio.is_part_visible(*role) {
            mask |= 1u32 << i;
        }
    }
    mask
}

/// Raycast the 3D scene from the live mouse cursor (handling regular, cutaway, X-ray, and
/// exploded views) to identify the hovered component for the Stage Inspector HUD.
#[allow(clippy::too_many_arguments)]
pub fn hover_part_picking_system(
    mut studio: ResMut<StudioState>,
    ui_rect: Res<UiViewportRect>,
    window: Single<&Window, With<PrimaryWindow>>,
    cam_q: Query<(&Transform, &Projection), With<WorldCamera>>,
    parts: Query<(&PartInstance, &Mesh3d, &Transform, &Visibility)>,
    meshes: Res<Assets<Mesh>>,
    mut bounds_cache: Local<HashMap<AssetId<Mesh>, MeshPickBounds>>,
    mut cached_mesh_rev: Local<u64>,
    mut last_pick_key: Local<Option<PickCacheKey>>,
) {
    if *cached_mesh_rev != studio.mesh_rev {
        bounds_cache.clear();
        *cached_mesh_rev = studio.mesh_rev;
        *last_pick_key = None;
    }

    if studio.testbench.playing || studio.reset_transition.is_some() {
        if studio.hovered_hit.is_some() {
            studio.hovered_hit = None;
            studio.hovered_part = None;
        }
        *last_pick_key = None;
        return;
    }

    let Some(cursor) = window.cursor_position() else {
        if studio.hovered_hit.is_some() {
            studio.hovered_hit = None;
            studio.hovered_part = None;
        }
        *last_pick_key = None;
        return;
    };
    let rect = ui_rect.logical_rect;
    if ui_rect.egui_capturing_pointer
        || rect.width() < 4.0
        || rect.height() < 4.0
        || !rect.contains(bevy_egui::egui::pos2(cursor.x, cursor.y))
    {
        if studio.hovered_hit.is_some() {
            studio.hovered_hit = None;
            studio.hovered_part = None;
        }
        *last_pick_key = None;
        return;
    }

    let Ok((cam_tf, cam_proj)) = cam_q.single() else {
        if studio.hovered_hit.is_some() {
            studio.hovered_hit = None;
            studio.hovered_part = None;
        }
        return;
    };

    let fov = match cam_proj {
        Projection::Perspective(p) => p.fov,
        _ => std::f32::consts::FRAC_PI_4,
    };

    let pick_key = PickCacheKey {
        cursor,
        rect_min_bits: [rect.min.x.to_bits(), rect.min.y.to_bits()],
        rect_size_bits: [rect.width().to_bits(), rect.height().to_bits()],
        fov_bits: fov.to_bits(),
        cam_pos: cam_tf.translation,
        cam_rot: cam_tf.rotation,
        explode_bits: studio.explode_factor.to_bits(),
        mesh_rev: studio.mesh_rev,
        hidden_mask: hidden_parts_bitmask(&studio),
        xray: studio.xray_housing,
        cutaway: studio.cutaway,
    };
    if *last_pick_key == Some(pick_key) {
        return;
    }
    *last_pick_key = Some(pick_key);

    let (world_orig, world_dir) = viewport_cursor_world_ray(
        Vec2::new(cursor.x, cursor.y),
        Vec2::new(rect.min.x, rect.min.y),
        Vec2::new(rect.width(), rect.height()),
        *cam_tf,
        fov,
    );

    let rotor_section_cut =
        SectionCutSpec::for_rotor(&studio.design, &studio.validation.cots, studio.cutaway);

    // Broadphase: rigid-inverse AABB slab test returning `tmin`, sorted front-to-back for early pruning
    struct Candidate<'a> {
        tmin: f32,
        is_xray: bool,
        inst: &'a PartInstance,
        mesh_id: AssetId<Mesh>,
        local_orig: Vec3,
        local_dir: Vec3,
        world_pos: Vec3,
        world_rot: Quat,
    }

    let mut candidates: Vec<Candidate<'_>> = Vec::with_capacity(24);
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
        let Some(VertexAttributeValues::Float32x3(verts)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            continue;
        };
        let Some(indices) = mesh.indices() else {
            continue;
        };
        if verts.is_empty() {
            continue;
        }

        let aabb = bounds_cache
            .entry(mesh3d.0.id())
            .or_insert_with(|| build_mesh_pick_bounds(verts, indices))
            .aabb;

        // Rigid transform inverse (all PartInstance transforms have scale == Vec3::ONE; skip identity)
        let (local_orig, local_dir) = if *tf == Transform::IDENTITY {
            (world_orig, world_dir)
        } else {
            let inv_rot = tf.rotation.conjugate();
            (inv_rot * (world_orig - tf.translation), inv_rot * world_dir)
        };

        let Some(tmin) = ray_intersects_aabb(local_orig, local_dir, aabb[0], aabb[1]) else {
            continue;
        };

        let is_xray = studio.xray_housing && inst.xray_alpha.is_some();
        candidates.push(Candidate {
            tmin,
            is_xray,
            inst,
            mesh_id: mesh3d.0.id(),
            local_orig,
            local_dir,
            world_pos: tf.translation,
            world_rot: tf.rotation,
        });
    }

    // Sort front-to-back (opaque candidates first, ascending by AABB entry distance tmin)
    candidates.sort_by(|a, b| a.is_xray.cmp(&b.is_xray).then(a.tmin.total_cmp(&b.tmin)));

    let mut best_opaque: Option<(f32, &PartInstance)> = None;
    let mut best_xray: Option<(f32, &PartInstance)> = None;

    for cand in &candidates {
        if !cand.is_xray {
            if let Some((best_t, _)) = best_opaque
                && cand.tmin >= best_t
            {
                break;
            }
        } else if best_opaque.is_some() {
            // In X-ray mode, any opaque internal hit wins over translucent outer shells
            break;
        } else if let Some((best_t, _)) = best_xray
            && cand.tmin >= best_t
        {
            break;
        }

        let Some(mesh) = meshes.get(cand.mesh_id) else {
            continue;
        };
        let Some(VertexAttributeValues::Float32x3(verts)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            continue;
        };
        let Some(indices) = mesh.indices() else {
            continue;
        };

        let mut min_t_local = match (cand.is_xray, best_opaque, best_xray) {
            (false, Some((t, _)), _) => t,
            (true, _, Some((t, _))) => t,
            _ => f32::INFINITY,
        };
        let mut hit_any = false;
        let cand_section = (cand.inst.role == PartRole::RotorBell && rotor_section_cut.enabled)
            .then_some(rotor_section_cut);
        let unclipped_hit = |t: f32| -> bool {
            let Some(sc) = cand_section else {
                return true;
            };
            let world_hit = cand.world_pos + cand.world_rot * (cand.local_orig + cand.local_dir * t);
            !sc.clips_world_point(world_hit)
        };
        let chunk_aabbs = bounds_cache
            .get(&cand.mesh_id)
            .map(|b| b.chunk_aabbs.as_slice())
            .unwrap_or(&[]);
        match indices {
            Indices::U16(idx16) => {
                if chunk_aabbs.is_empty() {
                    for tri in idx16.chunks_exact(3) {
                        let p0 = Vec3::from_array(verts[tri[0] as usize]);
                        let p1 = Vec3::from_array(verts[tri[1] as usize]);
                        let p2 = Vec3::from_array(verts[tri[2] as usize]);
                        if let Some(t) =
                            ray_triangle_front(cand.local_orig, cand.local_dir, p0, p1, p2)
                            && t < min_t_local
                            && unclipped_hit(t)
                        {
                            min_t_local = t;
                            hit_any = true;
                        }
                    }
                } else {
                    for (ci, chunk) in idx16.chunks(CHUNK_TRIS * 3).enumerate() {
                        if let Some(ca) = chunk_aabbs.get(ci) {
                            let Some(ct) =
                                ray_intersects_aabb(cand.local_orig, cand.local_dir, ca[0], ca[1])
                            else {
                                continue;
                            };
                            if ct >= min_t_local {
                                continue;
                            }
                        }
                        for tri in chunk.chunks_exact(3) {
                            let p0 = Vec3::from_array(verts[tri[0] as usize]);
                            let p1 = Vec3::from_array(verts[tri[1] as usize]);
                            let p2 = Vec3::from_array(verts[tri[2] as usize]);
                            if let Some(t) =
                                ray_triangle_front(cand.local_orig, cand.local_dir, p0, p1, p2)
                                && t < min_t_local
                                && unclipped_hit(t)
                            {
                                min_t_local = t;
                                hit_any = true;
                            }
                        }
                    }
                }
            }
            Indices::U32(idx32) => {
                if chunk_aabbs.is_empty() {
                    for tri in idx32.chunks_exact(3) {
                        let p0 = Vec3::from_array(verts[tri[0] as usize]);
                        let p1 = Vec3::from_array(verts[tri[1] as usize]);
                        let p2 = Vec3::from_array(verts[tri[2] as usize]);
                        if let Some(t) =
                            ray_triangle_front(cand.local_orig, cand.local_dir, p0, p1, p2)
                            && t < min_t_local
                            && unclipped_hit(t)
                        {
                            min_t_local = t;
                            hit_any = true;
                        }
                    }
                } else {
                    for (ci, chunk) in idx32.chunks(CHUNK_TRIS * 3).enumerate() {
                        if let Some(ca) = chunk_aabbs.get(ci) {
                            let Some(ct) =
                                ray_intersects_aabb(cand.local_orig, cand.local_dir, ca[0], ca[1])
                            else {
                                continue;
                            };
                            if ct >= min_t_local {
                                continue;
                            }
                        }
                        for tri in chunk.chunks_exact(3) {
                            let p0 = Vec3::from_array(verts[tri[0] as usize]);
                            let p1 = Vec3::from_array(verts[tri[1] as usize]);
                            let p2 = Vec3::from_array(verts[tri[2] as usize]);
                            if let Some(t) =
                                ray_triangle_front(cand.local_orig, cand.local_dir, p0, p1, p2)
                                && t < min_t_local
                                && unclipped_hit(t)
                            {
                                min_t_local = t;
                                hit_any = true;
                            }
                        }
                    }
                }
            }
        }
        if !hit_any {
            continue;
        }
        // Rigid transforms (unit scale, unit direction) preserve ray distance identically: world_t == min_t_local
        let world_t = min_t_local;

        if cand.is_xray {
            if best_xray.as_ref().is_none_or(|(t, _)| world_t < *t) {
                best_xray = Some((world_t, cand.inst));
            }
        } else if best_opaque.as_ref().is_none_or(|(t, _)| world_t < *t) {
            best_opaque = Some((world_t, cand.inst));
        }
    }

    // Bridge inter-pole airgaps on the rotating magnet ring using cached ActuatorEnvelope
    if let Some(mag_inst) = magnet_sample_inst
        && studio.is_part_visible(PartRole::MagnetPoles)
    {
        let env = &studio.validation.envelope;
        let explode_y_m = PartRole::MagnetPoles.explode_z_mm() * studio.explode_factor * 0.001;
        if let Some(t_mag) = ray_intersects_annulus_y(
            world_orig,
            world_dir,
            env.mag_ir * 0.001,
            env.mag_ro * 0.001,
            env.z_mag_bot * 0.001 + explode_y_m,
            env.z_mag_top * 0.001 + explode_y_m,
        ) && best_opaque.as_ref().is_none_or(|(t, _)| t_mag <= *t)
        {
            best_opaque = Some((t_mag, mag_inst));
        }
    }

    let next_hit = best_opaque.or(best_xray).map(|(_, inst)| HoveredPartHit {
        role: inst.role,
        planet_index: inst.planet_index,
        winding_phase: inst.winding_phase,
    });
    if studio.hovered_hit != next_hit {
        studio.hovered_hit = next_hit;
    }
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

/// Slab AABB intersection returning entry distance `Some(tmin)` for front-to-back pruning.
pub(crate) fn ray_intersects_aabb(orig: Vec3, dir: Vec3, bmin: Vec3, bmax: Vec3) -> Option<f32> {
    let mut tmin = 0.0_f32;
    let mut tmax = f32::INFINITY;
    for i in 0..3 {
        if dir[i].abs() < 1e-8 {
            if orig[i] < bmin[i] || orig[i] > bmax[i] {
                return None;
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
                return None;
            }
        }
    }
    Some(tmin)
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
        let hit = ray_triangle_front(orig, dir, a, b, c);
        assert!(hit.is_some_and(|t| (t - 1.0).abs() < 1e-4));
        assert!(ray_triangle_front(orig, dir, a, c, b).is_none());

        let t_aabb = ray_intersects_aabb(
            orig,
            dir,
            Vec3::new(-0.1, -0.1, -0.1),
            Vec3::new(0.1, 0.1, 0.1),
        );
        assert!(t_aabb.is_some_and(|t| (t - 0.9).abs() < 1e-4));

        let ann_hit = ray_intersects_annulus_y(
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Z,
            0.030,
            0.035,
            -0.010,
            0.010,
        );
        assert!(ann_hit.is_some_and(|t| (t - 0.065).abs() < 1e-4));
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
