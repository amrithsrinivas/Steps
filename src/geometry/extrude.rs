use glam::Vec2;

use super::tri_mesh::TriMesh;

/// Generate a closed CCW circular polygon of `segments` points around the origin.
pub fn circle_contour(radius_mm: f32, segments: usize) -> Vec<Vec2> {
    let n = segments.max(8);
    (0..n)
        .map(|i| {
            let a = std::f32::consts::TAU * (i as f32) / (n as f32);
            Vec2::new(radius_mm * a.cos(), radius_mm * a.sin())
        })
        .collect()
}

/// Unwrap polar angles of a strictly CCW contour starting at `start_idx` so angles are non-decreasing.
fn unwrapped_angles_from(pts: &[Vec2], start_idx: usize, min_start_angle: f32) -> (Vec<Vec2>, Vec<f32>) {
    let n = pts.len();
    let mut reordered = Vec::with_capacity(n + 1);
    let mut angles = Vec::with_capacity(n + 1);

    let first = pts[start_idx % n];
    let mut base_a = first.y.atan2(first.x);
    while base_a < min_start_angle - 1e-5 {
        base_a += std::f32::consts::TAU;
    }
    while base_a >= min_start_angle + std::f32::consts::TAU - 1e-5 {
        base_a -= std::f32::consts::TAU;
    }

    reordered.push(first);
    angles.push(base_a);

    let mut prev = base_a;
    for step in 1..n {
        let p = pts[(start_idx + step) % n];
        let mut a = p.y.atan2(p.x);
        while a < prev - 1e-5 {
            a += std::f32::consts::TAU;
        }
        if a < prev {
            a = prev;
        }
        reordered.push(p);
        angles.push(a);
        prev = a;
    }

    reordered.push(first);
    angles.push(base_a + std::f32::consts::TAU);
    (reordered, angles)
}

/// Extrude an annular region between two CCW star-shaped contours (`outer` outside `inner`)
/// from `z0` to `z1` along Z, with optional helical `twist_rad` over the full height.
pub fn extrude_annular_contour(
    outer: &[Vec2],
    inner: &[Vec2],
    z0: f32,
    z1: f32,
    twist_rad: f32,
    axial_slices: usize,
) -> TriMesh {
    assert!(outer.len() >= 3 && inner.len() >= 3);
    let slices = axial_slices.max(1);
    let n_out = outer.len();
    let n_in = inner.len();

    let o0 = outer[0].y.atan2(outer[0].x);
    let (out_pts, out_ang) = unwrapped_angles_from(outer, 0, o0);

    // Pick inner starting vertex with angle closest >= o0
    let mut best_in_start = 0;
    let mut best_diff = f32::INFINITY;
    for (idx, p) in inner.iter().enumerate() {
        let mut a = p.y.atan2(p.x) - o0;
        while a < 0.0 {
            a += std::f32::consts::TAU;
        }
        if a < best_diff {
            best_diff = a;
            best_in_start = idx;
        }
    }
    let (in_pts, in_ang) = unwrapped_angles_from(inner, best_in_start, o0);

    let mut positions = Vec::with_capacity((slices + 1) * (n_out + n_in));
    let mut indices = Vec::new();

    // Generate rings for each axial slice
    let ring_stride = n_out + n_in;
    for s in 0..=slices {
        let t = s as f32 / slices as f32;
        let z = z0 + (z1 - z0) * t;
        let tw = twist_rad * t;
        let (sin_t, cos_t) = tw.sin_cos();

        for p in &out_pts[..n_out] {
            positions.push([p.x * cos_t - p.y * sin_t, p.x * sin_t + p.y * cos_t, z]);
        }
        for p in &in_pts[..n_in] {
            positions.push([p.x * cos_t - p.y * sin_t, p.x * sin_t + p.y * cos_t, z]);
        }
    }

    let out_idx = |s: usize, k: usize| -> u32 { (s * ring_stride + (k % n_out)) as u32 };
    let in_idx = |s: usize, k: usize| -> u32 { (s * ring_stride + n_out + (k % n_in)) as u32 };

    // Outer & inner side walls
    for s in 0..slices {
        for k in 0..n_out {
            let a = out_idx(s, k);
            let b = out_idx(s, k + 1);
            let c = out_idx(s + 1, k + 1);
            let d = out_idx(s + 1, k);
            indices.push([a, b, c]);
            indices.push([a, c, d]);
        }
        for k in 0..n_in {
            let a = in_idx(s, k);
            let b = in_idx(s, k + 1);
            let c = in_idx(s + 1, k + 1);
            let d = in_idx(s + 1, k);
            indices.push([a, c, b]);
            indices.push([a, d, c]);
        }
    }

    // Two-pointer annular triangulation for bottom (s = 0) and top (s = slices) caps
    let mut oi = 0usize;
    let mut ii = 0usize;
    while oi < n_out || ii < n_in {
        let advance_outer = if oi == n_out {
            false
        } else if ii == n_in {
            true
        } else {
            out_ang[oi + 1] <= in_ang[ii + 1]
        };

        if advance_outer {
            // Top cap (+Z): (o_curr, o_next, i_curr)
            indices.push([
                out_idx(slices, oi),
                out_idx(slices, oi + 1),
                in_idx(slices, ii),
            ]);
            // Bottom cap (-Z)
            indices.push([out_idx(0, oi), in_idx(0, ii), out_idx(0, oi + 1)]);
            oi += 1;
        } else {
            // Top cap (+Z): (o_curr, i_next, i_curr)
            indices.push([
                out_idx(slices, oi),
                in_idx(slices, ii + 1),
                in_idx(slices, ii),
            ]);
            // Bottom cap (-Z)
            indices.push([out_idx(0, oi), in_idx(0, ii), in_idx(0, ii + 1)]);
            ii += 1;
        }
    }

    TriMesh::new(positions, indices)
}

/// Slice a CCW closed contour around the origin to the angular arc `[0, arc_rad]`,
/// returning open polylines ordered from angle 0 to `arc_rad`.
fn slice_contour_arc(pts: &[Vec2], arc_rad: f32) -> Vec<Vec2> {
    let n = pts.len();
    let (_, angs) = unwrapped_angles_from(pts, 0, 0.0);

    // Sample polar radius by intersecting ray angle theta with polygon segments
    let sample_at_angle = |theta: f32| -> Vec2 {
        let target_dir = Vec2::new(theta.cos(), theta.sin());
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            let det = target_dir.x * (b.y - a.y) - target_dir.y * (b.x - a.x);
            if det.abs() < 1e-8 {
                continue;
            }
            // target_dir * r = a + u * (b - a) => u * (b-a) - r * target_dir = -a
            let u = (target_dir.x * (-a.y) - target_dir.y * (-a.x)) / -det;
            let r = (a.x * (b.y - a.y) - a.y * (b.x - a.x)) / det;
            if (-1e-4..=1.0 + 1e-4).contains(&u) && r > 0.0 {
                return target_dir * r;
            }
        }
        // Fallback nearest point
        let r = pts[0].length();
        target_dir * r
    };

    let mut out = Vec::new();
    out.push(sample_at_angle(0.0));

    // Collect vertices strictly inside (0, arc_rad) in unwrapped order
    let mut interior: Vec<(f32, Vec2)> = Vec::new();
    for i in 0..n {
        let mut a = angs[i];
        while a < 0.0 {
            a += std::f32::consts::TAU;
        }
        while a >= std::f32::consts::TAU {
            a -= std::f32::consts::TAU;
        }
        if a > 1e-4 && a < arc_rad - 1e-4 {
            interior.push((a, pts[i]));
        }
    }
    interior.sort_by(|x, y| x.0.total_cmp(&y.0));
    for (_, p) in interior {
        if out.last().is_none_or(|prev| prev.distance(p) > 1e-4) {
            out.push(p);
        }
    }

    let end_pt = sample_at_angle(arc_rad);
    if out.last().is_none_or(|prev| prev.distance(end_pt) > 1e-4) {
        out.push(end_pt);
    }
    out
}

/// Extrude an annular sector from `0` to `arc_deg` (or full 360 if `arc_deg >= 359.5`)
/// with watertight cutaway end walls when `arc_deg < 359.5`.
pub fn extrude_annular_cutaway(
    outer: &[Vec2],
    inner: &[Vec2],
    z0: f32,
    z1: f32,
    arc_deg: f32,
) -> TriMesh {
    if arc_deg >= 359.5 {
        return extrude_annular_contour(outer, inner, z0, z1, 0.0, 1);
    }

    let arc_rad = arc_deg.clamp(30.0, 350.0).to_radians();
    let out_arc = slice_contour_arc(outer, arc_rad);
    let in_arc = slice_contour_arc(inner, arc_rad);

    let n_out = out_arc.len();
    let n_in = in_arc.len();
    let out_ang: Vec<f32> = out_arc
        .iter()
        .enumerate()
        .map(|(i, p)| {
            if i == 0 {
                0.0
            } else if i + 1 == n_out {
                arc_rad
            } else {
                let mut a = p.y.atan2(p.x);
                if a < 0.0 {
                    a += std::f32::consts::TAU;
                }
                a
            }
        })
        .collect();
    let in_ang: Vec<f32> = in_arc
        .iter()
        .enumerate()
        .map(|(i, p)| {
            if i == 0 {
                0.0
            } else if i + 1 == n_in {
                arc_rad
            } else {
                let mut a = p.y.atan2(p.x);
                if a < 0.0 {
                    a += std::f32::consts::TAU;
                }
                a
            }
        })
        .collect();

    let stride = n_out + n_in;
    let mut positions = Vec::with_capacity(stride * 2);
    for z in [z0, z1] {
        for p in &out_arc {
            positions.push([p.x, p.y, z]);
        }
        for p in &in_arc {
            positions.push([p.x, p.y, z]);
        }
    }

    let out_i = |s: usize, k: usize| -> u32 { (s * stride + k) as u32 };
    let in_i = |s: usize, k: usize| -> u32 { (s * stride + n_out + k) as u32 };

    let mut indices = Vec::new();

    // Outer arc wall
    for k in 0..(n_out - 1) {
        let a = out_i(0, k);
        let b = out_i(0, k + 1);
        let c = out_i(1, k + 1);
        let d = out_i(1, k);
        indices.push([a, b, c]);
        indices.push([a, c, d]);
    }

    // Inner arc wall
    for k in 0..(n_in - 1) {
        let a = in_i(0, k);
        let b = in_i(0, k + 1);
        let c = in_i(1, k + 1);
        let d = in_i(1, k);
        indices.push([a, c, b]);
        indices.push([a, d, c]);
    }

    // Cut wall at angle 0 (normal -Y)
    indices.push([in_i(0, 0), out_i(0, 0), out_i(1, 0)]);
    indices.push([in_i(0, 0), out_i(1, 0), in_i(1, 0)]);

    // Cut wall at angle arc_rad (normal +theta)
    indices.push([
        out_i(0, n_out - 1),
        in_i(0, n_in - 1),
        in_i(1, n_in - 1),
    ]);
    indices.push([
        out_i(0, n_out - 1),
        in_i(1, n_in - 1),
        out_i(1, n_out - 1),
    ]);

    // Top and bottom annular sector caps
    let mut oi = 0usize;
    let mut ii = 0usize;
    while oi < n_out - 1 || ii < n_in - 1 {
        let adv_out = if oi == n_out - 1 {
            false
        } else if ii == n_in - 1 {
            true
        } else {
            out_ang[oi + 1] <= in_ang[ii + 1]
        };

        if adv_out {
            indices.push([out_i(1, oi), out_i(1, oi + 1), in_i(1, ii)]);
            indices.push([out_i(0, oi), in_i(0, ii), out_i(0, oi + 1)]);
            oi += 1;
        } else {
            indices.push([out_i(1, oi), in_i(1, ii + 1), in_i(1, ii)]);
            indices.push([out_i(0, oi), in_i(0, ii), in_i(0, ii + 1)]);
            ii += 1;
        }
    }

    TriMesh::new(positions, indices)
}

/// Revolve a closed, CCW 2D cross-section polygon `profile_rz` (each point `(r_mm, z_mm)` with `r > 0`)
/// around the Z-axis. If `arc_deg < 359.5`, produces a watertight cutaway solid with capped cross-sections.
pub fn revolve_profile_rz(profile_rz: &[(f32, f32)], segments: usize, arc_deg: f32) -> TriMesh {
    assert!(profile_rz.len() >= 3);
    let m = profile_rz.len();
    let full = arc_deg >= 359.5;
    let segs = segments.max(12);
    let ring_count = if full { segs } else { segs + 1 };
    let arc_rad = if full {
        std::f32::consts::TAU
    } else {
        arc_deg.clamp(20.0, 350.0).to_radians()
    };

    let mut positions = Vec::with_capacity(ring_count * m);
    for s in 0..ring_count {
        let a = arc_rad * (s as f32) / (segs as f32);
        let (sin_a, cos_a) = a.sin_cos();
        for &(r, z) in profile_rz {
            positions.push([r * cos_a, r * sin_a, z]);
        }
    }

    let mut indices = Vec::new();
    for s in 0..segs {
        let s_next = if full { (s + 1) % segs } else { s + 1 };
        for j in 0..m {
            let j_next = (j + 1) % m;
            let a = (s * m + j) as u32;
            let b = (s * m + j_next) as u32;
            let c = (s_next * m + j_next) as u32;
            let d = (s_next * m + j) as u32;
            // Outward normal: (p_{s+1} - p_s) x (p_{j+1} - p_j)
            indices.push([a, d, c]);
            indices.push([a, c, b]);
        }
    }

    if !full {
        let cap_tris = ear_clip_2d(profile_rz);
        // Start face at theta = 0 (normal -Y): (a, b, c) CCW in (r, z) has +X x +Z = -Y
        for [i0, i1, i2] in &cap_tris {
            indices.push([*i0 as u32, *i1 as u32, *i2 as u32]);
        }
        // End face at theta = arc_rad (normal +theta): reverse winding
        let base = (segs * m) as u32;
        for [i0, i1, i2] in &cap_tris {
            indices.push([base + *i0 as u32, base + *i2 as u32, base + *i1 as u32]);
        }
    }

    TriMesh::new(positions, indices)
}

/// Simple ear-clipping triangulation for a CCW 2D polygon `(x, y)`.
fn ear_clip_2d(poly: &[(f32, f32)]) -> Vec<[usize; 3]> {
    let mut rem: Vec<usize> = (0..poly.len()).collect();
    let mut tris = Vec::with_capacity(poly.len().saturating_sub(2));

    let cross2 = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> f32 {
        (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
    };

    let point_in_tri = |p: (f32, f32), a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> bool {
        let c1 = cross2(a, b, p);
        let c2 = cross2(b, c, p);
        let c3 = cross2(c, a, p);
        c1 >= -1e-6 && c2 >= -1e-6 && c3 >= -1e-6
    };

    let mut guard = 0usize;
    while rem.len() > 3 && guard < poly.len() * poly.len() {
        let len = rem.len();
        let mut clipped = false;
        for i in 0..len {
            let prev = rem[(i + len - 1) % len];
            let curr = rem[i];
            let next = rem[(i + 1) % len];
            let (a, b, c) = (poly[prev], poly[curr], poly[next]);
            if cross2(a, b, c) <= 1e-6 {
                continue;
            }
            let contains_other = rem
                .iter()
                .any(|&idx| idx != prev && idx != curr && idx != next && point_in_tri(poly[idx], a, b, c));
            if !contains_other {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
        guard += 1;
    }

    if rem.len() == 3 {
        tris.push([rem[0], rem[1], rem[2]]);
    }
    tris
}

/// Generate a closed, watertight cylinder (no bore) centered at `(cx, cy)` from `z0` to `z1`.
pub fn solid_cylinder(cx: f32, cy: f32, radius_mm: f32, z0: f32, z1: f32, segments: usize) -> TriMesh {
    let n = segments.max(12);
    let mut positions = Vec::with_capacity(2 * n + 2);
    let mut indices = Vec::with_capacity(4 * n);

    for z in [z0, z1] {
        for i in 0..n {
            let a = std::f32::consts::TAU * (i as f32) / (n as f32);
            positions.push([cx + radius_mm * a.cos(), cy + radius_mm * a.sin(), z]);
        }
    }
    let bot_center = (2 * n) as u32;
    let top_center = (2 * n + 1) as u32;
    positions.push([cx, cy, z0]);
    positions.push([cx, cy, z1]);

    for i in 0..n {
        let next = (i + 1) % n;
        let b0 = i as u32;
        let b1 = next as u32;
        let t0 = (n + i) as u32;
        let t1 = (n + next) as u32;

        // Side quad
        indices.push([b0, b1, t1]);
        indices.push([b0, t1, t0]);
        // Bottom cap (-Z)
        indices.push([bot_center, b1, b0]);
        // Top cap (+Z)
        indices.push([top_center, t0, t1]);
    }

    TriMesh::new(positions, indices)
}

/// Generate a closed, watertight oriented box centered at `(cx, cy)` spanning `[z0, z1]`
/// rotated by `angle_rad` around the Z-axis.
pub fn solid_box(
    cx: f32,
    cy: f32,
    width_x: f32,
    depth_y: f32,
    z0: f32,
    z1: f32,
    angle_rad: f32,
) -> TriMesh {
    let hx = 0.5 * width_x.max(0.2);
    let hy = 0.5 * depth_y.max(0.2);
    let (s, c) = angle_rad.sin_cos();

    let local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)];
    let mut positions = Vec::with_capacity(8);
    for z in [z0, z1] {
        for &(lx, ly) in &local {
            positions.push([cx + lx * c - ly * s, cy + lx * s + ly * c, z]);
        }
    }

    // Bottom (0..3), Top (4..7) CCW viewed from outside
    let indices = vec![
        // Bottom (-Z)
        [0, 2, 1],
        [0, 3, 2],
        // Top (+Z)
        [4, 5, 6],
        [4, 6, 7],
        // Front (-Y local)
        [0, 1, 5],
        [0, 5, 4],
        // Right (+X local)
        [1, 2, 6],
        [1, 6, 5],
        // Back (+Y local)
        [2, 3, 7],
        [2, 7, 6],
        // Left (-X local)
        [3, 0, 4],
        [3, 4, 7],
    ];

    TriMesh::new(positions, indices)
}

/// Generate a clean, curved, watertight annular sector block spanning `[0, arc_deg]`
/// between `r_in_mm` and `r_out_mm` from `z0` to `z1`, subdivided along the arc by `arc_steps`.
pub fn sector_arc_block(
    r_in_mm: f32,
    r_out_mm: f32,
    z0: f32,
    z1: f32,
    arc_deg: f32,
    arc_steps: usize,
) -> TriMesh {
    let steps = arc_steps.max(2);
    let arc_rad = arc_deg.clamp(0.5, 350.0).to_radians();
    let n = steps + 1;
    let mut positions = Vec::with_capacity(n * 4);

    for z in [z0, z1] {
        for i in 0..=steps {
            let a = arc_rad * (i as f32) / (steps as f32);
            let (s, c) = a.sin_cos();
            positions.push([r_out_mm * c, r_out_mm * s, z]);
        }
        for i in 0..=steps {
            let a = arc_rad * (i as f32) / (steps as f32);
            let (s, c) = a.sin_cos();
            positions.push([r_in_mm * c, r_in_mm * s, z]);
        }
    }

    let stride = 2 * n;
    let out_i = |layer: usize, k: usize| -> u32 { (layer * stride + k) as u32 };
    let in_i = |layer: usize, k: usize| -> u32 { (layer * stride + n + k) as u32 };

    let mut indices = Vec::with_capacity(steps * 8 + 4);
    for k in 0..steps {
        // Outer curved wall (+r)
        indices.push([out_i(0, k), out_i(0, k + 1), out_i(1, k + 1)]);
        indices.push([out_i(0, k), out_i(1, k + 1), out_i(1, k)]);
        // Inner curved wall (-r)
        indices.push([in_i(0, k), in_i(1, k + 1), in_i(0, k + 1)]);
        indices.push([in_i(0, k), in_i(1, k), in_i(1, k + 1)]);
        // Top cap (+Z)
        indices.push([out_i(1, k), out_i(1, k + 1), in_i(1, k + 1)]);
        indices.push([out_i(1, k), in_i(1, k + 1), in_i(1, k)]);
        // Bottom cap (-Z)
        indices.push([out_i(0, k), in_i(0, k + 1), out_i(0, k + 1)]);
        indices.push([out_i(0, k), in_i(0, k), in_i(0, k + 1)]);
    }

    // Cut cap at angle 0 (-Y)
    indices.push([in_i(0, 0), out_i(0, 0), out_i(1, 0)]);
    indices.push([in_i(0, 0), out_i(1, 0), in_i(1, 0)]);
    // Cut cap at angle arc_rad (+theta)
    indices.push([out_i(0, steps), in_i(0, steps), in_i(1, steps)]);
    indices.push([out_i(0, steps), in_i(1, steps), out_i(1, steps)]);

    TriMesh::new(positions, indices)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn annular_extrude_and_cutaway_are_watertight() {
        let outer = circle_contour(20.0, 48);
        let inner = circle_contour(10.0, 32);

        let full = extrude_annular_contour(&outer, &inner, 0.0, 10.0, 0.1, 4);
        let diag = full.verify_watertight().expect("full annulus watertight");
        let expected_vol = std::f64::consts::PI * (20.0_f64.powi(2) - 10.0_f64.powi(2)) * 10.0;
        assert!((diag.signed_volume_mm3 - expected_vol).abs() / expected_vol < 0.02);

        let cut = extrude_annular_cutaway(&outer, &inner, 0.0, 10.0, 220.0);
        cut.verify_watertight().expect("cutaway annulus watertight");
    }

    #[test]
    fn revolved_cutaway_and_cylinder_are_watertight() {
        let profile = vec![(10.0, 0.0), (15.0, 0.0), (15.0, 12.0), (12.0, 12.0), (12.0, 4.0), (10.0, 4.0)];
        let full = revolve_profile_rz(&profile, 36, 360.0);
        full.verify_watertight().expect("full revolve watertight");

        let cut = revolve_profile_rz(&profile, 36, 225.0);
        cut.verify_watertight().expect("cutaway revolve watertight");

        let cyl = solid_cylinder(5.0, -3.0, 4.0, 0.0, 8.0, 24);
        cyl.verify_watertight().expect("solid cylinder watertight");

        let bx = solid_box(2.0, 4.0, 6.0, 3.0, -1.0, 2.5, 0.4);
        bx.verify_watertight().expect("solid box watertight");

        let sec = sector_arc_block(20.0, 25.0, 0.0, 8.0, 7.2, 4);
        sec.verify_watertight().expect("sector arc block watertight");
    }
}
