use glam::Vec2;

use super::tri_mesh::TriMesh;

/// Counterbored or plain circular hole feature embedded in a planar Z-extruded slab `[z0, z1]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CounterboreHole2D {
    pub cx: f32,
    pub cy: f32,
    pub through_r: f32,
    pub cb_r: f32,
    pub cb_depth: f32,
    pub from_top: bool,
    pub segments: usize,
}

impl CounterboreHole2D {
    pub fn plain(cx: f32, cy: f32, radius_mm: f32, segments: usize) -> Self {
        Self {
            cx,
            cy,
            through_r: radius_mm,
            cb_r: radius_mm,
            cb_depth: 0.0,
            from_top: true,
            segments,
        }
    }
}

fn signed_area_2d(pts: &[Vec2]) -> f32 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f32;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += a.x * b.y - a.y * b.x;
    }
    0.5 * sum
}

fn sanitize_loop(pts: &[Vec2], want_ccw: bool) -> Vec<Vec2> {
    let mut cleaned: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if cleaned.last().is_none_or(|prev| prev.distance(p) > 1e-4) {
            cleaned.push(p);
        }
    }
    if cleaned.len() > 2 && cleaned.first().unwrap().distance(*cleaned.last().unwrap()) < 1e-4 {
        cleaned.pop();
    }
    if cleaned.len() >= 3 {
        let area = signed_area_2d(&cleaned);
        if (want_ccw && area < 0.0) || (!want_ccw && area > 0.0) {
            cleaned.reverse();
        }
    }
    cleaned
}

fn cw_circle_at(cx: f32, cy: f32, r: f32, segments: usize) -> Vec<Vec2> {
    let n = segments.max(8);
    (0..n)
        .map(|i| {
            let a = -std::f32::consts::TAU * (i as f32) / (n as f32);
            Vec2::new(cx + r * a.cos(), cy + r * a.sin())
        })
        .collect()
}

fn earcut_polygon_with_holes(outer_ccw: &[Vec2], holes_cw: &[Vec<Vec2>]) -> (Vec<Vec2>, Vec<std::ops::Range<usize>>, Vec<[usize; 3]>) {
    let total_pts: usize = outer_ccw.len() + holes_cw.iter().map(|h| h.len()).sum::<usize>();
    let mut pts_2d = Vec::with_capacity(total_pts);
    let mut flat = Vec::with_capacity(total_pts * 2);
    let mut loops = Vec::with_capacity(1 + holes_cw.len());
    let mut hole_indices = Vec::with_capacity(holes_cw.len());

    let o_start = pts_2d.len();
    for &p in outer_ccw {
        pts_2d.push(p);
        flat.push(p.x as f64);
        flat.push(p.y as f64);
    }
    loops.push(o_start..pts_2d.len());

    for h in holes_cw {
        if h.len() < 3 {
            continue;
        }
        let h_start = pts_2d.len();
        hole_indices.push(h_start);
        for &p in h {
            pts_2d.push(p);
            flat.push(p.x as f64);
            flat.push(p.y as f64);
        }
        loops.push(h_start..pts_2d.len());
    }

    let raw_tris = earcutr::earcut(&flat, &hole_indices, 2).unwrap_or_default();
    let mut tris = Vec::with_capacity(raw_tris.len() / 3);
    for tri in raw_tris.chunks_exact(3) {
        let (a, mut b, mut c) = (tri[0], tri[1], tri[2]);
        if a == b || b == c || c == a {
            continue;
        }
        let area2 = (pts_2d[b] - pts_2d[a]).perp_dot(pts_2d[c] - pts_2d[a]);
        if area2 < 0.0 {
            std::mem::swap(&mut b, &mut c);
        }
        tris.push([a, b, c]);
    }
    (pts_2d, loops, tris)
}

/// Extrude an arbitrary planar outer contour with N arbitrary interior hole loops along Z `[z0, z1]`,
/// with optional helical twist across `axial_slices`. Watertight and strictly 2-manifold.
pub fn extrude_multi_hole_region(
    outer: &[Vec2],
    holes: &[Vec<Vec2>],
    z0: f32,
    z1: f32,
    twist_rad: f32,
    axial_slices: usize,
) -> TriMesh {
    let outer_ccw = sanitize_loop(outer, true);
    let holes_cw: Vec<Vec<Vec2>> = holes
        .iter()
        .map(|h| sanitize_loop(h, false))
        .filter(|h| h.len() >= 3)
        .collect();
    if outer_ccw.len() < 3 {
        return TriMesh::empty();
    }

    let (pts_2d, loops, cap_tris) = earcut_polygon_with_holes(&outer_ccw, &holes_cw);
    let n2d = pts_2d.len();
    let slices = axial_slices.max(1);

    let mut positions = Vec::with_capacity((slices + 1) * n2d);
    for s in 0..=slices {
        let t = s as f32 / slices as f32;
        let z = z0 + (z1 - z0) * t;
        let (st, ct) = (twist_rad * t).sin_cos();
        for p in &pts_2d {
            positions.push([p.x * ct - p.y * st, p.x * st + p.y * ct, z]);
        }
    }

    let mut indices = Vec::with_capacity(cap_tris.len() * 2 + slices * n2d * 2);
    for lp in &loops {
        let len = lp.end - lp.start;
        for k in 0..len {
            let u = lp.start + k;
            let v = lp.start + (k + 1) % len;
            for s in 0..slices {
                let b0 = (s * n2d + u) as u32;
                let b1 = (s * n2d + v) as u32;
                let t1 = ((s + 1) * n2d + v) as u32;
                let t0 = ((s + 1) * n2d + u) as u32;
                indices.push([b0, b1, t1]);
                indices.push([b0, t1, t0]);
            }
        }
    }

    let top_base = (slices * n2d) as u32;
    for &[a, b, c] in &cap_tris {
        indices.push([top_base + a as u32, top_base + b as u32, top_base + c as u32]);
        indices.push([a as u32, c as u32, b as u32]);
    }

    TriMesh::new(positions, indices)
}

/// Extrude a planar slab `[z0, z1]` with arbitrary through-holes and optional stepped counterbore
/// pockets (from `+Z` top or `-Z` bottom) as a single zero-overlap, 2-manifold watertight `TriMesh`.
pub fn extrude_counterbored_slab(
    outer: &[Vec2],
    plain_holes: &[Vec<Vec2>],
    counterbores: &[CounterboreHole2D],
    z0: f32,
    z1: f32,
) -> TriMesh {
    let dz = z1 - z0;
    let has_steps = counterbores.iter().any(|c| {
        c.cb_r > c.through_r + 0.05 && c.cb_depth > 0.05 && c.cb_depth < dz - 0.1
    });
    if !has_steps {
        let mut all_holes: Vec<Vec<Vec2>> = plain_holes.to_vec();
        for c in counterbores {
            all_holes.push(cw_circle_at(c.cx, c.cy, c.through_r, c.segments));
        }
        return extrude_multi_hole_region(outer, &all_holes, z0, z1, 0.0, 1);
    }

    let outer_ccw = sanitize_loop(outer, true);
    let plain_cw: Vec<Vec<Vec2>> = plain_holes
        .iter()
        .map(|h| sanitize_loop(h, false))
        .filter(|h| h.len() >= 3)
        .collect();

    let mut top_holes_cw = plain_cw.clone();
    let mut bot_holes_cw = plain_cw.clone();

    #[derive(Clone)]
    struct CbGeom {
        segs: usize,
        from_top: bool,
        z_step: f32,
        cb_pts: Vec<Vec2>,
        th_pts: Vec<Vec2>,
        top_loop_idx: usize,
        bot_loop_idx: usize,
    }

    let mut cb_geoms = Vec::with_capacity(counterbores.len());
    for c in counterbores {
        let segs = c.segments.max(8);
        let stepped = c.cb_r > c.through_r + 0.05 && c.cb_depth > 0.05 && c.cb_depth < dz - 0.1;
        if !stepped {
            let ring = cw_circle_at(c.cx, c.cy, c.through_r, segs);
            top_holes_cw.push(ring.clone());
            bot_holes_cw.push(ring);
        } else {
            let cb_ring = cw_circle_at(c.cx, c.cy, c.cb_r, segs);
            let th_ring = cw_circle_at(c.cx, c.cy, c.through_r, segs);
            let top_loop_idx = top_holes_cw.len();
            let bot_loop_idx = bot_holes_cw.len();
            if c.from_top {
                top_holes_cw.push(cb_ring.clone());
                bot_holes_cw.push(th_ring.clone());
            } else {
                top_holes_cw.push(th_ring.clone());
                bot_holes_cw.push(cb_ring.clone());
            }
            let z_step = if c.from_top {
                z1 - c.cb_depth
            } else {
                z0 + c.cb_depth
            };
            cb_geoms.push(CbGeom {
                segs,
                from_top: c.from_top,
                z_step,
                cb_pts: cb_ring,
                th_pts: th_ring,
                top_loop_idx,
                bot_loop_idx,
            });
        }
    }

    let (top_2d, top_loops, top_tris) = earcut_polygon_with_holes(&outer_ccw, &top_holes_cw);
    let (bot_2d, bot_loops, bot_tris) = earcut_polygon_with_holes(&outer_ccw, &bot_holes_cw);

    // Unified top & bottom boundary vertices for shared outer + plain holes
    let shared_2d_count = outer_ccw.len() + plain_cw.iter().map(|h| h.len()).sum::<usize>();
    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut top_vmap = vec![0u32; top_2d.len()];
    let mut bot_vmap = vec![0u32; bot_2d.len()];

    for i in 0..bot_2d.len() {
        bot_vmap[i] = positions.len() as u32;
        positions.push([bot_2d[i].x, bot_2d[i].y, z0]);
    }
    for i in 0..top_2d.len() {
        top_vmap[i] = positions.len() as u32;
        positions.push([top_2d[i].x, top_2d[i].y, z1]);
    }

    let mut indices = Vec::with_capacity(top_tris.len() + bot_tris.len() + shared_2d_count * 2);
    for &[a, b, c] in &top_tris {
        indices.push([top_vmap[a], top_vmap[b], top_vmap[c]]);
    }
    for &[a, b, c] in &bot_tris {
        indices.push([bot_vmap[a], bot_vmap[c], bot_vmap[b]]);
    }

    // Side walls for outer perimeter + all plain (unstepped) holes across z0..z1
    let shared_loop_count = 1 + plain_cw.len();
    for lp_idx in 0..shared_loop_count {
        let t_lp = &top_loops[lp_idx];
        let b_lp = &bot_loops[lp_idx];
        let len = t_lp.end - t_lp.start;
        for k in 0..len {
            let k1 = (k + 1) % len;
            let b0 = bot_vmap[b_lp.start + k];
            let b1 = bot_vmap[b_lp.start + k1];
            let t1 = top_vmap[t_lp.start + k1];
            let t0 = top_vmap[t_lp.start + k];
            indices.push([b0, b1, t1]);
            indices.push([b0, t1, t0]);
        }
    }

    // Handle any non-stepped through holes pushed after plain_cw?
    // Notice any non-stepped counterbore already went into both top_holes_cw and bot_holes_cw before `stepped` holes or interleaved!
    // Wait: let's match unstepped hole loops cleanly by checking loop positions after plain_cw:
    let mut cb_iter_idx = 0usize;
    let total_hole_loops = top_loops.len() - 1;
    for h_i in plain_cw.len()..total_hole_loops {
        let is_stepped = cb_geoms.get(cb_iter_idx).is_some_and(|g| g.top_loop_idx == h_i);
        if is_stepped {
            let g = &cb_geoms[cb_iter_idx];
            cb_iter_idx += 1;

            let mut cb_step_v = Vec::with_capacity(g.segs);
            for p in &g.cb_pts {
                cb_step_v.push(positions.len() as u32);
                positions.push([p.x, p.y, g.z_step]);
            }
            let mut th_step_v = Vec::with_capacity(g.segs);
            for p in &g.th_pts {
                th_step_v.push(positions.len() as u32);
                positions.push([p.x, p.y, g.z_step]);
            }

            let t_lp = &top_loops[1 + g.top_loop_idx];
            let b_lp = &bot_loops[1 + g.bot_loop_idx];
            let n = g.segs;
            for j in 0..n {
                let j1 = (j + 1) % n;
                if g.from_top {
                    // Upper bore wall (cb_step -> top)
                    let sb0 = cb_step_v[j];
                    let sb1 = cb_step_v[j1];
                    let st1 = top_vmap[t_lp.start + j1];
                    let st0 = top_vmap[t_lp.start + j];
                    indices.push([sb0, sb1, st1]);
                    indices.push([sb0, st1, st0]);

                    // Counterbore annular floor (+Z facing)
                    indices.push([cb_step_v[j], th_step_v[j], th_step_v[j1]]);
                    indices.push([cb_step_v[j], th_step_v[j1], cb_step_v[j1]]);

                    // Lower through-bore wall (bot -> th_step)
                    let lb0 = bot_vmap[b_lp.start + j];
                    let lb1 = bot_vmap[b_lp.start + j1];
                    let lt1 = th_step_v[j1];
                    let lt0 = th_step_v[j];
                    indices.push([lb0, lb1, lt1]);
                    indices.push([lb0, lt1, lt0]);
                } else {
                    // Upper through-bore wall (th_step -> top)
                    let sb0 = th_step_v[j];
                    let sb1 = th_step_v[j1];
                    let st1 = top_vmap[t_lp.start + j1];
                    let st0 = top_vmap[t_lp.start + j];
                    indices.push([sb0, sb1, st1]);
                    indices.push([sb0, st1, st0]);

                    // Counterbore annular ceiling (-Z facing)
                    indices.push([cb_step_v[j], th_step_v[j1], th_step_v[j]]);
                    indices.push([cb_step_v[j], cb_step_v[j1], th_step_v[j1]]);

                    // Lower bore wall (bot -> cb_step)
                    let lb0 = bot_vmap[b_lp.start + j];
                    let lb1 = bot_vmap[b_lp.start + j1];
                    let lt1 = cb_step_v[j1];
                    let lt0 = cb_step_v[j];
                    indices.push([lb0, lb1, lt1]);
                    indices.push([lb0, lt1, lt0]);
                }
            }
        } else {
            let t_lp = &top_loops[1 + h_i];
            let b_lp = &bot_loops[1 + h_i];
            let len = t_lp.end - t_lp.start;
            for k in 0..len {
                let k1 = (k + 1) % len;
                let b0 = bot_vmap[b_lp.start + k];
                let b1 = bot_vmap[b_lp.start + k1];
                let t1 = top_vmap[t_lp.start + k1];
                let t0 = top_vmap[t_lp.start + k];
                indices.push([b0, b1, t1]);
                indices.push([b0, t1, t0]);
            }
        }
    }

    TriMesh::new(positions, indices)
}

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

/// Sample the intersection of a CCW closed 2D contour around the origin at polar angle `theta`.
pub fn sample_contour_at_angle(pts: &[Vec2], theta: f32) -> Vec2 {
    let n = pts.len();
    let target_dir = Vec2::new(theta.cos(), theta.sin());
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let det = target_dir.x * (b.y - a.y) - target_dir.y * (b.x - a.x);
        if det.abs() < 1e-8 {
            continue;
        }
        let u = (target_dir.x * (-a.y) - target_dir.y * (-a.x)) / det;
        let r = (a.x * (b.y - a.y) - a.y * (b.x - a.x)) / det;
        if (-1e-4..=1.0 + 1e-4).contains(&u) && r > 0.0 {
            return target_dir * r;
        }
    }
    target_dir * pts[0].length()
}

/// Slice a CCW closed contour around the origin to the angular arc `[0, arc_rad]`,
/// returning open polylines ordered from angle 0 to `arc_rad`.
fn slice_contour_arc(pts: &[Vec2], arc_rad: f32) -> Vec<Vec2> {
    let n = pts.len();
    let (_, angs) = unwrapped_angles_from(pts, 0, 0.0);

    let mut out = Vec::new();
    out.push(sample_contour_at_angle(pts, 0.0));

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

    let end_pt = sample_contour_at_angle(pts, arc_rad);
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
    extrude_annular_cutaway_twisted(outer, inner, z0, z1, arc_deg, 0.0, 1)
}

/// Extrude a helical annular cutaway sector with optional axial twist across `axial_slices`.
pub fn extrude_annular_cutaway_twisted(
    outer: &[Vec2],
    inner: &[Vec2],
    z0: f32,
    z1: f32,
    arc_deg: f32,
    twist_rad: f32,
    axial_slices: usize,
) -> TriMesh {
    let slices = axial_slices.max(1);
    if arc_deg >= 359.5 {
        return extrude_annular_contour(outer, inner, z0, z1, twist_rad, slices);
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
    let mut positions = Vec::with_capacity(stride * (slices + 1));
    for s in 0..=slices {
        let frac = s as f32 / slices as f32;
        let z = z0 + (z1 - z0) * frac;
        let (sin_t, cos_t) = (twist_rad * frac).sin_cos();
        for p in &out_arc {
            positions.push([p.x * cos_t - p.y * sin_t, p.x * sin_t + p.y * cos_t, z]);
        }
        for p in &in_arc {
            positions.push([p.x * cos_t - p.y * sin_t, p.x * sin_t + p.y * cos_t, z]);
        }
    }

    let out_i = |s: usize, k: usize| -> u32 { (s * stride + k) as u32 };
    let in_i = |s: usize, k: usize| -> u32 { (s * stride + n_out + k) as u32 };

    let mut indices = Vec::new();

    for s in 0..slices {
        // Outer arc wall
        for k in 0..(n_out - 1) {
            let a = out_i(s, k);
            let b = out_i(s, k + 1);
            let c = out_i(s + 1, k + 1);
            let d = out_i(s + 1, k);
            indices.push([a, b, c]);
            indices.push([a, c, d]);
        }

        // Inner arc wall
        for k in 0..(n_in - 1) {
            let a = in_i(s, k);
            let b = in_i(s, k + 1);
            let c = in_i(s + 1, k + 1);
            let d = in_i(s + 1, k);
            indices.push([a, c, b]);
            indices.push([a, d, c]);
        }

        // Cut wall at angle 0 (normal -Y at z0)
        indices.push([in_i(s, 0), out_i(s, 0), out_i(s + 1, 0)]);
        indices.push([in_i(s, 0), out_i(s + 1, 0), in_i(s + 1, 0)]);

        // Cut wall at angle arc_rad
        indices.push([
            out_i(s, n_out - 1),
            in_i(s, n_in - 1),
            in_i(s + 1, n_in - 1),
        ]);
        indices.push([
            out_i(s, n_out - 1),
            in_i(s + 1, n_in - 1),
            out_i(s + 1, n_out - 1),
        ]);
    }

    // Top (s = slices) and bottom (s = 0) annular sector caps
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
            indices.push([out_i(slices, oi), out_i(slices, oi + 1), in_i(slices, ii)]);
            indices.push([out_i(0, oi), in_i(0, ii), out_i(0, oi + 1)]);
            oi += 1;
        } else {
            indices.push([out_i(slices, oi), in_i(slices, ii + 1), in_i(slices, ii)]);
            indices.push([out_i(0, oi), in_i(0, ii), in_i(0, ii + 1)]);
            ii += 1;
        }
    }

    TriMesh::new(positions, indices)
}

/// Revolve a closed, CCW 2D cross-section polygon `profile_rz` (each point `(r_mm, z_mm)` with `r > 0`)
/// around the Z-axis. If `arc_deg < 359.5`, produces a watertight cutaway solid with capped cross-sections.
pub fn revolve_profile_rz(profile_rz: &[(f32, f32)], segments: usize, arc_deg: f32) -> TriMesh {
    sweep_profile_arc_rz_impl(profile_rz, segments.max(12), arc_deg, 20.0)
}

/// Sweep a closed, CCW 2D cross-section polygon `(r_mm, z_mm)` across a partial angular arc `[0, arc_deg]`
/// (`1.0..=350.0`), capping both angular end faces with ear-clipped triangles.
pub fn sweep_profile_arc_rz(profile_rz: &[(f32, f32)], arc_deg: f32, arc_steps: usize) -> TriMesh {
    sweep_profile_arc_rz_impl(profile_rz, arc_steps.max(2), arc_deg.clamp(1.0, 350.0), 1.0)
}

fn sweep_profile_arc_rz_impl(
    profile_rz: &[(f32, f32)],
    segments: usize,
    arc_deg: f32,
    min_cut_deg: f32,
) -> TriMesh {
    assert!(profile_rz.len() >= 3);
    // Strip consecutive duplicate (r, z) points so zero-length edges cannot stall ear_clip_2d
    let mut clean_rz: Vec<(f32, f32)> = Vec::with_capacity(profile_rz.len());
    for &(r, z) in profile_rz {
        if let Some(&(pr, pz)) = clean_rz.last()
            && (r - pr).abs() < 1e-4
            && (z - pz).abs() < 1e-4
        {
            continue;
        }
        clean_rz.push((r, z));
    }
    if clean_rz.len() >= 2
        && let (Some(&(fr, fz)), Some(&(lr, lz))) = (clean_rz.first(), clean_rz.last())
        && (fr - lr).abs() < 1e-4
        && (fz - lz).abs() < 1e-4
    {
        clean_rz.pop();
    }
    let profile_rz = clean_rz.as_slice();
    assert!(profile_rz.len() >= 3);
    let m = profile_rz.len();
    let full = arc_deg >= 359.5;
    let segs = segments.max(2);
    let ring_count = if full { segs } else { segs + 1 };
    let arc_rad = if full {
        std::f32::consts::TAU
    } else {
        arc_deg.clamp(min_cut_deg, 350.0).to_radians()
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

/// Generate a closed, watertight solid of revolution centered at `(cx, cy)` spanning from
/// bottom center pole `z_bot_pole` through open CCW `(r > 0, z)` rings up/inward to `z_top_pole`.
pub fn revolved_solid_axis(
    cx: f32,
    cy: f32,
    z_bot_pole: f32,
    z_top_pole: f32,
    rings_rz: &[(f32, f32)],
    segments: usize,
) -> TriMesh {
    assert!(rings_rz.len() >= 2);
    let n = segments.max(10);
    let m = rings_rz.len();
    let mut positions = Vec::with_capacity(n * m + 2);

    for s in 0..n {
        let a = std::f32::consts::TAU * (s as f32) / (n as f32);
        let (sin_a, cos_a) = a.sin_cos();
        for &(r, z) in rings_rz {
            positions.push([cx + r * cos_a, cy + r * sin_a, z]);
        }
    }
    let bot_pole = (n * m) as u32;
    let top_pole = (n * m + 1) as u32;
    positions.push([cx, cy, z_bot_pole]);
    positions.push([cx, cy, z_top_pole]);

    let mut indices = Vec::with_capacity(n * (2 * (m - 1) + 2));
    for s in 0..n {
        let s_next = (s + 1) % n;
        for j in 0..(m - 1) {
            let a = (s * m + j) as u32;
            let b = (s * m + j + 1) as u32;
            let c = (s_next * m + j + 1) as u32;
            let d = (s_next * m + j) as u32;
            indices.push([a, d, c]);
            indices.push([a, c, b]);
        }
        let a0 = (s * m) as u32;
        let d0 = (s_next * m) as u32;
        indices.push([bot_pole, d0, a0]);

        let am = (s * m + m - 1) as u32;
        let dm = (s_next * m + m - 1) as u32;
        indices.push([top_pole, am, dm]);
    }

    TriMesh::new(positions, indices)
}

/// Socket-head cap screw profile with chamfered top crown and recessed socket bore.
pub fn solid_socket_bolt(
    cx: f32,
    cy: f32,
    r_head: f32,
    z0: f32,
    z1: f32,
    head_up: bool,
    segments: usize,
) -> TriMesh {
    let h = (z1 - z0).abs().max(0.8);
    let ch = (h * 0.18).min(r_head * 0.22);
    let r_sock = r_head * 0.52;
    let depth = h * 0.56;
    if head_up {
        let rings = [
            (r_head * 0.88, z0),
            (r_head, z0 + ch * 0.6),
            (r_head, z1 - ch),
            (r_head - ch, z1),
            (r_sock, z1),
            (r_sock * 0.88, z1 - depth),
        ];
        revolved_solid_axis(cx, cy, z0, z1 - depth, &rings, segments)
    } else {
        let rings = [
            (r_sock * 0.88, z0 + depth),
            (r_sock, z0),
            (r_head - ch, z0),
            (r_head, z0 + ch),
            (r_head, z1 - ch * 0.6),
            (r_head * 0.88, z1),
        ];
        revolved_solid_axis(cx, cy, z0 + depth, z1, &rings, segments)
    }
}

/// Triangulate a simple CCW polygon whose vertices are indices into `pts_2d`.
fn ear_clip_indexed_2d(pts_2d: &[Vec2], poly_indices: &[usize]) -> Vec<[usize; 3]> {
    let local_pts: Vec<(f32, f32)> = poly_indices
        .iter()
        .map(|&idx| (pts_2d[idx].x, pts_2d[idx].y))
        .collect();
    ear_clip_2d(&local_pts)
        .into_iter()
        .map(|[a, b, c]| [poly_indices[a], poly_indices[b], poly_indices[c]])
        .collect()
}

/// Extrude a closed disc bounded by `outer` and `inner` (both CCW around origin) with `hole_count`
/// equally spaced circular pin holes centered at radius `hole_circle_r` and angle `2*pi*k/hole_count`.
/// Uses manifold radial sector decomposition so caps and walls are strictly watertight.
#[allow(clippy::too_many_arguments)]
pub fn extrude_perforated_disc(
    outer: &[Vec2],
    inner: &[Vec2],
    hole_circle_r: f32,
    hole_count: usize,
    hole_radius: f32,
    hole_segments: usize,
    z0: f32,
    z1: f32,
) -> TriMesh {
    let m = hole_count.max(2);
    let half_hole = (hole_segments / 2).max(4);
    let s_hole = half_hole * 2;
    let sector_span = std::f32::consts::TAU / m as f32;

    let mut pts_2d: Vec<Vec2> = Vec::new();
    let push_pt = |pts: &mut Vec<Vec2>, p: Vec2| -> usize {
        let idx = pts.len();
        pts.push(p);
        idx
    };

    // Shared ray anchor vertices at sector dividers ray_ang[k] = (k - 0.5) * sector_span
    let mut out_ray = Vec::with_capacity(m);
    let mut in_ray = Vec::with_capacity(m);
    let mut mid_ray = Vec::with_capacity(m);
    for k in 0..m {
        let ray_ang = (k as f32 - 0.5) * sector_span;
        out_ray.push(push_pt(&mut pts_2d, sample_contour_at_angle(outer, ray_ang)));
        in_ray.push(push_pt(&mut pts_2d, sample_contour_at_angle(inner, ray_ang)));
        mid_ray.push(push_pt(
            &mut pts_2d,
            Vec2::new(hole_circle_r * ray_ang.cos(), hole_circle_r * ray_ang.sin()),
        ));
    }

    // Extract unwrapped angles for outer/inner once
    let collect_sector_pts = |src: &[Vec2], a0: f32, a1: f32| -> Vec<(f32, Vec2)> {
        let mut items = Vec::new();
        for &p in src {
            let mut rel = p.y.atan2(p.x) - a0;
            while rel < 0.0 {
                rel += std::f32::consts::TAU;
            }
            while rel >= std::f32::consts::TAU {
                rel -= std::f32::consts::TAU;
            }
            let span = a1 - a0;
            if rel > 1e-4 && rel < span - 1e-4 {
                items.push((rel, p));
            }
        }
        items.sort_by(|x, y| x.0.total_cmp(&y.0));
        items
    };

    let mut out_sectors: Vec<Vec<usize>> = Vec::with_capacity(m);
    let mut in_sectors: Vec<Vec<usize>> = Vec::with_capacity(m);
    let mut hole_loops: Vec<Vec<usize>> = Vec::with_capacity(m);

    for k in 0..m {
        let a0 = (k as f32 - 0.5) * sector_span;
        let a1 = (k as f32 + 0.5) * sector_span;
        let beta = k as f32 * sector_span;

        let mut o_seq = vec![out_ray[k]];
        let out_end_p = pts_2d[out_ray[(k + 1) % m]];
        for (_, p) in collect_sector_pts(outer, a0, a1) {
            let prev_p = pts_2d[*o_seq.last().unwrap()];
            if prev_p.distance(p) > 2e-3 && out_end_p.distance(p) > 2e-3 {
                o_seq.push(push_pt(&mut pts_2d, p));
            }
        }
        o_seq.push(out_ray[(k + 1) % m]);
        out_sectors.push(o_seq);

        let mut i_seq = vec![in_ray[k]];
        let in_end_p = pts_2d[in_ray[(k + 1) % m]];
        for (_, p) in collect_sector_pts(inner, a0, a1) {
            let prev_p = pts_2d[*i_seq.last().unwrap()];
            if prev_p.distance(p) > 2e-3 && in_end_p.distance(p) > 2e-3 {
                i_seq.push(push_pt(&mut pts_2d, p));
            }
        }
        i_seq.push(in_ray[(k + 1) % m]);
        in_sectors.push(i_seq);

        // Hole centered at (hole_circle_r, beta); local angle 0 points to H_left (beta - pi/2)
        let center = Vec2::new(hole_circle_r * beta.cos(), hole_circle_r * beta.sin());
        let mut h_loop = Vec::with_capacity(s_hole);
        for j in 0..s_hole {
            let local_a = (beta - std::f32::consts::FRAC_PI_2)
                + std::f32::consts::TAU * (j as f32) / (s_hole as f32);
            h_loop.push(push_pt(
                &mut pts_2d,
                center + Vec2::new(hole_radius * local_a.cos(), hole_radius * local_a.sin()),
            ));
        }
        hole_loops.push(h_loop);
    }

    let n2d = pts_2d.len();
    let mut positions = Vec::with_capacity(n2d * 2);
    for p in &pts_2d {
        positions.push([p.x, p.y, z0]);
    }
    for p in &pts_2d {
        positions.push([p.x, p.y, z1]);
    }
    let bot_v = |idx: usize| -> u32 { idx as u32 };
    let top_v = |idx: usize| -> u32 { (n2d + idx) as u32 };

    let mut indices = Vec::new();

    // Physical side walls only along outer perimeter, inner bore, and circular holes
    for k in 0..m {
        let o = &out_sectors[k];
        for w in o.windows(2) {
            let (i0, i1) = (w[0], w[1]);
            indices.push([bot_v(i0), bot_v(i1), top_v(i1)]);
            indices.push([bot_v(i0), top_v(i1), top_v(i0)]);
        }
        let inn = &in_sectors[k];
        for w in inn.windows(2) {
            let (i0, i1) = (w[0], w[1]);
            indices.push([bot_v(i0), top_v(i1), bot_v(i1)]);
            indices.push([bot_v(i0), top_v(i0), top_v(i1)]);
        }
        let h = &hole_loops[k];
        for j in 0..s_hole {
            let i0 = h[j];
            let i1 = h[(j + 1) % s_hole];
            indices.push([bot_v(i0), top_v(i1), bot_v(i1)]);
            indices.push([bot_v(i0), top_v(i0), top_v(i1)]);
        }
    }

    // Sector-split top and bottom caps (zero-hole simple CCW polygons per half)
    for k in 0..m {
        let k_next = (k + 1) % m;
        let o = &out_sectors[k];
        let inn = &in_sectors[k];
        let h = &hole_loops[k];

        let mut outer_half = Vec::with_capacity(o.len() + half_hole + 4);
        outer_half.extend_from_slice(o);
        outer_half.push(mid_ray[k_next]);
        for j in (0..=half_hole).rev() {
            outer_half.push(h[j]);
        }
        outer_half.push(mid_ray[k]);

        let mut inner_half = Vec::with_capacity(inn.len() + half_hole + 4);
        for &idx in inn.iter().rev() {
            inner_half.push(idx);
        }
        inner_half.push(mid_ray[k]);
        inner_half.push(h[0]);
        for j in ((half_hole)..s_hole).rev() {
            inner_half.push(h[j]);
        }
        inner_half.push(mid_ray[k_next]);

        for tri in ear_clip_indexed_2d(&pts_2d, &outer_half)
            .into_iter()
            .chain(ear_clip_indexed_2d(&pts_2d, &inner_half))
        {
            indices.push([top_v(tri[0]), top_v(tri[1]), top_v(tri[2])]);
            indices.push([bot_v(tri[0]), bot_v(tri[2]), bot_v(tri[1])]);
        }
    }

    TriMesh::new(positions, indices)
}

/// Sweep a CCW 2D cross-section polygon `(u, v)` continuously around a closed 3D curve of
/// `(center_point, reference_outward_normal)` stations with zero caps (watertight topological torus).
pub fn sweep_closed_coil_loop(
    stations: &[(glam::Vec3, glam::Vec3)],
    section_uv: &[(f32, f32)],
) -> TriMesh {
    let n = stations.len();
    let m = section_uv.len();
    assert!(n >= 3 && m >= 3);

    let mut positions = Vec::with_capacity(n * m);
    for s in 0..n {
        let p_prev = stations[(s + n - 1) % n].0;
        let p_curr = stations[s].0;
        let p_next = stations[(s + 1) % n].0;
        let t = (p_next - p_prev).normalize_or_zero();
        let n_ref = stations[s].1;
        let mut b = t.cross(n_ref);
        if b.length_squared() < 1e-6 {
            let fallback = if t.z.abs() < 0.8 {
                glam::Vec3::Z
            } else {
                glam::Vec3::X
            };
            b = t.cross(fallback);
        }
        b = b.normalize();
        let normal = b.cross(t).normalize();
        for &(u, v) in section_uv {
            let wp = p_curr + normal * u + b * v;
            positions.push([wp.x, wp.y, wp.z]);
        }
    }

    let mut indices = Vec::with_capacity(n * m * 2);
    for s in 0..n {
        let s_next = (s + 1) % n;
        for j in 0..m {
            let j_next = (j + 1) % m;
            let a = (s * m + j) as u32;
            let b = (s_next * m + j) as u32;
            let c = (s_next * m + j_next) as u32;
            let d = (s * m + j_next) as u32;
            indices.push([a, d, c]);
            indices.push([a, c, b]);
        }
    }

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

        let cut_helix = extrude_annular_cutaway_twisted(&outer, &inner, 0.0, 10.0, 225.0, -0.22, 8);
        cut_helix.verify_watertight().expect("helical cutaway annulus watertight");

        // Verify sample_contour_at_angle hits exact midpoint of flat diamond edges
        let diamond = vec![
            Vec2::new(10.0, 0.0),
            Vec2::new(0.0, 10.0),
            Vec2::new(-10.0, 0.0),
            Vec2::new(0.0, -10.0),
        ];
        let hit = sample_contour_at_angle(&diamond, std::f32::consts::FRAC_PI_4);
        assert!((hit - Vec2::new(5.0, 5.0)).length() < 1e-3);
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

        let bolt_up = solid_socket_bolt(0.0, 0.0, 3.0, 0.0, 2.2, true, 18);
        bolt_up.verify_watertight().expect("socket bolt up watertight");

        let bolt_dn = solid_socket_bolt(0.0, 0.0, 3.0, -2.2, 0.0, false, 18);
        bolt_dn.verify_watertight().expect("socket bolt down watertight");

        let coil_prof = vec![
            (18.0, 0.2),
            (22.0, 0.2),
            (22.6, 0.8),
            (21.7, 1.7),
            (18.3, 1.7),
            (17.4, 0.8),
        ];
        let coil = sweep_profile_arc_rz(&coil_prof, 10.0, 4);
        coil.verify_watertight().expect("crowned coil arc watertight");

        let outer = circle_contour(30.0, 96);
        let inner = circle_contour(8.0, 32);
        let perf = extrude_perforated_disc(&outer, &inner, 19.0, 6, 3.2, 16, 0.0, 4.5);
        perf.verify_watertight().expect("perforated disc watertight");

        let stations: Vec<(glam::Vec3, glam::Vec3)> = (0..16)
            .map(|i| {
                let a = std::f32::consts::TAU * (i as f32) / 16.0;
                (
                    glam::Vec3::new(20.0 + 4.0 * a.cos(), 4.0 * a.sin(), 2.0),
                    glam::Vec3::new(a.cos(), a.sin(), 0.0),
                )
            })
            .collect();
        let sect = [(-0.8, -0.8), (0.8, -0.8), (0.8, 0.8), (-0.8, 0.8)];
        let loop_mesh = sweep_closed_coil_loop(&stations, &sect);
        loop_mesh.verify_watertight().expect("closed coil loop watertight");
    }
}
