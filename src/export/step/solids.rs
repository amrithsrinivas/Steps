//! Analytic & manifold triangulated AP214 solid B-Rep builders.

use std::collections::HashMap;

use crate::geometry::{
    CadBody, CadContour2D, ExtrudedCadPart, PartCadSpec, RevolvedCadPart, StackedExtrusionsSolid,
    TriMesh, UnifiedRevolvedPart,
};

use super::writer::{StepWriter, escape_step};

impl StepWriter {
    pub(super) fn emit_split_cylinder_faces(
        &mut self,
        cx: f64,
        cy: f64,
        r: f64,
        z0: f64,
        z1: f64,
        is_outer: bool,
    ) -> (Vec<usize>, usize, usize) {
        // Two 180-deg cylindrical half-faces avoid periodic SEAM ambiguity across STEP importers
        let ax_cyl = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let cyl_surf = self.emit_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax_cyl},{r:.6})"));

        let ax_bot = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let ax_top = self.axis2([cx, cy, z1], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);

        let p_b_pos = [cx + r, cy, z0];
        let p_b_neg = [cx - r, cy, z0];
        let p_t_pos = [cx + r, cy, z1];
        let p_t_neg = [cx - r, cy, z1];

        let vb_pos = self.vertex(p_b_pos[0], p_b_pos[1], p_b_pos[2]);
        let vb_neg = self.vertex(p_b_neg[0], p_b_neg[1], p_b_neg[2]);
        let vt_pos = self.vertex(p_t_pos[0], p_t_pos[1], p_t_pos[2]);
        let vt_neg = self.vertex(p_t_neg[0], p_t_neg[1], p_t_neg[2]);

        let e_b_top_half = self.circle_arc_edge(vb_pos, vb_neg, ax_bot, r);
        let e_b_bot_half = self.circle_arc_edge(vb_neg, vb_pos, ax_bot, r);
        let e_t_top_half = self.circle_arc_edge(vt_pos, vt_neg, ax_top, r);
        let e_t_bot_half = self.circle_arc_edge(vt_neg, vt_pos, ax_top, r);

        let e_v_pos = self.line_edge(vb_pos, vt_pos, p_b_pos, p_t_pos);
        let e_v_neg = self.line_edge(vb_neg, vt_neg, p_b_neg, p_t_neg);

        if is_outer {
            let l_h1 = self.orient_edges_loop(&[
                (e_b_top_half, true),
                (e_v_neg, true),
                (e_t_top_half, false),
                (e_v_pos, false),
            ]);
            let l_h2 = self.orient_edges_loop(&[
                (e_b_bot_half, true),
                (e_v_pos, true),
                (e_t_bot_half, false),
                (e_v_neg, false),
            ]);
            let fb1 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l_h1},.T.)"));
            let fb2 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l_h2},.T.)"));
            let f1 = self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb1}),#{cyl_surf},.T.)"));
            let f2 = self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb2}),#{cyl_surf},.T.)"));
            let tl = self.orient_edges_loop(&[(e_t_top_half, true), (e_t_bot_half, true)]);
            let bl = self.orient_edges_loop(&[(e_b_bot_half, false), (e_b_top_half, false)]);
            (vec![f1, f2], tl, bl)
        } else {
            let l_h1 = self.orient_edges_loop(&[
                (e_b_top_half, false),
                (e_v_pos, true),
                (e_t_top_half, true),
                (e_v_neg, false),
            ]);
            let l_h2 = self.orient_edges_loop(&[
                (e_b_bot_half, false),
                (e_v_neg, true),
                (e_t_bot_half, true),
                (e_v_pos, false),
            ]);
            let fb1 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l_h1},.T.)"));
            let fb2 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l_h2},.T.)"));
            let f1 = self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb1}),#{cyl_surf},.F.)"));
            let f2 = self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb2}),#{cyl_surf},.F.)"));
            let tl = self.orient_edges_loop(&[(e_t_bot_half, false), (e_t_top_half, false)]);
            let bl = self.orient_edges_loop(&[(e_b_top_half, true), (e_b_bot_half, true)]);
            (vec![f1, f2], tl, bl)
        }
    }

    /// Shared helper emitting either a plain cylindrical bore or a stepped counterbored tunnel
    /// with zero duplicated boundary edges. Returns `(faces, top_loop, top_rad, bot_loop, bot_rad)`.
    #[allow(clippy::too_many_arguments)]
    fn emit_axial_hole_tunnel(
        &mut self,
        cx: f64,
        cy: f64,
        through_r: f64,
        z0: f64,
        z1: f64,
        cb_r_opt: Option<f64>,
        cb_d_opt: Option<f64>,
        cb_from_top: bool,
    ) -> (Vec<usize>, usize, f64, usize, f64) {
        if let (Some(cb_r), Some(cb_d)) = (cb_r_opt, cb_d_opt)
            && cb_r > through_r + 0.04
            && cb_d > 0.04
            && cb_d < (z1 - z0) - 0.08
        {
            let z_step = if cb_from_top { z1 - cb_d } else { z0 + cb_d };
            let mut faces = Vec::with_capacity(5);
            if cb_from_top {
                let (f_up, tl_cb, bl_cb) =
                    self.emit_split_cylinder_faces(cx, cy, cb_r, z_step, z1, false);
                let (f_lo, tl_th, bl_th) =
                    self.emit_split_cylinder_faces(cx, cy, through_r, z0, z_step, false);
                faces.extend(f_up);
                faces.extend(f_lo);
                faces.push(self.plane_face(
                    [cx, cy, z_step],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    bl_cb,
                    &[tl_th],
                    true,
                ));
                return (faces, tl_cb, cb_r, bl_th, through_r);
            } else {
                let (f_lo, tl_cb, bl_cb) =
                    self.emit_split_cylinder_faces(cx, cy, cb_r, z0, z_step, false);
                let (f_up, tl_th, bl_th) =
                    self.emit_split_cylinder_faces(cx, cy, through_r, z_step, z1, false);
                faces.extend(f_lo);
                faces.extend(f_up);
                faces.push(self.plane_face(
                    [cx, cy, z_step],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    tl_cb,
                    &[bl_th],
                    false,
                ));
                return (faces, tl_th, through_r, bl_cb, cb_r);
            }
        }
        let (faces, tl, bl) = self.emit_split_cylinder_faces(cx, cy, through_r, z0, z1, false);
        (faces, tl, through_r, bl, through_r)
    }

    fn emit_contour_prism(
        &mut self,
        contour: &CadContour2D,
        z0: f64,
        z1: f64,
        is_outer: bool,
    ) -> (Vec<usize>, usize, usize) {
        if let Some(([cx, cy], r)) = contour.exact_circle {
            return self.emit_split_cylinder_faces(cx, cy, r, z0, z1, is_outer);
        }
        let mut pts = clean_2d_loop(&contour.points_mm);
        if signed_area_f64(&pts) < 0.0 {
            pts.reverse();
        }
        let n = pts.len();
        let mut v_bot = Vec::with_capacity(n);
        let mut v_top = Vec::with_capacity(n);
        for &[x, y] in &pts {
            v_bot.push(self.vertex(x, y, z0));
            v_top.push(self.vertex(x, y, z1));
        }
        let mut e_bot = Vec::with_capacity(n);
        let mut e_top = Vec::with_capacity(n);
        let mut e_vert = Vec::with_capacity(n);
        for i in 0..n {
            let j = (i + 1) % n;
            e_bot.push(self.line_edge(
                v_bot[i],
                v_bot[j],
                [pts[i][0], pts[i][1], z0],
                [pts[j][0], pts[j][1], z0],
            ));
            e_top.push(self.line_edge(
                v_top[i],
                v_top[j],
                [pts[i][0], pts[i][1], z1],
                [pts[j][0], pts[j][1], z1],
            ));
            e_vert.push(self.line_edge(
                v_bot[i],
                v_top[i],
                [pts[i][0], pts[i][1], z0],
                [pts[i][0], pts[i][1], z1],
            ));
        }

        let mut faces = Vec::with_capacity(n);
        for i in 0..n {
            let j = (i + 1) % n;
            let dx = pts[j][0] - pts[i][0];
            let dy = pts[j][1] - pts[i][1];
            let seg_len = dx.hypot(dy).max(1e-9);
            let out_n = if is_outer {
                [dy / seg_len, -dx / seg_len, 0.0]
            } else {
                [-dy / seg_len, dx / seg_len, 0.0]
            };
            let lp = if is_outer {
                self.orient_edges_loop(&[
                    (e_bot[i], true),
                    (e_vert[j], true),
                    (e_top[i], false),
                    (e_vert[i], false),
                ])
            } else {
                self.orient_edges_loop(&[
                    (e_bot[i], false),
                    (e_vert[i], true),
                    (e_top[i], true),
                    (e_vert[j], false),
                ])
            };
            let face_id = self.plane_face(
                [pts[i][0], pts[i][1], z0],
                out_n,
                [0.0, 0.0, 1.0],
                lp,
                &[],
                true,
            );
            faces.push(face_id);
        }

        let top_loop = if is_outer {
            let dir_edges: Vec<(usize, bool)> = e_top.iter().map(|&e| (e, true)).collect();
            self.orient_edges_loop(&dir_edges)
        } else {
            let dir_edges: Vec<(usize, bool)> = e_top.iter().rev().map(|&e| (e, false)).collect();
            self.orient_edges_loop(&dir_edges)
        };
        let bot_loop = if is_outer {
            let dir_edges: Vec<(usize, bool)> = e_bot.iter().rev().map(|&e| (e, false)).collect();
            self.orient_edges_loop(&dir_edges)
        } else {
            let dir_edges: Vec<(usize, bool)> = e_bot.iter().map(|&e| (e, true)).collect();
            self.orient_edges_loop(&dir_edges)
        };
        (faces, top_loop, bot_loop)
    }

    pub(super) fn emit_extruded_solid(&mut self, ex: &ExtrudedCadPart) -> usize {
        if ex.twist_rad.abs() > 1e-4 {
            let mesh = ex.to_tri_mesh(0.0, 0.0);
            return self.emit_tri_brep(&mesh, &ex.name);
        }

        let z0 = ex.z0_mm;
        let z1 = ex.z1_mm;
        let mut all_faces = Vec::new();
        let (out_faces, out_top, out_bot) = self.emit_contour_prism(&ex.outer, z0, z1, true);
        all_faces.extend(out_faces);

        let mut top_inner_loops = Vec::new();
        let mut bot_inner_loops = Vec::new();
        for lp in &ex.inner_loops {
            let (f, tl, bl) = self.emit_contour_prism(lp, z0, z1, false);
            all_faces.extend(f);
            top_inner_loops.push(tl);
            bot_inner_loops.push(bl);
        }

        for h in &ex.circular_holes {
            let (f, tl, _, bl, _) = self.emit_axial_hole_tunnel(
                h.cx_mm,
                h.cy_mm,
                h.radius_mm,
                z0,
                z1,
                h.counterbore_radius_mm,
                h.counterbore_depth_mm,
                h.counterbore_from_top,
            );
            all_faces.extend(f);
            top_inner_loops.push(tl);
            bot_inner_loops.push(bl);
        }

        let top_cap = self.plane_face(
            [0.0, 0.0, z1],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            out_top,
            &top_inner_loops,
            true,
        );
        let bot_cap = self.plane_face(
            [0.0, 0.0, z0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            out_bot,
            &bot_inner_loops,
            false,
        );
        all_faces.push(top_cap);
        all_faces.push(bot_cap);

        let shell = self.emit_id_list("CLOSED_SHELL('',", &all_faces, ")");
        let esc = escape_step(&ex.name);
        self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{esc}',#{shell})"))
    }

    fn emit_revolved_solid(&mut self, rev: &RevolvedCadPart) -> usize {
        let mut pts = clean_2d_loop(&rev.rz_profile_mm);
        if signed_area_f64(&pts) < 0.0 {
            pts.reverse();
        }
        let m = pts.len();
        let [cx, cy] = rev.axis_xy_mm;

        let mut vp = Vec::with_capacity(m);
        let mut vn = Vec::with_capacity(m);
        let mut rings_a0 = Vec::with_capacity(m);
        let mut rings_a1 = Vec::with_capacity(m);
        for &[r, z] in &pts {
            let rad = r.max(0.1);
            let p_p = self.vertex(cx + rad, cy, z);
            let p_n = self.vertex(cx - rad, cy, z);
            let ax = self.axis2([cx, cy, z], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
            rings_a0.push(self.circle_arc_edge(p_p, p_n, ax, rad));
            rings_a1.push(self.circle_arc_edge(p_n, p_p, ax, rad));
            vp.push(p_p);
            vn.push(p_n);
        }

        let mut e_mer_p = Vec::with_capacity(m);
        let mut e_mer_n = Vec::with_capacity(m);
        for j in 0..m {
            let k = (j + 1) % m;
            let [r0, z0] = pts[j];
            let [r1, z1] = pts[k];
            e_mer_p.push(self.line_edge(vp[j], vp[k], [cx + r0, cy, z0], [cx + r1, cy, z1]));
            e_mer_n.push(self.line_edge(vn[j], vn[k], [cx - r0, cy, z0], [cx - r1, cy, z1]));
        }

        let mut faces = Vec::with_capacity(m * 2);
        for j in 0..m {
            let k = (j + 1) % m;
            let [r0, z0] = pts[j];
            let [r1, z1] = pts[k];
            let dr = r1 - r0;
            let dz = z1 - z0;
            let (surf, same_sense) = if dr.abs() < 1e-4 {
                let ax = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let cyl = self.emit_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax},{r0:.6})"));
                (cyl, dz > 0.0)
            } else if dz.abs() < 1e-4 {
                let ax = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let pl = self.emit_fmt(format_args!("PLANE('',#{ax})"));
                (pl, dr < 0.0)
            } else {
                let semi = (dr.abs() / dz.abs()).atan();
                let ax = if dr * dz > 0.0 {
                    self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
                } else {
                    self.axis2([cx, cy, z0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0])
                };
                let con =
                    self.emit_fmt(format_args!("CONICAL_SURFACE('',#{ax},{r0:.6},{semi:.8})"));
                (con, dz > 0.0)
            };

            let l0 = self.orient_edges_loop(&[
                (rings_a0[j], true),
                (e_mer_n[j], true),
                (rings_a0[k], false),
                (e_mer_p[j], false),
            ]);
            let l1 = self.orient_edges_loop(&[
                (rings_a1[j], true),
                (e_mer_p[j], true),
                (rings_a1[k], false),
                (e_mer_n[j], false),
            ]);
            let fb0 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l0},.T.)"));
            let fb1 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l1},.T.)"));
            let s_str = if same_sense { ".T." } else { ".F." };
            faces.push(self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb0}),#{surf},{s_str})")));
            faces.push(self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb1}),#{surf},{s_str})")));
        }

        let shell = self.emit_id_list("CLOSED_SHELL('',", &faces, ")");
        let esc = escape_step(&rev.name);
        self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{esc}',#{shell})"))
    }

    /// Strictly 2-manifold triangulated B-Rep for helical/twisted gears:
    /// deduplicates every undirected edge `(min(i,j), max(i,j))` into a single shared `EDGE_CURVE`
    /// oriented by `i < j`, guaranteeing exact `(T=1, F=1)` half-edge pairing across every edge.
    fn emit_tri_brep(&mut self, mesh: &TriMesh, name: &str) -> usize {
        let mut v_ids = Vec::with_capacity(mesh.positions.len());
        for &[x, y, z] in &mesh.positions {
            v_ids.push(self.vertex(x as f64, y as f64, z as f64));
        }

        let mut edge_map: HashMap<(u32, u32), usize> =
            HashMap::with_capacity(mesh.indices.len() * 3 / 2);
        let mut faces = Vec::with_capacity(mesh.indices.len());

        let pos_f64 = |idx: u32| -> [f64; 3] {
            let p = mesh.positions[idx as usize];
            [p[0] as f64, p[1] as f64, p[2] as f64]
        };

        for &[i0, i1, i2] in &mesh.indices {
            let p0 = pos_f64(i0);
            let p1 = pos_f64(i1);
            let p2 = pos_f64(i2);

            let mut directed = [(0usize, true); 3];
            for (slot, (a, b)) in [(i0, i1), (i1, i2), (i2, i0)].into_iter().enumerate() {
                let (lo, hi, sense) = if a < b { (a, b, true) } else { (b, a, false) };
                let ec = *edge_map.entry((lo, hi)).or_insert_with(|| {
                    self.line_edge(
                        v_ids[lo as usize],
                        v_ids[hi as usize],
                        pos_f64(lo),
                        pos_f64(hi),
                    )
                });
                directed[slot] = (ec, sense);
            }

            let ux = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let vx = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let nx = [
                ux[1] * vx[2] - ux[2] * vx[1],
                ux[2] * vx[0] - ux[0] * vx[2],
                ux[0] * vx[1] - ux[1] * vx[0],
            ];
            let lp = self.orient_edges_loop(&directed);
            faces.push(self.plane_face(p0, nx, ux, lp, &[], true));
        }

        let shell = self.emit_id_list("CLOSED_SHELL('',", &faces, ")");
        let esc = escape_step(name);
        self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{esc}',#{shell})"))
    }

    fn emit_unified_revolved_solid(&mut self, uni: &UnifiedRevolvedPart) -> usize {
        let mut pts = clean_2d_loop(&uni.rz_profile_mm);
        if signed_area_f64(&pts) < 0.0 {
            pts.reverse();
        }
        let m = pts.len();
        if m < 3 {
            return self.emit_tri_brep(&uni.to_tri_mesh(0.0, 0.0), &uni.name);
        }

        let mut vp = Vec::with_capacity(m);
        let mut vn = Vec::with_capacity(m);
        let mut rings_a0 = Vec::with_capacity(m);
        let mut rings_a1 = Vec::with_capacity(m);
        for &[r, z] in &pts {
            let rad = r.max(0.1);
            let p_p = self.vertex(rad, 0.0, z);
            let p_n = self.vertex(-rad, 0.0, z);
            let ax = self.axis2([0.0, 0.0, z], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
            rings_a0.push(self.circle_arc_edge(p_p, p_n, ax, rad));
            rings_a1.push(self.circle_arc_edge(p_n, p_p, ax, rad));
            vp.push(p_p);
            vn.push(p_n);
        }

        let mut faces = Vec::with_capacity(m * 2);

        // 1. Cylindrical & conical walls (dz != 0)
        for j in 0..m {
            let k = (j + 1) % m;
            let [r0, z0] = pts[j];
            let [r1, z1] = pts[k];
            let dr = r1 - r0;
            let dz = z1 - z0;
            if dz.abs() < 1e-4 {
                continue;
            }
            let e_mp = self.line_edge(vp[j], vp[k], [r0, 0.0, z0], [r1, 0.0, z1]);
            let e_mn = self.line_edge(vn[j], vn[k], [-r0, 0.0, z0], [-r1, 0.0, z1]);

            let (surf, same_sense) = if dr.abs() < 1e-4 {
                let ax = self.axis2([0.0, 0.0, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let cyl = self.emit_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax},{r0:.6})"));
                (cyl, dz > 0.0)
            } else {
                let semi = (dr.abs() / dz.abs()).atan();
                let ax = if dr * dz > 0.0 {
                    self.axis2([0.0, 0.0, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
                } else {
                    self.axis2([0.0, 0.0, z0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0])
                };
                let con =
                    self.emit_fmt(format_args!("CONICAL_SURFACE('',#{ax},{r0:.6},{semi:.8})"));
                (con, dz > 0.0)
            };

            let l0 = self.orient_edges_loop(&[
                (rings_a0[j], true),
                (e_mn, true),
                (rings_a0[k], false),
                (e_mp, false),
            ]);
            let l1 = self.orient_edges_loop(&[
                (rings_a1[j], true),
                (e_mp, true),
                (rings_a1[k], false),
                (e_mn, false),
            ]);
            let fb0 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l0},.T.)"));
            let fb1 = self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{l1},.T.)"));
            let s_str = if same_sense { ".T." } else { ".F." };
            faces.push(self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb0}),#{surf},{s_str})")));
            faces.push(self.emit_fmt(format_args!("ADVANCED_FACE('',(#{fb1}),#{surf},{s_str})")));
        }

        // 2. Axial through/counterbored hole tunnels & standoff bosses (via shared counterbore helper)
        struct BoundLoopAttachment {
            z: f64,
            r_center: f64,
            hole_rad: f64,
            loop_id: usize,
            expected_plus_z: bool,
        }
        let mut attachments: Vec<BoundLoopAttachment> = Vec::new();

        for h in &uni.holes {
            let r_dist = h.cx_mm.hypot(h.cy_mm);
            let (f_h, tl, r_top, bl, r_bot) = self.emit_axial_hole_tunnel(
                h.cx_mm,
                h.cy_mm,
                h.through_r_mm,
                h.z_bot_mm,
                h.z_top_mm,
                h.cb_r_mm,
                h.cb_depth_mm,
                h.cb_from_top,
            );
            faces.extend(f_h);
            attachments.push(BoundLoopAttachment {
                z: h.z_top_mm,
                r_center: r_dist,
                hole_rad: r_top,
                loop_id: tl,
                expected_plus_z: true,
            });
            attachments.push(BoundLoopAttachment {
                z: h.z_bot_mm,
                r_center: r_dist,
                hole_rad: r_bot,
                loop_id: bl,
                expected_plus_z: false,
            });
        }

        for b in &uni.bosses {
            let r_dist = b.cx_mm.hypot(b.cy_mm);
            let (f_out, tl_out, bl_out) = self.emit_split_cylinder_faces(
                b.cx_mm,
                b.cy_mm,
                b.outer_r_mm,
                b.z_base_mm,
                b.z_top_mm,
                true,
            );
            let (f_in, tl_in, bl_in) = self.emit_split_cylinder_faces(
                b.cx_mm,
                b.cy_mm,
                b.hole_r_mm,
                b.hole_exit_z_mm,
                b.z_top_mm,
                false,
            );
            faces.extend(f_out);
            faces.extend(f_in);
            let top_cap = self.plane_face(
                [b.cx_mm, b.cy_mm, b.z_top_mm],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                tl_out,
                &[tl_in],
                true,
            );
            faces.push(top_cap);
            attachments.push(BoundLoopAttachment {
                z: b.z_base_mm,
                r_center: r_dist,
                hole_rad: b.outer_r_mm,
                loop_id: bl_out,
                expected_plus_z: true,
            });
            attachments.push(BoundLoopAttachment {
                z: b.hole_exit_z_mm,
                r_center: r_dist,
                hole_rad: b.hole_r_mm,
                loop_id: bl_in,
                expected_plus_z: false,
            });
        }

        // 3. Horizontal annular PLANEs (dz == 0) with exact inner hole/boss bounds
        for j in 0..m {
            let k = (j + 1) % m;
            let [r0, z0] = pts[j];
            let [r1, z1] = pts[k];
            if (z1 - z0).abs() >= 1e-4 {
                continue;
            }
            let dr = r1 - r0;
            if dr.abs() < 1e-4 {
                continue;
            }
            let face_plus_z = dr < 0.0;
            let (out_idx, in_idx) = if face_plus_z { (j, k) } else { (k, j) };
            let r_min = r0.min(r1);
            let r_max = r0.max(r1);

            let outer_loop = if face_plus_z {
                self.orient_edges_loop(&[(rings_a0[out_idx], true), (rings_a1[out_idx], true)])
            } else {
                self.orient_edges_loop(&[(rings_a1[out_idx], false), (rings_a0[out_idx], false)])
            };
            let inner_main = if face_plus_z {
                self.orient_edges_loop(&[(rings_a1[in_idx], false), (rings_a0[in_idx], false)])
            } else {
                self.orient_edges_loop(&[(rings_a0[in_idx], true), (rings_a1[in_idx], true)])
            };

            let mut inner_bounds = vec![inner_main];
            for att in &attachments {
                if att.expected_plus_z == face_plus_z
                    && (att.z - z0).abs() < 0.03
                    && att.r_center - att.hole_rad >= r_min - 0.04
                    && att.r_center + att.hole_rad <= r_max + 0.04
                {
                    inner_bounds.push(att.loop_id);
                }
            }

            let pface = self.plane_face(
                [0.0, 0.0, z0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                outer_loop,
                &inner_bounds,
                face_plus_z,
            );
            faces.push(pface);
        }

        let shell = self.emit_id_list("CLOSED_SHELL('',", &faces, ")");
        let esc = escape_step(&uni.name);
        self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{esc}',#{shell})"))
    }

    fn emit_stacked_extrusions_solids(&mut self, st: &StackedExtrusionsSolid) -> Vec<usize> {
        if st.layers.is_empty() {
            return Vec::new();
        }
        if st.layers.len() == 1 {
            return vec![self.emit_extruded_solid(&st.layers[0])];
        }
        // For stacked helical gears (e.g. SunGear_DriveHub + helical SunGear_Teeth),
        // emit each layer as its own clean non-overlapping manifold solid (zero coplanar internal faces).
        if st.layers.iter().any(|l| l.twist_rad.abs() > 1e-4) {
            return st
                .layers
                .iter()
                .map(|l| self.emit_extruded_solid(l))
                .collect();
        }

        // Check strict radial nesting between every adjacent layer pair so the transition annular
        // PLANE never self-intersects (e.g. when a SunGear drive hub radius sits between tooth root
        // and tip radii). Non-nested stacks fall back to separate watertight solids per layer.
        let contour_r_bounds = |c: &CadContour2D| -> (f64, f64) {
            if let Some(([cx, cy], r)) = c.exact_circle {
                let d = cx.hypot(cy);
                ((r - d).max(0.0), d + r)
            } else {
                let mut r_min = f64::INFINITY;
                let mut r_max = 0.0_f64;
                for p in &c.points_mm {
                    let r = p[0].hypot(p[1]);
                    r_min = r_min.min(r);
                    r_max = r_max.max(r);
                }
                if r_min.is_finite() {
                    (r_min, r_max)
                } else {
                    (0.0, 0.0)
                }
            }
        };
        let layer_bounds: Vec<(f64, f64)> = st
            .layers
            .iter()
            .map(|l| contour_r_bounds(&l.outer))
            .collect();
        let strictly_nested = layer_bounds.windows(2).all(|w| {
            let (min_lo, max_lo) = w[0];
            let (min_hi, max_hi) = w[1];
            min_lo > max_hi + 0.05 || min_hi > max_lo + 0.05
        });
        if !strictly_nested {
            return st
                .layers
                .iter()
                .map(|l| self.emit_extruded_solid(l))
                .collect();
        }

        let mut all_faces = Vec::new();
        let z_start = st.layers.first().unwrap().z0_mm;
        let z_end = st.layers.last().unwrap().z1_mm;

        let mut bore_top = None;
        let mut bore_bot = None;
        if let Some(first_bore) = st.layers[0].inner_loops.first() {
            let (bf, bt, bb) = self.emit_contour_prism(first_bore, z_start, z_end, false);
            all_faces.extend(bf);
            bore_top = Some(bt);
            bore_bot = Some(bb);
        }

        let mut layer_loops = Vec::with_capacity(st.layers.len());
        let mut layer_radii = Vec::with_capacity(st.layers.len());
        for layer in &st.layers {
            let (wf, tl, bl) =
                self.emit_contour_prism(&layer.outer, layer.z0_mm, layer.z1_mm, true);
            all_faces.extend(wf);
            layer_loops.push((tl, bl, layer.z0_mm, layer.z1_mm));
            let area = if let Some((_, r)) = layer.outer.exact_circle {
                std::f64::consts::PI * r * r
            } else {
                signed_area_f64(&layer.outer.points_mm).abs()
            };
            layer_radii.push(area);
        }

        let mut flange_hole_bot = Vec::new();
        let mut flange_hole_top = Vec::new();
        let l0 = &st.layers[0];
        let (l0_min_r, _) = layer_bounds[0];
        let (l1_min_r, l1_max_r) = layer_bounds[1];
        let bore_max_r = l0
            .inner_loops
            .first()
            .map(|b| contour_r_bounds(b).1)
            .unwrap_or(0.0);
        for h in &l0.circular_holes {
            let hd = h.cx_mm.hypot(h.cy_mm);
            if hd - h.radius_mm < bore_max_r + 0.08 || hd + h.radius_mm > l0_min_r - 0.08 {
                continue;
            }
            if hd - h.radius_mm >= l1_max_r + 0.08 {
                // Through-hole exiting the exposed step face at z = l0.z1_mm
                let (fh, tl, bl) = self.emit_split_cylinder_faces(
                    h.cx_mm,
                    h.cy_mm,
                    h.radius_mm,
                    l0.z0_mm,
                    l0.z1_mm,
                    false,
                );
                all_faces.extend(fh);
                flange_hole_top.push(tl);
                flange_hole_bot.push(bl);
            } else if hd + h.radius_mm <= l1_min_r - 0.08 {
                // Blind hole entering from z = l0.z0_mm and capped cleanly at z = l0.z1_mm inside layer 1
                let (fh, tl, bl) = self.emit_split_cylinder_faces(
                    h.cx_mm,
                    h.cy_mm,
                    h.radius_mm,
                    l0.z0_mm,
                    l0.z1_mm,
                    false,
                );
                all_faces.extend(fh);
                all_faces.push(self.plane_face(
                    [h.cx_mm, h.cy_mm, l0.z1_mm],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    tl,
                    &[],
                    false,
                ));
                flange_hole_bot.push(bl);
            }
        }

        let (_, first_bl, first_z0, _) = layer_loops[0];
        let mut bot_in: Vec<usize> = bore_bot.into_iter().collect();
        bot_in.extend(flange_hole_bot);
        all_faces.push(self.plane_face(
            [0.0, 0.0, first_z0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            first_bl,
            &bot_in,
            false,
        ));

        let (last_tl, _, _, last_z1) = *layer_loops.last().unwrap();
        let top_in: Vec<usize> = bore_top.into_iter().collect();
        all_faces.push(self.plane_face(
            [0.0, 0.0, last_z1],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            last_tl,
            &top_in,
            true,
        ));

        for i in 0..(st.layers.len() - 1) {
            let (tl_lo, _, _, z_mid) = layer_loops[i];
            let (_, bl_hi, _, _) = layer_loops[i + 1];
            if layer_radii[i] >= layer_radii[i + 1] {
                let mut inner_lps = vec![bl_hi];
                if i == 0 {
                    inner_lps.extend(flange_hole_top.iter().copied());
                }
                all_faces.push(self.plane_face(
                    [0.0, 0.0, z_mid],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    tl_lo,
                    &inner_lps,
                    true,
                ));
            } else {
                all_faces.push(self.plane_face(
                    [0.0, 0.0, z_mid],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    bl_hi,
                    &[tl_lo],
                    false,
                ));
            }
        }

        let shell = self.emit_id_list("CLOSED_SHELL('',", &all_faces, ")");
        let esc = escape_step(&st.name);
        vec![self.emit_fmt(format_args!("MANIFOLD_SOLID_BREP('{esc}',#{shell})"))]
    }

    pub(super) fn emit_cad_spec_solids(&mut self, spec: &PartCadSpec) -> Vec<usize> {
        match &spec.body {
            CadBody::Empty => Vec::new(),
            CadBody::UnifiedRevolved(uni) => {
                let mut solids = Vec::with_capacity(1 + uni.extra_extrusions.len());
                solids.push(self.emit_unified_revolved_solid(uni));
                for ex in &uni.extra_extrusions {
                    solids.push(self.emit_extruded_solid(ex));
                }
                solids
            }
            CadBody::StackedExtrusions(st) => self.emit_stacked_extrusions_solids(st),
            CadBody::Extrusions(exts) => {
                exts.iter().map(|ex| self.emit_extruded_solid(ex)).collect()
            }
            CadBody::Revolutions(revs) => {
                revs.iter().map(|r| self.emit_revolved_solid(r)).collect()
            }
        }
    }
}

pub(super) fn signed_area_f64(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f64;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += a[0] * b[1] - a[1] * b[0];
    }
    0.5 * sum
}

pub(super) fn clean_2d_loop(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(prev) = out.last() {
            let d = (p[0] - prev[0]).hypot(p[1] - prev[1]);
            if d <= 1e-6 {
                continue;
            }
        }
        out.push(p);
    }
    if out.len() > 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-6 {
            out.pop();
        }
    }
    out
}
