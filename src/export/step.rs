use std::fmt::Write;
use std::path::Path;

use crate::design::{ActuatorDesign, GearboxSpec, validate_design};
use crate::geometry::{
    CadContour2D, ExtrudedCadPart, GeneratedAssembly, GeneratedPart, PartCadSpec, PartRole,
    RevolvedCadPart, StackedExtrusionsSolid, UnifiedRevolvedPart, cycloidal_disc_cad_part,
    rotor_bearing_z_bounds,
};
use crate::sim::solve_assembly_kinematics;

struct StepWriter {
    buf: String,
    next_id: usize,
    ctx_id: usize,
    app_ctx_id: usize,
    prod_ctx_id: usize,
    prod_def_ctx_id: usize,
}

impl StepWriter {
    fn new(description: &str, filename: &str) -> Self {
        let mut s = String::with_capacity(64 * 1024);
        let _ = writeln!(s, "ISO-10303-21;");
        let _ = writeln!(s, "HEADER;");
        let _ = writeln!(s, "FILE_DESCRIPTION(('{}'),'2;1');", escape_step(description));
        let _ = writeln!(
            s,
            "FILE_NAME('{}','2026-12-04T00:00:00',('Steps'),('Steps Actuator Studio'),'Steps Analytic AP214','Steps','');",
            escape_step(filename)
        );
        let _ = writeln!(
            s,
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN {{ 1 0 10303 214 1 1 1 1 }}'));"
        );
        let _ = writeln!(s, "ENDSEC;");
        let _ = writeln!(s, "DATA;");

        let mut w = Self {
            buf: s,
            next_id: 1,
            ctx_id: 0,
            app_ctx_id: 0,
            prod_ctx_id: 0,
            prod_def_ctx_id: 0,
        };
        w.write_global_context();
        w
    }

    fn emit(&mut self, entity: &str) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = writeln!(self.buf, "#{id}={entity};");
        id
    }

    fn write_global_context(&mut self) {
        self.app_ctx_id = self.emit("APPLICATION_CONTEXT('core data for automotive mechanical design processes')");
        let app = self.app_ctx_id;
        self.emit(&format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"
        ));
        self.prod_ctx_id = self.emit(&format!("PRODUCT_CONTEXT('',#{} ,'mechanical')", app));
        self.prod_def_ctx_id = self.emit(&format!(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"
        ));

        let len_u = self.emit("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        let ang_u = self.emit("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        let sol_u = self.emit("(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))");
        let unc = self.emit(&format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#{len_u},'distance_accuracy_value','confusion accuracy')"
        ));
        self.ctx_id = self.emit(&format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len_u},#{ang_u},#{sol_u}))REPRESENTATION_CONTEXT('Context3D','3D'))"
        ));
    }

    fn pt(&mut self, x: f64, y: f64, z: f64) -> usize {
        self.emit(&format!("CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}))"))
    }

    fn dir(&mut self, x: f64, y: f64, z: f64) -> usize {
        let len = (x * x + y * y + z * z).sqrt();
        let (nx, ny, nz) = if len > 1e-12 {
            (x / len, y / len, z / len)
        } else {
            (0.0, 0.0, 1.0)
        };
        self.emit(&format!("DIRECTION('',({nx:.8},{ny:.8},{nz:.8}))"))
    }

    fn axis2(&mut self, origin: [f64; 3], z_axis: [f64; 3], x_axis: [f64; 3]) -> usize {
        let p = self.pt(origin[0], origin[1], origin[2]);
        let dz = self.dir(z_axis[0], z_axis[1], z_axis[2]);
        let dx = self.dir(x_axis[0], x_axis[1], x_axis[2]);
        self.emit(&format!("AXIS2_PLACEMENT_3D('',#{p},#{dz},#{dx})"))
    }

    fn vertex(&mut self, x: f64, y: f64, z: f64) -> usize {
        let p = self.pt(x, y, z);
        self.emit(&format!("VERTEX_POINT('',#{p})"))
    }

    fn line_edge(&mut self, v0: usize, v1: usize, p0: [f64; 3], p1: [f64; 3]) -> usize {
        let cp = self.pt(p0[0], p0[1], p0[2]);
        let dv = self.dir(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
        let vec_id = self.emit(&format!("VECTOR('',#{dv},1.0)"));
        let line_id = self.emit(&format!("LINE('',#{cp},#{vec_id})"));
        self.emit(&format!("EDGE_CURVE('',#{v0},#{v1},#{line_id},.T.)"))
    }

    fn circle_arc_edge(&mut self, v0: usize, v1: usize, ax2: usize, radius: f64) -> usize {
        let circ_id = self.emit(&format!("CIRCLE('',#{ax2},{radius:.6})"));
        self.emit(&format!("EDGE_CURVE('',#{v0},#{v1},#{circ_id},.T.)"))
    }

    fn orient_edges_loop(&mut self, directed: &[(usize, bool)]) -> usize {
        let mut oe_ids = Vec::with_capacity(directed.len());
        for &(ec, sense) in directed {
            let s_str = if sense { ".T." } else { ".F." };
            oe_ids.push(format!("#{}", self.emit(&format!("ORIENTED_EDGE('',*,*,#{ec},{s_str})"))));
        }
        self.emit(&format!("EDGE_LOOP('',({}))", oe_ids.join(",")))
    }

    fn plane_face(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        ref_x: [f64; 3],
        outer_loop: usize,
        inner_loops: &[usize],
        same_sense: bool,
    ) -> usize {
        let ax = self.axis2(origin, normal, ref_x);
        let surf = self.emit(&format!("PLANE('',#{ax})"));
        let mut bounds = Vec::with_capacity(1 + inner_loops.len());
        bounds.push(format!(
            "#{}",
            self.emit(&format!("FACE_OUTER_BOUND('',#{outer_loop},.T.)"))
        ));
        for &hl in inner_loops {
            bounds.push(format!("#{}", self.emit(&format!("FACE_BOUND('',#{hl},.T.)"))));
        }
        let s_str = if same_sense { ".T." } else { ".F." };
        self.emit(&format!(
            "ADVANCED_FACE('',({}),#{surf},{s_str})",
            bounds.join(",")
        ))
    }

    fn emit_split_cylinder_faces(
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
        let cyl_surf = self.emit(&format!("CYLINDRICAL_SURFACE('',#{ax_cyl},{r:.6})"));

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

        let (faces, top_loop, bot_loop) = if is_outer {
            // +Y half: right-hand outward +Y (bot pos->neg, v_neg up, top neg->pos, v_pos down)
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
            let fb1 = self.emit(&format!("FACE_OUTER_BOUND('',#{l_h1},.T.)"));
            let fb2 = self.emit(&format!("FACE_OUTER_BOUND('',#{l_h2},.T.)"));
            let f1 = self.emit(&format!("ADVANCED_FACE('',(#{fb1}),#{cyl_surf},.T.)"));
            let f2 = self.emit(&format!("ADVANCED_FACE('',(#{fb2}),#{cyl_surf},.T.)"));
            // Cap loops (top CCW seen from +Z, bot CW seen from +Z)
            let tl = self.orient_edges_loop(&[(e_t_top_half, true), (e_t_bot_half, true)]);
            let bl = self.orient_edges_loop(&[(e_b_bot_half, false), (e_b_top_half, false)]);
            (vec![f1, f2], tl, bl)
        } else {
            // Inner cylinder bore: normal -r points into bore (same_sense = .F.)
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
            let fb1 = self.emit(&format!("FACE_OUTER_BOUND('',#{l_h1},.T.)"));
            let fb2 = self.emit(&format!("FACE_OUTER_BOUND('',#{l_h2},.T.)"));
            let f1 = self.emit(&format!("ADVANCED_FACE('',(#{fb1}),#{cyl_surf},.F.)"));
            let f2 = self.emit(&format!("ADVANCED_FACE('',(#{fb2}),#{cyl_surf},.F.)"));
            // Inner cap loops: top cap hole CW seen from +Z, bottom cap hole CCW seen from +Z
            let tl = self.orient_edges_loop(&[(e_t_bot_half, false), (e_t_top_half, false)]);
            let bl = self.orient_edges_loop(&[(e_b_top_half, true), (e_b_bot_half, true)]);
            (vec![f1, f2], tl, bl)
        };
        (faces, top_loop, bot_loop)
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
        // Ensure CCW order for polygon edge math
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

    fn emit_extruded_solid(&mut self, ex: &ExtrudedCadPart) -> usize {
        // Helical extrusion falls back to triangulated planar strips around Z if twist_rad != 0
        if ex.twist_rad.abs() > 1e-4 {
            let mesh = ex.to_tri_mesh(0.0, 0.0);
            return self.emit_tri_brep(&mesh);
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
            if let (Some(cb_r), Some(cb_d)) = (h.counterbore_radius_mm, h.counterbore_depth_mm)
                && cb_r > h.radius_mm + 0.04
                && cb_d > 0.04
                && cb_d < (z1 - z0) - 0.08
            {
                let z_step = if h.counterbore_from_top {
                    z1 - cb_d
                } else {
                    z0 + cb_d
                };
                if h.counterbore_from_top {
                    let (f_up, tl_cb, bl_cb) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, cb_r, z_step, z1, false);
                    let (f_lo, tl_th, bl_th) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.radius_mm, z0, z_step, false);
                    all_faces.extend(f_up);
                    all_faces.extend(f_lo);
                    // Reuse cylinder boundary edge loops directly so ZERO duplicate STEP edges are created
                    let seat_face = self.plane_face(
                        [h.cx_mm, h.cy_mm, z_step],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                        bl_cb,
                        &[tl_th],
                        true,
                    );
                    all_faces.push(seat_face);
                    top_inner_loops.push(tl_cb);
                    bot_inner_loops.push(bl_th);
                } else {
                    let (f_lo, tl_cb, bl_cb) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, cb_r, z0, z_step, false);
                    let (f_up, tl_th, bl_th) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.radius_mm, z_step, z1, false);
                    all_faces.extend(f_lo);
                    all_faces.extend(f_up);
                    let seat_face = self.plane_face(
                        [h.cx_mm, h.cy_mm, z_step],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                        tl_cb,
                        &[bl_th],
                        false,
                    );
                    all_faces.push(seat_face);
                    top_inner_loops.push(tl_th);
                    bot_inner_loops.push(bl_cb);
                }
            } else {
                let (f, tl, bl) = self.emit_split_cylinder_faces(
                    h.cx_mm,
                    h.cy_mm,
                    h.radius_mm,
                    z0,
                    z1,
                    false,
                );
                all_faces.extend(f);
                top_inner_loops.push(tl);
                bot_inner_loops.push(bl);
            }
        }

        let top_cap = self.plane_face([0.0, 0.0, z1], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], out_top, &top_inner_loops, true);
        let bot_cap = self.plane_face([0.0, 0.0, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], out_bot, &bot_inner_loops, false);
        all_faces.push(top_cap);
        all_faces.push(bot_cap);

        let face_list: Vec<String> = all_faces.iter().map(|id| format!("#{id}")).collect();
        let shell = self.emit(&format!("CLOSED_SHELL('',({}))", face_list.join(",")));
        self.emit(&format!(
            "MANIFOLD_SOLID_BREP('{}',#{shell})",
            escape_step(&ex.name)
        ))
    }

    fn emit_revolved_solid(&mut self, rev: &RevolvedCadPart) -> usize {
        let pts = clean_2d_loop(&rev.rz_profile_mm);
        let m = pts.len();
        let [cx, cy] = rev.axis_xy_mm;

        // Build closed CCW (r, z) rings at theta = 0 (+X) and theta = pi (-X)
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
            // CCW in (r, z): tangent = (dr, dz), outward radial/axial normal = (dz, -dr)
            let (surf, same_sense) = if dr.abs() < 1e-4 {
                let ax = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let cyl = self.emit(&format!("CYLINDRICAL_SURFACE('',#{ax},{r0:.6})"));
                (cyl, dz > 0.0)
            } else if dz.abs() < 1e-4 {
                let ax = self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
                let pl = self.emit(&format!("PLANE('',#{ax})"));
                (pl, dr < 0.0)
            } else {
                // Conical bevel segment
                let semi = (dr.abs() / dz.abs()).atan();
                let (ax, s_sense) = if dr * dz > 0.0 {
                    (
                        self.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                        dz > 0.0,
                    )
                } else {
                    (
                        self.axis2([cx, cy, z0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]),
                        dz > 0.0,
                    )
                };
                let con = self.emit(&format!("CONICAL_SURFACE('',#{ax},{r0:.6},{semi:.8})"));
                (con, s_sense)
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
            let fb0 = self.emit(&format!("FACE_OUTER_BOUND('',#{l0},.T.)"));
            let fb1 = self.emit(&format!("FACE_OUTER_BOUND('',#{l1},.T.)"));
            let s_str = if same_sense { ".T." } else { ".F." };
            faces.push(self.emit(&format!("ADVANCED_FACE('',(#{fb0}),#{surf},{s_str})")));
            faces.push(self.emit(&format!("ADVANCED_FACE('',(#{fb1}),#{surf},{s_str})")));
        }

        let face_list: Vec<String> = faces.iter().map(|id| format!("#{id}")).collect();
        let shell = self.emit(&format!("CLOSED_SHELL('',({}))", face_list.join(",")));
        self.emit(&format!(
            "MANIFOLD_SOLID_BREP('{}',#{shell})",
            escape_step(&rev.name)
        ))
    }

    fn emit_tri_brep(&mut self, mesh: &crate::geometry::TriMesh) -> usize {
        // Fallback exact planar triangulated closed B-Rep for helical/twisted gears
        let mut v_ids = Vec::with_capacity(mesh.positions.len());
        for &[x, y, z] in &mesh.positions {
            v_ids.push(self.vertex(x as f64, y as f64, z as f64));
        }
        let mut faces = Vec::with_capacity(mesh.indices.len());
        for &[i0, i1, i2] in &mesh.indices {
            let p0 = [
                mesh.positions[i0 as usize][0] as f64,
                mesh.positions[i0 as usize][1] as f64,
                mesh.positions[i0 as usize][2] as f64,
            ];
            let p1 = [
                mesh.positions[i1 as usize][0] as f64,
                mesh.positions[i1 as usize][1] as f64,
                mesh.positions[i1 as usize][2] as f64,
            ];
            let p2 = [
                mesh.positions[i2 as usize][0] as f64,
                mesh.positions[i2 as usize][1] as f64,
                mesh.positions[i2 as usize][2] as f64,
            ];
            let e0 = self.line_edge(v_ids[i0 as usize], v_ids[i1 as usize], p0, p1);
            let e1 = self.line_edge(v_ids[i1 as usize], v_ids[i2 as usize], p1, p2);
            let e2 = self.line_edge(v_ids[i2 as usize], v_ids[i0 as usize], p2, p0);
            let ux = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let vx = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let nx = [
                ux[1] * vx[2] - ux[2] * vx[1],
                ux[2] * vx[0] - ux[0] * vx[2],
                ux[0] * vx[1] - ux[1] * vx[0],
            ];
            let lp = self.orient_edges_loop(&[(e0, true), (e1, true), (e2, true)]);
            faces.push(self.plane_face(p0, nx, ux, lp, &[], true));
        }
        let face_list: Vec<String> = faces.iter().map(|id| format!("#{id}")).collect();
        let shell = self.emit(&format!("CLOSED_SHELL('',({}))", face_list.join(",")));
        self.emit(&format!("MANIFOLD_SOLID_BREP('HelicalSolid',#{shell})"))
    }

    fn emit_unified_revolved_solid(&mut self, uni: &UnifiedRevolvedPart) -> usize {
        let mut pts = clean_2d_loop(&uni.rz_profile_mm);
        if signed_area_f64(&pts) < 0.0 {
            pts.reverse();
        }
        let m = pts.len();
        if m < 3 {
            return self.emit_tri_brep(&uni.to_tri_mesh(0.0, 0.0));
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
                let cyl = self.emit(&format!("CYLINDRICAL_SURFACE('',#{ax},{r0:.6})"));
                (cyl, dz > 0.0)
            } else {
                let semi = (dr.abs() / dz.abs()).atan();
                let ax = if dr * dz > 0.0 {
                    self.axis2([0.0, 0.0, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
                } else {
                    self.axis2([0.0, 0.0, z0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0])
                };
                let con = self.emit(&format!("CONICAL_SURFACE('',#{ax},{r0:.6},{semi:.8})"));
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
            let fb0 = self.emit(&format!("FACE_OUTER_BOUND('',#{l0},.T.)"));
            let fb1 = self.emit(&format!("FACE_OUTER_BOUND('',#{l1},.T.)"));
            let s_str = if same_sense { ".T." } else { ".F." };
            faces.push(self.emit(&format!("ADVANCED_FACE('',(#{fb0}),#{surf},{s_str})")));
            faces.push(self.emit(&format!("ADVANCED_FACE('',(#{fb1}),#{surf},{s_str})")));
        }

        // 2. Pre-emit axial through/counterbored hole tunnels & standoff bosses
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
            let z0 = h.z_bot_mm;
            let z1 = h.z_top_mm;
            if let (Some(cb_r), Some(cb_d)) = (h.cb_r_mm, h.cb_depth_mm)
                && cb_r > h.through_r_mm + 0.04
                && cb_d > 0.04
                && cb_d < (z1 - z0) - 0.08
            {
                let z_step = if h.cb_from_top { z1 - cb_d } else { z0 + cb_d };
                if h.cb_from_top {
                    let (f_up, tl_cb, bl_cb) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, cb_r, z_step, z1, false);
                    let (f_lo, tl_th, bl_th) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.through_r_mm, z0, z_step, false);
                    faces.extend(f_up);
                    faces.extend(f_lo);
                    faces.push(self.plane_face(
                        [h.cx_mm, h.cy_mm, z_step],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                        bl_cb,
                        &[tl_th],
                        true,
                    ));
                    attachments.push(BoundLoopAttachment { z: z1, r_center: r_dist, hole_rad: cb_r, loop_id: tl_cb, expected_plus_z: true });
                    attachments.push(BoundLoopAttachment { z: z0, r_center: r_dist, hole_rad: h.through_r_mm, loop_id: bl_th, expected_plus_z: false });
                } else {
                    let (f_lo, tl_cb, bl_cb) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, cb_r, z0, z_step, false);
                    let (f_up, tl_th, bl_th) =
                        self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.through_r_mm, z_step, z1, false);
                    faces.extend(f_lo);
                    faces.extend(f_up);
                    faces.push(self.plane_face(
                        [h.cx_mm, h.cy_mm, z_step],
                        [0.0, 0.0, 1.0],
                        [1.0, 0.0, 0.0],
                        tl_cb,
                        &[bl_th],
                        false,
                    ));
                    attachments.push(BoundLoopAttachment { z: z1, r_center: r_dist, hole_rad: h.through_r_mm, loop_id: tl_th, expected_plus_z: true });
                    attachments.push(BoundLoopAttachment { z: z0, r_center: r_dist, hole_rad: cb_r, loop_id: bl_cb, expected_plus_z: false });
                }
            } else {
                let (f_h, tl, bl) =
                    self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.through_r_mm, z0, z1, false);
                faces.extend(f_h);
                attachments.push(BoundLoopAttachment { z: z1, r_center: r_dist, hole_rad: h.through_r_mm, loop_id: tl, expected_plus_z: true });
                attachments.push(BoundLoopAttachment { z: z0, r_center: r_dist, hole_rad: h.through_r_mm, loop_id: bl, expected_plus_z: false });
            }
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

        // 3. Emit horizontal annular PLANEs (dz == 0) with exact inner hole/boss bounds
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

        let face_list: Vec<String> = faces.iter().map(|id| format!("#{id}")).collect();
        let shell = self.emit(&format!("CLOSED_SHELL('',({}))", face_list.join(",")));
        self.emit(&format!(
            "MANIFOLD_SOLID_BREP('{}',#{shell})",
            escape_step(&uni.name)
        ))
    }

    fn emit_stacked_extrusions_solid(&mut self, st: &StackedExtrusionsSolid) -> usize {
        if st.layers.is_empty() {
            return self.emit_tri_brep(&crate::geometry::TriMesh::empty());
        }
        if st.layers.len() == 1 {
            return self.emit_extruded_solid(&st.layers[0]);
        }
        if st.layers.iter().any(|l| l.twist_rad.abs() > 1e-4) {
            let mut combined = crate::geometry::TriMesh::empty();
            for l in &st.layers {
                combined.append_translated(&l.to_tri_mesh(0.0, 0.0), [0.0, 0.0, 0.0]);
            }
            return self.emit_tri_brep(&combined);
        }

        let mut all_faces = Vec::new();
        let z_start = st.layers.first().unwrap().z0_mm;
        let z_end = st.layers.last().unwrap().z1_mm;

        // Shared continuous coaxial bore from bottom of stack to top of stack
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
            let (wf, tl, bl) = self.emit_contour_prism(&layer.outer, layer.z0_mm, layer.z1_mm, true);
            all_faces.extend(wf);
            layer_loops.push((tl, bl, layer.z0_mm, layer.z1_mm));
            let area = if let Some((_, r)) = layer.outer.exact_circle {
                std::f64::consts::PI * r * r
            } else {
                signed_area_f64(&layer.outer.points_mm).abs()
            };
            layer_radii.push(area);
        }

        // Layer 0 outer drive flange holes (e.g., 4x coupler bolt + 2x dowel holes on SunGear_DriveHub / EccentricCam_DriveCollar)
        let mut flange_hole_bot = Vec::new();
        let mut flange_hole_top = Vec::new();
        let l0 = &st.layers[0];
        let l1 = &st.layers[1];
        let l1_max_r = l1
            .outer
            .exact_circle
            .map(|(c, r)| c[0].hypot(c[1]) + r)
            .unwrap_or_else(|| {
                l1.outer
                    .points_mm
                    .iter()
                    .map(|p| p[0].hypot(p[1]))
                    .fold(0.0_f64, f64::max)
            });
        let l0_max_r = l0
            .outer
            .exact_circle
            .map(|(c, r)| c[0].hypot(c[1]) + r)
            .unwrap_or_else(|| {
                l0.outer
                    .points_mm
                    .iter()
                    .map(|p| p[0].hypot(p[1]))
                    .fold(0.0_f64, f64::max)
            });
        for h in &l0.circular_holes {
            let hd = h.cx_mm.hypot(h.cy_mm);
            if hd - h.radius_mm >= l1_max_r + 0.08 && hd + h.radius_mm <= l0_max_r - 0.08 {
                let (fh, tl, bl) =
                    self.emit_split_cylinder_faces(h.cx_mm, h.cy_mm, h.radius_mm, l0.z0_mm, l0.z1_mm, false);
                all_faces.extend(fh);
                flange_hole_top.push(tl);
                flange_hole_bot.push(bl);
            }
        }

        // Bottom cap (-Z)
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

        // Top cap (+Z)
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

        // Transition planar shoulders between adjacent layers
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

        let face_list: Vec<String> = all_faces.iter().map(|id| format!("#{id}")).collect();
        let shell = self.emit(&format!("CLOSED_SHELL('',({}))", face_list.join(",")));
        self.emit(&format!(
            "MANIFOLD_SOLID_BREP('{}',#{shell})",
            escape_step(&st.name)
        ))
    }

    fn emit_cad_spec_solids(&mut self, spec: &PartCadSpec) -> Vec<usize> {
        if let Some(ref uni) = spec.unified_revolved {
            return vec![self.emit_unified_revolved_solid(uni)];
        }
        if let Some(ref st) = spec.stacked_solid {
            return vec![self.emit_stacked_extrusions_solid(st)];
        }
        let mut solids = Vec::with_capacity(spec.extrusions.len() + spec.revolutions.len());
        for ex in &spec.extrusions {
            solids.push(self.emit_extruded_solid(ex));
        }
        for rev in &spec.revolutions {
            solids.push(self.emit_revolved_solid(rev));
        }
        solids
    }

    fn bind_product_shape(&mut self, product_name: &str, solid_ids: &[usize]) -> (usize, usize, usize) {
        let app_ctx = self.app_ctx_id;
        let prod_ctx = self.prod_ctx_id;
        let pd_ctx = self.prod_def_ctx_id;
        let ctx = self.ctx_id;

        let prod = self.emit(&format!(
            "PRODUCT('{n}','{n}','',(#{prod_ctx}))",
            n = escape_step(product_name)
        ));
        let pdf = self.emit(&format!("PRODUCT_DEFINITION_FORMATION('','',#{prod})"));
        let pd = self.emit(&format!(
            "PRODUCT_DEFINITION('design','',#{pdf},#{pd_ctx})"
        ));
        let pds = self.emit(&format!(
            "PRODUCT_DEFINITION_SHAPE('','',#{pd})"
        ));
        let origin_ax = self.axis2([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
        let mut items: Vec<String> = solid_ids.iter().map(|id| format!("#{id}")).collect();
        items.push(format!("#{origin_ax}"));
        let shape_rep = self.emit(&format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{}',({}),#{ctx})",
            escape_step(product_name),
            items.join(",")
        ));
        self.emit(&format!(
            "SHAPE_DEFINITION_REPRESENTATION(#{pds},#{shape_rep})"
        ));
        let _ = app_ctx;
        (pd, shape_rep, origin_ax)
    }

    fn place_instance(
        &mut self,
        inst_id: &str,
        inst_desc: &str,
        parent: (usize, usize),
        child: (usize, usize, usize),
        pose: ([f64; 3], [f64; 3], [f64; 3]),
    ) {
        let (top_pd, top_shape_rep) = parent;
        let (child_pd, child_shape_rep, child_origin_ax) = child;
        let (origin, z_axis, x_axis) = pose;
        let dest_ax = self.axis2(origin, z_axis, x_axis);
        let idt = self.emit(&format!(
            "ITEM_DEFINED_TRANSFORMATION('','',#{child_origin_ax},#{dest_ax})"
        ));
        let rr = self.emit(&format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{child_shape_rep},#{top_shape_rep})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt})SHAPE_REPRESENTATION_RELATIONSHIP())"
        ));
        let nauo = self.emit(&format!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}','{}','',#{top_pd},#{child_pd},$)",
            escape_step(inst_id),
            escape_step(inst_desc)
        ));
        let pds_rel = self.emit(&format!("PRODUCT_DEFINITION_SHAPE('','',#{nauo})"));
        self.emit(&format!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{pds_rel})"
        ));
    }

    fn finish(mut self) -> String {
        let _ = writeln!(self.buf, "ENDSEC;");
        let _ = writeln!(self.buf, "END-ISO-10303-21;");
        self.buf
    }
}

fn escape_step(s: &str) -> String {
    s.replace('\'', "''")
}

fn signed_area_f64(pts: &[[f64; 2]]) -> f64 {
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

fn clean_2d_loop(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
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

/// Export a single custom-manufactured CAD part to ISO 10303-21 AP214 `.step` text.
pub fn export_part_step_string(design: &ActuatorDesign, part: &GeneratedPart) -> Result<String, String> {
    let spec = part
        .cad_spec
        .as_ref()
        .ok_or_else(|| format!("Part {} has no parametric CAD spec for STEP export", part.name))?;
    if spec.is_empty() {
        return Err(format!("Part {} has empty solid list", part.name));
    }
    let filename = format!("{}.step", part.role.file_stem());
    let mut writer = StepWriter::new(&format!("{} - {}", design.name, part.name), &filename);
    let solids = writer.emit_cad_spec_solids(spec);
    writer.bind_product_shape(part.role.file_stem(), &solids);
    Ok(writer.finish())
}

/// Export all custom-manufactured parts as individual `(filename, step_text)` entries
/// plus an assembly-level `<name>_assembly.step`.
pub fn collect_step_entries(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
) -> Result<Vec<(String, String)>, String> {
    let mut out = Vec::new();
    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        if let Some(ref spec) = part.cad_spec
            && !spec.is_empty()
        {
            let txt = export_part_step_string(design, part)?;
            out.push((format!("{}.step", part.role.file_stem()), txt));
        }
    }

    // Combined multi-body assembly STEP
    let asm_filename = format!("{}_assembly.step", design.name.to_lowercase().replace(' ', "_"));
    let mut writer = StepWriter::new(&format!("{} Full Assembly", design.name), &asm_filename);
    let asm_prod_ctx = writer.prod_ctx_id;
    let asm_pd_ctx = writer.prod_def_ctx_id;
    let ctx = writer.ctx_id;

    let top_prod = writer.emit(&format!(
        "PRODUCT('{n}','{n}','',(#{asm_prod_ctx}))",
        n = escape_step(&design.name)
    ));
    let top_pdf = writer.emit(&format!("PRODUCT_DEFINITION_FORMATION('','',#{top_prod})"));
    let top_pd = writer.emit(&format!(
        "PRODUCT_DEFINITION('assembly','',#{top_pdf},#{asm_pd_ctx})"
    ));
    let top_pds = writer.emit(&format!("PRODUCT_DEFINITION_SHAPE('','',#{top_pd})"));
    let top_ax = writer.axis2([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let top_shape_rep = writer.emit(&format!(
        "SHAPE_REPRESENTATION('{}',(#{top_ax}),#{ctx})",
        escape_step(&design.name)
    ));
    writer.emit(&format!(
        "SHAPE_DEFINITION_REPRESENTATION(#{top_pds},#{top_shape_rep})"
    ));

    let rep = validate_design(design);
    let cots = &rep.cots;
    let kin_pose = solve_assembly_kinematics(design, 0.0);

    for part in &asm.parts {
        if !part.printable_for_stl {
            continue;
        }
        let Some(ref spec) = part.cad_spec else {
            continue;
        };
        if spec.is_empty() {
            continue;
        }
        let solids = writer.emit_cad_spec_solids(spec);
        let (child_pd, child_rep, child_ax) = writer.bind_product_shape(part.role.file_stem(), &solids);

        if part.role == PartRole::PlanetGear {
            match &design.gearbox {
                GearboxSpec::Planetary(g) => {
                    let np = g.num_planets.max(1);
                    for k in 0..np {
                        let p = kin_pose.orbiting_elements.get(k as usize).cloned();
                        let (px, py, spin) = match p {
                            Some(elem) => (elem.x_mm as f64, elem.y_mm as f64, elem.world_spin_rad as f64),
                            None => {
                                let orbit_r = (0.5 * g.module_mm * (g.sun_teeth + g.planet_teeth) as f32) as f64;
                                let a = std::f64::consts::TAU * (k as f64) / (np as f64);
                                (orbit_r * a.cos(), orbit_r * a.sin(), a)
                            }
                        };
                        writer.place_instance(
                            &format!("planet_{}", k + 1),
                            &format!("Planet Gear {}", k + 1),
                            (top_pd, top_shape_rep),
                            (child_pd, child_rep, child_ax),
                            ([px, py, 0.0], [0.0, 0.0, 1.0], [spin.cos(), spin.sin(), 0.0]),
                        );
                    }
                }
                GearboxSpec::Cycloidal(c) => {
                    let disc_n = c.disc_count.clamp(1, 2);
                    let disc_t = c.disc_thickness_mm.max(2.5);
                    let disc_gap = c.disc_spacing_mm();
                    let ecc = c.eccentricity_mm as f64;
                    writer.place_instance(
                        "cycloidal_disc_a",
                        "Cycloidal Disc A (0 deg)",
                        (top_pd, top_shape_rep),
                        (child_pd, child_rep, child_ax),
                        ([ecc, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                    );
                    if disc_n == 2 {
                        let disc_b_cad = cycloidal_disc_cad_part(
                            c,
                            cots,
                            1.0,
                            0.0,
                            disc_t,
                            "CycloidalDisc_B",
                        );
                        let disc_b_solid = writer.emit_extruded_solid(&disc_b_cad);
                        let (db_pd, db_rep, db_ax) =
                            writer.bind_product_shape("cycloidal_disc_b", &[disc_b_solid]);
                        writer.place_instance(
                            "cycloidal_disc_b",
                            "Cycloidal Disc B (180 deg)",
                            (top_pd, top_shape_rep),
                            (db_pd, db_rep, db_ax),
                            ([-ecc, 0.0, (disc_t + disc_gap) as f64], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                        );
                    }
                }
            }
        } else {
            writer.place_instance(
                part.role.file_stem(),
                &part.name,
                (top_pd, top_shape_rep),
                (child_pd, child_rep, child_ax),
                ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            );
        }
    }

    // Also include positioned COTS Main Output Bearing, Rotor Bearing, Planet/Cam Bearings & DIN 6325 Pins in _assembly.step
    let gear_top = design.gearbox.face_width_total_mm() as f64;
    let z_brg_bot = gear_top + design.housing.axial_clearance_mm as f64;
    let out_brg_part = ExtrudedCadPart {
        name: format!("COTS_{}", cots.main_output_bearing.sku),
        z0_mm: z_brg_bot,
        z1_mm: z_brg_bot + cots.main_output_bearing.width_mm.max(4.0) as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, (0.5 * cots.main_output_bearing.od_mm) as f64, 48, "COTS"),
        inner_loops: vec![CadContour2D::circle(0.0, 0.0, (0.5 * cots.main_output_bearing.bore_mm) as f64, 48, "COTS")],
        circular_holes: Vec::new(),
    };
    let ob_solid = writer.emit_extruded_solid(&out_brg_part);
    let (ob_pd, ob_rep, ob_ax) = writer.bind_product_shape(cots.main_output_bearing.sku, &[ob_solid]);
    writer.place_instance(
        "cots_main_output_bearing",
        cots.main_output_bearing.sku,
        (top_pd, top_shape_rep),
        (ob_pd, ob_rep, ob_ax),
        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
    );

    let driver_bay_mm = (design.motor.stator_od_mm * 0.10).clamp(6.5, 11.0);
    let z_endbell_bot = -design.housing.axial_clearance_mm
        - design.motor.rotor_bell_height_mm()
        - design.housing.axial_clearance_mm
        - 1.6
        - driver_bay_mm
        - design.housing.flange_thickness_mm;
    let (rb_z0_f32, rb_z1_f32) = rotor_bearing_z_bounds(design, cots, z_endbell_bot);
    let rear_brg_part = ExtrudedCadPart {
        name: format!("COTS_{}", cots.rotor_bearing.sku),
        z0_mm: rb_z0_f32 as f64,
        z1_mm: rb_z1_f32 as f64,
        twist_rad: 0.0,
        axial_slices: 1,
        outer: CadContour2D::circle(0.0, 0.0, (0.5 * cots.rotor_bearing.od_mm) as f64, 36, "COTS"),
        inner_loops: vec![CadContour2D::circle(0.0, 0.0, (0.5 * cots.rotor_bearing.bore_mm) as f64, 36, "COTS")],
        circular_holes: Vec::new(),
    };
    let rb_solid = writer.emit_extruded_solid(&rear_brg_part);
    let (rb_pd, rb_rep, rb_ax) = writer.bind_product_shape(cots.rotor_bearing.sku, &[rb_solid]);
    writer.place_instance(
        "cots_rotor_bearing",
        cots.rotor_bearing.sku,
        (top_pd, top_shape_rep),
        (rb_pd, rb_rep, rb_ax),
        ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
    );

    // Positioned COTS planet/cam bearings & DIN 6325 carrier/output pins
    match &design.gearbox {
        GearboxSpec::Planetary(g) => {
            let brg_w = cots.planet_or_cam_bearing.width_mm.min(g.face_width_mm).max(2.0) as f64;
            let zb0 = 0.5 * (g.face_width_mm as f64 - brg_w);
            let pb_part = ExtrudedCadPart {
                name: format!("COTS_{}", cots.planet_or_cam_bearing.sku),
                z0_mm: zb0,
                z1_mm: zb0 + brg_w,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, (0.5 * cots.planet_or_cam_bearing.od_mm) as f64, 32, "COTS"),
                inner_loops: vec![CadContour2D::circle(0.0, 0.0, (0.5 * cots.planet_or_cam_bearing.bore_mm) as f64, 32, "COTS")],
                circular_holes: Vec::new(),
            };
            let pb_solid = writer.emit_extruded_solid(&pb_part);
            let (pb_pd, pb_rep, pb_ax) = writer.bind_product_shape(cots.planet_or_cam_bearing.sku, &[pb_solid]);

            let z_carrier_top = (z_brg_bot + cots.main_output_bearing.width_mm.max(4.0) as f64)
                .max(z_brg_bot + design.housing.flange_thickness_mm as f64);
            let pin_part = ExtrudedCadPart {
                name: format!("COTS_DIN6325_{:.0}mm", cots.planet_or_output_pin.diameter_mm),
                z0_mm: -0.45,
                z1_mm: z_carrier_top + cots.planet_pin_eclip.thickness_mm as f64 + 0.30,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, (0.5 * cots.planet_or_output_pin.diameter_mm) as f64, 24, "COTS"),
                inner_loops: Vec::new(),
                circular_holes: Vec::new(),
            };
            let pin_solid = writer.emit_extruded_solid(&pin_part);
            let (pn_pd, pn_rep, pn_ax) = writer.bind_product_shape(&pin_part.name, &[pin_solid]);

            let orbit_r = (0.5 * g.module_mm * (g.sun_teeth + g.planet_teeth) as f32) as f64;
            let np = g.num_planets.max(1);
            for k in 0..np {
                let a = std::f64::consts::TAU * (k as f64) / (np as f64);
                let px = orbit_r * a.cos();
                let py = orbit_r * a.sin();
                writer.place_instance(
                    &format!("cots_planet_brg_{}", k + 1),
                    cots.planet_or_cam_bearing.sku,
                    (top_pd, top_shape_rep),
                    (pb_pd, pb_rep, pb_ax),
                    ([px, py, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
                writer.place_instance(
                    &format!("cots_carrier_pin_{}", k + 1),
                    &pin_part.name,
                    (top_pd, top_shape_rep),
                    (pn_pd, pn_rep, pn_ax),
                    ([px, py, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
            }
        }
        GearboxSpec::Cycloidal(c) => {
            let z_carrier_top = (z_brg_bot + cots.main_output_bearing.width_mm.max(4.0) as f64)
                .max(z_brg_bot + design.housing.flange_thickness_mm as f64);
            let pin_part = ExtrudedCadPart {
                name: format!("COTS_DIN6325_{:.0}mm", cots.planet_or_output_pin.diameter_mm),
                z0_mm: 0.15,
                z1_mm: z_carrier_top - 0.15,
                twist_rad: 0.0,
                axial_slices: 1,
                outer: CadContour2D::circle(0.0, 0.0, (0.5 * cots.planet_or_output_pin.diameter_mm) as f64, 24, "COTS"),
                inner_loops: Vec::new(),
                circular_holes: Vec::new(),
            };
            let pin_solid = writer.emit_extruded_solid(&pin_part);
            let (pn_pd, pn_rep, pn_ax) = writer.bind_product_shape(&pin_part.name, &[pin_solid]);
            let out_r = 0.5 * c.output_pin_circle_mm as f64;
            let n_out = c.output_pin_count.clamp(3, 12);
            for k in 0..n_out {
                let a = std::f64::consts::TAU * (k as f64) / (n_out as f64);
                writer.place_instance(
                    &format!("cots_output_pin_{}", k + 1),
                    &pin_part.name,
                    (top_pd, top_shape_rep),
                    (pn_pd, pn_rep, pn_ax),
                    ([out_r * a.cos(), out_r * a.sin(), 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
                );
            }
        }
    }

    out.push((asm_filename, writer.finish()));
    Ok(out)
}

pub fn export_all_steps(
    design: &ActuatorDesign,
    asm: &GeneratedAssembly,
    dir: &Path,
) -> Result<(), String> {
    std::fs::create_dir_all(dir)
        .map_err(|e| format!("Failed to create STEP dir {}: {e}", dir.display()))?;
    for (name, txt) in collect_step_entries(design, asm)? {
        let p = dir.join(name);
        std::fs::write(&p, txt).map_err(|e| format!("Failed to write {}: {e}", p.display()))?;
    }
    Ok(())
}
