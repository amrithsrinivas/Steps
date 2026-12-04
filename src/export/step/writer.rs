//! Low-level ISO 10303-21 AP214 ASCII STEP writer with `fmt::Write` streaming and direction caching.

use std::collections::HashMap;
use std::fmt::{self, Write};
use std::time::{SystemTime, UNIX_EPOCH};

pub(super) struct StepWriter {
    buf: String,
    next_id: usize,
    pub(super) ctx_id: usize,
    pub(super) prod_ctx_id: usize,
    pub(super) prod_def_ctx_id: usize,
    dir_cache: HashMap<[i64; 3], usize>,
}

impl StepWriter {
    pub(super) fn new(description: &str, filename: &str) -> Self {
        let mut s = String::with_capacity(64 * 1024);
        let ts = iso8601_utc_now();
        let _ = writeln!(s, "ISO-10303-21;");
        let _ = writeln!(s, "HEADER;");
        let _ = writeln!(
            s,
            "FILE_DESCRIPTION(('{}'),'2;1');",
            escape_step(description)
        );
        let _ = writeln!(
            s,
            "FILE_NAME('{}','{}',('Steps'),('Steps Actuator Studio'),'Steps Analytic AP214','Steps','');",
            escape_step(filename),
            ts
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
            prod_ctx_id: 0,
            prod_def_ctx_id: 0,
            dir_cache: HashMap::with_capacity(32),
        };
        w.write_global_context();
        w
    }

    #[inline]
    pub(super) fn emit_fmt(&mut self, args: fmt::Arguments<'_>) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.buf, "#{id}=");
        let _ = self.buf.write_fmt(args);
        let _ = writeln!(self.buf, ";");
        id
    }

    #[inline]
    pub(super) fn emit(&mut self, entity: &str) -> usize {
        self.emit_fmt(format_args!("{entity}"))
    }

    pub(super) fn emit_id_list(&mut self, prefix: &str, ids: &[usize], suffix: &str) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.buf, "#{id}={prefix}(");
        for (i, item_id) in ids.iter().enumerate() {
            if i > 0 {
                self.buf.push(',');
            }
            let _ = write!(self.buf, "#{item_id}");
        }
        let _ = writeln!(self.buf, "){suffix};");
        id
    }

    fn write_global_context(&mut self) {
        let app = self
            .emit("APPLICATION_CONTEXT('core data for automotive mechanical design processes')");
        self.emit_fmt(format_args!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#{app})"
        ));
        self.prod_ctx_id =
            self.emit_fmt(format_args!("PRODUCT_CONTEXT('',#{} ,'mechanical')", app));
        self.prod_def_ctx_id = self.emit_fmt(format_args!(
            "PRODUCT_DEFINITION_CONTEXT('part definition',#{app},'design')"
        ));

        let len_u = self.emit("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        let ang_u = self.emit("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        let sol_u = self.emit("(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))");
        let unc = self.emit_fmt(format_args!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04),#{len_u},'distance_accuracy_value','confusion accuracy')"
        ));
        self.ctx_id = self.emit_fmt(format_args!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len_u},#{ang_u},#{sol_u}))REPRESENTATION_CONTEXT('Context3D','3D'))"
        ));
    }

    pub(super) fn pt(&mut self, x: f64, y: f64, z: f64) -> usize {
        self.emit_fmt(format_args!("CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}))"))
    }

    pub(super) fn dir(&mut self, x: f64, y: f64, z: f64) -> usize {
        let len = (x * x + y * y + z * z).sqrt();
        let (nx, ny, nz) = if len > 1e-12 {
            (x / len, y / len, z / len)
        } else {
            (0.0, 0.0, 1.0)
        };
        let key = [
            (nx * 1e7).round() as i64,
            (ny * 1e7).round() as i64,
            (nz * 1e7).round() as i64,
        ];
        if let Some(&cached) = self.dir_cache.get(&key) {
            return cached;
        }
        let id = self.emit_fmt(format_args!("DIRECTION('',({nx:.8},{ny:.8},{nz:.8}))"));
        self.dir_cache.insert(key, id);
        id
    }

    pub(super) fn axis2(&mut self, origin: [f64; 3], z_axis: [f64; 3], x_axis: [f64; 3]) -> usize {
        let p = self.pt(origin[0], origin[1], origin[2]);
        let dz = self.dir(z_axis[0], z_axis[1], z_axis[2]);
        let dx = self.dir(x_axis[0], x_axis[1], x_axis[2]);
        self.emit_fmt(format_args!("AXIS2_PLACEMENT_3D('',#{p},#{dz},#{dx})"))
    }

    pub(super) fn vertex(&mut self, x: f64, y: f64, z: f64) -> usize {
        let p = self.pt(x, y, z);
        self.emit_fmt(format_args!("VERTEX_POINT('',#{p})"))
    }

    pub(super) fn line_edge(&mut self, v0: usize, v1: usize, p0: [f64; 3], p1: [f64; 3]) -> usize {
        let cp = self.pt(p0[0], p0[1], p0[2]);
        let dv = self.dir(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
        let vec_id = self.emit_fmt(format_args!("VECTOR('',#{dv},1.0)"));
        let line_id = self.emit_fmt(format_args!("LINE('',#{cp},#{vec_id})"));
        self.emit_fmt(format_args!("EDGE_CURVE('',#{v0},#{v1},#{line_id},.T.)"))
    }

    pub(super) fn circle_arc_edge(
        &mut self,
        v0: usize,
        v1: usize,
        ax2: usize,
        radius: f64,
    ) -> usize {
        let circ_id = self.emit_fmt(format_args!("CIRCLE('',#{ax2},{radius:.6})"));
        self.emit_fmt(format_args!("EDGE_CURVE('',#{v0},#{v1},#{circ_id},.T.)"))
    }

    pub(super) fn orient_edges_loop(&mut self, directed: &[(usize, bool)]) -> usize {
        let mut oe_ids = Vec::with_capacity(directed.len());
        for &(ec, sense) in directed {
            let s_str = if sense { ".T." } else { ".F." };
            oe_ids.push(self.emit_fmt(format_args!("ORIENTED_EDGE('',*,*,#{ec},{s_str})")));
        }
        self.emit_id_list("EDGE_LOOP('',", &oe_ids, ")")
    }

    pub(super) fn plane_face(
        &mut self,
        origin: [f64; 3],
        normal: [f64; 3],
        ref_x: [f64; 3],
        outer_loop: usize,
        inner_loops: &[usize],
        same_sense: bool,
    ) -> usize {
        let ax = self.axis2(origin, normal, ref_x);
        let surf = self.emit_fmt(format_args!("PLANE('',#{ax})"));
        let mut bounds = Vec::with_capacity(1 + inner_loops.len());
        bounds.push(self.emit_fmt(format_args!("FACE_OUTER_BOUND('',#{outer_loop},.T.)")));
        for &hl in inner_loops {
            bounds.push(self.emit_fmt(format_args!("FACE_BOUND('',#{hl},.T.)")));
        }
        let s_str = if same_sense { ".T." } else { ".F." };
        let id = self.next_id;
        self.next_id += 1;
        let _ = write!(self.buf, "#{id}=ADVANCED_FACE('',(");
        for (i, b) in bounds.iter().enumerate() {
            if i > 0 {
                self.buf.push(',');
            }
            let _ = write!(self.buf, "#{b}");
        }
        let _ = writeln!(self.buf, "),#{surf},{s_str});");
        id
    }

    pub(super) fn bind_product_shape(
        &mut self,
        product_name: &str,
        solid_ids: &[usize],
    ) -> (usize, usize, usize) {
        let prod_ctx = self.prod_ctx_id;
        let pd_ctx = self.prod_def_ctx_id;
        let ctx = self.ctx_id;
        let esc = escape_step(product_name);

        let prod = self.emit_fmt(format_args!("PRODUCT('{esc}','{esc}','',(#{prod_ctx}))"));
        let pdf = self.emit_fmt(format_args!("PRODUCT_DEFINITION_FORMATION('','',#{prod})"));
        let pd = self.emit_fmt(format_args!(
            "PRODUCT_DEFINITION('design','',#{pdf},#{pd_ctx})"
        ));
        let pds = self.emit_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));
        let origin_ax = self.axis2([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);

        let mut items = Vec::with_capacity(solid_ids.len() + 1);
        items.extend_from_slice(solid_ids);
        items.push(origin_ax);
        let shape_rep = self.emit_id_list(
            &format!("ADVANCED_BREP_SHAPE_REPRESENTATION('{esc}',"),
            &items,
            &format!(",#{ctx})"),
        );
        self.emit_fmt(format_args!(
            "SHAPE_DEFINITION_REPRESENTATION(#{pds},#{shape_rep})"
        ));
        (pd, shape_rep, origin_ax)
    }

    pub(super) fn place_instance(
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
        let idt = self.emit_fmt(format_args!(
            "ITEM_DEFINED_TRANSFORMATION('','',#{child_origin_ax},#{dest_ax})"
        ));
        let rr = self.emit_fmt(format_args!(
            "(REPRESENTATION_RELATIONSHIP('','',#{child_shape_rep},#{top_shape_rep})REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt})SHAPE_REPRESENTATION_RELATIONSHIP())"
        ));
        let e_id = escape_step(inst_id);
        let e_desc = escape_step(inst_desc);
        let nauo = self.emit_fmt(format_args!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{e_id}','{e_desc}','',#{top_pd},#{child_pd},$)"
        ));
        let pds_rel = self.emit_fmt(format_args!("PRODUCT_DEFINITION_SHAPE('','',#{nauo})"));
        self.emit_fmt(format_args!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{pds_rel})"
        ));
    }

    pub(super) fn finish(mut self) -> String {
        let _ = writeln!(self.buf, "ENDSEC;");
        let _ = writeln!(self.buf, "END-ISO-10303-21;");
        self.buf
    }
}

pub(super) fn escape_step(s: &str) -> String {
    s.replace('\'', "''")
}

/// Format current UTC wall-clock time as ISO-8601 `YYYY-MM-DDTHH:MM:SS` without external date crates.
fn iso8601_utc_now() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    let hh = rem / 3600;
    let mm = (rem % 3600) / 60;
    let ss = rem % 60;

    // Howard Hinnant civil-from-days algorithm
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(m <= 2);
    format!("{year:04}-{m:02}-{d:02}T{hh:02}:{mm:02}:{ss:02}")
}
