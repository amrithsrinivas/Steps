use glam::Vec2;

use super::extrude::{
    CounterboreHole2D, circle_contour, extrude_annular_contour, extrude_counterbored_slab,
    extrude_multi_hole_region, extrude_multi_hole_region_with_straight_holes, revolve_profile_rz,
};
use super::tri_mesh::TriMesh;

#[derive(Debug, Clone, PartialEq)]
pub struct CadContour2D {
    pub points_mm: Vec<[f64; 2]>,
    pub exact_circle: Option<([f64; 2], f64)>,
    pub layer: &'static str,
}

impl CadContour2D {
    pub fn from_vec2(pts: &[Vec2], layer: &'static str) -> Self {
        Self {
            points_mm: pts.iter().map(|p| [p.x as f64, p.y as f64]).collect(),
            exact_circle: None,
            layer,
        }
    }

    pub fn circle(cx: f64, cy: f64, radius_mm: f64, segments: usize, layer: &'static str) -> Self {
        let pts = circle_contour(radius_mm as f32, segments)
            .into_iter()
            .map(|p| [p.x as f64 + cx, p.y as f64 + cy])
            .collect();
        Self {
            points_mm: pts,
            exact_circle: Some(([cx, cy], radius_mm)),
            layer,
        }
    }

    pub fn to_vec2_offset(&self, outward_offset_mm: f64) -> Vec<Vec2> {
        if let Some(([cx, cy], r)) = self.exact_circle {
            let new_r = (r + outward_offset_mm).max(0.25) as f32;
            return circle_contour(new_r, self.points_mm.len().max(16))
                .into_iter()
                .map(|p| Vec2::new(p.x + cx as f32, p.y + cy as f32))
                .collect();
        }
        let mut raw: Vec<Vec2> = Vec::with_capacity(self.points_mm.len());
        for p in &self.points_mm {
            let v = Vec2::new(p[0] as f32, p[1] as f32);
            if raw.last().is_none_or(|prev| prev.distance(v) > 1e-4) {
                raw.push(v);
            }
        }
        if raw.len() > 2 && raw.first().unwrap().distance(*raw.last().unwrap()) < 1e-4 {
            raw.pop();
        }
        if outward_offset_mm.abs() < 1e-5 || raw.len() < 3 {
            return raw;
        }
        // Check winding so CW contours offset with the same physical outward sign as CCW contours
        let mut area2 = 0.0_f32;
        for i in 0..raw.len() {
            let a = raw[i];
            let b = raw[(i + 1) % raw.len()];
            area2 += a.x * b.y - a.y * b.x;
        }
        let winding_sign = if area2 < 0.0 { -1.0_f32 } else { 1.0_f32 };
        let n = raw.len();
        let off = outward_offset_mm as f32;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let p_prev = raw[(i + n - 1) % n];
            let p_curr = raw[i];
            let p_next = raw[(i + 1) % n];
            let d1 = (p_curr - p_prev).normalize_or_zero();
            let d2 = (p_next - p_curr).normalize_or_zero();
            let n1 = Vec2::new(d1.y, -d1.x) * winding_sign;
            let n2 = Vec2::new(d2.y, -d2.x) * winding_sign;
            let bis = (n1 + n2).normalize_or_zero();
            let denom = bis.dot(n1).abs().max(0.5);
            out.push(p_curr + bis * (off / denom));
        }
        out
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct HoleFeature2D {
    pub cx_mm: f64,
    pub cy_mm: f64,
    pub radius_mm: f64,
    pub segments: usize,
    pub label: String,
    pub fit_class: &'static str,
    pub counterbore_radius_mm: Option<f64>,
    pub counterbore_depth_mm: Option<f64>,
    pub counterbore_from_top: bool,
}

impl HoleFeature2D {
    pub fn plain(
        cx_mm: f64,
        cy_mm: f64,
        radius_mm: f64,
        segments: usize,
        label: impl Into<String>,
        fit_class: &'static str,
    ) -> Self {
        Self {
            cx_mm,
            cy_mm,
            radius_mm,
            segments,
            label: label.into(),
            fit_class,
            counterbore_radius_mm: None,
            counterbore_depth_mm: None,
            counterbore_from_top: true,
        }
    }

    pub fn counterbored(
        center_xy_mm: [f64; 2],
        through_radius_mm: f64,
        cb_spec: (f64, f64, bool),
        segments: usize,
        label: impl Into<String>,
        fit_class: &'static str,
    ) -> Self {
        Self {
            cx_mm: center_xy_mm[0],
            cy_mm: center_xy_mm[1],
            radius_mm: through_radius_mm,
            segments,
            label: label.into(),
            fit_class,
            counterbore_radius_mm: Some(cb_spec.0),
            counterbore_depth_mm: Some(cb_spec.1),
            counterbore_from_top: cb_spec.2,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ExtrudedCadPart {
    pub name: String,
    pub z0_mm: f64,
    pub z1_mm: f64,
    pub twist_rad: f64,
    pub axial_slices: usize,
    pub outer: CadContour2D,
    pub inner_loops: Vec<CadContour2D>,
    pub circular_holes: Vec<HoleFeature2D>,
}

impl ExtrudedCadPart {
    /// Tessellate this extruded part with calibrated print compensation:
    /// - `xy_contour_comp_mm` shifts outer perimeters radially (negative shrinks OD to offset outward ooze).
    /// - `hole_expand_mm` expands internal bore & circular hole **diameters** (`bore_delta = 0.5 * hole_expand_mm`
    ///   in radius, without double-counting `xy_contour_comp_mm`).
    /// - When `twist_rad != 0`, outer & inner gear contours twist across `axial_slices` while
    ///   axial `circular_holes` (e.g. DIN 6325 dowel pin bores) remain strictly vertical and untwisted.
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        // Internal weld seams tagged `"SEAM_JOIN"` track the mating wall's offset so multi-segment
        // `UnifiedRevolvedPart` assemblies never split apart into floating shells under print compensation.
        let bore_delta = 0.5 * hole_expand_mm;
        let outer_off = if self.outer.layer == "SEAM_JOIN" {
            bore_delta
        } else {
            xy_contour_comp_mm
        };
        let outer_vec = self.outer.to_vec2_offset(outer_off);
        let inner_vecs: Vec<Vec<Vec2>> = self
            .inner_loops
            .iter()
            .map(|lp| {
                let off = if lp.layer == "SEAM_JOIN" {
                    xy_contour_comp_mm
                } else {
                    bore_delta
                };
                lp.to_vec2_offset(off)
            })
            .collect();

        let has_cb = self
            .circular_holes
            .iter()
            .any(|h| h.counterbore_radius_mm.is_some());

        if !has_cb || self.twist_rad.abs() > 1e-4 {
            let straight_holes: Vec<Vec<Vec2>> = self
                .circular_holes
                .iter()
                .map(|h| {
                    let r = (h.radius_mm + bore_delta) as f32;
                    circle_contour(r.max(0.25), h.segments)
                        .into_iter()
                        .map(|p| Vec2::new(p.x + h.cx_mm as f32, p.y + h.cy_mm as f32))
                        .collect()
                })
                .collect();
            if self.twist_rad.abs() > 1e-4 && !straight_holes.is_empty() {
                return extrude_multi_hole_region_with_straight_holes(
                    &outer_vec,
                    &inner_vecs,
                    &straight_holes,
                    self.z0_mm as f32,
                    self.z1_mm as f32,
                    self.twist_rad as f32,
                    self.axial_slices,
                );
            }
            let mut all_holes = inner_vecs;
            all_holes.extend(straight_holes);
            return extrude_multi_hole_region(
                &outer_vec,
                &all_holes,
                self.z0_mm as f32,
                self.z1_mm as f32,
                self.twist_rad as f32,
                self.axial_slices,
            );
        }

        let cbs: Vec<CounterboreHole2D> = self
            .circular_holes
            .iter()
            .map(|h| {
                let thru_r = ((h.radius_mm + bore_delta) as f32).max(0.25);
                let cb_r = h
                    .counterbore_radius_mm
                    .map(|r| ((r + bore_delta) as f32).max(thru_r))
                    .unwrap_or(thru_r);
                CounterboreHole2D {
                    cx: h.cx_mm as f32,
                    cy: h.cy_mm as f32,
                    through_r: thru_r,
                    cb_r,
                    cb_depth: h.counterbore_depth_mm.unwrap_or(0.0) as f32,
                    from_top: h.counterbore_from_top,
                    segments: h.segments,
                }
            })
            .collect();

        extrude_counterbored_slab(
            &outer_vec,
            &inner_vecs,
            &cbs,
            self.z0_mm as f32,
            self.z1_mm as f32,
        )
    }

    /// Tessellate this annular flange/plate across a cutaway sector `[start_deg, start_deg + arc_deg]`
    /// retaining every hole/counterbore strictly inside the solid sector so mounting points stay
    /// visible in cutaway view without overhanging cut walls.
    pub fn to_cutaway_tri_mesh(
        &self,
        r_in_mm: f64,
        r_out_mm: f64,
        start_deg: f64,
        arc_deg: f64,
        segments: usize,
    ) -> TriMesh {
        let clamped_arc = arc_deg.clamp(15.0, 359.0) as f32;
        let r_in = (r_in_mm as f32).max(0.25);
        let r_out = (r_out_mm as f32).max(r_in + 0.4);
        let start = start_deg as f32;
        let n = ((segments as f32 * clamped_arc / 360.0).ceil() as usize).max(12);
        let mut sector_outer = Vec::with_capacity((n + 1) * 2);
        for i in 0..=n {
            let a = (start + clamped_arc * (i as f32 / n as f32)).to_radians();
            sector_outer.push(Vec2::new(r_out * a.cos(), r_out * a.sin()));
        }
        for i in (0..=n).rev() {
            let a = (start + clamped_arc * (i as f32 / n as f32)).to_radians();
            sector_outer.push(Vec2::new(r_in * a.cos(), r_in * a.sin()));
        }

        let retained_cbs: Vec<CounterboreHole2D> = self
            .circular_holes
            .iter()
            .filter_map(|h| {
                let thru_r = (h.radius_mm as f32).max(0.25);
                let cb_r = h
                    .counterbore_radius_mm
                    .map(|r| (r as f32).max(thru_r))
                    .unwrap_or(thru_r);
                let cx = h.cx_mm as f32;
                let cy = h.cy_mm as f32;
                hole_inside_cutaway_sector(cx, cy, cb_r, r_in, r_out, start, clamped_arc).then_some(
                    CounterboreHole2D {
                        cx,
                        cy,
                        through_r: thru_r,
                        cb_r,
                        cb_depth: h.counterbore_depth_mm.unwrap_or(0.0) as f32,
                        from_top: h.counterbore_from_top,
                        segments: h.segments,
                    },
                )
            })
            .collect();

        extrude_counterbored_slab(
            &sector_outer,
            &[],
            &retained_cbs,
            self.z0_mm as f32,
            self.z1_mm as f32,
        )
    }
}

/// Returns `true` when a circular hole or fastener at `(cx, cy)` of radius `hole_r` sits cleanly
/// inside radial bounds `(r_in, r_out)` and angular cutaway sector `[start_deg, start_deg + arc_deg]`.
pub fn hole_inside_cutaway_sector(
    cx: f32,
    cy: f32,
    hole_r: f32,
    r_in: f32,
    r_out: f32,
    start_deg: f32,
    arc_deg: f32,
) -> bool {
    let dist = cx.hypot(cy);
    if dist - hole_r <= r_in + 0.12 || dist + hole_r >= r_out - 0.12 {
        return false;
    }
    if arc_deg >= 359.0 {
        return true;
    }
    let rel_deg = (cy.atan2(cx).to_degrees() - start_deg).rem_euclid(360.0);
    let half_ang_deg = (hole_r / dist.max(hole_r + 0.05))
        .clamp(-1.0, 1.0)
        .asin()
        .to_degrees()
        + 1.6;
    rel_deg > half_ang_deg && rel_deg < arc_deg - half_ang_deg
}

#[derive(Debug, Clone, PartialEq)]
pub struct RevolvedCadPart {
    pub name: String,
    pub axis_xy_mm: [f64; 2],
    pub rz_profile_mm: Vec<[f64; 2]>,
    pub segments: usize,
}

impl RevolvedCadPart {
    /// Tessellate this revolved profile with calibrated print compensation.
    /// Outer surfaces vs. inner bores are classified strictly via the **2D RZ outward polygon
    /// normal radial component $n_r$** (positive $n_r \Rightarrow$ outer surface shifted by
    /// `xy_contour_comp_mm`; negative $n_r \Rightarrow$ inner bore expanded by `0.5 * hole_expand_mm`),
    /// so stepped shafts and internal circlip grooves always compensate in the physically correct sign.
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        let pts: Vec<(f32, f32)> = if self.rz_profile_mm.len() >= 3
            && (xy_contour_comp_mm.abs() > 1e-5 || hole_expand_mm.abs() > 1e-5)
        {
            let mut prof = self.rz_profile_mm.clone();
            let mut area2 = 0.0_f64;
            for i in 0..prof.len() {
                let a = prof[i];
                let b = prof[(i + 1) % prof.len()];
                area2 += a[0] * b[1] - a[1] * b[0];
            }
            if area2 < 0.0 {
                prof.reverse();
            }
            let n = prof.len();
            // For a CCW polygon in (r, z), outward normal of edge (dr, dz) is (dz, -dr) / len
            let mut edge_nr = vec![0.0_f64; n];
            for i in 0..n {
                let a = prof[i];
                let b = prof[(i + 1) % n];
                let dr = b[0] - a[0];
                let dz = b[1] - a[1];
                let len = dr.hypot(dz);
                if len > 1e-9 {
                    edge_nr[i] = dz / len;
                }
            }
            let bore_delta = 0.5 * hole_expand_mm;
            let mut out = Vec::with_capacity(n);
            for i in 0..n {
                let nr_prev = edge_nr[(i + n - 1) % n];
                let nr_next = edge_nr[i];
                let mut nr = nr_prev + nr_next;
                if nr.abs() < 1e-5 {
                    // Purely horizontal collinear vertex: inherit nearest non-zero edge normal
                    for step in 1..n {
                        let cand = edge_nr[(i + step) % n];
                        if cand.abs() >= 1e-5 {
                            nr = cand;
                            break;
                        }
                    }
                }
                let dr = if nr >= 0.0 {
                    xy_contour_comp_mm
                } else {
                    bore_delta
                };
                out.push((((prof[i][0] + dr).max(0.25)) as f32, prof[i][1] as f32));
            }
            out
        } else {
            self.rz_profile_mm
                .iter()
                .map(|&[r, z]| (r as f32, z as f32))
                .collect()
        };

        if self.axis_xy_mm[0].abs() < 1e-5 && self.axis_xy_mm[1].abs() < 1e-5 {
            revolve_profile_rz(&pts, self.segments.max(36), 360.0)
        } else {
            let mut m = revolve_profile_rz(&pts, self.segments.max(24), 360.0);
            for p in &mut m.positions {
                p[0] += self.axis_xy_mm[0] as f32;
                p[1] += self.axis_xy_mm[1] as f32;
            }
            m
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct DxfDrawingSpec {
    pub file_stem: String,
    pub title: String,
    pub outer_contours: Vec<CadContour2D>,
    pub inner_contours: Vec<CadContour2D>,
    pub hole_circles: Vec<(f64, f64, f64, &'static str)>,
    pub notes: Vec<String>,
}

/// Through or counterbored axial cylindrical hole piercing between two horizontal rings of a `UnifiedRevolvedPart`.
#[derive(Debug, Clone, PartialEq)]
pub struct AxialHoleSpec {
    pub cx_mm: f64,
    pub cy_mm: f64,
    pub through_r_mm: f64,
    pub z_bot_mm: f64,
    pub z_top_mm: f64,
    pub cb_r_mm: Option<f64>,
    pub cb_depth_mm: Option<f64>,
    pub cb_from_top: bool,
    pub segments: usize,
    pub label: String,
    pub fit_class: &'static str,
}

/// Coaxial or off-axis hollow cylindrical standoff protruding axially from a horizontal flange plane.
#[derive(Debug, Clone, PartialEq)]
pub struct AxialBossSpec {
    pub name: String,
    pub cx_mm: f64,
    pub cy_mm: f64,
    pub outer_r_mm: f64,
    pub hole_r_mm: f64,
    pub z_base_mm: f64,
    pub z_top_mm: f64,
    pub hole_exit_z_mm: f64,
    pub segments: usize,
}

/// Stepped solid-of-revolution combined with drilled/counterbored axial holes and/or standoff bosses,
/// exported as ONE single connected `MANIFOLD_SOLID_BREP` in STEP AP214.
#[derive(Debug, Clone, PartialEq)]
pub struct UnifiedRevolvedPart {
    pub name: String,
    pub rz_profile_mm: Vec<[f64; 2]>,
    pub flange_segments_for_mesh: Vec<ExtrudedCadPart>,
    pub mesh_only_revolutions: Vec<RevolvedCadPart>,
    /// Additional integral extrusions merged into monolithic parts (e.g., internal ring gear teeth or
    /// cycloidal pin pockets when `!split_ring_housing`), preserved across STL, 3MF, and STEP exports.
    pub extra_extrusions: Vec<ExtrudedCadPart>,
    pub holes: Vec<AxialHoleSpec>,
    pub bosses: Vec<AxialBossSpec>,
    pub segments: usize,
}

impl UnifiedRevolvedPart {
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        let mut combined = TriMesh::empty();
        for ex in &self.flange_segments_for_mesh {
            combined.append_translated(
                &ex.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm),
                [0.0, 0.0, 0.0],
            );
        }
        for rev in &self.mesh_only_revolutions {
            combined.append_translated(
                &rev.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm),
                [0.0, 0.0, 0.0],
            );
        }
        let bore_delta = 0.5 * hole_expand_mm;
        for b in &self.bosses {
            let o_r = ((b.outer_r_mm + xy_contour_comp_mm) as f32).max(0.5);
            let i_r = ((b.hole_r_mm + bore_delta) as f32)
                .max(0.25)
                .min(o_r - 0.25);
            let z0 = b.z_base_mm.min(b.z_top_mm) as f32;
            let z1 = b.z_base_mm.max(b.z_top_mm) as f32;
            let bm = extrude_annular_contour(
                &circle_contour(o_r, b.segments),
                &circle_contour(i_r, b.segments.max(12)),
                z0,
                z1,
                0.0,
                1,
            );
            combined.append_translated(&bm, [b.cx_mm as f32, b.cy_mm as f32, 0.0]);
        }
        if combined.positions.is_empty() && self.rz_profile_mm.len() >= 3 {
            let rev = RevolvedCadPart {
                name: self.name.clone(),
                axis_xy_mm: [0.0, 0.0],
                rz_profile_mm: self.rz_profile_mm.clone(),
                segments: self.segments,
            };
            combined.append_translated(
                &rev.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm),
                [0.0, 0.0, 0.0],
            );
        }
        for ex in &self.extra_extrusions {
            combined.append_translated(
                &ex.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm),
                [0.0, 0.0, 0.0],
            );
        }
        combined
    }
}

/// Stacks multiple coaxial/eccentric extruded features seamlessly across planar Z interfaces
/// into ONE connected `MANIFOLD_SOLID_BREP` (e.g., SunGear + Hub, EccentricCam + Lobes + Spacer).
#[derive(Debug, Clone, PartialEq)]
pub struct StackedExtrusionsSolid {
    pub name: String,
    pub layers: Vec<ExtrudedCadPart>,
}

/// Explicit tagged 3D solid body representation (replaces overlapping optional fields).
#[derive(Debug, Clone, PartialEq, Default)]
pub enum CadBody {
    #[default]
    Empty,
    UnifiedRevolved(UnifiedRevolvedPart),
    StackedExtrusions(StackedExtrusionsSolid),
    Extrusions(Vec<ExtrudedCadPart>),
    Revolutions(Vec<RevolvedCadPart>),
}

/// Complete analytic parametric CAD definition attached to custom manufacturable parts
/// so STEP AP214, DXF R2010, and process-compensated STL/3MF share one single source of truth.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PartCadSpec {
    pub body: CadBody,
    pub dxf_drawings: Vec<DxfDrawingSpec>,
}

impl PartCadSpec {
    pub fn unified(uni: UnifiedRevolvedPart, dxf_drawings: Vec<DxfDrawingSpec>) -> Self {
        Self {
            body: CadBody::UnifiedRevolved(uni),
            dxf_drawings,
        }
    }

    pub fn stacked(stacked: StackedExtrusionsSolid, dxf_drawings: Vec<DxfDrawingSpec>) -> Self {
        Self {
            body: CadBody::StackedExtrusions(stacked),
            dxf_drawings,
        }
    }

    pub fn extrusions(extrusions: Vec<ExtrudedCadPart>, dxf_drawings: Vec<DxfDrawingSpec>) -> Self {
        Self {
            body: CadBody::Extrusions(extrusions),
            dxf_drawings,
        }
    }

    pub fn dxf_only(dxf_drawings: Vec<DxfDrawingSpec>) -> Self {
        Self {
            body: CadBody::Empty,
            dxf_drawings,
        }
    }

    pub fn is_empty(&self) -> bool {
        match &self.body {
            CadBody::Empty => true,
            CadBody::UnifiedRevolved(_) => false,
            CadBody::StackedExtrusions(s) => s.layers.is_empty(),
            CadBody::Extrusions(v) => v.is_empty(),
            CadBody::Revolutions(v) => v.is_empty(),
        }
    }

    pub fn build_compensated_mesh(&self, xy_contour_comp_mm: f32, hole_expand_mm: f32) -> TriMesh {
        let mut combined = TriMesh::empty();
        match &self.body {
            CadBody::Empty => {}
            CadBody::UnifiedRevolved(uni) => {
                combined.append_translated(
                    &uni.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64),
                    [0.0, 0.0, 0.0],
                );
            }
            CadBody::StackedExtrusions(stacked) => {
                for ex in &stacked.layers {
                    let m = ex.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
                    combined.append_translated(&m, [0.0, 0.0, 0.0]);
                }
            }
            CadBody::Extrusions(extrusions) => {
                for ex in extrusions {
                    let m = ex.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
                    combined.append_translated(&m, [0.0, 0.0, 0.0]);
                }
            }
            CadBody::Revolutions(revolutions) => {
                for rev in revolutions {
                    let m = rev.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
                    combined.append_translated(&m, [0.0, 0.0, 0.0]);
                }
            }
        }
        combined
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn print_compensation_signs_on_extruded_and_stepped_revolved_parts() {
        let xy = -0.08_f64;
        let hole = 0.16_f64;

        let ex = ExtrudedCadPart {
            name: "TestRing".to_string(),
            z0_mm: 0.0,
            z1_mm: 6.0,
            twist_rad: 0.0,
            axial_slices: 1,
            outer: CadContour2D::circle(0.0, 0.0, 25.0, 64, "CUT_OUTER"),
            inner_loops: vec![CadContour2D::circle(0.0, 0.0, 10.0, 48, "BORE_H7_FINISH")],
            circular_holes: vec![HoleFeature2D::plain(17.5, 0.0, 2.0, 24, "Pin", "H7")],
        };
        let nom = ex.to_tri_mesh(0.0, 0.0);
        let comp = ex.to_tri_mesh(xy, hole);

        let max_r = |m: &TriMesh| {
            m.positions
                .iter()
                .map(|p| p[0].hypot(p[1]))
                .fold(0.0_f32, f32::max)
        };
        let min_r = |m: &TriMesh| {
            m.positions
                .iter()
                .map(|p| p[0].hypot(p[1]))
                .fold(f32::INFINITY, f32::min)
        };
        assert!(
            ((max_r(&comp) - max_r(&nom)) - (-0.08)).abs() < 1e-3,
            "Extruded OD delta: {:.4}",
            max_r(&comp) - max_r(&nom)
        );
        assert!(
            ((min_r(&comp) - min_r(&nom)) - 0.08).abs() < 1e-3,
            "Extruded bore delta (must be +0.08, not +0.16): {:.4}",
            min_r(&comp) - min_r(&nom)
        );

        let stepped = RevolvedCadPart {
            name: "SteppedShaftAndGroove".to_string(),
            axis_xy_mm: [0.0, 0.0],
            rz_profile_mm: vec![
                [3.0, 0.0],
                [6.0, 0.0],
                [6.0, 8.0],
                [25.0, 8.0],
                [25.0, 20.0],
                [18.0, 20.0],
                [18.0, 15.0],
                [20.0, 15.0],
                [20.0, 13.0],
                [18.0, 13.0],
                [18.0, 10.0],
                [3.0, 10.0],
            ],
            segments: 48,
        };
        let rev_comp = stepped.to_tri_mesh(xy, hole);
        // Check small external journal at z == 0.0: outer radius must be 6.0 - 0.08 = 5.92 (NOT 6.08!)
        let journal_r = rev_comp
            .positions
            .iter()
            .filter(|p| p[2].abs() < 0.05)
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0_f32, f32::max);
        assert!(
            (journal_r - 5.92).abs() < 1e-3,
            "External stepped journal should shrink to 5.92 mm, got {journal_r:.4}"
        );
        // Check inner bore at z == 0.0: must expand to 3.0 + 0.08 = 3.08
        let bore_r = rev_comp
            .positions
            .iter()
            .filter(|p| p[2].abs() < 0.05)
            .map(|p| p[0].hypot(p[1]))
            .fold(f32::INFINITY, f32::min);
        assert!(
            (bore_r - 3.08).abs() < 1e-3,
            "Inner bore should expand to 3.08 mm, got {bore_r:.4}"
        );
        let groove_r = rev_comp
            .positions
            .iter()
            .filter(|p| (p[2] - 14.0).abs() < 1.2)
            .map(|p| p[0].hypot(p[1]))
            .filter(|&r| r > 15.0 && r < 23.0)
            .fold(0.0_f32, f32::max);
        assert!(
            (groove_r - 20.08).abs() < 1e-3,
            "Internal circlip groove should expand to 20.08 mm, got {groove_r:.4}"
        );
    }

    #[test]
    fn helical_ring_insert_dowel_holes_stay_straight_and_untwisted() {
        let ring = ExtrudedCadPart {
            name: "HelicalRingInsert".to_string(),
            z0_mm: 0.0,
            z1_mm: 10.0,
            twist_rad: 0.35,
            axial_slices: 8,
            outer: CadContour2D::circle(0.0, 0.0, 42.0, 72, "CUT_OUTER"),
            inner_loops: vec![CadContour2D::circle(0.0, 0.0, 32.0, 72, "CUT_OUTER")],
            circular_holes: vec![HoleFeature2D::plain(37.0, 0.0, 1.5, 16, "Dowel #1", "H7")],
        };
        let mesh = ring.to_tri_mesh(0.0, 0.0);
        mesh.verify_watertight()
            .expect("helical ring with straight dowel hole must be watertight");

        for z_target in [0.0_f32, 5.0, 10.0] {
            let mut sx = 0.0_f32;
            let mut sy = 0.0_f32;
            let mut cnt = 0usize;
            for p in &mesh.positions {
                if (p[2] - z_target).abs() < 0.05 && (p[0] - 37.0).hypot(p[1]) < 2.0 {
                    sx += p[0];
                    sy += p[1];
                    cnt += 1;
                }
            }
            assert!(cnt >= 12, "Expected >= 12 dowel vertices at z={z_target}");
            let cx = sx / cnt as f32;
            let cy = sy / cnt as f32;
            assert!(
                (cx - 37.0).abs() < 0.05 && cy.abs() < 0.05,
                "Dowel hole drifted at z={z_target}: ({cx:.3}, {cy:.3})"
            );
        }
    }
}
