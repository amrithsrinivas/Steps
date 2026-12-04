use glam::Vec2;

use super::extrude::{
    CounterboreHole2D, circle_contour, extrude_annular_contour, extrude_counterbored_slab,
    extrude_multi_hole_region, revolve_profile_rz,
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
        let raw: Vec<Vec2> = self
            .points_mm
            .iter()
            .map(|p| Vec2::new(p[0] as f32, p[1] as f32))
            .collect();
        if outward_offset_mm.abs() < 1e-5 || raw.len() < 3 {
            return raw;
        }
        // Offset polygon radially/along vertex normals (CCW outward)
        let n = raw.len();
        let off = outward_offset_mm as f32;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let p_prev = raw[(i + n - 1) % n];
            let p_curr = raw[i];
            let p_next = raw[(i + 1) % n];
            let d1 = (p_curr - p_prev).normalize_or_zero();
            let d2 = (p_next - p_curr).normalize_or_zero();
            let n1 = Vec2::new(d1.y, -d1.x);
            let n2 = Vec2::new(d2.y, -d2.x);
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
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        let outer_vec = self.outer.to_vec2_offset(xy_contour_comp_mm);
        let bore_delta = 0.5 * hole_expand_mm - xy_contour_comp_mm;
        let inner_vecs: Vec<Vec<Vec2>> = self
            .inner_loops
            .iter()
            .map(|lp| lp.to_vec2_offset(bore_delta))
            .collect();

        let has_cb = self
            .circular_holes
            .iter()
            .any(|h| h.counterbore_radius_mm.is_some());

        if !has_cb || self.twist_rad.abs() > 1e-4 {
            let mut all_holes = inner_vecs;
            for h in &self.circular_holes {
                let r = (h.radius_mm + bore_delta) as f32;
                let pts: Vec<Vec2> = circle_contour(r.max(0.25), h.segments)
                    .into_iter()
                    .map(|p| Vec2::new(p.x + h.cx_mm as f32, p.y + h.cy_mm as f32))
                    .collect();
                all_holes.push(pts);
            }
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
}

#[derive(Debug, Clone, PartialEq)]
pub struct RevolvedCadPart {
    pub name: String,
    pub axis_xy_mm: [f64; 2],
    pub rz_profile_mm: Vec<[f64; 2]>,
    pub segments: usize,
}

impl RevolvedCadPart {
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        let mut pts: Vec<(f32, f32)> = if self.rz_profile_mm.len() >= 3
            && (xy_contour_comp_mm.abs() > 1e-5 || hole_expand_mm.abs() > 1e-5)
        {
            let r_mid = self.rz_profile_mm.iter().map(|p| p[0]).sum::<f64>()
                / self.rz_profile_mm.len() as f64;
            let bore_delta = 0.5 * hole_expand_mm - xy_contour_comp_mm;
            self.rz_profile_mm
                .iter()
                .map(|&[r, z]| {
                    let dr = if r >= r_mid {
                        xy_contour_comp_mm
                    } else {
                        bore_delta
                    };
                    ((r + dr).max(0.25) as f32, z as f32)
                })
                .collect()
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
            let _ = &mut pts;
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
    pub holes: Vec<AxialHoleSpec>,
    pub bosses: Vec<AxialBossSpec>,
    pub segments: usize,
}

impl UnifiedRevolvedPart {
    pub fn to_tri_mesh(&self, xy_contour_comp_mm: f64, hole_expand_mm: f64) -> TriMesh {
        let mut combined = TriMesh::empty();
        for ex in &self.flange_segments_for_mesh {
            combined.append_translated(&ex.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm), [0.0, 0.0, 0.0]);
        }
        for rev in &self.mesh_only_revolutions {
            combined.append_translated(&rev.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm), [0.0, 0.0, 0.0]);
        }
        for b in &self.bosses {
            let bore_delta = 0.5 * hole_expand_mm - xy_contour_comp_mm;
            let o_r = ((b.outer_r_mm + xy_contour_comp_mm) as f32).max(0.5);
            let i_r = ((b.hole_r_mm + bore_delta) as f32).max(0.25).min(o_r - 0.25);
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
            return rev.to_tri_mesh(xy_contour_comp_mm, hole_expand_mm);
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

/// Complete analytic parametric CAD definition attached to custom manufacturable parts
/// so STEP AP214, DXF R2010, and process-compensated STL/3MF share one single source of truth.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PartCadSpec {
    pub unified_revolved: Option<UnifiedRevolvedPart>,
    pub stacked_solid: Option<StackedExtrusionsSolid>,
    pub extrusions: Vec<ExtrudedCadPart>,
    pub revolutions: Vec<RevolvedCadPart>,
    pub dxf_drawings: Vec<DxfDrawingSpec>,
}

impl PartCadSpec {
    pub fn is_empty(&self) -> bool {
        self.unified_revolved.is_none()
            && self.stacked_solid.is_none()
            && self.extrusions.is_empty()
            && self.revolutions.is_empty()
    }

    pub fn build_compensated_mesh(&self, xy_contour_comp_mm: f32, hole_expand_mm: f32) -> TriMesh {
        let mut combined = TriMesh::empty();
        if let Some(ref uni) = self.unified_revolved {
            combined.append_translated(
                &uni.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64),
                [0.0, 0.0, 0.0],
            );
            return combined;
        }
        if let Some(ref stacked) = self.stacked_solid {
            for ex in &stacked.layers {
                let m = ex.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
                combined.append_translated(&m, [0.0, 0.0, 0.0]);
            }
            return combined;
        }
        for ex in &self.extrusions {
            let m = ex.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
            combined.append_translated(&m, [0.0, 0.0, 0.0]);
        }
        for rev in &self.revolutions {
            let m = rev.to_tri_mesh(xy_contour_comp_mm as f64, hole_expand_mm as f64);
            combined.append_translated(&m, [0.0, 0.0, 0.0]);
        }
        combined
    }
}
