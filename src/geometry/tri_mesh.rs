use std::collections::HashMap;

use bevy::asset::RenderAssetUsages;
use bevy::mesh::{Indices, Mesh, PrimitiveTopology};
use glam::{Vec3, Vec3A};

/// Indexed triangle mesh in millimeter CAD coordinates (Z-up, right-handed, outward CCW faces).
#[derive(Debug, Clone, PartialEq)]
pub struct TriMesh {
    pub positions: Vec<[f32; 3]>,
    pub indices: Vec<[u32; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeshDiagnostics {
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub signed_volume_mm3: f64,
    pub bounds_min_mm: [f32; 3],
    pub bounds_max_mm: [f32; 3],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MeshError {
    EmptyMesh,
    NonFiniteVertex(usize),
    OutOfBoundsIndex { tri: usize, index: u32 },
    DegenerateTriangle(usize),
    NonManifoldOrOpenEdge { a: u32, b: u32, count: usize },
    MissingOppositeHalfEdge { a: u32, b: u32 },
    InvertedWinding { signed_volume_mm3_x1000: i64 },
}

impl TriMesh {
    pub fn new(positions: Vec<[f32; 3]>, indices: Vec<[u32; 3]>) -> Self {
        Self { positions, indices }
    }

    pub fn empty() -> Self {
        Self {
            positions: Vec::new(),
            indices: Vec::new(),
        }
    }

    /// Append another watertight mesh with an optional translation offset in mm.
    pub fn append_translated(&mut self, other: &TriMesh, offset_mm: [f32; 3]) {
        self.positions.reserve(other.positions.len());
        self.indices.reserve(other.indices.len());
        let base = self.positions.len() as u32;
        for p in &other.positions {
            self.positions.push([
                p[0] + offset_mm[0],
                p[1] + offset_mm[1],
                p[2] + offset_mm[2],
            ]);
        }
        for tri in &other.indices {
            self.indices
                .push([tri[0] + base, tri[1] + base, tri[2] + base]);
        }
    }

    /// Compute signed volume in mm^3 using divergence theorem.
    pub fn signed_volume_mm3(&self) -> f64 {
        let mut sum = 0.0_f64;
        for tri in &self.indices {
            let p0 = self.positions[tri[0] as usize];
            let p1 = self.positions[tri[1] as usize];
            let p2 = self.positions[tri[2] as usize];
            let v0 = glam::DVec3::new(p0[0] as f64, p0[1] as f64, p0[2] as f64);
            let v1 = glam::DVec3::new(p1[0] as f64, p1[1] as f64, p1[2] as f64);
            let v2 = glam::DVec3::new(p2[0] as f64, p2[1] as f64, p2[2] as f64);
            sum += v0.dot(v1.cross(v2));
        }
        sum / 6.0
    }

    /// Verify mesh is closed, manifold, finite, and has positive outward volume.
    pub fn verify_watertight(&self) -> Result<MeshDiagnostics, MeshError> {
        if self.positions.is_empty() || self.indices.is_empty() {
            return Err(MeshError::EmptyMesh);
        }

        let mut min_b = [f32::INFINITY; 3];
        let mut max_b = [f32::NEG_INFINITY; 3];
        for (i, p) in self.positions.iter().enumerate() {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                return Err(MeshError::NonFiniteVertex(i));
            }
            for k in 0..3 {
                min_b[k] = min_b[k].min(p[k]);
                max_b[k] = max_b[k].max(p[k]);
            }
        }

        let mut half_edges: HashMap<(u32, u32), usize> =
            HashMap::with_capacity(self.indices.len() * 3);
        let n_verts = self.positions.len() as u32;

        for (t_idx, tri) in self.indices.iter().enumerate() {
            let [a, b, c] = *tri;
            if a >= n_verts || b >= n_verts || c >= n_verts {
                return Err(MeshError::OutOfBoundsIndex {
                    tri: t_idx,
                    index: a.max(b).max(c),
                });
            }
            if a == b || b == c || c == a {
                return Err(MeshError::DegenerateTriangle(t_idx));
            }
            for (u, v) in [(a, b), (b, c), (c, a)] {
                *half_edges.entry((u, v)).or_insert(0) += 1;
            }
        }

        for (&(a, b), &count) in &half_edges {
            if count != 1 {
                return Err(MeshError::NonManifoldOrOpenEdge { a, b, count });
            }
            if half_edges.get(&(b, a)).copied() != Some(1) {
                return Err(MeshError::MissingOppositeHalfEdge { a, b });
            }
        }

        let vol = self.signed_volume_mm3();
        if vol <= 0.0 {
            return Err(MeshError::InvertedWinding {
                signed_volume_mm3_x1000: (vol * 1000.0) as i64,
            });
        }

        Ok(MeshDiagnostics {
            vertex_count: self.positions.len(),
            triangle_count: self.indices.len(),
            signed_volume_mm3: vol,
            bounds_min_mm: min_b,
            bounds_max_mm: max_b,
        })
    }

    /// Convert Z-up millimeter CAD mesh into a Y-up meter Bevy Mesh with crease-split normals.
    /// Transform `(x, y, z)_mm -> (x, z, -y) * 0.001_m` preserves right-handed winding (`det = +1`).
    /// Uses a 2-pass flat CSR vertex-to-face adjacency array (zero per-vertex heap allocations),
    /// pre-transforms vertices once, and emits compact `Indices::U16` whenever vertex count <= 65535.
    pub fn to_bevy_mesh(&self, crease_angle_deg: f32) -> Mesh {
        let cos_threshold = crease_angle_deg.to_radians().cos();
        let n_verts = self.positions.len();
        let n_tris = self.indices.len();

        // Single cad_to_bevy pass over unique input vertices
        let bevy_pos: Vec<Vec3> = self.positions.iter().copied().map(cad_to_bevy).collect();

        // Pass 1: face normals + per-vertex incident face counts
        let mut counts = vec![0u32; n_verts];
        let mut face_normals: Vec<Vec3A> = Vec::with_capacity(n_tris);
        for tri in &self.indices {
            let i0 = tri[0] as usize;
            let i1 = tri[1] as usize;
            let i2 = tri[2] as usize;
            let p0 = bevy_pos[i0];
            let p1 = bevy_pos[i1];
            let p2 = bevy_pos[i2];
            let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            face_normals.push(n.into());
            counts[i0] += 1;
            counts[i1] += 1;
            counts[i2] += 1;
        }

        // Prefix sum -> flat CSR offsets & adjacency buffer
        let mut offsets = Vec::with_capacity(n_verts + 1);
        let mut running = 0u32;
        for &c in &counts {
            offsets.push(running);
            running += c;
        }
        offsets.push(running);

        let mut cursor = offsets[..n_verts].to_vec();
        let mut adj = vec![0u32; running as usize];
        for (f_idx, tri) in self.indices.iter().enumerate() {
            let f_u32 = f_idx as u32;
            for &v_idx in tri {
                let slot = &mut cursor[v_idx as usize];
                adj[*slot as usize] = f_u32;
                *slot += 1;
            }
        }

        let mut out_positions: Vec<[f32; 3]> = Vec::with_capacity(n_verts * 2);
        let mut out_normals: Vec<[f32; 3]> = Vec::with_capacity(n_verts * 2);
        let mut out_indices: Vec<u32> = Vec::with_capacity(n_tris * 3);
        let mut vert_cache: HashMap<(u32, [i16; 3]), u32> = HashMap::with_capacity(n_verts * 2);

        for (f_idx, tri) in self.indices.iter().enumerate() {
            let fn_curr = face_normals[f_idx];
            for &v_idx in tri {
                let v = v_idx as usize;
                let start = offsets[v] as usize;
                let end = offsets[v + 1] as usize;
                let mut accum = Vec3A::ZERO;
                for &adj_idx in &adj[start..end] {
                    let fn_adj = face_normals[adj_idx as usize];
                    if fn_curr.dot(fn_adj) >= cos_threshold {
                        accum += fn_adj;
                    }
                }
                let n = accum.normalize_or(fn_curr.normalize_or(Vec3A::Y));
                let qn = [
                    (n.x * 1024.0).round() as i16,
                    (n.y * 1024.0).round() as i16,
                    (n.z * 1024.0).round() as i16,
                ];
                let out_idx = *vert_cache.entry((v_idx, qn)).or_insert_with(|| {
                    let p = bevy_pos[v];
                    let new_id = out_positions.len() as u32;
                    out_positions.push([p.x, p.y, p.z]);
                    out_normals.push([n.x, n.y, n.z]);
                    new_id
                });
                out_indices.push(out_idx);
            }
        }

        let mut mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        );
        let use_u16 = out_positions.len() <= u16::MAX as usize;
        mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, out_positions);
        mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, out_normals);
        if use_u16 {
            let idx16: Vec<u16> = out_indices.into_iter().map(|i| i as u16).collect();
            mesh.insert_indices(Indices::U16(idx16));
        } else {
            mesh.insert_indices(Indices::U32(out_indices));
        }
        mesh
    }
}

#[inline]
fn cad_to_bevy(p_mm: [f32; 3]) -> Vec3 {
    Vec3::new(p_mm[0] * 0.001, p_mm[2] * 0.001, -p_mm[1] * 0.001)
}

#[cfg(test)]
mod tests {
    use crate::design::DesignPreset;
    use crate::geometry::{PartRole, build_assembly};

    #[test]
    fn to_bevy_mesh_deduplicates_smooth_vertices() {
        let design = DesignPreset::Qdd36R8.build();
        let asm = build_assembly(&design, false);
        let rotor = asm
            .parts
            .iter()
            .find(|p| p.role == PartRole::RotorBell)
            .expect("rotor part");
        let tri_verts = rotor.mesh.indices.len() * 3;
        let mesh = rotor.mesh.to_bevy_mesh(34.0);
        let v_count = mesh.count_vertices();
        assert!(
            v_count < tri_verts,
            "Expected vertex deduplication (< {tri_verts}), got {v_count}"
        );
    }
}
