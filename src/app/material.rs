use bevy::asset::{RenderAssetUsages, load_internal_asset, uuid_handle};
use bevy::mesh::MeshVertexBufferLayoutRef;
use bevy::pbr::{ExtendedMaterial, MaterialExtension, MaterialPipeline, MaterialPipelineKey};
use bevy::prelude::*;
use bevy::render::render_resource::{
    AsBindGroup, Extent3d, RenderPipelineDescriptor, ShaderType, SpecializedMeshPipelineError,
    TextureDimension, TextureFormat, TextureViewDescriptor, TextureViewDimension,
};
use bevy::shader::ShaderRef;
use bevy::sprite_render::{AlphaMode2d, Material2d, Material2dPlugin};
use wgpu_types::{Face, TextureDataOrder};

use crate::design::{ActuatorDesign, ResolvedCotsBom};

pub const SECTION_CUT_SHADER_HANDLE: Handle<Shader> =
    uuid_handle!("9f4c2a1e-8b3d-4e7a-a125-3c9f7e12d401");
pub const OUTLINE_MASK_SHADER_HANDLE: Handle<Shader> =
    uuid_handle!("4a8e9c12-3f7b-4d6e-9c01-8b2d5f3e7a02");
pub const OUTLINE_COMPOSITE_SHADER_HANDLE: Handle<Shader> =
    uuid_handle!("7c1b3e5d-2a94-4f8c-b310-6d4e2a9f5c03");

/// Shared world-space angular section-cut specification for rotating `RotorBell` components.
/// Both the GPU WGSL shader (`section_cut.wgsl`) and CPU hover ray picking evaluate this exact rule.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SectionCutSpec {
    pub enabled: bool,
    pub start_rad: f32,
    pub arc_rad: f32,
    pub keep_hub_r_m: f32,
}

impl SectionCutSpec {
    pub const fn disabled() -> Self {
        Self {
            enabled: false,
            start_rad: 0.0,
            arc_rad: std::f32::consts::TAU,
            keep_hub_r_m: 0.0,
        }
    }

    pub fn for_rotor(design: &ActuatorDesign, cots: &ResolvedCotsBom, cutaway: bool) -> Self {
        if !cutaway {
            return Self::disabled();
        }
        let arc_deg = design.housing.cutaway_arc_deg.clamp(90.0, 330.0);
        let start_deg = -3.0_f32;
        let rotor_arc_deg = (arc_deg + 6.0).min(350.0);
        let keep_hub_r_m = crate::geometry::rotor_keep_hub_radius_mm(design, cots) * 0.001;
        Self {
            enabled: true,
            start_rad: start_deg.to_radians(),
            arc_rad: rotor_arc_deg.to_radians(),
            keep_hub_r_m,
        }
    }

    pub fn to_vec4(self) -> Vec4 {
        Vec4::new(
            if self.enabled { 1.0 } else { 0.0 },
            self.start_rad,
            self.arc_rad,
            self.keep_hub_r_m,
        )
    }

    /// True if a Bevy world-space point `(x, y, z)` lies inside the open cutaway void and is clipped.
    pub fn clips_world_point(self, world_p: Vec3) -> bool {
        if !self.enabled {
            return false;
        }
        let px = world_p.x;
        let py = -world_p.z;
        let r = px.hypot(py);
        if r <= self.keep_hub_r_m {
            return false;
        }
        let wrapped = (py.atan2(px) - self.start_rad).rem_euclid(std::f32::consts::TAU);
        wrapped > self.arc_rad
    }
}

#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct SectionCutExtension {
    #[uniform(100)]
    pub params: Vec4,
}

impl SectionCutExtension {
    pub fn from_spec(spec: SectionCutSpec) -> Self {
        Self {
            params: spec.to_vec4(),
        }
    }
}

impl MaterialExtension for SectionCutExtension {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Handle(SECTION_CUT_SHADER_HANDLE)
    }
}

pub type ActuatorSectionMaterial = ExtendedMaterial<StandardMaterial, SectionCutExtension>;

/// Embed the section-cut WGSL shader and register `ExtendedMaterial<StandardMaterial, SectionCutExtension>`.
pub fn register_section_cut_material(app: &mut App) {
    load_internal_asset!(
        app,
        SECTION_CUT_SHADER_HANDLE,
        "section_cut.wgsl",
        Shader::from_wgsl
    );
    app.add_plugins(MaterialPlugin::<ActuatorSectionMaterial>::default());
}

/// Unlit white silhouette mask material supporting section-cut world-space clipping.
#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct OutlineMaskMaterial {
    #[uniform(0)]
    pub section_cut: Vec4,
}

impl Material for OutlineMaskMaterial {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Handle(OUTLINE_MASK_SHADER_HANDLE)
    }

    fn alpha_mode(&self) -> AlphaMode {
        AlphaMode::Opaque
    }

    fn enable_prepass() -> bool {
        false
    }

    fn enable_shadows() -> bool {
        false
    }

    fn specialize(
        _pipeline: &MaterialPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _layout: &MeshVertexBufferLayoutRef,
        _key: MaterialPipelineKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        // Render front and back faces into the silhouette mask so cutaway interiors remain solid.
        descriptor.primitive.cull_mode = None;
        Ok(())
    }
}

/// Packed uniform parameters for the screen-space outline edge-detection composite pass.
#[derive(ShaderType, Debug, Clone, Copy)]
pub struct OutlineCompositeUniform {
    /// `xy` = physical viewport origin (px), `z` = outline radius (px), `w` = unused.
    pub params: Vec4,
    /// Linear RGBA outline stroke color.
    pub color: LinearRgba,
}

/// Screen-space 2D overlay material that turns a binary silhouette mask into a crisp CAD outline.
#[derive(Asset, TypePath, AsBindGroup, Debug, Clone)]
pub struct OutlineCompositeMaterial {
    #[uniform(0)]
    pub uniform: OutlineCompositeUniform,
    #[texture(1)]
    pub mask_texture: Handle<Image>,
}

impl Material2d for OutlineCompositeMaterial {
    fn fragment_shader() -> ShaderRef {
        ShaderRef::Handle(OUTLINE_COMPOSITE_SHADER_HANDLE)
    }

    fn alpha_mode(&self) -> AlphaMode2d {
        AlphaMode2d::Blend
    }
}

/// Embed outline shaders and register mask + composite materials for the idle component highlighter.
pub fn register_outline_materials(app: &mut App) {
    load_internal_asset!(
        app,
        OUTLINE_MASK_SHADER_HANDLE,
        "outline_mask.wgsl",
        Shader::from_wgsl
    );
    load_internal_asset!(
        app,
        OUTLINE_COMPOSITE_SHADER_HANDLE,
        "outline_composite.wgsl",
        Shader::from_wgsl
    );
    app.add_plugins((
        MaterialPlugin::<OutlineMaskMaterial>::default(),
        Material2dPlugin::<OutlineCompositeMaterial>::default(),
    ));
}

pub fn make_actuator_material(
    rgba: [f32; 4],
    metallic: f32,
    roughness: f32,
    xray: bool,
    section_cut: SectionCutSpec,
) -> ActuatorSectionMaterial {
    let base = if xray {
        let alpha = if rgba[3] < 0.99 { rgba[3].clamp(0.08, 0.35) } else { 0.18 };
        StandardMaterial {
            base_color: Color::srgba(rgba[0], rgba[1], rgba[2], alpha),
            metallic: metallic * 0.25,
            perceptual_roughness: roughness.max(0.28),
            reflectance: 0.22,
            alpha_mode: AlphaMode::Blend,
            double_sided: false,
            cull_mode: Some(Face::Back),
            ..default()
        }
    } else if section_cut.enabled {
        // Render cut interior walls solidly rather than leaving single-sided holes along discarded edges
        StandardMaterial {
            base_color: Color::srgb(rgba[0], rgba[1], rgba[2]),
            metallic,
            perceptual_roughness: roughness,
            double_sided: true,
            cull_mode: None,
            ..default()
        }
    } else {
        StandardMaterial {
            base_color: Color::srgb(rgba[0], rgba[1], rgba[2]),
            metallic,
            perceptual_roughness: roughness,
            ..default()
        }
    };
    ActuatorSectionMaterial {
        base,
        extension: SectionCutExtension::from_spec(section_cut),
    }
}

/// CPU-prefiltered `EnvironmentMapLight` (16x16x6 Lambertian diffuse + 64x64x6 7-mip specular).
/// Avoids runtime GPU compute storage-texture dependencies so PBR studio reflections work across
/// all desktop/integrated GPUs and fallback drivers.
pub fn build_studio_env_map(images: &mut Assets<Image>) -> EnvironmentMapLight {
    // 1. Diffuse irradiance cubemap (16x16x6, mip 1) via Fibonacci-sphere cosine convolution
    const DIFF_SIZE: usize = 16;
    const DIFF_SAMPLES: usize = 48;
    let golden = std::f32::consts::PI * (3.0 - 5.0_f32.sqrt());
    let sample_dirs: Vec<(Vec3, [f32; 3])> = (0..DIFF_SAMPLES)
        .map(|i| {
            let y = 1.0 - 2.0 * ((i as f32 + 0.5) / DIFF_SAMPLES as f32);
            let r = (1.0 - y * y).max(0.0).sqrt();
            let phi = golden * i as f32;
            let dir = Vec3::new(phi.cos() * r, y, phi.sin() * r);
            (dir, eval_studio_softbox(dir, 0.0))
        })
        .collect();

    let mut diff_bytes = Vec::with_capacity(DIFF_SIZE * DIFF_SIZE * 6 * 8);
    for face in 0..6 {
        for y in 0..DIFF_SIZE {
            let v = ((y as f32 + 0.5) / DIFF_SIZE as f32) * 2.0 - 1.0;
            for x in 0..DIFF_SIZE {
                let u = ((x as f32 + 0.5) / DIFF_SIZE as f32) * 2.0 - 1.0;
                let n = cubemap_face_dir(face, u, v).normalize();
                let mut acc = [0.0_f32; 3];
                let mut w_sum = 0.0_f32;
                for (sdir, scol) in &sample_dirs {
                    let w = n.dot(*sdir).max(0.0);
                    if w > 0.0 {
                        acc[0] += scol[0] * w;
                        acc[1] += scol[1] * w;
                        acc[2] += scol[2] * w;
                        w_sum += w;
                    }
                }
                let inv = if w_sum > 1e-4 { 1.0 / w_sum } else { 1.0 };
                for ch in [acc[0] * inv, acc[1] * inv, acc[2] * inv, 1.0] {
                    diff_bytes.extend_from_slice(&f32_to_f16_bits(ch).to_le_bytes());
                }
            }
        }
    }

    let mut diffuse_img = Image::new(
        Extent3d {
            width: DIFF_SIZE as u32,
            height: DIFF_SIZE as u32,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        diff_bytes,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::RENDER_WORLD,
    );
    diffuse_img.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..Default::default()
    });

    // 2. Specular radiance cubemap (64x64x6, 7 mip levels down to 1x1)
    const SPEC_SIZE: usize = 64;
    const SPEC_MIPS: u32 = 7;
    let total_texels: usize = (0..SPEC_MIPS)
        .map(|m| {
            let s = (SPEC_SIZE >> m).max(1);
            s * s * 6
        })
        .sum();
    let mut spec_bytes = Vec::with_capacity(total_texels * 8);

    for mip in 0..SPEC_MIPS {
        let size = (SPEC_SIZE >> mip).max(1);
        let roughness = (mip as f32) / ((SPEC_MIPS - 1) as f32);
        for face in 0..6 {
            for y in 0..size {
                let v = ((y as f32 + 0.5) / size as f32) * 2.0 - 1.0;
                for x in 0..size {
                    let u = ((x as f32 + 0.5) / size as f32) * 2.0 - 1.0;
                    let dir = cubemap_face_dir(face, u, v).normalize();
                    let hdr = eval_studio_softbox(dir, roughness);
                    for ch in [hdr[0], hdr[1], hdr[2], 1.0] {
                        spec_bytes.extend_from_slice(&f32_to_f16_bits(ch).to_le_bytes());
                    }
                }
            }
        }
    }

    let mut specular_img = Image::new_uninit(
        Extent3d {
            width: SPEC_SIZE as u32,
            height: SPEC_SIZE as u32,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::RENDER_WORLD,
    );
    specular_img.data_order = TextureDataOrder::MipMajor;
    specular_img.texture_descriptor.mip_level_count = SPEC_MIPS;
    specular_img.data = Some(spec_bytes);
    specular_img.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..Default::default()
    });

    EnvironmentMapLight {
        diffuse_map: images.add(diffuse_img),
        specular_map: images.add(specular_img),
        intensity: 850.0,
        rotation: Quat::IDENTITY,
        affects_lightmapped_mesh_diffuse: true,
    }
}

fn eval_studio_softbox(dir: Vec3, roughness: f32) -> [f32; 3] {
    let blur = roughness * roughness * 0.72;
    let energy_scale = 1.0 / (1.0 + blur * 4.0);

    // Base neutral studio cyclorama gradient (Chalk sky -> cool horizon -> warm Chalk floor)
    let up = dir.y.clamp(-1.0, 1.0);
    let mut col = if up >= 0.0 {
        let t = up.powf(0.65);
        [0.55 + 0.35 * t, 0.54 + 0.35 * t, 0.52 + 0.37 * t]
    } else {
        let t = (-up).powf(0.75);
        [0.55 - 0.19 * t, 0.54 - 0.20 * t, 0.52 - 0.21 * t]
    };

    // Overhead main studio softbox
    let top_align = dir.dot(Vec3::new(0.18, 0.96, 0.20).normalize());
    let top_box = smoothstep(0.76 - blur * 0.9, 0.90 - blur * 0.25, top_align) * energy_scale;
    for (c, add) in col.iter_mut().zip([3.4, 3.35, 3.25]) {
        *c += top_box * add;
    }

    // Warm right key light strip
    let key_align = dir.dot(Vec3::new(0.76, 0.45, 0.46).normalize());
    let key_strip = smoothstep(0.84 - blur * 0.95, 0.94 - blur * 0.25, key_align) * energy_scale;
    for (c, add) in col.iter_mut().zip([2.7, 2.55, 2.35]) {
        *c += key_strip * add;
    }

    // Cool left rim light strip
    let rim_align = dir.dot(Vec3::new(-0.82, 0.32, -0.47).normalize());
    let rim_strip = smoothstep(0.85 - blur * 0.95, 0.95 - blur * 0.25, rim_align) * energy_scale;
    for (c, add) in col.iter_mut().zip([1.85, 2.05, 2.35]) {
        *c += rim_strip * add;
    }

    // Subtle dark horizon band damped softly at high roughness
    let band_width = 7.5 / (1.0 + blur * 4.0);
    let band = (-((dir.y + 0.06) * band_width).powi(2)).exp();
    let band_strength = 0.42 * (1.0 - roughness * 0.7);
    for c in &mut col {
        *c *= 1.0 - band_strength * band;
    }

    col
}

fn cubemap_face_dir(face: usize, u: f32, v: f32) -> Vec3 {
    match face {
        0 => Vec3::new(1.0, -v, -u),  // +X
        1 => Vec3::new(-1.0, -v, u),  // -X
        2 => Vec3::new(u, 1.0, v),    // +Y
        3 => Vec3::new(u, -1.0, -v),  // -Y
        4 => Vec3::new(u, -v, 1.0),   // +Z
        _ => Vec3::new(-u, -v, -1.0), // -Z
    }
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0).max(1e-4)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Minimal IEEE-754 binary32 -> binary16 bit conversion (positive studio HDR values).
fn f32_to_f16_bits(val: f32) -> u16 {
    let bits = val.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let mant = bits & 0x007f_ffff;
    if exp <= 0 {
        sign
    } else if exp >= 31 {
        sign | 0x7bff
    } else {
        sign | ((exp as u16) << 10) | ((mant >> 13) as u16)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn section_cut_clips_outer_cutaway_wedge_and_keeps_inner_bearing_hub() {
        let spec = SectionCutSpec {
            enabled: true,
            start_rad: (-3.0_f32).to_radians(),
            arc_rad: 231.0_f32.to_radians(),
            keep_hub_r_m: 0.018,
        };
        // Inner bearing/coupler hub (r <= 18 mm) is preserved 360 deg even in cutaway void (~300 deg)
        let inner_void = Vec3::new(
            0.012 * 300.0_f32.to_radians().cos(),
            0.0,
            -0.012 * 300.0_f32.to_radians().sin(),
        );
        assert!(!spec.clips_world_point(inner_void));

        // Outer bell point at +90 deg (inside solid 231 deg arc starting -3 deg) stays solid
        let outer_solid = Vec3::new(0.0, 0.0, -0.038);
        assert!(!spec.clips_world_point(outer_solid));

        // Outer bell point at 270 deg (inside open cutaway window) is clipped
        let outer_cut = Vec3::new(0.0, 0.0, 0.038);
        assert!(spec.clips_world_point(outer_cut));
    }
}
