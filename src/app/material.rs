use bevy::asset::{RenderAssetUsages, uuid_handle};
use bevy::pbr::{ExtendedMaterial, MaterialExtension};
use bevy::prelude::*;
use bevy::render::render_resource::{
    AsBindGroup, Extent3d, ShaderType, TextureDimension, TextureFormat, TextureViewDescriptor,
    TextureViewDimension,
};
use bevy::shader::ShaderRef;

use crate::design::{ActuatorDesign, MaterialPreset};
use crate::geometry::PartRole;

pub const SURFACE_SHADER_HANDLE: Handle<Shader> =
    uuid_handle!("8c3f7a42-1f90-4a8e-b3d1-5e6c8a2f9b10");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum SurfaceKind {
    Flat = 0,
    BrushedAluminum = 1,
    MachinedSteel = 2,
    SiliconSteel = 3,
    CopperWinding = 4,
    CarbonNylon = 5,
    PrintedPetg = 6,
    Fr4Pcb = 7,
}

impl From<MaterialPreset> for SurfaceKind {
    fn from(preset: MaterialPreset) -> Self {
        match preset {
            MaterialPreset::Aluminum7075 => Self::BrushedAluminum,
            MaterialPreset::Steel4140 => Self::MachinedSteel,
            MaterialPreset::CarbonNylonPA12 => Self::CarbonNylon,
            MaterialPreset::Petg => Self::PrintedPetg,
        }
    }
}

pub fn surface_kind_for_part(
    role: PartRole,
    is_submesh: bool,
    design: &ActuatorDesign,
) -> SurfaceKind {
    match role {
        PartRole::SunGear | PartRole::PlanetGear => SurfaceKind::from(design.gear_material),
        PartRole::RingHousing | PartRole::PlanetCarrier | PartRole::RearEndbell => {
            SurfaceKind::from(design.housing_material)
        }
        PartRole::Bearings | PartRole::Fasteners | PartRole::MagnetPoles => {
            SurfaceKind::MachinedSteel
        }
        PartRole::StatorCore => SurfaceKind::SiliconSteel,
        PartRole::CopperWindings => SurfaceKind::CopperWinding,
        PartRole::RotorBell => SurfaceKind::BrushedAluminum,
        PartRole::DriverBoard => {
            if is_submesh {
                SurfaceKind::MachinedSteel
            } else {
                SurfaceKind::Fr4Pcb
            }
        }
    }
}

#[derive(ShaderType, Debug, Clone, Copy)]
pub struct SurfaceUniform {
    pub kind: u32,
    pub intensity: f32,
    pub scale_mm: f32,
    pub _pad: f32,
}

impl Default for SurfaceUniform {
    fn default() -> Self {
        Self {
            kind: SurfaceKind::Flat as u32,
            intensity: 1.0,
            scale_mm: 1.0,
            _pad: 0.0,
        }
    }
}

#[derive(Asset, AsBindGroup, TypePath, Debug, Clone, Default)]
pub struct ActuatorSurfaceExt {
    #[uniform(100)]
    pub params: SurfaceUniform,
}

impl MaterialExtension for ActuatorSurfaceExt {
    fn fragment_shader() -> ShaderRef {
        SURFACE_SHADER_HANDLE.into()
    }
}

pub type ActuatorMaterial = ExtendedMaterial<StandardMaterial, ActuatorSurfaceExt>;

pub fn make_actuator_material(
    rgba: [f32; 4],
    metallic: f32,
    roughness: f32,
    xray: bool,
    kind: SurfaceKind,
    realistic_textures: bool,
) -> ActuatorMaterial {
    let base = if xray {
        StandardMaterial {
            base_color: Color::srgba(rgba[0], rgba[1], rgba[2], 0.24),
            metallic: metallic * 0.5,
            perceptual_roughness: roughness,
            alpha_mode: AlphaMode::Blend,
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

    ExtendedMaterial {
        base,
        extension: ActuatorSurfaceExt {
            params: SurfaceUniform {
                kind: kind as u32,
                intensity: if realistic_textures { 1.0 } else { 0.0 },
                scale_mm: 1.0,
                _pad: 0.0,
            },
        },
    }
}

/// Generates a 64x64x6 Rgba16Float studio softbox cubemap for Bevy's GPU-filtered
/// `GeneratedEnvironmentMapLight`. Includes bright overhead/side softboxes and warm Chalk ground
/// bounce so machined metallic gears and housings pick up realistic studio reflections.
pub fn build_studio_env_map(images: &mut Assets<Image>) -> GeneratedEnvironmentMapLight {
    const SIZE: usize = 64;
    let mut bytes = Vec::with_capacity(SIZE * SIZE * 6 * 8);

    for face in 0..6 {
        for y in 0..SIZE {
            let v = ((y as f32 + 0.5) / SIZE as f32) * 2.0 - 1.0;
            for x in 0..SIZE {
                let u = ((x as f32 + 0.5) / SIZE as f32) * 2.0 - 1.0;
                let dir = cubemap_face_dir(face, u, v).normalize();
                let hdr = eval_studio_softbox(dir);
                for ch in [hdr[0], hdr[1], hdr[2], 1.0] {
                    bytes.extend_from_slice(&f32_to_f16_bits(ch).to_le_bytes());
                }
            }
        }
    }

    let mut image = Image::new(
        Extent3d {
            width: SIZE as u32,
            height: SIZE as u32,
            depth_or_array_layers: 6,
        },
        TextureDimension::D2,
        bytes,
        TextureFormat::Rgba16Float,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_view_descriptor = Some(TextureViewDescriptor {
        dimension: Some(TextureViewDimension::Cube),
        ..Default::default()
    });

    GeneratedEnvironmentMapLight {
        environment_map: images.add(image),
        intensity: 850.0,
        ..default()
    }
}

fn eval_studio_softbox(dir: Vec3) -> [f32; 3] {
    // Base neutral studio cyclorama gradient (Chalk sky -> cool horizon -> warm Chalk floor)
    let up = dir.y.clamp(-1.0, 1.0);
    let mut col = if up >= 0.0 {
        let t = up.powf(0.65);
        [
            0.55 + 0.35 * t,
            0.54 + 0.35 * t,
            0.52 + 0.37 * t,
        ]
    } else {
        let t = (-up).powf(0.75);
        [
            0.55 - 0.19 * t,
            0.54 - 0.20 * t,
            0.52 - 0.21 * t,
        ]
    };

    // Overhead main studio softbox
    let top_align = dir.dot(Vec3::new(0.18, 0.96, 0.20).normalize());
    let top_box = smoothstep(0.76, 0.90, top_align);
    for (c, add) in col.iter_mut().zip([3.4, 3.35, 3.25]) {
        *c += top_box * add;
    }

    // Warm right key light strip
    let key_align = dir.dot(Vec3::new(0.76, 0.45, 0.46).normalize());
    let key_strip = smoothstep(0.84, 0.94, key_align);
    for (c, add) in col.iter_mut().zip([2.7, 2.55, 2.35]) {
        *c += key_strip * add;
    }

    // Cool left rim light strip
    let rim_align = dir.dot(Vec3::new(-0.82, 0.32, -0.47).normalize());
    let rim_strip = smoothstep(0.85, 0.95, rim_align);
    for (c, add) in col.iter_mut().zip([1.85, 2.05, 2.35]) {
        *c += rim_strip * add;
    }

    // Subtle dark horizon band so cylindrical edges read cleanly in metallic reflections
    let band = (-((dir.y + 0.06) * 7.5).powi(2)).exp();
    for c in &mut col {
        *c *= 1.0 - 0.42 * band;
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
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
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
