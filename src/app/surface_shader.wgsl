#import bevy_pbr::{
    pbr_types,
    pbr_functions::alpha_discard,
    pbr_fragment::pbr_input_from_standard_material,
    decal::clustered::apply_decals,
}

#ifdef PREPASS_PIPELINE
#import bevy_pbr::{
    prepass_io::{VertexOutput, FragmentOutput},
    pbr_deferred_functions::deferred_output,
}
#else
#import bevy_pbr::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
    pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT,
}
#endif

#ifdef VISIBILITY_RANGE_DITHER
#import bevy_pbr::pbr_functions::visibility_range_dither;
#endif

#ifdef MESHLET_MESH_MATERIAL_PASS
#import bevy_pbr::meshlet_visibility_buffer_resolve::resolve_vertex_output
#endif

#ifdef OIT_ENABLED
#import bevy_core_pipeline::oit::oit_draw
#endif

#ifdef FORWARD_DECAL
#import bevy_pbr::decal::forward::get_forward_decal_info
#endif

struct SurfaceUniform {
    kind: u32,
    intensity: f32,
    scale_mm: f32,
    _pad: f32,
};

@group(#{MATERIAL_BIND_GROUP}) @binding(100)
var<uniform> surface: SurfaceUniform;

const TAU: f32 = 6.2831853;

fn hash31(p: vec3<f32>) -> f32 {
    var p3 = fract(p * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}

fn noise3(p: vec3<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);

    let n000 = hash31(i + vec3<f32>(0.0, 0.0, 0.0));
    let n100 = hash31(i + vec3<f32>(1.0, 0.0, 0.0));
    let n010 = hash31(i + vec3<f32>(0.0, 1.0, 0.0));
    let n110 = hash31(i + vec3<f32>(1.0, 1.0, 0.0));
    let n001 = hash31(i + vec3<f32>(0.0, 0.0, 1.0));
    let n101 = hash31(i + vec3<f32>(1.0, 0.0, 1.0));
    let n011 = hash31(i + vec3<f32>(0.0, 1.0, 1.0));
    let n111 = hash31(i + vec3<f32>(1.0, 1.0, 1.0));

    let nx00 = mix(n000, n100, u.x);
    let nx10 = mix(n010, n110, u.x);
    let nx01 = mix(n001, n101, u.x);
    let nx11 = mix(n011, n111, u.x);

    let nxy0 = mix(nx00, nx10, u.y);
    let nxy1 = mix(nx01, nx11, u.y);
    return mix(nxy0, nxy1, u.z);
}

fn fbm2(p: vec3<f32>) -> f32 {
    return noise3(p) * 0.65 + noise3(p * 2.17 + vec3<f32>(11.3, 5.7, 19.1)) * 0.35;
}

// Anti-aliased sinusoid in (-1..1) using precomputed pixel filter width of `phase`.
fn aa_sin(phase: f32, fw_phase: f32) -> f32 {
    let fade = 1.0 - smoothstep(1.1, 3.0, fw_phase);
    return sin(phase) * fade;
}

@fragment
fn fragment(
#ifdef MESHLET_MESH_MATERIAL_PASS
    @builtin(position) frag_coord: vec4<f32>,
#else
    vertex_output: VertexOutput,
    @builtin(front_facing) is_front: bool,
#endif
) -> FragmentOutput {
#ifdef MESHLET_MESH_MATERIAL_PASS
    let vertex_output = resolve_vertex_output(frag_coord);
    let is_front = true;
#endif

    var in = vertex_output;

#ifdef VISIBILITY_RANGE_DITHER
    visibility_range_dither(in.position, in.visibility_range_dither);
#endif

#ifdef FORWARD_DECAL
    let forward_decal_info = get_forward_decal_info(in);
    in.world_position = forward_decal_info.world_position;
    in.uv = forward_decal_info.uv;
#endif

    // Extract local CAD millimeter coordinates from vertex UV0/UV1 before branching
    // so screen-space derivatives stay strictly in uniform control flow.
#ifdef VERTEX_UVS_A
    let x_mm = in.uv.x;
    let y_mm = in.uv.y;
#else
    let x_mm = 0.0;
    let y_mm = 0.0;
#endif

#ifdef VERTEX_UVS_B
    let z_mm = in.uv_b.x;
    let r_mm = in.uv_b.y;
#else
    let z_mm = 0.0;
    let r_mm = length(vec2<f32>(x_mm, y_mm));
#endif

    let scale = max(surface.scale_mm, 0.1);
    let pos_mm = vec3<f32>(x_mm, y_mm, z_mm) * scale;
    let r_scaled = r_mm * scale;
    let fw_x = fwidth(pos_mm.x);
    let fw_y = fwidth(pos_mm.y);
    let fw_z = fwidth(pos_mm.z);
    let fw_r = fwidth(r_scaled);

    var pbr_input = pbr_input_from_standard_material(in, is_front);
    pbr_input.material.base_color = alpha_discard(pbr_input.material, pbr_input.material.base_color);

    let strength = clamp(surface.intensity, 0.0, 1.0);
    if strength > 0.001 && surface.kind != 0u {
        let orig_rgb = pbr_input.material.base_color.rgb;
        let orig_a = pbr_input.material.base_color.a;
        let base_rough = pbr_input.material.perceptual_roughness;
        let base_metal = pbr_input.material.metallic;

        var color_mul = vec3<f32>(1.0);
        var color_add = vec3<f32>(0.0);
        var rough_delta = 0.0;
        var metal_delta = 0.0;

        if surface.kind == 1u {
            // 1: Concentric CNC brushed / lathe-turned Aluminum
            let lathe_freq = 15.0;
            let lathe = aa_sin(r_scaled * lathe_freq, fw_r * lathe_freq);
            let axial = aa_sin(pos_mm.z * 11.0, fw_z * 11.0);
            let streak = fbm2(vec3<f32>(r_scaled * 2.8, pos_mm.z * 2.0, noise3(pos_mm * 0.45) * 4.0)) - 0.5;
            let bead = noise3(pos_mm * 4.2) - 0.5;

            let brush = lathe * 0.50 + axial * 0.25 + streak * 0.65 + bead * 0.25;
            color_mul = vec3<f32>(1.0 + brush * 0.08);
            rough_delta = -brush * 0.075;
        } else if surface.kind == 2u {
            // 2: Ground / CNC Machined 4140 Steel
            let fine_turn = aa_sin(r_scaled * 22.0 + pos_mm.z * 9.0, (fw_r + fw_z) * 16.0);
            let micro_grain = fbm2(pos_mm * 4.8) - 0.5;
            let oil_sheen = noise3(pos_mm * 0.35 + vec3<f32>(2.1, 7.4, 3.3)) - 0.5;

            let pat = fine_turn * 0.38 + micro_grain * 0.55 + oil_sheen * 0.30;
            color_mul = vec3<f32>(1.0 + pat * 0.075);
            rough_delta = -pat * 0.065;
        } else if surface.kind == 3u {
            // 3: Laminated Silicon-Steel Stator Core (~0.45 mm sheet stack along CAD Z)
            let sheet_pitch = 0.45;
            let phase = (pos_mm.z / sheet_pitch) * TAU;
            let fw_p = (fw_z / sheet_pitch) * TAU;
            let stack_wave = aa_sin(phase, fw_p);
            let groove = smoothstep(-0.85, -0.35, stack_wave);
            let sheet_id = floor(pos_mm.z / sheet_pitch);
            let sheet_tint = (hash31(vec3<f32>(sheet_id, 13.7, 29.1)) - 0.5)
                * (1.0 - smoothstep(1.2, 3.0, fw_p));
            let steel_grain = noise3(pos_mm * 3.8) - 0.5;

            color_mul = vec3<f32>(0.84 + 0.22 * groove + sheet_tint * 0.14 + steel_grain * 0.05);
            rough_delta = (1.0 - groove) * 0.14 + steel_grain * 0.05;
        } else if surface.kind == 4u {
            // 4: Wound Enameled Copper Magnet Wire Strands
            let wire_freq = 12.5;
            let strand_a = aa_sin((r_scaled + pos_mm.z * 0.85) * wire_freq, (fw_r + fw_z) * wire_freq);
            let strand_b = aa_sin((r_scaled * 0.7 - pos_mm.z * 1.15) * wire_freq, (fw_r + fw_z) * wire_freq);
            let wire = clamp(strand_a * 0.72 + strand_b * 0.28, -1.0, 1.0);
            let crown = wire * 0.5 + 0.5;
            let varnish = noise3(pos_mm * 2.5) - 0.5;

            color_mul = vec3<f32>(
                0.78 + 0.34 * crown + varnish * 0.06,
                0.72 + 0.38 * crown + varnish * 0.05,
                0.68 + 0.36 * crown,
            );
            rough_delta = (0.45 - crown) * 0.16;
            metal_delta = (crown - 0.5) * 0.12;
        } else if surface.kind == 5u {
            // 5: PA12-CF Chopped Carbon Fiber Nylon
            let base_grain = fbm2(pos_mm * 3.4) - 0.5;
            let fiber_a = noise3(pos_mm * vec3<f32>(9.5, 2.2, 9.5));
            let fiber_b = noise3(pos_mm * vec3<f32>(2.4, 10.5, 6.0) + vec3<f32>(4.2, 8.9, 1.7));
            let speckle = smoothstep(0.68, 0.86, max(fiber_a, fiber_b));

            color_mul = vec3<f32>(0.92 + base_grain * 0.24 + speckle * 0.38);
            rough_delta = 0.05 - speckle * 0.24;
            metal_delta = speckle * 0.12;
        } else if surface.kind == 6u {
            // 6: 3D-Printed PETG (0.28 mm FDM layer ridges along CAD Z)
            let layer_pitch = 0.28;
            let phase = (pos_mm.z / layer_pitch) * TAU;
            let fw_p = (fw_z / layer_pitch) * TAU;
            let layer_wave = aa_sin(phase, fw_p);
            let ridge = layer_wave * 0.5 + 0.5;
            let extrusion = noise3(vec3<f32>(pos_mm.x * 1.6, pos_mm.y * 1.6, pos_mm.z * 3.5)) - 0.5;

            color_mul = vec3<f32>(0.88 + 0.18 * ridge + extrusion * 0.06);
            rough_delta = (0.5 - ridge) * 0.14;
        } else if surface.kind == 7u {
            // 7: Matte FR4 PCB + Fiberglass Weave + Faint Copper Trace Pattern
            let weave_x = aa_sin(pos_mm.x * 8.5, fw_x * 8.5);
            let weave_y = aa_sin(pos_mm.y * 8.5, fw_y * 8.5);
            let weave = weave_x * weave_y;
            let trace_band = aa_sin((r_scaled * 2.4 + atan2(pos_mm.y, pos_mm.x + 1e-5) * 3.0) * 1.5, fw_r * 3.6);
            let trace_mask = smoothstep(0.55, 0.85, trace_band) * 0.35;

            color_mul = vec3<f32>(0.96 + weave * 0.05);
            color_add = vec3<f32>(0.01, 0.045, 0.025) * trace_mask;
            rough_delta = weave * 0.05 - trace_mask * 0.10;
        }

        let modulated_rgb = max(orig_rgb * color_mul + color_add, vec3<f32>(0.0));
        pbr_input.material.base_color = vec4<f32>(
            mix(orig_rgb, modulated_rgb, strength),
            orig_a,
        );
        pbr_input.material.perceptual_roughness = clamp(
            base_rough + rough_delta * strength,
            0.08,
            0.96,
        );
        pbr_input.material.metallic = clamp(
            base_metal + metal_delta * strength,
            0.0,
            1.0,
        );
    }

    apply_decals(&pbr_input);

#ifdef PREPASS_PIPELINE
    let out = deferred_output(in, pbr_input);
#else
    var out: FragmentOutput;
    if (pbr_input.material.flags & STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u {
        out.color = apply_pbr_lighting(pbr_input);
    } else {
        out.color = pbr_input.material.base_color;
    }
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
#endif

#ifdef OIT_ENABLED
    let alpha_mode = pbr_input.material.flags & pbr_types::STANDARD_MATERIAL_FLAGS_ALPHA_MODE_RESERVED_BITS;
    if alpha_mode != pbr_types::STANDARD_MATERIAL_FLAGS_ALPHA_MODE_OPAQUE {
        oit_draw(in.position, out.color);
        discard;
    }
#endif

#ifdef FORWARD_DECAL
    out.color.a = min(forward_decal_info.alpha, out.color.a);
#endif

    return out;
}
