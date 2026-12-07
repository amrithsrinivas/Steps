#import bevy_sprite::mesh2d_vertex_output::VertexOutput
#ifdef SRGB_OUTPUT
#import bevy_render::color_operations::linear_to_srgb
#endif
#ifdef OKLAB_OUTPUT
#import bevy_render::color_operations::linear_rgb_to_oklab
#endif

struct OutlineCompositeUniform {
    // xy = viewport physical origin (px), z = outline radius (px), w = unused
    params: vec4<f32>,
    // linear RGBA outline color
    color: vec4<f32>,
};

@group(#{MATERIAL_BIND_GROUP}) @binding(0)
var<uniform> outline: OutlineCompositeUniform;
@group(#{MATERIAL_BIND_GROUP}) @binding(1)
var mask_tex: texture_2d<f32>;

fn sample_mask(px: vec2<i32>, max_px: vec2<i32>) -> f32 {
    let clamped = clamp(px, vec2<i32>(0, 0), max_px);
    return textureLoad(mask_tex, clamped, 0).r;
}

@fragment
fn fragment(mesh: VertexOutput) -> @location(0) vec4<f32> {
    let dims = vec2<i32>(textureDimensions(mask_tex, 0));
    if (dims.x <= 0 || dims.y <= 0) {
        discard;
    }
    let max_px = dims - vec2<i32>(1, 1);
    let center_px = vec2<i32>(floor(mesh.position.xy - outline.params.xy));
    if (sample_mask(center_px, max_px) > 0.5) {
        discard;
    }

    let r = max(i32(round(outline.params.z)), 1);
    let r_half = max(r / 2, 1);
    let r_diag = max(i32(round(outline.params.z * 0.70710678)), 1);

    var hit = 0.0;
    hit = max(hit, sample_mask(center_px + vec2<i32>( r,  0), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>(-r,  0), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>( 0,  r), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>( 0, -r), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>( r_diag,  r_diag), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>(-r_diag,  r_diag), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>( r_diag, -r_diag), max_px));
    hit = max(hit, sample_mask(center_px + vec2<i32>(-r_diag, -r_diag), max_px));
    if (r_half < r) {
        hit = max(hit, sample_mask(center_px + vec2<i32>( r_half,  0), max_px));
        hit = max(hit, sample_mask(center_px + vec2<i32>(-r_half,  0), max_px));
        hit = max(hit, sample_mask(center_px + vec2<i32>( 0,  r_half), max_px));
        hit = max(hit, sample_mask(center_px + vec2<i32>( 0, -r_half), max_px));
    }
    if (hit <= 0.5) {
        discard;
    }

    var output_color = outline.color;
#ifdef SRGB_OUTPUT
    output_color = vec4(linear_to_srgb(output_color.rgb), output_color.a);
#endif
#ifdef OKLAB_OUTPUT
    output_color = vec4(linear_rgb_to_oklab(output_color.rgb), output_color.a);
#endif
    return output_color;
}
