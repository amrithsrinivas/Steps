#import bevy_pbr::forward_io::VertexOutput

struct OutlineMaskUniform {
    // xyzw = (enabled > 0.5, start_rad, arc_rad, keep_hub_r_m)
    section_cut: vec4<f32>,
};

@group(#{MATERIAL_BIND_GROUP}) @binding(0)
var<uniform> mask_params: OutlineMaskUniform;

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    if (mask_params.section_cut.x > 0.5) {
        let px = in.world_position.x;
        let py = -in.world_position.z;
        let r = length(vec2<f32>(px, py));
        if (r > mask_params.section_cut.w) {
            let tau = 6.28318530718;
            let angle = atan2(py, px);
            let delta = angle - mask_params.section_cut.y;
            let wrapped = delta - tau * floor(delta / tau);
            if (wrapped > mask_params.section_cut.z) {
                discard;
            }
        }
    }
    return vec4<f32>(1.0, 1.0, 1.0, 1.0);
}
