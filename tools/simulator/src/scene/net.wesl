// Knotted goal net: coverage of the square mesh is computed per pixel, so it neither
// flickers up close nor vanishes far away.
import bevy_pbr::render::{
    forward_io::{FragmentOutput, VertexOutput},
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

/// Thickness of the twine relative to one mesh.
const TWINE: f32 = 0.065;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    let p = in.uv;
    let footprint = max(fwidth(p), vec2(1e-4));
    let to_line = abs(fract(p - 0.5) - 0.5);
    let half_width = 0.5 * TWINE;
    // Box-filter each family of twines over the pixel.
    let covered = clamp((half_width - to_line) / footprint + 0.5, vec2(0.0), vec2(1.0))
        * min(vec2(1.0), 2.0 * half_width / footprint);
    let coverage = mix(
        1.0 - (1.0 - covered.x) * (1.0 - covered.y),
        4.0 * half_width,
        smoothstep(0.35, 0.9, max(footprint.x, footprint.y)),
    );
    if coverage < 0.01 {
        discard;
    }
    var pbr = pbr_input_from_standard_material(in, is_front);
    pbr.material.base_color.a = min(coverage * 1.15, 1.0);
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(pbr, apply_pbr_lighting(pbr));
    return out;
}
