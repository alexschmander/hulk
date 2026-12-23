// Turf, painted lines and the surroundings in one draw, plus the grass blades that
// grow around a low camera. Blades reuse the ground's color, so lines continue on them.
import bevy_pbr::render::{
    forward_io::{FragmentOutput, Vertex, VertexOutput, decompress_vertex},
    mesh_functions,
    mesh_view_bindings::{globals, view},
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
    view_transformations::position_world_to_clip,
};
import super::noise::{hash21, value_noise};

struct Turf {
    // Half length, half width, line width, border strip.
    field: vec4<f32>,
    // Penalty area depth and half width, goal area depth and half width.
    areas: vec4<f32>,
    // Penalty mark distance and size, center circle radius, corner arc radius.
    marks: vec4<f32>,
    // Blade spacing and height, radius of the densest blades, number of imprints in `pressed`.
    blades: vec4<f32>,
    // Mown stripes per half: up to the penalty area, up to the goal area, inside the goal area.
    // Then the camera height above which no blades grow.
    stripes: vec4<f32>,
    // Half extents and corner radius of the ranks, then whether to clip to the pitch.
    bowl: vec4<f32>,
    // Feet and balls pressing the grass down: position and strength.
    pressed: array<vec4<f32>, 24>,
}
@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> turf: Turf;
// Brightness and tint of the blades, and noise with detail at every size.
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var grass_texture: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var grass_sampler: sampler;

/// Grass ends at a kerb, followed by a paved strip in front of the ranks.
const KERB: f32 = 0.85;

/// Signed distance to an axis-aligned box outline.
fn box_outline(p: vec2<f32>, center: vec2<f32>, half: vec2<f32>) -> f32 {
    let d = abs(p - center) - half;
    return abs(length(max(d, vec2(0.0))) + min(max(d.x, d.y), 0.0));
}

/// Distance to the nearest painted line center. Markings are symmetric about both axes.
fn line_distance(p: vec2<f32>) -> f32 {
    let q = abs(p);
    let half = turf.field.xy;
    var d = box_outline(q, vec2(0.0), half);
    d = min(d, max(q.x, q.y - half.y));
    d = min(d, abs(length(q) - turf.marks.z));
    // Mirrored boxes around the goal line, of which only the half on the field is painted.
    let areas = min(
        box_outline(q, vec2(half.x, 0.0), turf.areas.xy),
        box_outline(q, vec2(half.x, 0.0), turf.areas.zw),
    );
    d = min(d, max(areas, q.x - half.x));
    let mark = abs(q - vec2(half.x - turf.marks.x, 0.0));
    d = min(d, max(min(mark.x, mark.y), max(mark.x, mark.y) - turf.marks.y * 0.5));
    if turf.marks.w > 0.0 && all(q < half) {
        d = min(d, abs(length(q - half) - turf.marks.w));
    }
    return d;
}

/// How strongly a point is painted, antialiased over the pixel footprint.
fn paint(p: vec2<f32>, footprint: f32) -> f32 {
    let half_width = turf.field.z * 0.5;
    let soft = max(footprint * 0.5, 0.004);
    let coverage = 1.0 - smoothstep(half_width - soft, half_width + soft, line_distance(p));
    // Lines thinner than a pixel fade instead of flickering.
    return coverage * min(1.0, turf.field.z / max(footprint, 1e-4));
}

/// Position across the mown stripes in stripe widths from the halfway line, and the local width.
/// Stripes start and end at the field lines, so a whole number is always the edge of a stripe.
fn stripe(x: f32) -> vec2<f32> {
    let penalty_line = turf.field.x - turf.areas.x;
    let goal_area_line = turf.field.x - turf.areas.z;
    let counts = turf.stripes;
    if x < penalty_line {
        let width = penalty_line / counts.x;
        return vec2(x / width, width);
    }
    if x < goal_area_line {
        let width = (goal_area_line - penalty_line) / counts.y;
        return vec2(counts.x + (x - penalty_line) / width, width);
    }
    if x < turf.field.x {
        let width = turf.areas.z / counts.z;
        return vec2(counts.x + counts.y + (x - goal_area_line) / width, width);
    }
    // Whole stripes also fill the grass between the goal line and the kerb.
    let verge = turf.bowl.x - KERB - turf.field.x;
    let width = verge / max(round(verge / 1.1), 1.0);
    return vec2(counts.x + counts.y + counts.z + (x - turf.field.x) / width, width);
}

/// Sample the lawn with a tile of the given size in meters.
fn lawn(p: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>, tile: f32) -> vec3<f32> {
    return textureSampleGrad(grass_texture, grass_sampler, p / tile, dx / tile, dy / tile).rgb;
}

fn grass_color(p: vec2<f32>, dx: vec2<f32>, dy: vec2<f32>, to_view: vec3<f32>, blade: bool) -> vec3<f32> {
    // Mown stripes lean towards or away from the viewer, which makes them light or dark.
    let mown = stripe(abs(p.x));
    let phase = sign(p.x) * mown.x + 0.5;
    // Tufts and wear, from a hand's width to several meters.
    let tufts = lawn(p, dx, dy, 6.1).b - 0.5;
    let wear = lawn(p.yx, dx.yx, dy.yx, 37.0).b - 0.5;
    let footprint = max(abs(dx.x), abs(dy.x));
    let edge = clamp(footprint / mown.y, 0.02, 0.5);
    let saw = abs(fract((phase + 0.10 * tufts) * 0.5) - 0.5) * 2.0;
    let lean = smoothstep(0.5 - edge, 0.5 + edge, saw) * 2.0 - 1.0;
    let sheen = lean * (0.12 + 0.10 * to_view.x);
    var near = vec3(0.4, 0.5, 0.5);
    if !blade {
        near = lawn(p, dx, dy, 1.3);
    }
    let brightness = near.r * 2.5 * (1.0 + 0.45 * tufts + 0.25 * wear) * (1.0 + sheen);
    let tint = clamp(0.42 + 0.5 * (near.g - 0.5) + 0.45 * tufts + 0.7 * wear, 0.0, 1.0);
    return mix(vec3(0.046, 0.130, 0.022), vec3(0.100, 0.176, 0.034), tint) * brightness;
}

/// Distance to the front wall of the ranks; positive on the side of the pitch.
fn wall_distance(p: vec2<f32>) -> f32 {
    let q = abs(p) - turf.bowl.xy + turf.bowl.z;
    return turf.bowl.z - length(max(q, vec2(0.0))) - min(max(q.x, q.y), 0.0);
}

/// Kerb and pavement along the wall, then the park outside the stadium.
fn surroundings_color(p: vec2<f32>, wall: f32, footprint: f32) -> vec3<f32> {
    let grain = value_noise(p * 0.45) * 0.4 + value_noise(p * 3.1) * 0.3
        + mix(0.5, value_noise(p * 41.0), clamp(1.0 - footprint * 30.0, 0.0, 1.0)) * 0.3;
    let soft = max(footprint, 0.004);
    let kerb = smoothstep(KERB - 0.12 - soft, KERB - 0.12 + soft, wall);
    // The wall keeps light from the ground at its foot.
    let shadow = 1.0 - 0.55 * exp(-max(wall, 0.0) * 5.0);
    let pavement = mix(vec3(0.105, 0.107, 0.112), vec3(0.30, 0.30, 0.29), kerb) * (0.7 + 0.6 * grain) * shadow;
    let edge = -wall + 5.0 * value_noise(p * 0.12);
    let park = mix(vec3(0.030, 0.060, 0.018), vec3(0.070, 0.085, 0.030), value_noise(p * 0.21))
        * (0.7 + 0.6 * grain);
    return mix(pavement, park, smoothstep(15.0, 16.0, edge));
}

/// Which of its four cells one level below a cell shares its blade with.
fn heir(cell: vec2<f32>, level: f32) -> vec2<f32> {
    let choice = u32(hash21(cell + level * 31.7) * 4.0);
    return cell * 2.0 + vec2(f32(choice & 1u), f32(choice >> 1u));
}

@vertex
fn vertex(compressed: Vertex) -> VertexOutput {
    let in = decompress_vertex(compressed, compressed.instance_index);
    let world_from_local = mesh_functions::get_world_from_local(in.instance_index);
    var out: VertexOutput;
    out.world_normal = vec3(0.0, 1.0, 0.0);
    out.uv = in.uv;
    var world = mesh_functions::mesh_position_local_to_world(world_from_local, vec4(in.position, 1.0)).xyz;
    // The ground uses negative heights; blades use 0 at the root to 1 at the tip.
    if in.uv.y >= 0.0 {
        // Each ring keeps one of four blades of the ring inside it, in the same place.
        let scale = world_from_local[0].x;
        var level = round(log2(scale));
        var cell = round(world.xz / (turf.blades.x * scale));
        let parent = floor(cell * 0.5);
        let leaves = any(heir(parent, level) != cell);
        for (; level > 0.0; level -= 1.0) {
            cell = heir(cell, level - 1.0);
        }
        let random = vec4(hash21(cell), hash21(cell + 71.3), hash21(cell + 13.7), hash21(cell + 137.1));
        let root = (cell + random.xy - 0.5) * turf.blades.x;
        let angle = random.z * 6.2832;
        let facing = vec2(cos(angle), sin(angle));
        let distance = length(root - view.world_position.xz);
        let outside = wall_distance(root) < KERB + 0.02;
        // The others shrink towards the edge of their ring.
        let edge = distance / (turf.blades.z * scale);
        var height = turf.blades.y * (0.65 + 0.7 * random.w)
            * select(1.0, 1.0 - smoothstep(0.6, 0.95, edge), leaves || scale > 15.0)
            * (1.0 - smoothstep(0.6, 1.0, view.world_position.y / turf.stripes.w))
            // Seen along the pitch, tall grass would bury the lines or fray them.
            * mix(1.0, 0.45, smoothstep(2.0, 10.0, distance))
            * (1.0 - 0.45 * paint(root, 0.02))
            * select(1.0, 0.0, outside);
        let gust = value_noise(root * 0.8 + globals.time * vec2(0.9, 0.35)) - 0.35;
        var bend = facing * 0.45 + vec2(0.45, 0.15) * gust;
        for (var i = 0u; i < u32(turf.blades.w); i++) {
            let press = turf.pressed[i];
            let away = root - press.xz;
            let reach = 1.0 - smoothstep(0.05, 0.17, length(away));
            let flatten = reach * press.w * (1.0 - smoothstep(0.02, 0.2, press.y));
            bend = mix(bend, normalize(away + facing * 0.02) * 1.1, flatten);
            height *= 1.0 - 0.6 * flatten;
        }
        let t = in.uv.y;
        // Keep distant blades about a pixel wide.
        let width = max(0.0019, distance * 0.0011) * (1.0 - t * 0.85) * in.uv.x;
        let side = vec2(-facing.y, facing.x) * width;
        let lean = bend * height * t * t;
        world = vec3(root.x + side.x + lean.x, height * t * (1.0 - 0.25 * dot(bend, bend) * t), root.y + side.y + lean.y);
        out.world_normal = normalize(vec3(facing.x * 0.22 + bend.x * 0.15, 1.0, facing.y * 0.22 + bend.y * 0.15));
        out.uv = vec2(random.w, t);
        if height < 0.002 {
            world.y = -1.0;
        }
    }
    out.world_position = vec4(world, 1.0);
    out.position = position_world_to_clip(world);
    @if(VERTEX_OUTPUT_INSTANCE_INDEX)
    out.instance_index = in.instance_index;
    return out;
}

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> FragmentOutput {
    var pbr = pbr_input_from_standard_material(in, true);
    let p = in.world_position.xz;
    // Leave the captured room visible beyond the field and its border strip.
    if turf.bowl.w > 0.5 && any(abs(p) > turf.field.xy + vec2(turf.field.w)) {
        discard;
    }
    let blade = in.uv.y >= 0.0;
    // Blades are too narrow for derivatives.
    let distance = distance(in.world_position.xyz, view.world_position);
    let nominal = max(0.01, distance * 0.001);
    let dx = select(dpdx(p), vec2(nominal, 0.0), blade);
    let dy = select(dpdy(p), vec2(0.0, nominal), blade);
    let footprint = max(length(dx), length(dy));
    let wall = wall_distance(p);
    let on_turf = smoothstep(KERB - footprint, KERB + footprint, wall);
    var color = vec3(0.0);
    if on_turf > 0.0 {
        color = grass_color(p, dx, dy, pbr.V, blade);
        // Paint sits on the fibers, so some grass shows through.
        let worn = 0.80 + 0.2 * value_noise(p * 34.0);
        color = mix(color, vec3(0.74, 0.76, 0.72), paint(p, select(footprint, footprint * 0.4, blade)) * worn);
    }
    if on_turf < 1.0 {
        color = mix(surroundings_color(p, wall, footprint), color, on_turf);
    }
    if blade {
        // Self-shadowed roots and brighter, slightly yellow tips; less so in the distance.
        let contrast = 1.0 / (1.0 + distance * 0.12);
        color *= 1.0 + contrast * (mix(-0.62, 0.62, in.uv.y) + 0.5 * (in.uv.x - 0.5));
        color.r *= 1.0 + 0.25 * in.uv.y * in.uv.x;
    } else {
        // Little light reaches the soil between dense blades.
        let covered = on_turf * (1.0 - smoothstep(0.5, 0.9, view.world_position.y / turf.stripes.w));
        color *= 1.0 - 0.55 * covered * (1.0 - smoothstep(1.0, 12.0, distance));
    }
    pbr.material.base_color = vec4(color, 1.0);
    pbr.material.perceptual_roughness = mix(0.78, 0.9, on_turf);
    pbr.material.reflectance = vec3(mix(0.35, 0.22, on_turf));
    var out: FragmentOutput;
    // The park outside the stadium fades into the haze at the horizon.
    let haze = smoothstep(25.0, 140.0, length(p)) * step(wall, 0.0);
    let lit = mix(apply_pbr_lighting(pbr).rgb, vec3(0.52, 0.38, 0.36), haze);
    out.color = main_pass_post_lighting_processing(pbr, vec4(lit, 1.0));
    return out;
}
