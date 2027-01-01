// A picture laid over part of another: an eye into the headset's own image,
// its sharp middle over it, an eye into the window, and the HUD.

struct Lay {
    // The part of the source taken: its corner, and its size
    part: vec4<f32>,
    // The part of the target drawn, in clip space: its corner (bottom left),
    // and its size
    onto: vec4<f32>,
    // x: how wide the edge is faded, of the part (0: none)
    // y: 1 when the source holds display values over their own alpha (the
    //    HUD's, egui's), and the target takes light
    how: vec4<f32>,
}

@group(0) @binding(0) var source: texture_2d<f32>;
@group(0) @binding(1) var smooth_sampler: sampler;
@group(1) @binding(0) var<uniform> lay: Lay;

struct Corner {
    @builtin(position) at: vec4<f32>,
    @location(0) part: vec2<f32>,
}

@vertex
fn vs_main(@builtin(vertex_index) i: u32) -> Corner {
    let corner = vec2<f32>(f32(i & 1u), f32(i >> 1u));
    var out: Corner;
    out.at = vec4<f32>(lay.onto.xy + corner * lay.onto.zw, 0.0, 1.0);
    out.part = vec2<f32>(corner.x, 1.0 - corner.y);
    return out;
}

fn light_of(shown: vec3<f32>) -> vec3<f32> {
    let low = shown / 12.92;
    let high = pow((shown + 0.055) / 1.055, vec3<f32>(2.4));
    return select(high, low, shown <= vec3<f32>(0.04045));
}

@fragment
fn fs_main(in: Corner) -> @location(0) vec4<f32> {
    var c = textureSampleLevel(source, smooth_sampler, lay.part.xy + in.part * lay.part.zw, 0.0);
    if (lay.how.y > 0.5) {
        let a = max(c.a, 1e-4);
        return vec4<f32>(light_of(clamp(c.rgb / a, vec3<f32>(0.0), vec3<f32>(1.0))) * c.a, c.a);
    }
    if (lay.how.x > 0.0) {
        let edge = min(in.part, vec2<f32>(1.0) - in.part) / lay.how.x;
        let a = smoothstep(0.0, 1.0, min(edge.x, edge.y));
        return vec4<f32>(c.rgb * a, a);
    }
    return vec4<f32>(c.rgb, c.a);
}
