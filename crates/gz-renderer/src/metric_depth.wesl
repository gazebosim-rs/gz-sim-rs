// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
import bevy_pbr::render::{forward_io::VertexOutput, mesh_view_bindings::view};

struct MetricFragmentOutput {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
}

// Snapping triangle XY vertices to the rasterizer subpixel grid changes its
// interpolated depth. Interpolated world positions still lie on the original
// face. Recover that plane and intersect the exact pixel-center camera ray.
// Coverage, occlusion, the stored GPU attachment and readback remain GPU owned.
fn metric_depth(in: VertexOutput) -> f32 {
    let point = in.world_position.xyz;
    let normal = cross(dpdx(point), dpdy(point));
    let uv = (in.position.xy - view.viewport.xy) / view.viewport.zw;
    let near_h = view.world_from_clip * vec4(2.0 * uv.x - 1.0, 1.0 - 2.0 * uv.y, 1.0, 1.0);
    let ray = near_h.xyz / near_h.w - view.world_position;
    let denominator = dot(normal, ray);
    if (denominator == 0.0) {
        return in.position.z;
    }
    let distance = dot(normal, point - view.world_position) / denominator;
    let exact_point = view.world_position + distance * ray;
    let clip = view.clip_from_world * vec4(exact_point, 1.0);
    return clamp(clip.z / clip.w, 0.0, 1.0);
}
