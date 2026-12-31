// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
import bevy_pbr::render::{
    forward_io::VertexOutput,
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{alpha_discard, apply_pbr_lighting, main_pass_post_lighting_processing},
    pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT,
};
import gz_renderer::metric_depth::{MetricFragmentOutput, metric_depth};

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) is_front: bool) -> MetricFragmentOutput {
    // Derivatives must execute before any material alpha discard.
    let depth = metric_depth(in);
    var input = pbr_input_from_standard_material(in, is_front);
    input.material.base_color = alpha_discard(input.material.flags,
        input.material.alpha_cutoff, input.material.base_color);
    var color = input.material.base_color;
    if ((input.material.flags & STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u) {
        color = apply_pbr_lighting(input);
    }
    var out: MetricFragmentOutput;
    out.color = main_pass_post_lighting_processing(input, color);
    out.depth = depth;
    return out;
}
