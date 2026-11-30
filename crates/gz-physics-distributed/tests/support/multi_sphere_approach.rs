// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn approaching_pair() -> MultiSphereSpec {
    let scene = gz_sim_scene::distributed_hinge::distributed_multi_sphere_spec(
        include_str!("../../../../examples/distributed_hinge_two_spheres.sdf"),
        "distributed_hinge_two_spheres.sdf",
        "default",
    )
    .unwrap();
    let mut spec: MultiSphereSpec =
        serde_json::from_value(serde_json::to_value(scene).unwrap()).unwrap();
    let diameter = spec.spheres[0].radius + spec.spheres[1].radius;
    for (i, sphere) in spec.spheres.iter_mut().enumerate() {
        sphere.position = [5. + i as f64 * (diameter + 0.001), 2., 0.];
        sphere.velocity = [if i == 0 { 2. } else { -2. }, 0., 0.];
    }
    spec
}
