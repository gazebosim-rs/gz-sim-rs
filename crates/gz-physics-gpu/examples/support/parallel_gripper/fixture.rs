// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics_gpu::ParallelGripperLane;
pub fn fixture(mass: f64, mu: f64, open: bool) -> ParallelGripperLane {
    ParallelGripperLane {
        position: [0.028, -0.05, 0.05],
        speed: [0.; 3],
        mass: [0.38, 0.12, 0.12],
        half_size: [[0.006, 0.018]; 2],
        ball: [0., 0.022],
        velocity: [0.; 2],
        angle: 0.,
        spin: 0.,
        radius: 0.022,
        ball_mass: mass,
        gravity: 9.81,
        ground: 0.,
        target: if open {
            [0.028, -0.05, 0.05]
        } else {
            [0.028, -0.022, 0.022]
        },
        stiffness: [270., 1100., 1100.],
        damping: [23., 16., 16.],
        force_limit: [25., 9., 9.],
        friction: [mu, mu, 0.3],
        normal_impulse: [0.; 3],
        tangent_impulse: [0.; 3],
        support_impulse: [0.; 2],
        lower: [0.02, -0.07, 0.015],
        upper: [0.22, -0.015, 0.07],
    }
}
