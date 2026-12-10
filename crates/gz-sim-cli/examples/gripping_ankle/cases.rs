// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Common approach fixtures for one and two stationary corners.
use super::*;
pub(super) fn grid(step_us: u64) -> [Case; 9] {
    let x = Case {
        name: "long_grip",
        step_us,
        local: DVec3::new(0.7, 0.3, 0.),
        yaw: 0.,
        mu: 0.48,
        at_com: false,
        edge: true,
    };
    [
        x,
        Case {
            name: "long_grip_reversed",
            local: -x.local,
            ..x
        },
        Case {
            name: "mirrored",
            local: DVec3::new(0.7, -0.3, 0.),
            ..x
        },
        Case {
            name: "backwards",
            local: DVec3::new(-0.7, 0.3, 0.),
            ..x
        },
        Case {
            name: "yawed_edge",
            yaw: 0.43,
            ..x
        },
        Case {
            name: "edge_crossing",
            mu: 0.55,
            ..x
        },
        Case {
            name: "high_grip",
            local: DVec3::new(0.9, 0.4, 0.),
            mu: 0.67,
            ..x
        },
        Case {
            name: "tipping_only",
            ..x
        },
        Case {
            name: "free_slide",
            mu: 0.30,
            edge: false,
            local: DVec3::new(1.2, 0.9, 0.),
            ..x
        },
    ]
}
