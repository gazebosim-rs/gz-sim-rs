// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[derive(Debug, Clone, Copy)]
pub(super) struct Case {
    pub(super) name: &'static str,
    pub(super) step_us: u64,
    pub(super) speed: f64,
    pub(super) mu: f64,
    pub(super) yaw: f64,
}
impl Case {
    pub(super) fn step(self) -> u64 {
        self.step_us * 1000
    }
    pub(super) fn friction(self) -> f64 {
        self.mu
    }
    pub(super) fn effort(self, _: u64) -> f64 {
        0.
    }
    pub(super) fn rotation(self) -> DQuat {
        DQuat::from_rotation_z(self.yaw)
    }
    pub(super) fn lateral(self) -> DVec3 {
        self.rotation() * DVec3::Y
    }
    pub(super) fn roll_axis(self) -> DVec3 {
        self.rotation() * DVec3::X
    }
    pub(super) fn world(self, y: f64, z: f64) -> DVec3 {
        y * self.lateral() + z * DVec3::Z
    }
    pub(super) fn orientation(self, s: State) -> DQuat {
        self.rotation() * DQuat::from_rotation_x(s.q.z)
    }
}
impl Scene {
    pub(super) fn new(c: Case) -> Result<Self> {
        Self::with_motion(
            c,
            HZ,
            HZ + A + B,
            (c.speed * c.lateral()).to_array(),
            c.rotation(),
        )
    }
}
pub(super) fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
