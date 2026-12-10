// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Continued rolling after both ends of a loaded edge stop slipping.
use super::*;

/// Motion and reactions over the entire command, including earlier sliding.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct AnchoredAnkleStep {
    /// Earlier transitions and integrated reactions. Once both ends hold,
    /// `gripping_corner` is absent and `tipping.edge_corners` identifies both.
    pub grip: GrippingAnkleStep,
    /// Seconds into this command when the second corner stopped, inclusive
    /// of the right endpoint. Absent on entry with both ends already fixed.
    pub anchor_time_s: Option<f64>,
    /// Both loaded endpoints are stationary at the end. Roll can continue.
    pub anchored: bool,
}

impl RapierBackend {
    /// Continue an isolated unpowered ankle through both stops on a
    /// level plane with positive friction and no bounce. Of the admissible
    /// static reactions choose the pair with minimum sum of squared norms.
    /// Renewed sliding, unloading or another strike rejects the command
    /// atomically. A pause returns an empty report.
    pub fn step_anchored_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<AnchoredAnkleStep, PhysicsError> {
        self.advance_grip(joint, plane, dt, Limit::Both)
    }
}

impl Edge<'_> {
    pub(super) fn fixed_edge(&self, p: Path) -> bool {
        let radius = self.offset(p, 0).length();
        let tol = 128. * f64::EPSILON * self.frame.half.length() * p.rate.x.abs();
        p.velocity.length() + radius * p.rate.z.abs() <= tol
    }

    // With one endpoint pinned the other speed is the edge length
    // times the absolute yaw rate. Use its signed zero, within the
    // same short terminal interval as first grip.
    pub(super) fn second_stop(&self, p: Path, a: Sample, remaining: f64) -> Option<f64> {
        if a.min_speed > 1e-9 {
            return None;
        }
        let h = -p.rate.z / a.slope.rate.z;
        let dt = h.min(remaining);
        (h > 0.
            && h <= 1e-10
            && h <= remaining + 1e-14
            && (p.rate.z + dt * a.slope.rate.z).abs() * 2. * self.offset(p, 0).length() <= 2e-13)
            .then_some(dt)
    }
}
