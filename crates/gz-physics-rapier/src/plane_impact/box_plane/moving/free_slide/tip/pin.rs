// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One stationary endpoint and a second sliding endpoint.
use super::*;

/// Reactions over a full command, including any flat and sliding phases.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct GrippingAnkleStep {
    /// Whole-step impulses and final forces. The support sticks only
    /// when both endpoints are stationary.
    pub tipping: TippingAnkleStep,
    /// Seconds into this command at first grip, including a stop at
    /// the right endpoint. Absent if the corner was already stationary.
    pub grip_time_s: Option<f64>,
    /// Stationary corner in the sole's four-corner order at the end.
    pub gripping_corner: Option<usize>,
}

impl RapierBackend {
    /// Advance an isolated, unpowered ankle through tipping and first
    /// grip on a level plane. Requires positive friction and no bounce.
    /// Static traction must fit inside the friction cone. A second stop,
    /// renewed slip, impact or loss of an endpoint rejects the entire
    /// step without changing the scene. A pause returns an empty report.
    pub fn step_gripping_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<GrippingAnkleStep, PhysicsError> {
        Ok(self.advance_grip(joint, plane, dt, Limit::One)?.grip)
    }

    pub(super) fn advance_grip(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
        limit: Limit,
    ) -> Result<AnchoredAnkleStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(AnchoredAnkleStep::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let (end, sweep, report) = pair.advance_edge(start, dt.as_secs_f64(), limit)?;
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_step(
            ids[1],
            plane,
            dt,
            report.grip.tipping.slide.support.normal_impulse_ns,
            true,
        );
        Ok(report)
    }
}

// The fixed point is relative to the initial edge midpoint. Keeping
// its coordinates here avoids subtracting large world positions.
#[derive(Clone, Copy)]
pub(super) struct Pin {
    pub index: usize,
    pub yaw_sign: f64,
    fixed: Vector,
}

impl Edge<'_> {
    pub(super) fn offset(&self, p: Path, index: usize) -> Vector {
        // Rolling about the edge leaves its direction unchanged.
        let delta = self.frame.pair.model[1].corners[self.indices[index]] - self.center;
        Rotation::from_rotation_z(p.turn.z) * (self.frame.start[1].q * delta)
    }

    pub(super) fn constrain(&self, mut p: Path, pin: Pin) -> Path {
        let offset = self.offset(p, pin.index);
        p.travel = (pin.fixed - offset).with_z(0.);
        p.velocity = -p.rate.z * Vector::Z.cross(offset);
        p
    }

    pub(super) fn pin(&self, p: Path, index: usize) -> Pin {
        Pin {
            index,
            yaw_sign: p.rate.z.signum(),
            fixed: p.travel + self.offset(p, index),
        }
    }

    pub(super) fn stationary(&self, p: Path) -> Option<Pin> {
        (0..2).find_map(|i| {
            let spin = p.rate.z * Vector::Z.cross(self.offset(p, i));
            let tol = 64.
                * f64::EPSILON
                * (p.velocity.length()
                    + spin.length()
                    + self.frame.half.length() * p.rate.x.hypot(p.rate.z));
            ((p.velocity + spin).length() <= tol).then(|| self.pin(p, i))
        })
    }

    // Sliding steps are limited by the time to arrest. In the final
    // short segment extrapolate the two-component velocity to zero.
    // A shallow speed minimum with finite transverse slip is not grip.
    pub(super) fn arrest(&self, p: Path, a: Sample, remaining: f64) -> Option<(usize, f64)> {
        if a.min_speed > 1e-9 {
            return None;
        }
        let motion = |i| {
            let arm = self.offset(p, i);
            let v = p.velocity + p.rate.z * Vector::Z.cross(arm);
            let dv = a.slope.velocity + a.slope.rate.z * Vector::Z.cross(arm)
                - p.rate.z.powi(2) * arm.with_z(0.);
            (v, dv)
        };
        let mut first = None;
        for i in 0..2 {
            let (v, dv) = motion(i);
            if v.length() > 1e-9 {
                continue;
            }
            let (other, accel) = motion(1 - i);
            let h = -v.dot(dv) / dv.length_squared();
            if h > 0.
                && h <= 1e-10
                && h <= remaining + 1e-14
                && other.length() > h * accel.length() + 1e-12
                && (v + dv * h.min(remaining)).length() <= 2e-13
                && first.is_none_or(|(_, x)| h < x)
            {
                let part = h.min(remaining);
                let end = p.add(a.slope, part);
                let actual = end.velocity + end.rate.z * Vector::Z.cross(self.offset(end, i));
                if actual.length() <= 2e-13 {
                    first = Some((i, part));
                }
            }
        }
        first
    }
}
