// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Flat translation with Coulomb traction opposite the full slip vector.
//! The brake holds an already stationary joint. Engagement at a nonzero
//! relative rate would require a separate angular impulse.
use super::*;

/// One interval of flat support with the ankle held at its current angle.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct BrakedAnkleStep {
    /// Ground reactions and sliding loss over the interval.
    pub support: AnkleSupport,
    /// Average force on the foot from the shank in world coordinates.
    pub mean_hinge_force_n: [f64; 3],
    /// Average torque on the foot along the positive joint axis.
    /// An ideal brake at zero joint speed does no work.
    pub mean_brake_torque_nm: f64,
}

// Each corner shares the same traction per unit normal force. Only the
// total and two first moments constrain the normal split. The remaining
// diagonal transfer c is zero for the unconstrained minimum squared norm.
// Move it just enough to eliminate a negative corner if necessary.
fn loads(half: Vector, cop: Vector, weight: f64) -> Result<[f64; 4], PhysicsError> {
    // Repeated velocity normalization can move a limiting center of
    // pressure by a few ulps per step. Bound drift in sole-local units.
    let x = cop.x / half.x;
    let y = cop.y / half.y;
    if !x.is_finite() || !y.is_finite() || x.abs().max(y.abs()) > 1. + 1e-12 {
        return Err(unsupported());
    }
    let x = x.clamp(-1., 1.);
    let y = y.clamp(-1., 1.);
    let c = ((x.abs() + y.abs() - 1.).max(0.)).copysign(x * y);
    Ok([
        1. - x - y + c,
        1. + x - y - c,
        1. - x + y - c,
        1. + x + y + c,
    ]
    .map(|n| 0.25 * weight * n.max(0.)))
}

impl Ankle {
    pub(super) fn translate_sole(
        &self,
        start: Links,
        dt: f64,
    ) -> Result<(Links, BrakedAnkleStep), PhysicsError> {
        let [leg, foot] = start;
        let m = &self.model[1];
        let g = -m.acceleration.z;
        let half = m.corners[7];
        if g <= 0.
            || m.acceleration.with_z(0.) != Vector::ZERO
            || m.restitution != 0.
            || (foot.q * Vector::Z - Vector::Z).length() > 1e-12
            || m.corners[..4]
                .iter()
                .any(|&r| m.gap(foot, r).abs() > m.tolerance)
            || start.iter().any(|s| s.w != Vector::ZERO || s.v.z != 0.)
            || leg.v != foot.v
        {
            return Err(unsupported());
        }
        let speed = foot.v.x.hypot(foot.v.y);
        let dir = if speed > 0. {
            foot.v.with_z(0.) / speed
        } else {
            Vector::ZERO
        };
        let decel = self.mu * g;
        let weight = self.mass * g;
        let stop = if speed == 0. {
            0.
        } else if decel == 0. {
            f64::INFINITY
        } else {
            speed / decel
        };
        // Snap only roundoff at the right endpoint. A stopped foot already
        // carries the static distribution even if all the impulse was sliding.
        let stopped = stop <= dt || (stop - dt <= 1e-12 && speed - decel * dt <= 1e-12);
        let moving = dt.min(stop);
        let final_speed = if stopped { 0. } else { speed - decel * moving };
        let distance = 0.5 * (speed + final_speed) * moving;
        let mut end = start;
        for link in &mut end {
            link.x += dir * distance;
            if decel > 0. {
                link.v = dir * final_speed;
            }
        }

        // For zero angular acceleration the entire ground resultant passes
        // through the combined COM. On a level sole, r_xy = -H F_xy / N.
        let offset = self.fraction * (leg.q * self.arms[0] - foot.q * self.arms[1]);
        let height = half.z + offset.z;
        let center = offset.with_z(0.);
        let moving_cop = center + dir * (self.mu * height);
        let sliding = loads(half, foot.q.inverse() * moving_cop, weight)?;
        let (cop, forces) = if stopped {
            (center, loads(half, foot.q.inverse() * center, weight)?)
        } else {
            (moving_cop, sliding)
        };
        let impulses = std::array::from_fn(|i| sliding[i] * moving + forces[i] * (dt - moving));
        let force = -dir * (self.mu * weight);
        let impulse = force * moving;
        let loss = self.mu * weight * distance;
        let ground_mean = if dt > 0. {
            (force * (moving / dt)).with_z(weight)
        } else {
            Vector::ZERO
        };
        let hinge = -self.fraction * ground_mean;
        let torque = (leg.q * self.arms[0]).cross(hinge).dot(leg.q * self.axis);
        let point = (end[1].x + cop).with_z(m.floor);
        if !loss.is_finite()
            || !torque.is_finite()
            || !hinge.is_finite()
            || !force.is_finite()
            || !impulse.is_finite()
            || !(weight * dt).is_finite()
            || !point.is_finite()
            || end.iter().any(|s| !s.x.is_finite() || !s.v.is_finite())
        {
            return Err(PhysicsError::InvalidValue);
        }
        Ok((
            end,
            BrakedAnkleStep {
                support: AnkleSupport {
                    duration_s: dt,
                    normal_impulse_ns: weight * dt,
                    corner_impulses_ns: impulses,
                    corner_forces_n: forces,
                    center_of_pressure_m: point.into(),
                    motor_work_j: 0.,
                    tangential_impulse_ns: impulse.into(),
                    tangential_force_n: if stopped { [0.; 3] } else { force.into() },
                    slip_velocity_m_s: end[1].v.into(),
                    sticking: stopped && self.mu > 0.,
                    friction_loss_j: loss,
                    slip_distance_m: if self.mu > 0. { distance } else { 0. },
                },
                mean_hinge_force_n: hinge.into(),
                mean_brake_torque_nm: torque,
            },
        ))
    }
}

impl RapierBackend {
    /// Hold the hinge at its current angle while a flat sole translates
    /// on a level plane. Requires gravity, zero bounce, no motor effort
    /// and initially equal link velocities with zero rotation. Rejects
    /// tipping before mutation. The brake applies to this call only.
    pub fn step_braked_ankle_plane(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<BrakedAnkleStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(BrakedAnkleStep::default());
        }
        let (pair, start, ids) = self.ankle_pair(joint, plane, dt)?;
        if self.pending_joint_effort(joint).is_some() {
            return Err(unsupported());
        }
        let (end, step) = pair.translate_sole(start, dt.as_secs_f64())?;
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, 0.);
        self.finish_plane_step(ids[1], plane, dt, step.support.normal_impulse_ns, true);
        Ok(step)
    }
}
