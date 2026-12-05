// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Constrained flight and impulse balance of a box on a world-fixed revolute.
use super::*;

/// Impact-only quantities on the foot. A flight without a strike returns
/// zeros and no impact. Smooth gravity and support forces are excluded.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct HingedBoxStep {
    /// Ground impulse and its moment about the center of mass.
    pub impact: Option<BoxPlaneImpact>,
    /// World impulse applied by the pivot to the box.
    pub hinge_impulse_ns: [f64; 3],
    /// World angular impulse at the pivot, excluding the moment of its force.
    pub hinge_angular_impulse_nms: [f64; 3],
    /// Signed hinge speed just before impact.
    pub incoming_rate_rad_s: f64,
    /// Signed hinge speed just after impact.
    pub outgoing_rate_rad_s: f64,
}

pub(super) struct Pivot {
    anchor: Vector,
    axis: Vector,
    local: Vector,
    inertia: f64,
    force: Vector,
    effort: f64,
    max_acc: f64,
}

impl Pivot {
    fn new(
        m: &BoxModel,
        start: State,
        world: Pose,
        child: Pose,
        effort: f64,
    ) -> Result<Self, PhysicsError> {
        let axis = (world.rotation * Vector::X).normalize();
        let local = -child.translation;
        let r = start.q * local;
        let anchor = world.translation;
        // A joint can be created with an inconsistent starting twist.
        // Never turn that discrepancy into an unreported projection impulse.
        if (start.x - anchor - r).length() > 1e-11 * (1. + r.length())
            || (start.q * child.rotation * Vector::X - axis).length() > 1e-11
            || start.w.cross(axis).length() > 1e-11 * (1. + start.w.length())
            || (start.v - start.w.cross(r)).length() > 1e-11 * (1. + start.v.length())
        {
            return Err(PhysicsError::InvalidJoint);
        }
        let principal = (start.q * m.axes).inverse() * axis;
        let inertia =
            principal.dot(principal / m.inverse) + m.mass * axis.cross(r).length_squared();
        let force = m.mass * m.acceleration;
        let max_acc =
            (effort.abs() + axis.cross(r).length() * axis.cross(force).length()) / inertia;
        if !inertia.is_normal() || inertia <= 0. || !max_acc.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        Ok(Self {
            anchor,
            axis,
            local,
            inertia,
            force,
            effort,
            max_acc,
        })
    }

    fn state(&self, q: Rotation, rate: f64) -> State {
        let r = q * self.local;
        let w = self.axis * rate;
        State {
            x: self.anchor + r,
            v: w.cross(r),
            q,
            w,
        }
    }

    // For constant world load, I_p theta'' = effort + A cos(theta) + B sin(theta).
    // Symmetric fourth-order composition of kick-drift-kick maps. Double
    // the grid until both the angle and the joint speed agree.
    pub(super) fn at(&self, start: State, t: f64) -> Result<State, PhysicsError> {
        if t == 0. {
            return Ok(start);
        }
        let rate = start.w.dot(self.axis);
        let r = start.q * self.local;
        let a = self.axis.cross(r).dot(self.force) / self.inertia;
        let b = self.axis.cross(self.axis.cross(r)).dot(self.force) / self.inertia;
        let c = self.effort / self.inertia;
        let pose = |angle: f64, speed: f64| {
            let q = (Rotation::from_scaled_axis(self.axis * angle) * start.q).normalize();
            self.state(q, speed)
        };
        if a == 0. && b == 0. {
            return Ok(pose(t * (rate + 0.5 * c * t), rate + c * t));
        }
        let acceleration = |theta: f64| {
            let (sin, cos) = theta.sin_cos();
            c + a * cos + b * sin
        };
        const OUTER: f64 = 1.3512071919596578;
        let mut previous = None;
        for level in 0..=12 {
            let n = 1 << level;
            let h = t / f64::from(n);
            if h * self.max_acc.sqrt() > 0.1 {
                continue;
            }
            let (mut angle, mut speed) = (0., rate);
            for _ in 0..n {
                for coeff in [OUTER, 1. - 2. * OUTER, OUTER] {
                    let dt = h * coeff;
                    speed += 0.5 * dt * acceleration(angle);
                    angle += dt * speed;
                    speed += 0.5 * dt * acceleration(angle);
                }
            }
            if let Some((q, v)) = previous {
                let dq: f64 = angle - q;
                let dv: f64 = speed - v;
                if dq.abs() <= ROTATION_TOL && dv.abs() <= ROTATION_TOL * (1. + speed.abs()) {
                    return Ok(pose(angle, speed));
                }
            }
            previous = Some((angle, speed));
        }
        Err(PhysicsError::InvalidValue)
    }

    fn flight<'a>(
        &'a self,
        model: &'a BoxModel,
        start: State,
        duration: f64,
    ) -> Result<Flight<'a>, PhysicsError> {
        let max_rate = start.w.length() + self.max_acc * duration;
        // Bound the entire arc so the public joint angle unwraps uniquely.
        if !max_rate.is_finite() || max_rate * duration >= std::f64::consts::PI {
            return Err(PhysicsError::InvalidValue);
        }
        let radius = self.local.length() + model.corners[0].length();
        let curvature = radius * (self.max_acc + max_rate * max_rate);
        Ok(Flight {
            model,
            start,
            curvature,
            path: Trajectory::Hinged(self),
        })
    }

    fn strike(
        &self,
        m: &BoxModel,
        s: State,
        time_s: f64,
        i: usize,
    ) -> Result<(State, HingedBoxStep), PhysicsError> {
        let r = m.unique_arm(s, i)?;
        let offset = s.q * self.local;
        let jacobian = self.axis.cross(offset + r).z;
        let rate = s.w.dot(self.axis);
        let incoming = rate * jacobian;
        let effective_mass_kg = self.inertia / (jacobian * jacobian);
        let j = -(1. + m.restitution) * incoming * effective_mass_kg;
        if !j.is_finite() || j <= 0. {
            return Err(unresolved());
        }
        let after = self.state(s.q, rate + j * jacobian / self.inertia);
        let ground = j * Vector::Z;
        let hinge = m.mass * (after.v - s.v) - ground;
        // Angular momentum about the center changes by the ground moment,
        // the hinge force moment and a pure couple perpendicular to the axis.
        let axes = s.q * m.axes;
        let delta_l = axes * ((axes.inverse() * (after.w - s.w)) / m.inverse);
        let moment = r.cross(ground);
        let couple = delta_l - moment + offset.cross(hinge);
        if !hinge.is_finite() || !couple.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        let impact = BoxPlaneImpact {
            time_s,
            point_m: (s.x + r).with_z(m.floor).to_array(),
            effective_mass_kg,
            normal_impulse_ns: j,
            angular_impulse_nms: moment.to_array(),
            incoming_speed_m_s: incoming,
            outgoing_speed_m_s: after.v.z + after.w.cross(r).z,
        };
        Ok((
            after,
            HingedBoxStep {
                impact: Some(impact),
                hinge_impulse_ns: hinge.to_array(),
                hinge_angular_impulse_nms: couple.to_array(),
                incoming_rate_rad_s: rate,
                outgoing_rate_rad_s: after.w.dot(self.axis),
            },
        ))
    }
}

impl RapierBackend {
    /// Advance a frictionless box pinned by one unbounded world revolute.
    /// Preserve the anchor during gravity-driven flight and a single corner
    /// rebound. Reject incompatible twist, motors and second contacts atomically.
    pub fn step_hinged_box_plane(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<HingedBoxStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(HingedBoxStep::default());
        }
        let (None, id, world, child) = self.plane_hinge(joint)? else {
            return Err(unsupported());
        };
        let pair = self.plane_pair(id, plane, dt, true)?;
        let (mut model, start) = BoxModel::from_pair(pair)?;
        let pivot = Pivot::new(
            &model,
            start,
            world,
            child,
            self.pending_joint_effort(joint).unwrap_or(0.),
        )?;
        model.tolerance += ROTATION_TOL * pivot.local.length();
        let duration = dt.as_secs_f64();
        let flight = pivot.flight(&model, start, duration)?;
        let (mut end, first) = flight.advance(duration)?;
        let mut report = HingedBoxStep::default();
        if let Some((t, i)) = first {
            let (after, hit) = pivot.strike(&model, flight.at(t)?, t, i)?;
            end = after;
            if t < duration {
                if model.restitution == 0. {
                    return Err(unresolved());
                }
                let left = duration - t;
                let (last, another) = pivot.flight(&model, after, left)?.advance(left)?;
                if another.is_some() {
                    return Err(unresolved());
                }
                end = last;
            }
            report = hit;
        }
        if !end.x.is_finite() || !end.v.is_finite() || !end.q.is_finite() || !end.w.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        let rb = &mut self.world.bodies[self.bodies[&id].0];
        rb.set_position(Pose::from_parts(end.x, end.q), true);
        rb.set_linvel(end.v, true);
        rb.set_angvel(end.w, true);
        // atan2 retains the sign at almost a half turn, even when
        // the sine of the half angle rounds to exactly one.
        let delta = end.q * start.q.inverse();
        let sweep = 2. * delta.xyz().dot(pivot.axis).atan2(delta.w);
        self.publish_plane_hinge(joint, sweep);
        self.finish_plane_step(
            id,
            plane,
            dt,
            report.impact.map_or(0., |h| h.normal_impulse_ns),
            false,
        );
        Ok(report)
    }
}

#[cfg(test)]
#[path = "hinge_tests.rs"]
mod tests;
