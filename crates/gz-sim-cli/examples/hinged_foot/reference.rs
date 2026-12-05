// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent one-coordinate pendulum. The instantaneous hit is prescribed;
//! neither the input state nor the reference requires the backend's event search.
use super::*;
use glam::DVec2;

pub(super) struct Reference {
    pub(super) c: Case,
    pub(super) corner: DVec3,
    pub(super) anchor: DVec3,
    pub(super) strike: Strike,
    pub(super) free: Impact,
    pose: DQuat,
    arm: DVec3,
    inertia: f64,
    zero: f64,
}

impl Reference {
    pub(super) fn new(c: Case) -> Result<Self> {
        let pose = DQuat::from_rotation_y(0.6) * DQuat::from_rotation_x(0.5);
        let corner = -HALF * (pose.inverse() * DVec3::Z).signum();
        let r = pose * corner;
        let arm = -(pose * PIVOT);
        let anchor = -DVec3::Z * r.z - arm;
        let axis = c.axis;
        let derivative = axis.cross(arm + r).z;
        if derivative.abs() < 1e-8 {
            return Err("corner has zero normal hinge leverage".into());
        }
        let [x, y, z] = (HALF * HALF).to_array();
        let moments = MASS / 3. * DVec3::new(y + z, x + z, x + y);
        let world_inertia = |v| pose * (moments * (pose.inverse() * v));
        let inertia = axis.dot(world_inertia(axis)) + MASS * axis.cross(arm).length_squared();
        let incoming = -SPEED / derivative;
        let outgoing = -c.restitution * incoming;
        let change = outgoing - incoming;
        let mass = inertia / derivative.powi(2);
        let j = inertia * change / derivative;
        // Linear and angular momentum balance about COM, including the
        // moment of the hinge force separately from the pure bearing couple.
        let hinge = MASS * change * axis.cross(arm) - j * DVec3::Z;
        let moment = r.cross(DVec3::Z);
        let couple = world_inertia(change * axis) + arm.cross(hinge) - moment * j;
        let impact = |m, j| Impact {
            time_s: c.hit_ns as f64 * 1e-9,
            point_m: (anchor + arm + r).to_array(),
            effective_mass_kg: m,
            normal_impulse_ns: j,
            angular_impulse_nms: (moment * j).to_array(),
            incoming_speed_m_s: -SPEED,
            outgoing_speed_m_s: SPEED * c.restitution,
        };
        // Releasing the pivot just before contact preserves both velocities.
        // Use the unconstrained normal compliance for the second prediction.
        let a = pose.inverse() * moment;
        let free_mass = (1. / MASS + a.dot(a / moments)).recip();
        let free = impact(free_mass, free_mass * SPEED * (1. + c.restitution));
        let strike = Strike {
            impact: impact(mass, j),
            hinge_impulse_ns: hinge.to_array(),
            hinge_angular_impulse_nms: couple.to_array(),
            incoming_rate_rad_s: incoming,
            outgoing_rate_rad_s: outgoing,
        };
        let mut s = Self {
            c,
            corner,
            anchor,
            strike,
            free,
            pose,
            arm,
            inertia,
            zero: 0.,
        };
        s.zero = s.integrate(-s.strike.impact.time_s, incoming, 25e-6).x;
        Ok(s)
    }

    // Classical RK4 for I_p θ'' = axis · (r_com(θ) × mg), integrated
    // backward for construction and forward for post-collision flight.
    pub(super) fn integrate(&self, t: f64, rate: f64, max_step: f64) -> DVec2 {
        let axis = self.c.axis;
        let rhs = |q: DVec2| {
            let arm = DQuat::from_axis_angle(axis, q.x) * self.arm;
            let torque = arm.cross(-MASS * self.c.gravity * DVec3::Z);
            DVec2::new(q.y, axis.dot(torque) / self.inertia)
        };
        let n = (t.abs() / max_step).ceil().max(1.) as u32;
        let h = t / f64::from(n);
        let mut q = DVec2::new(0., rate);
        for _ in 0..n {
            let a = rhs(q);
            let b = rhs(q + 0.5 * h * a);
            let c = rhs(q + 0.5 * h * b);
            let d = rhs(q + h * c);
            q += h / 6. * (a + 2. * (b + c) + d);
        }
        q
    }
    fn body(&self, q: DVec2) -> BodyState {
        let rotation = DQuat::from_axis_angle(self.c.axis, q.x);
        let arm = rotation * self.arm;
        let w = self.c.axis * q.y;
        BodyState {
            position: (self.anchor + arm).to_array(),
            orientation: (rotation * self.pose).to_array(),
            velocity: w.cross(arm).to_array(),
            angular_velocity: w.to_array(),
        }
    }
    pub(super) fn incoming(&self) -> BodyState {
        self.body(DVec2::new(0., self.strike.incoming_rate_rad_s))
    }
    pub(super) fn lands(&self, ns: u64) -> bool {
        ns > 0
            && self.c.hit_ns <= ns
            && (ns == self.c.step_ns() || self.c.hit_ns > ns - self.c.step_ns())
    }
    pub(super) fn state(&self, ns: u64) -> (BodyState, JointState) {
        let rate = if ns > 0 && ns >= self.c.hit_ns {
            self.strike.outgoing_rate_rad_s
        } else {
            self.strike.incoming_rate_rad_s
        };
        let q = self.integrate((ns as f64 - self.c.hit_ns as f64) * 1e-9, rate, 25e-6);
        (
            self.body(q),
            JointState {
                position: q.x - self.zero,
                velocity: q.y,
            },
        )
    }
}
