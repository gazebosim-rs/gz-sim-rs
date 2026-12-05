// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Analytical total impulses and their first time moments from one initial state.
//! No backend integration, contact queries or timestepping enter this reference.
use super::*;
use glam::DVec4;

pub(super) struct Reference {
    pub(super) c: Case,
    direction: DVec3,
    normal_hit: f64,
    tangent_hit: f64,
    friction_force: f64,
    slide_s: f64,
    slip: f64,
}

impl Reference {
    pub(super) fn new(c: Case) -> Self {
        let slip = c.horizontal + c.spin.cross(ARM);
        let direction = -slip.normalize_or_zero();
        let normal_hit = MASS * SPEED * (1. + c.restitution);
        // For a uniform solid sphere Δu = (1/m + r²/I) J = 7 J / (2 m).
        let stop = 2. * MASS * slip.length() / 7.;
        let tangent_hit = stop.min(c.friction * normal_hit);
        let friction_force = if c.restitution == 0. {
            c.friction * MASS * G
        } else {
            0.
        };
        let slide_s = if stop == tangent_hit {
            0.
        } else if friction_force > 0. {
            (stop - tangent_hit) / friction_force
        } else {
            f64::INFINITY
        };
        Self {
            c,
            direction,
            normal_hit,
            tangent_hit,
            friction_force,
            slide_s,
            slip: slip.length(),
        }
    }

    pub(super) fn rolling_ns(&self) -> Option<f64> {
        (self.slide_s.is_finite() && self.c.restitution == 0.)
            .then_some(self.c.impact_ns as f64 + self.slide_s * 1e9)
    }

    fn elapsed(&self, ns: u64) -> f64 {
        (ns as f64 - self.c.impact_ns as f64) * 1e-9
    }

    fn total(&self, ns: u64) -> (f64, f64) {
        if ns == 0 || ns < self.c.impact_ns {
            return (0., 0.);
        }
        let t = self.elapsed(ns);
        let support = if self.c.restitution == 0. {
            MASS * G * t
        } else {
            0.
        };
        (
            self.normal_hit + support,
            self.tangent_hit + self.friction_force * t.min(self.slide_s),
        )
    }

    pub(super) fn sample(&self, ns: u64) -> Sample {
        let c = self.c;
        let seconds = ns as f64 * 1e-9;
        let from_hit = self.elapsed(ns);
        let after = from_hit.max(0.);
        let sliding = after.min(self.slide_s);
        let (normal, j) = self.total(ns);
        let (prior_n, prior_j) = self.total(ns.saturating_sub(c.step_us * 1000));
        let incoming = ns == 0 || ns < c.impact_ns;
        let vz = if incoming {
            -SPEED
        } else {
            c.restitution * SPEED
        };
        let g = if incoming || c.restitution > 0. {
            G
        } else {
            0.
        };
        let z = RADIUS + from_hit * (vz - 0.5 * g * from_hit);
        // Every impact impulse acts throughout the remaining time; the
        // uniform support friction acts at the midpoint of its sliding span.
        let integral =
            self.tangent_hit * after + self.friction_force * sliding * (after - 0.5 * sliding);
        let position = c.horizontal * seconds + self.direction * (integral / MASS);
        let velocity = c.horizontal + self.direction * (j / MASS);
        let spin_per_impulse = ARM.cross(self.direction) / INERTIA;
        let w = c.spin + spin_per_impulse * j;
        let rotation = if c.spin.cross(spin_per_impulse).length_squared() < 1e-24 {
            DQuat::from_scaled_axis(c.spin * seconds + spin_per_impulse * integral)
        } else {
            let before = DQuat::from_scaled_axis(c.spin * (seconds - after));
            let start = c.spin + spin_per_impulse * self.tangent_hit;
            DQuat::from_scaled_axis(w * (after - sliding))
                * changing_axis(start, w, sliding, 0.0002)
                * before
        };
        let mut sample = Sample::new(
            BodyState {
                position: position.with_z(z).to_array(),
                velocity: velocity.with_z(vz - g * from_hit).to_array(),
                angular_velocity: w.to_array(),
                orientation: rotation.to_array(),
            },
            normal - prior_n,
            self.direction * (j - prior_j),
        );
        // Independent work budget. Integrate slip speed against friction
        // impulse and subtract the normal energy lost to restitution.
        let normal_speed = if incoming {
            SPEED
        } else {
            c.restitution * SPEED
        };
        sample.energy_j = 0.5 * MASS * (normal_speed.powi(2) + c.horizontal.length_squared())
            + 0.5 * INERTIA * c.spin.length_squared()
            - self.slip * j
            + 7. * j * j / (4. * MASS);
        sample
    }
}

// Independent RK4 integration of q' = (ω,0)q/2 in world axes. Only the
// changing-axis orientation needs quadrature; velocity and spin stay closed form.
pub(super) fn changing_axis(start: DVec3, end: DVec3, t: f64, max_step: f64) -> DQuat {
    let steps = (t / max_step).ceil().max(1.) as u32;
    let h = t / f64::from(steps);
    let derivative = |q: DVec4, i: f64| {
        let w = start.lerp(end, i / f64::from(steps));
        let v = q.truncate();
        (w * q.w + w.cross(v)).extend(-w.dot(v)) * 0.5
    };
    let mut q = DVec4::W;
    for i in 0..steps {
        let s = f64::from(i);
        let k1 = derivative(q, s);
        let k2 = derivative(q + 0.5 * h * k1, s + 0.5);
        let k3 = derivative(q + 0.5 * h * k2, s + 0.5);
        let k4 = derivative(q + h * k3, s + 1.);
        q += (k1 + 2. * (k2 + k3) + k4) * (h / 6.);
    }
    DQuat::from_array(q.normalize().to_array())
}
