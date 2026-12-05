// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Coulomb impulses at one point on an isotropic sphere.
use super::*;

// World-frame angular velocity varies linearly during a supported slide.
// The second Magnus term accounts for the order of rotations about different
// axes. Parallel rates commute and need just one exponential.
fn spin_arc(start: Vector, end: Vector, dt: f64) -> Result<Rotation, PhysicsError> {
    let mean = (start + end) * (0.5 * dt);
    if start.cross(end) == Vector::ZERO {
        return Ok(Rotation::from_scaled_axis(mean));
    }
    let mut coarse = Rotation::from_scaled_axis(mean);
    for level in 0..=12 {
        let n = 1 << level;
        let h = dt / f64::from(n);
        if h * start.length().max(end.length()) > 1. {
            continue;
        }
        let mut q = Rotation::IDENTITY;
        let mut a = start;
        for i in 1..=n {
            let b = start.lerp(end, f64::from(i) / f64::from(n));
            let arc = (a + b) * (0.5 * h) - a.cross(b) * (h * h / 12.);
            q = Rotation::from_scaled_axis(arc) * q;
            a = b;
        }
        q = q.normalize();
        if (q - coarse).length() < 1e-12 {
            return Ok(q);
        }
        coarse = q;
    }
    Err(PhysicsError::InvalidValue)
}

pub(super) struct Slide {
    pub(super) attitude: Rotation,
    pub(super) omega: Vector,
    pub(super) displacement: Vector,
    pub(super) impulse: Vector,
}

pub(super) struct Contact {
    pub(super) radius: f64,
    pub(super) mu: f64,
    pub(super) restitution: f64,
    pub(super) acceleration: f64,
    pub(super) dt: f64,
    pub(super) normal: f64,
}

impl Contact {
    pub(super) fn advance(
        &self,
        body: &RigidBody,
        vertical: &Motion,
    ) -> Result<Slide, PhysicsError> {
        let mut out = Slide {
            attitude: *body.rotation(),
            omega: body.angvel(),
            displacement: Vector::ZERO,
            impulse: Vector::ZERO,
        };
        let arm = -Vector::Z * self.radius;
        let slip = (body.linvel() + out.omega.cross(arm)).with_z(0.);
        let speed = slip.x.hypot(slip.y);
        let inv = body.mass_properties().local_mprops.inv_principal_inertia;
        if !speed.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        if (out.omega != Vector::ZERO || (speed > 0. && self.mu > 0.))
            && (!inv.is_finite()
                || inv.min_element() <= 0.
                || inv.min_element() != inv.max_element())
        {
            return Err(unsupported());
        }
        if speed == 0. || self.mu == 0. || self.normal == 0. {
            out.attitude = Rotation::from_scaled_axis(out.omega * self.dt) * out.attitude;
            return Ok(out);
        }

        // With no lateral drive, all impulses oppose the same slip direction.
        // A unit impulse changes contact speed by 1/m + r²/I. Cap the
        // cumulative impulse at the first zero of slip, including during dwell.
        let mass = body.mass();
        let direction = -slip / speed;
        let stop = speed / (mass.recip() + self.radius * self.radius * inv.x);
        let total = stop.min(self.mu * self.normal);
        let spin = arm.cross(direction) * inv.x;
        let mut at = 0.;
        let mut applied = 0.;
        // The first moment of friction about the end of the step gives
        // the displacement correction relative to free flight.
        let mut moment = 0.;
        let mut dwell = 0.;
        if let Some(first) = vertical.hit {
            let mut incoming = -(body.linvel().z + self.acceleration * first);
            let e = self.restitution;
            let g = -self.acceleration;
            let impact_budget = if vertical.supported {
                // Sum the geometric series separately from steady support,
                // preserving small impact impulses even on a long step.
                dwell = (first + 2. * e * incoming / (g * (1. - e))).min(self.dt);
                total.min(self.mu * mass * (1. + e) * incoming / (1. - e))
            } else {
                total
            };
            let mut time = first;
            // Resolve distinct bounces while slip remains. If their times
            // coalesce in f64, apply the remaining impulse at that instant.
            for _ in 0..4096 {
                out.attitude = Rotation::from_scaled_axis((time - at) * out.omega) * out.attitude;
                at = time;
                // The vertical solve owns endpoint rounding. Never move the
                // last pulse to the preceding impact if the next flight is
                // a few ulps longer than the remaining time.
                let next = if g > 0. {
                    (time + 2. * e * incoming / g).min(self.dt)
                } else {
                    time
                };
                let last = next <= time;
                let after = if last {
                    impact_budget
                } else {
                    (applied + self.mu * mass * (1. + e) * incoming).min(impact_budget)
                };
                moment += (after - applied) * (self.dt - time);
                applied = after;
                out.omega = body.angvel() + applied * spin;
                if applied >= impact_budget {
                    break;
                }
                incoming *= e;
                time = next;
            }
            if applied < impact_budget {
                return Err(PhysicsError::InvalidValue);
            }
        }

        if total > applied {
            out.attitude = Rotation::from_scaled_axis((dwell - at) * out.omega) * out.attitude;
            let duration =
                ((total - applied) / (self.mu * mass * -self.acceleration)).min(self.dt - dwell);
            let end = body.angvel() + total * spin;
            out.attitude = spin_arc(out.omega, end, duration)? * out.attitude;
            out.omega = end;
            moment += (total - applied) * (self.dt - dwell - 0.5 * duration);
            at = dwell + duration;
        }
        out.attitude =
            (Rotation::from_scaled_axis((self.dt - at) * out.omega) * out.attitude).normalize();
        out.impulse = direction * total;
        out.displacement = direction * (moment / mass);
        Ok(out)
    }
}
