// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Pure lateral motion. The transverse revolute permits pitch but transmits
//! roll torque. With centered links, aligned principal X axes and no drive,
//! pitch remains zero and both links share one roll coordinate.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct Roll {
    pub(super) height: f64,  // Upright combined COM above the sole.
    pub(super) inertia: f64, // About the longitudinal axis through that COM.
}

impl Ankle {
    pub(super) fn lateral_stance(
        &self,
        [leg, foot]: Links,
        effort: f64,
    ) -> Result<Stance<'_>, PhysicsError> {
        let m = &self.model[1];
        let axis = foot.q * Vector::X;
        let lateral = foot.q * Vector::Y;
        let inertia = self
            .model
            .each_ref()
            .map(|b| tensor(b, Rotation::IDENTITY).x_axis);
        if effort != 0.
            || m.restitution != 0.
            || m.acceleration.z >= 0.
            || m.acceleration.with_z(0.) != Vector::ZERO
            || axis.z.abs() > 1e-12
            || (leg.q * Vector::X - axis).length() > 1e-12
            || (leg.q * Vector::Y - lateral).length() > 1e-12
            || (leg.q * self.axis).cross(lateral).length() > 1e-12
            || self.arms.iter().any(|a| a.with_z(0.).length() > 1e-12)
            || foot.w.cross(axis).length() > 1e-12
            || (leg.w - foot.w).length() > 1e-12
            || foot.v.dot(axis).abs() > SLIP_TOL_M_S
            || inertia
                .iter()
                .any(|i| i.cross(Vector::X).length() > 1e-12 * i.x)
        {
            return Err(unsupported());
        }
        let separation = self.arms[0].z - self.arms[1].z;
        let half = m.corners[7];
        let inertia = Pair::new(inertia[0].x, inertia[1].x);
        Ok(Stance {
            mode: Mode::Auto,
            pair: self,
            inertia,
            half: Vector::new(half.y, half.x, half.z),
            torque: 0.,
            roll: Some(Roll {
                height: half.z + self.fraction * separation,
                inertia: inertia.sum() + self.reduced * separation.powi(2),
            }),
        })
    }
}

impl Stance<'_> {
    pub(super) fn lateral_rhs(
        &self,
        y: Motion,
        edge: f64,
        roll: Roll,
    ) -> Result<(Motion, Mode), PhysicsError> {
        let [leg, foot] = &self.pair.model;
        let mass = self.pair.mass;
        // In (lateral, vertical) coordinates positive angle tips toward +Y.
        // r runs from the combined COM to the loaded side of the sole.
        let q = y.angle.y;
        let w2 = y.rate.y.powi(2);
        let r = Rotation::from_rotation_y(q) * Vector::new(edge * self.half.x, 0., -roll.height);
        let shank = leg.corners[7];
        let dz = self.pair.arms[0].z - self.pair.arms[1].z;
        let clearance =
            -r.z + ((1. - self.pair.fraction) * dz - shank.z) * q.cos() - shank.y * q.sin().abs();
        if !roll.inertia.is_finite()
            || !roll.height.is_finite()
            || !clearance.is_finite()
            || q.abs() >= std::f64::consts::FRAC_PI_2
            || clearance <= leg.tolerance
        {
            return Err(unresolved());
        }
        // Eliminate N = M(g + rz*w² + rx*alpha) from I*alpha = rz*T - rx*N.
        // On a flat sole the load split supplies the entire balancing moment.
        let base = -foot.acceleration.z + r.z * w2;
        let (free, response) = if edge == 0. {
            (0., 0.)
        } else {
            let denom = roll.inertia + mass * r.x * r.x;
            (-mass * r.x * base / denom, r.z / denom)
        };
        let (tangent, mode) = if self.pair.mu > 0. {
            traction::Law {
                normal: mass * (base + r.x * free),
                coupling: mass * r.x * response,
                acceleration: r.z * free - r.x * w2,
                mobility: mass.recip() + r.z * response,
            }
            .solve(self, y.tangent)?
        } else {
            (Tangent::default(), Mode::Auto)
        };
        let alpha = free + response * tangent.impulse;
        let normal = mass * (base + r.x * alpha);
        let difference = if edge == 0. {
            r.z * tangent.impulse / self.half.x
        } else {
            edge * normal
        };
        if !alpha.is_finite() || !normal.is_finite() || !difference.is_finite() {
            return Err(unresolved());
        }
        Ok((
            Motion {
                angle: y.rate,
                rate: Pair::repeat(alpha),
                load: 0.5 * Pair::new(normal - difference, normal + difference),
                tangent,
            },
            mode,
        ))
    }

    // Flat lateral support has constant loads until arrest. Integrate the
    // triangle of slip and the first moment of force exactly, including
    // the stationary remainder when a step straddles the stop.
    pub(super) fn flat_slide(&self, mut y: Motion, dt: f64) -> Result<Segment, PhysicsError> {
        let d = self.rhs(y, 0.)?;
        let u = y.tangent.slip;
        let stop = u.abs() / d.tangent.slip.abs();
        let moving = dt.min(stop);
        let mut v = u + d.tangent.slip * moving;
        if dt >= stop || (stop - dt <= RETURN_TIME_TOL_S && v.abs() <= SLIP_TOL_M_S) {
            v = 0.;
        }
        let rest = dt - moving;
        y.load = d.load * moving + Pair::repeat(0.5 * d.load.sum() * rest);
        let distance = 0.5 * (u + v) * moving;
        y.tangent = Tangent {
            slip: v,
            impulse: d.tangent.impulse * moving,
            displacement: d.tangent.slip * moving * (0.5 * moving + rest),
            loss: -d.tangent.impulse * distance,
            distance: distance.abs(),
        };
        Ok(Segment {
            end: y,
            edge: 0.,
            hit: None,
            released: false,
        })
    }
}
