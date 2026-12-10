// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! First isolated vertex impact. The normal passes through the vertex, not
//! generally the center of mass, so translation and rotation respond together.
use super::*;
mod hinge;
mod moving;
pub use hinge::HingedBoxStep;
pub use moving::{
    AnchoredAnkleStep, AnkleSupport, AnkleTail, BrakedAnkleStep, EdgeContact, FreeAnkleSlide,
    GrippingAnkleStep, MovingAnkleSequence, MovingAnkleStep, ReturningAnkleStep,
    RockingAnkleSequence, TippingAnkleStep,
};

// Quaternion chord distance, compared on successively doubled grids.
const ROTATION_TOL: f64 = 2e-13;

/// Report from a free box and plane interval, including free flight.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoxPlaneStep {
    pub impact: Option<BoxPlaneImpact>,
}

/// A single instantaneous reaction on the box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxPlaneImpact {
    /// Seconds from the start of the public step. The right endpoint is included.
    pub time_s: f64,
    /// World location of the striking vertex at impact.
    pub point_m: [f64; 3],
    /// Inverse normal response to a unit normal impulse, before friction coupling.
    pub effective_mass_kg: f64,
    /// Along world +Z.
    pub normal_impulse_ns: f64,
    /// World angular impulse about the center of mass.
    pub angular_impulse_nms: [f64; 3],
    /// Signed normal velocity of the vertex immediately before impact.
    pub incoming_speed_m_s: f64,
    /// Signed normal velocity of the same vertex immediately after impact.
    pub outgoing_speed_m_s: f64,
}

fn unresolved() -> PhysicsError {
    PhysicsError::Unsupported {
        engine: "rapier",
        capability: "box step requires free flight or one supported isolated strike",
    }
}

#[derive(Clone, Copy)]
struct State {
    x: Vector,
    v: Vector,
    q: Rotation,
    w: Vector,
}

struct BoxModel {
    corners: [Vector; 8],
    axes: Rotation,
    inverse: Vector,
    mass: f64,
    acceleration: Vector,
    floor: f64,
    restitution: f64,
    tolerance: f64,
}

impl BoxModel {
    fn from_pair(pair: PlanePair<'_>) -> Result<(Self, State), PhysicsError> {
        if pair.mu != 0. {
            return Err(unresolved());
        }
        Self::with_reach(pair, 0., 2.)
    }

    fn with_reach(
        pair: PlanePair<'_>,
        reach: f64,
        angular_factor: f64,
    ) -> Result<(Self, State), PhysicsError> {
        let b = pair.body;
        let half = pair
            .shape
            .shape()
            .as_cuboid()
            .ok_or_else(unresolved)?
            .half_extents;
        let mass = &b.mass_properties().local_mprops;
        if mass.local_com != Vector::ZERO
            || !mass.inv_principal_inertia.is_finite()
            || mass.inv_principal_inertia.min_element() <= 0.
        {
            return Err(unresolved());
        }
        let start = State {
            x: b.translation(),
            v: b.linvel(),
            q: *b.rotation(),
            w: b.angvel(),
        };
        let model = BoxModel {
            corners: std::array::from_fn(|i| {
                let sign = |bit| if i & bit == 0 { -1. } else { 1. };
                half * Vector::new(sign(1), sign(2), sign(4))
            }),
            axes: mass.principal_inertia_local_frame,
            inverse: mass.inv_principal_inertia,
            mass: b.mass(),
            acceleration: pair.acceleration,
            floor: pair.floor_z,
            restitution: pair.restitution,
            // Include coordinate roundoff and the angular convergence
            // tolerance converted to a distance at the outermost vertex.
            tolerance: 32. * f64::EPSILON * (start.x.z.abs() + pair.floor_z.abs() + half.length())
                + ROTATION_TOL * (reach + angular_factor * half.length()),
        };
        if model
            .corners
            .iter()
            .any(|&r| model.gap(start, r) < -model.tolerance)
        {
            return Err(PhysicsError::InvalidValue);
        }
        Ok((model, start))
    }

    fn gap(&self, s: State, r: Vector) -> f64 {
        (s.x.z - self.floor) + (s.q * r).z
    }

    fn unique_arm(&self, s: State, corner: usize) -> Result<Vector, PhysicsError> {
        if self
            .corners
            .iter()
            .enumerate()
            .any(|(i, &r)| i != corner && self.gap(s, r) <= self.tolerance)
        {
            return Err(unresolved());
        }
        Ok(s.q * self.corners[corner])
    }

    fn strike(
        &self,
        mut s: State,
        time_s: f64,
        corner: usize,
    ) -> Result<(State, BoxPlaneImpact), PhysicsError> {
        let r = self.unique_arm(s, corner)?;
        let lever = r.cross(Vector::Z);
        let frame = s.q * self.axes;
        let response = frame * (self.inverse * (frame.inverse() * lever));
        let effective_mass_kg = (self.mass.recip() + lever.dot(response)).recip();
        let incoming = s.v.z + s.w.dot(lever);
        let j = -(1. + self.restitution) * effective_mass_kg * incoming;
        if !j.is_finite() || j <= 0. {
            return Err(unresolved());
        }
        s.x.z = self.floor - r.z;
        s.v.z += j / self.mass;
        s.w += j * response;
        let impact = BoxPlaneImpact {
            time_s,
            point_m: (s.x + r).with_z(self.floor).to_array(),
            effective_mass_kg,
            normal_impulse_ns: j,
            angular_impulse_nms: (j * lever).to_array(),
            incoming_speed_m_s: incoming,
            outgoing_speed_m_s: s.v.z + s.w.dot(lever),
        };
        Ok((s, impact))
    }
}

enum Trajectory<'a> {
    Free { momentum: Vector, rate: f64 },
    Hinged(&'a hinge::Pivot),
    Linked(&'a moving::Swing<'a>, usize),
}

struct Flight<'a> {
    model: &'a BoxModel,
    start: State,
    path: Trajectory<'a>,
    curvature: f64,
}

impl<'a> Flight<'a> {
    fn new(model: &'a BoxModel, start: State) -> Self {
        let frame = start.q * model.axes;
        let momentum = frame * (model.inverse.recip() * (frame.inverse() * start.w));
        let rate = model.inverse.max_element() * momentum.length();
        // |omega| <= ||I^-1|| |L| and Euler's equation gives
        // |omega'| <= rate². Include both angular and centripetal terms.
        let curvature = model.acceleration.z.abs() + 2. * model.corners[0].length() * rate * rate;
        Self {
            model,
            start,
            path: Trajectory::Free { momentum, rate },
            curvature,
        }
    }

    fn at(&self, t: f64) -> Result<State, PhysicsError> {
        let (momentum, rate) = match self.path {
            Trajectory::Free { momentum, rate } => (momentum, rate),
            Trajectory::Hinged(pivot) => return pivot.at(self.start, t),
            Trajectory::Linked(pair, i) => return Ok(pair.at(t)?.0[i]),
        };
        let m = self.model;
        let mut s = self.start;
        s.x += t * (s.v + 0.5 * t * m.acceleration);
        s.v += t * m.acceleration;
        if !s.x.is_finite() || !s.v.is_finite() || !self.curvature.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        if rate == 0. || t == 0. {
            return Ok(s);
        }
        let initial = s.q * m.axes;
        let mut previous = None;
        for level in 0..=12 {
            let n = 1 << level;
            if t * rate > 0.1 * f64::from(n) {
                continue;
            }
            let frame = crate::free_rotation::attitude_interval(
                initial,
                momentum,
                Vector::ZERO,
                m.inverse,
                t,
                n,
            )?;
            if previous.is_some_and(|p: Rotation| (frame - p).length() <= ROTATION_TOL) {
                s.q = (frame * m.axes.inverse()).normalize();
                s.w = frame * (m.inverse * (frame.inverse() * momentum));
                return Ok(s);
            }
            previous = Some(frame);
        }
        Err(PhysicsError::InvalidValue)
    }

    // A strictly descending bracket has a unique closing root. Start at
    // the secant crossing and use the actual corner velocity for Newton
    // updates. Keep bisection as a fallback for a poorly scaled derivative.
    fn root(
        &self,
        r: Vector,
        mut a: f64,
        mut b: f64,
        lo: f64,
        hi: f64,
        tolerance: f64,
    ) -> Result<f64, PhysicsError> {
        let m = self.model;
        if lo <= tolerance {
            return Ok(a);
        }
        if hi.abs() <= tolerance {
            return Ok(b);
        }
        let mut t = a + (b - a) * (lo / (lo - hi));
        for iteration in 0..60 {
            let s = self.at(t)?;
            let gap = m.gap(s, r);
            if gap.abs() <= 4. * f64::EPSILON * m.corners[0].length() {
                return Ok(t);
            }
            if gap > 0. {
                a = t;
            } else {
                b = t;
            }
            let newton = t - gap / (s.v.z + s.w.cross(s.q * r).z);
            t = if iteration < 6 && a < newton && newton < b {
                newton
            } else {
                0.5 * (a + b)
            };
            if t == a || t == b {
                break;
            }
        }
        Ok(b)
    }

    fn first(
        &self,
        a: (f64, State),
        b: (f64, State),
        depth: u32,
        subdivisions: &mut u32,
    ) -> Result<Option<(f64, usize)>, PhysicsError> {
        let m = self.model;
        let h = b.0 - a.0;
        let change = h * self.curvature;
        let mut hit = None;
        let mut links = None;
        for (i, &r) in m.corners.iter().enumerate() {
            let lo = m.gap(a.1, r);
            let hi = m.gap(b.1, r);
            let v = a.1.v.z + a.1.w.cross(a.1.q * r).z;
            // Linear interpolation error is at most max |gap''| h² / 8.
            // A launch from contact is also clear if v t - M t² / 2 > 0.
            if lo.min(hi) > m.tolerance + change * h / 8.
                || (lo >= -m.tolerance && v > 0.5 * change)
            {
                continue;
            }
            let mut closing = v + change < 0.;
            let mut tolerance = m.tolerance;
            if let Trajectory::Linked(swing, 1) = self.path
                && let Some((min, max, opens)) = swing.vertical_bounds(a.0, h, r, &mut links)?
            {
                if lo >= -m.tolerance
                    && ((opens && v >= -1e-12)
                        || v + 0.5 * h * min.min(0.) > 0.
                        || lo.min(hi) > max.max(0.) * h * h / 8. + m.tolerance)
                {
                    continue;
                }
                closing |= v + h * max.max(0.) < 0.;
                // Near a shallow return, the geometry tolerance alone
                // could snap a still-open gap to a much earlier sample.
                tolerance = tolerance
                    .min(4. * f64::EPSILON * m.corners[0].length() + v.abs() * ROTATION_TOL);
            }
            if closing {
                if hi <= tolerance {
                    let t = self.root(r, a.0, b.0, lo, hi, tolerance)?;
                    if hit.is_none_or(|(earliest, _)| t < earliest) {
                        hit = Some((t, i));
                    }
                }
                continue;
            }
            if depth == 0 || *subdivisions == 0 || lo < -m.tolerance {
                return Err(unresolved());
            }
            *subdivisions -= 1;
            let mid = 0.5 * (a.0 + b.0);
            let split = (mid, self.at(mid)?);
            if let Some(earlier) = self.first(a, split, depth - 1, subdivisions)? {
                return Ok(Some(earlier));
            }
            return self.first(split, b, depth - 1, subdivisions);
        }
        Ok(hit)
    }

    fn advance(&self, dt: f64) -> Result<(State, Option<(f64, usize)>), PhysicsError> {
        let end = self.at(dt)?;
        let mut subdivisions = 512;
        let hit = self.first((0., self.start), (dt, end), 40, &mut subdivisions)?;
        Ok((end, hit))
    }
}

impl RapierBackend {
    /// Advance one centered box over a fixed horizontal plane. Resolve a
    /// single frictionless vertex strike at its actual time, or reject an
    /// ambiguous, sustained or second contact before consuming any commands.
    pub fn step_box_plane(
        &mut self,
        id: BodyId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<BoxPlaneStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(BoxPlaneStep::default());
        }
        let pair = self.plane_pair(id, plane, dt, false)?;
        let (model, start) = BoxModel::from_pair(pair)?;
        let duration = dt.as_secs_f64();
        let flight = Flight::new(&model, start);
        let (mut end, first) = flight.advance(duration)?;
        let mut report = BoxPlaneStep::default();
        if let Some((t, i)) = first {
            let (after, impact) = model.strike(flight.at(t)?, t, i)?;
            end = after;
            if t < duration {
                if model.restitution == 0. {
                    return Err(unresolved());
                }
                let (last, another) = Flight::new(&model, after).advance(duration - t)?;
                if another.is_some() {
                    return Err(unresolved());
                }
                end = last;
            }
            report.impact = Some(impact);
        }
        let state = BodyState {
            position: end.x.to_array(),
            velocity: end.v.to_array(),
            orientation: end.q.to_array(),
            angular_velocity: end.w.to_array(),
        };
        self.commit_plane_step(
            id,
            plane,
            dt,
            state,
            report.impact.map_or(0., |h| h.normal_impulse_ns),
            false,
        )?;
        Ok(report)
    }
}

#[cfg(test)]
#[path = "box_plane_tests.rs"]
mod tests;
