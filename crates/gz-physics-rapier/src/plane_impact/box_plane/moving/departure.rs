// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! At liftoff the old support point has zero normal speed. It may even
//! have zero normal acceleration. Certify the opening interval from the
//! free equations without a position nudge or a blind interval.
use super::*;
use rapier3d_f64::na::Vector2;
type Pair = Vector2<f64>;

pub(super) struct Opening {
    axis: Vector,
    torque: f64,
    diagonal: Pair,
    fourth: f64,
}

impl Opening {
    pub(super) fn new(
        pair: &Ankle,
        start: Links,
        energy: f64,
        effort: f64,
    ) -> Result<Self, PhysicsError> {
        let axis = start[1].q * Vector::Y;
        let torque = effort * (start[0].q * pair.axis).dot(axis).signum();
        let inertia = Pair::from(
            pair.model
                .each_ref()
                .map(|m| tensor(m, Rotation::IDENTITY).y_axis.y),
        );
        let [b, a] = pair.arms.map(|v| v.length());
        let k = pair.reduced * b * a;
        let diagonal = inertia + pair.reduced * Pair::new(b * b, a * a);
        // Bound angular acceleration and its next two derivatives by
        // differentiating M alpha = rhs. Only the off-diagonal depends
        // on relative pitch, through sine and cosine with amplitude k.
        let det = diagonal.x * diagonal.y - k * k;
        if det <= 64. * f64::EPSILON * diagonal.x * diagonal.y {
            return Err(unresolved());
        }
        let solve = |v: Pair| (diagonal.yx().component_mul(&v) + k * v.yx()) / det;
        let w = inertia.map(|i| (energy / i).sqrt());
        let d = w.sum();
        let w2 = w.component_mul(&w);
        let acc = solve(Pair::repeat(torque.abs()) + k * w2.yx());
        let wa = w.component_mul(&acc);
        let jerk = solve(k * (d * (w2 + acc) + 2. * wa).yx());
        let wj = w.component_mul(&jerk);
        let aa = acc.component_mul(&acc);
        let snap = solve(
            k * ((d * d + acc.sum()) * (w2 + acc) + 4. * d * wa + 2. * (aa + wj + d * jerk)).yx(),
        );
        let bound = snap + 4. * wj + 3. * aa + 6. * w2.component_mul(&acc) + w2.component_mul(&w2);
        let fourth = pair.fraction * b * bound.x
            + (pair.fraction * a + pair.model[1].corners[0].length()) * bound.y;
        if !fourth.is_finite() {
            return Err(unresolved());
        }
        Ok(Self {
            axis,
            torque,
            diagonal,
            fourth,
        })
    }

    fn derivatives(&self, pair: &Ankle, [s, f]: Links, local: Vector) -> (f64, f64) {
        let b = s.q * pair.arms[0];
        let a = f.q * pair.arms[1];
        let axis = self.axis;
        let c = pair.reduced * axis.cross(b).dot(a);
        let m = -pair.reduced * b.dot(a);
        let solve = |x, y| {
            let d = self.diagonal;
            Pair::new(d.y * x - m * y, d.x * y - m * x) / (d.x * d.y - m * m)
        };
        let ws = s.w.dot(axis);
        let wf = f.w.dot(axis);
        let acc = solve(-self.torque - c * wf * wf, self.torque + c * ws * ws);
        let dc = -m * (wf - ws);
        let dm = c * (wf - ws);
        let jerk = solve(
            -dc * wf * wf - (2. * c * wf + dm) * acc.y,
            dc * ws * ws + (2. * c * ws - dm) * acc.x,
        );
        let mut z = pair.model[1].acceleration.z;
        let mut dz = 0.;
        for (r, w, u, j) in [
            (-pair.fraction * b, ws, acc.x, jerk.x),
            (pair.fraction * a + f.q * local, wf, acc.y, jerk.y),
        ] {
            let tangent = axis.cross(r).z;
            z += tangent * u - r.z * w * w;
            dz += tangent * (j - w * w * w) - 3. * r.z * w * u;
        }
        (z, dz)
    }
}

impl Swing<'_> {
    // Bounds on the second derivative over [t,t+h]. The Taylor
    // envelopes are concave below and convex above, so their outside
    // extrema occur at the endpoints. They remain useful on the next
    // tick when both clearance and speed can still be extremely small.
    pub(in super::super) fn vertical_bounds(
        &self,
        t: f64,
        h: f64,
        r: Vector,
        state: &mut Option<Links>,
    ) -> Result<Option<(f64, f64, bool)>, PhysicsError> {
        let Some(bound) = &self.departure else {
            return Ok(None);
        };
        let links = match *state {
            Some(links) => links,
            None => *state.insert(self.at(t)?.0),
        };
        let (mut a, j) = bound.derivatives(self.pair, links, r);
        let initial = self.departing && t == 0.;
        if initial && a.abs() < 1e-11 {
            a = 0.;
        }
        let change = 0.5 * h * bound.fourth;
        let min = a + h * (j - change).min(0.);
        let max = a + h * (j + change).max(0.);
        // A convex gap with zero initial speed opens even when the
        // first nonzero derivative at release is the third derivative.
        let opens = initial && min >= 0. && (a > 0. || j > 0.);
        Ok(Some((min, max, opens)))
    }
}
