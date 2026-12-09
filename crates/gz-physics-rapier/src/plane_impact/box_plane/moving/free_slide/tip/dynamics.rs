// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sliding contact on a line. Solve the two normal acceleration
//! constraints after eliminating translation and the internal hinge.
use super::*;

#[derive(Clone, Copy)]
struct Acceleration {
    foot: Vector,
    angular: Vector,
    joint: f64,
    hinge: Vector,
}

impl Acceleration {
    fn at(self, r: Vector) -> Vector {
        self.foot + self.angular.cross(r)
    }
    fn add(self, x: Self, n: f64) -> Self {
        Self {
            foot: self.foot + n * x.foot,
            angular: self.angular + n * x.angular,
            joint: self.joint + n * x.joint,
            hinge: self.hinge + n * x.hinge,
        }
    }
}

impl Edge<'_> {
    pub(super) fn sample(&self, p: Path) -> Result<Sample, PhysicsError> {
        let pair = self.frame.pair;
        let [leg, foot] = self.links(p);
        let [shank, sole] = &pair.model;
        let m = pair.metric(leg.q, foot.q)?;
        let a = m.arm;
        let b = leg.q * pair.arms[0];
        let d = m.separation;
        let lambda = pair.fraction;
        let reduced = pair.reduced;
        let ws = leg.w;
        let wf = foot.w;
        // Derivative of the relative angular velocity due to motion of
        // the hinge axis, and the convective part of d''.
        let transport = ws.cross(wf - ws);
        let convective = transport.cross(a) + wf.cross(wf.cross(a)) - ws.cross(ws.cross(b));
        let gs = ws.cross(tensor(shank, leg.q) * ws);
        let gf = wf.cross(m.foot * wf) + m.foot * transport;
        let response = |angular: Vector, joint: f64, f: Vector, bias: f64| {
            let (alpha, u) = m.solve(angular, joint);
            let (turn, rel) = m.motion(alpha, u);
            let relative = rel + bias * convective;
            Acceleration {
                foot: bias * sole.acceleration + f / pair.mass + lambda * relative,
                angular: turn + bias * transport,
                joint: u,
                hinge: reduced * relative - lambda * f,
            }
        };
        let free = response(
            -gs - gf - reduced * d.cross(convective),
            -m.axis.dot(gf + reduced * a.cross(convective)),
            Vector::ZERO,
            1.,
        );
        let r = self.indices.map(|i| foot.q * sole.corners[i]);
        let slip = r.map(|arm| (foot.v + wf.cross(arm)).with_z(0.));
        let speed = slip.map(|v| v.length());
        let min_speed = speed[0].min(speed[1]);
        if min_speed <= 1e-10 {
            return Err(unsupported());
        }
        let traction = slip.map(|v| Vector::Z - pair.mu * v.normalize());
        let columns: [Acceleration; 2] = std::array::from_fn(|i| {
            let f = traction[i];
            response(
                (r[i] + lambda * d).cross(f),
                m.axis.cross(r[i] + lambda * a).dot(f),
                f,
                0.,
            )
        });
        let rhs = r.map(|p| -(free.at(p) + wf.cross(wf.cross(p))).z);
        // Sliding couples rows through the tangential forces. The
        // two-by-two matrix is generally not symmetric.
        let [[x, y], [z, w]] = r.map(|arm| columns.map(|c| c.at(arm).z));
        let det = x * w - y * z;
        // Positive principal minors exclude ambiguous lift/slide modes.
        if x <= 0.
            || w <= 0.
            || det <= 64. * f64::EPSILON * (x.abs() + y.abs()) * (z.abs() + w.abs())
        {
            return Err(unresolved());
        }
        let n = [
            (w * rhs[0] - y * rhs[1]) / det,
            (x * rhs[1] - z * rhs[0]) / det,
        ];
        for ([u, v], target) in [([x, y], rhs[0]), ([z, w], rhs[1])] {
            let (a, b) = (u * n[0], v * n[1]);
            if (a + b - target).abs() > 1e-11 * (a.abs() + b.abs() + target.abs()) {
                return Err(unresolved());
            }
        }
        let result = free.add(columns[0], n[0]).add(columns[1], n[1]);
        let center = foot.q * self.center;
        let accel = result.at(center) + wf.cross(wf.cross(center));
        let angular = Vector::new(
            result.angular.dot(foot.q * self.axis),
            -self.frame.sign * result.joint,
            result.angular.z,
        );
        let clearance = shank
            .corners
            .iter()
            .map(|&c| shank.gap(leg, c))
            .fold(f64::INFINITY, f64::min);
        let mut impulse = [Vector::ZERO; 4];
        for i in 0..2 {
            impulse[self.indices[i]] = traction[i] * n[i];
        }
        let travel = n[0] * speed[0] + n[1] * speed[1];
        if !accel.is_finite()
            || !angular.is_finite()
            || !travel.is_finite()
            || clearance <= shank.tolerance
            || n.iter().any(|&f| f <= 0.)
        {
            return Err(unresolved());
        }
        Ok(Sample {
            edge: n[0].min(n[1]),
            sides: [n[0], n[1], 0., 0.],
            clearance,
            min_speed,
            slope: Path {
                travel: p.velocity,
                velocity: accel.with_z(0.),
                turn: p.rate,
                rate: angular,
                impulse,
                hinge: result.hinge,
                loss: pair.mu * travel,
                distance: travel / (n[0] + n[1]),
            },
        })
    }
}
