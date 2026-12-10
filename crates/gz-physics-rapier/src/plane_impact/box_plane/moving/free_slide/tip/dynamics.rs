// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sliding and static contact on a line. Solve the two normal acceleration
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
    pub(super) fn sample(&self, p: Path, mode: roll::Mode) -> Result<Sample, PhysicsError> {
        let p = mode.project(self, p);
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
        let slip = if matches!(mode, roll::Mode::Sliding) {
            r.map(|arm| (foot.v + wf.cross(arm)).with_z(0.))
        } else {
            // Evaluate directly from the edge velocity near arrest to
            // avoid subtracting two much larger roll contributions.
            [0, 1].map(|i| p.velocity + p.rate.z * Vector::Z.cross(self.offset(p, i)))
        };
        let speed = slip.map(|v| v.length());

        let column = |i: usize, f: Vector| {
            response(
                (r[i] + lambda * d).cross(f),
                m.axis.cross(r[i] + lambda * a).dot(f),
                f,
                0.,
            )
        };
        let bias = r.map(|arm| free.at(arm) + wf.cross(wf.cross(arm)));
        let (forces, result, min_speed, margins) = if matches!(mode, roll::Mode::Anchored) {
            let (forces, accel, margins) = anchored_response(column, free, r, bias, pair.mu)?;
            (forces, accel, f64::INFINITY, Some(margins))
        } else if let roll::Mode::Held(pin, limit) = mode {
            let i = pin.index;
            let j = 1 - i;
            if p.rate.z * pin.yaw_sign <= 0.
                || speed[j] <= if limit.allows_anchor() { 0. } else { 1e-12 }
            {
                return Err(unsupported());
            }
            let direction = Vector::Z - pair.mu * slip[j].normalize();
            let (fixed, moving, accel) = held_response(column, free, r, bias, i, direction)?;
            let margin = pair.mu * fixed.z - fixed.with_z(0.).length();
            if margin < -128. * f64::EPSILON * pair.mu * fixed.z {
                return Err(unsupported());
            }
            let mut forces = [Vector::ZERO; 2];
            forces[i] = fixed;
            forces[j] = moving;
            (forces, accel, speed[j], Some([margin.max(0.), 0., 0.]))
        } else {
            let min_speed = speed[0].min(speed[1]);
            if min_speed
                <= if matches!(mode, roll::Mode::Sliding) {
                    1e-10
                } else {
                    1e-15
                }
            {
                return Err(unsupported());
            }
            let traction = slip.map(|v| Vector::Z - pair.mu * v.normalize());
            let columns = [column(0, traction[0]), column(1, traction[1])];
            let n = sliding_loads(r, bias, columns)?;
            let accel = free.add(columns[0], n[0]).add(columns[1], n[1]);
            (
                [traction[0] * n[0], traction[1] * n[1]],
                accel,
                min_speed,
                None,
            )
        };
        let n = forces.map(|f| f.z);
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
            impulse[self.indices[i]] = forces[i];
        }
        let travel = match mode {
            roll::Mode::Anchored => 0.,
            roll::Mode::Held(pin, _) => n[1 - pin.index] * speed[1 - pin.index],
            _ => n[0] * speed[0] + n[1] * speed[1],
        };
        if !accel.is_finite()
            || !angular.is_finite()
            || !travel.is_finite()
            || clearance <= shank.tolerance
            || n.iter().any(|&f| f <= 0.)
        {
            return Err(unresolved());
        }
        let [a, b, axial] = margins.unwrap_or_default();
        let fixed = matches!(mode, roll::Mode::Anchored);
        Ok(Sample {
            // On a fixed edge monitor each normal and each transverse
            // reserve separately, plus the shared axial reserve.
            edge: if fixed { axial } else { n[0].min(n[1]) },
            sides: [n[0], n[1], a, b],
            clearance,
            min_speed,
            slope: Path {
                travel: p.velocity,
                velocity: if fixed {
                    Vector::ZERO
                } else {
                    accel.with_z(0.)
                },
                turn: p.rate,
                rate: if fixed { angular.with_z(0.) } else { angular },
                impulse,
                hinge: result.hinge,
                loss: pair.mu * travel,
                distance: travel / (n[0] + n[1]),
            },
        })
    }
}

fn sliding_loads(
    r: [Vector; 2],
    bias: [Vector; 2],
    columns: [Acceleration; 2],
) -> Result<[f64; 2], PhysicsError> {
    let rhs = bias.map(|v| -v.z);
    // Sliding couples rows through the tangential forces. The
    // two-by-two matrix is generally not symmetric.
    let [[x, y], [z, w]] = r.map(|arm| columns.map(|c| c.at(arm).z));
    let det = x * w - y * z;
    // Positive principal minors exclude ambiguous lift/slide modes.
    if x <= 0. || w <= 0. || det <= 64. * f64::EPSILON * (x.abs() + y.abs()) * (z.abs() + w.abs()) {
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

    Ok(n)
}

// Eliminate the three forces at the stationary endpoint before solving
// the remaining normal row. The static force is an unknown, never a
// normalized zero velocity or a clamped kinetic friction force.
fn held_response(
    column: impl Fn(usize, Vector) -> Acceleration,
    free: Acceleration,
    r: [Vector; 2],
    bias: [Vector; 2],
    i: usize,
    direction: Vector,
) -> Result<(Vector, Vector, Acceleration), PhysicsError> {
    let j = 1 - i;
    let cols = [Vector::X, Vector::Y, Vector::Z].map(|u| column(i, u));
    let [x, y, z] = cols.map(|c| c.at(r[i]));
    let block = Matrix::from_cols(x, y, z);
    if block.determinant() <= 1e-12 * x.length() * y.length() * z.length() {
        return Err(unresolved());
    }
    let inv = block.inverse();
    let slide = column(j, direction);
    let at_rest = -(inv * bias[i]);
    let coupling = inv * slide.at(r[i]);
    let row = Vector::from(cols.map(|c| c.at(r[j]).z));
    let diag = slide.at(r[j]).z;
    let schur = diag - row.dot(coupling);
    if schur <= 1e-12 * (diag.abs() + row.length() * coupling.length()) {
        return Err(unresolved());
    }
    let n = -(bias[j].z + row.dot(at_rest)) / schur;
    let force = at_rest - n * coupling;
    let residual = bias[i] + block * force + n * slide.at(r[i]);
    let scale = bias[i].length()
        + x.length() * force.x.abs()
        + y.length() * force.y.abs()
        + z.length() * force.z.abs()
        + n.abs() * slide.at(r[i]).length();
    let other = bias[j].z + row.dot(force) + n * diag;
    if !force.is_finite()
        || !n.is_finite()
        || residual.length() > 1e-11 * scale
        || other.abs()
            > 1e-11 * (bias[j].z.abs() + row.length() * force.length() + (n * diag).abs())
    {
        return Err(unresolved());
    }
    let result = free
        .add(cols[0], force.x)
        .add(cols[1], force.y)
        .add(cols[2], force.z)
        .add(slide, n);
    Ok((force, n * direction, result))
}

// Each endpoint contributes a normal row and one transverse row.
// Their along-edge accelerations are identical at zero yaw rate.
fn anchored_response(
    column: impl Fn(usize, Vector) -> Acceleration,
    free: Acceleration,
    r: [Vector; 2],
    bias: [Vector; 2],
    mu: f64,
) -> Result<([Vector; 2], Acceleration, [f64; 3]), PhysicsError> {
    use rapier3d_f64::na::{SMatrix, SVector};
    let axis = (r[1] - r[0]).with_z(0.).normalize();
    let side = axis.cross(Vector::Z);
    let rows = [
        (0, Vector::Z),
        (1, Vector::Z),
        (0, side),
        (1, side),
        (0, axis),
    ];
    let cols = rows.map(|(i, v)| column(i, v));
    let w = SMatrix::<f64, 5, 5>::from_fn(|i, j| {
        let (k, v) = rows[i];
        v.dot(cols[j].at(r[k]))
    });
    let rhs = SVector::from(rows.map(|(i, v)| -v.dot(bias[i])));
    let reaction = w.cholesky().ok_or_else(unresolved)?.solve(&rhs);
    let (forces, margin) = edge::static_pair(reaction, axis, side, mu).ok_or_else(unsupported)?;
    let [a, b] = [0, 1].map(|i| column(i, forces[i]));
    for i in 0..2 {
        let x = a.at(r[i]);
        let y = b.at(r[i]);
        let error = (bias[i] + x + y).length();
        if !error.is_finite() || error > 1e-11 * (bias[i].length() + x.length() + y.length()) {
            return Err(unresolved());
        }
    }
    Ok((forces, free.add(a, 1.).add(b, 1.), margin))
}
