// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Four coplanar vertices have only three independent normal velocities.
use super::*;
use rapier3d_f64::na::{Matrix4, Vector4};
type Loads = Vector4<f64>;
type Response = Matrix4<f64>;

struct Normal {
    w: Response,
    inverse: Response,
}

impl Normal {
    fn new(w: Response) -> Result<Self, PhysicsError> {
        // The two diagonals have the same midpoint. Adding opposite loads
        // on those diagonals changes neither net force nor torque. Lift only
        // that null direction, and remove it again when solving.
        if !w.iter().all(|v| v.is_finite()) {
            return Err(unresolved());
        }
        let z = Loads::new(0.5, -0.5, -0.5, 0.5);
        let lifted = w + (w.trace() * 0.25) * z * z.transpose();
        let factor = lifted.cholesky().ok_or_else(unresolved)?;
        let inverse = factor.inverse();
        if !inverse.norm().is_finite() || w.norm() * inverse.norm() > 1e12 {
            return Err(unresolved());
        }
        Ok(Self { w, inverse })
    }

    fn solve(&self, b: Loads) -> Result<Loads, PhysicsError> {
        if !b.iter().all(|v| v.is_finite()) {
            return Err(unresolved());
        }
        // Do not turn cancellation noise at a support boundary into a
        // loaded contact with its own friction constraint.
        let clean = |j: Loads| {
            let noise = 32. * f64::EPSILON * j.amax();
            j.map(|x| if x <= noise { 0. } else { x })
        };
        let sign = Loads::new(1., -1., -1., 1.);
        let mut n = self.inverse * b;
        n -= (0.25 * sign.dot(&n)) * sign;
        // Project the minimum-norm solution onto the feasible interval
        // of equivalent loads. The interval can collapse to one point.
        let lo = -n[0].min(n[3]);
        let hi = n[1].min(n[2]);
        if lo <= hi {
            return Ok(clean(n + 0f64.clamp(lo, hi) * sign));
        }
        // Normal velocity is affine on the plane. If one end separates
        // faster than its target, all loaded points lie on a boundary edge
        // or a single vertex. Enumerate these small active sets explicitly.
        let tol = 128. * f64::EPSILON * b.amax();
        let valid = |j: Loads| (self.w * j - b).min() >= -tol;
        for (i, k) in [(0, 1), (2, 3), (0, 2), (1, 3)] {
            let a = self.w[(i, i)];
            let d = self.w[(k, k)];
            let c = self.w[(i, k)];
            let det = a.mul_add(d, -c * c);
            let mut j = Loads::zeros();
            j[i] = (b[i] * d - b[k] * c) / det;
            j[k] = (b[k] * a - b[i] * c) / det;
            if j[i] > 0. && j[k] > 0. && valid(j) {
                return Ok(clean(j));
            }
        }
        for i in 0..4 {
            let mut j = Loads::zeros();
            j[i] = b[i] / self.w[(i, i)];
            if j[i] > 0. && valid(j) {
                return Ok(j);
            }
        }
        if b.max() <= 0. {
            return Ok(Loads::zeros());
        }
        Err(unresolved())
    }
}

// Apply all four tangential loads together. Projecting each local impulse
// onto its disk is equivalent at a fixed point to Coulomb friction opposing
// the outgoing velocity. Re-solve the normal problem for every iterate.
struct Friction {
    blocks: [[Matrix; 4]; 4],
    normal: Normal,
    before: [Vector; 4],
    rhs: Loads,
    mu: f64,
}
impl Friction {
    fn solve(&self) -> Result<[(Vector, bool); 4], PhysicsError> {
        // The trace bounds the largest eigenvalue of the tangential response.
        let trace: f64 = (0..4)
            .map(|i| {
                let w = self.blocks[i][i];
                w.x_axis.x + w.y_axis.y
            })
            .sum();
        if !trace.is_normal() || trace <= 0. {
            return Err(unresolved());
        }
        let step = trace.recip();
        let speed = self.before.iter().map(|v| v.length()).fold(0., f64::max);
        let mut t = [Vector::ZERO; 4];
        for _ in 0..2048 {
            let dv: [Vector; 4] = self.blocks.map(|row| (0..4).map(|k| row[k] * t[k]).sum());
            let n = self.normal.solve(self.rhs - Loads::from(dv.map(|v| v.z)))?;
            let mut out = [(Vector::ZERO, false); 4];
            let mut change = 0_f64;
            for i in 0..4 {
                let up: Vector = (0..4).map(|k| n[k] * self.blocks[i][k].z_axis).sum();
                let slip = (self.before[i] + dv[i] + up).with_z(0.);
                let candidate = t[i] - step * slip;
                let radius = self.mu * n[i];
                let length = candidate.x.hypot(candidate.y);
                if !length.is_finite() || !radius.is_finite() {
                    return Err(unresolved());
                }
                let next = if length <= radius {
                    candidate
                } else {
                    (radius / length) * candidate
                };
                let delta = next - t[i];
                change = change.max(delta.x.hypot(delta.y));
                // At incipient slip a stationary corner can be exactly on
                // the disk boundary. Classify by velocity at convergence.
                let stuck = n[i] > 0. && slip.x.hypot(slip.y) <= 1e-11 * speed;
                out[i] = (next.with_z(n[i]), stuck);
                t[i] = next;
            }
            if change <= 32. * f64::EPSILON * n.amax() {
                return Ok(out);
            }
        }
        Err(unresolved())
    }
}

impl Ankle {
    pub(in super::super) fn sole_jump(
        &self,
        m: &Metric,
        foot: State,
        r: [Vector; 4],
        mu: f64,
        arrival: Arrival,
    ) -> Result<Jump, PhysicsError> {
        let points = r.map(|a| Point {
            arm: self.fraction * m.separation + a,
            lever: m.axis.cross(self.fraction * m.arm + a),
        });
        let before = r.map(|a| foot.v + foot.w.cross(a));
        if before.iter().any(|v| !v.is_finite()) {
            return Err(unresolved());
        }
        match arrival {
            Arrival::Flight(_) if before.iter().any(|v| v.z >= 0.) => return Err(unresolved()),
            Arrival::Rocking => {
                let speed = before.iter().map(|v| v.z.abs()).fold(0., f64::max);
                let tol = 128. * f64::EPSILON * speed;
                if before.iter().any(|v| v.z > tol)
                    || before.iter().filter(|v| v.z < -tol).count() != 2
                {
                    return Err(unresolved());
                }
            }
            _ => {}
        }
        let e = self.model[1].restitution;
        let rhs = Loads::from(before.map(|v| -(1. + e) * v.z));
        let normal_rows = points.map(|p| p.row(m, Vector::Z));
        let w = Response::from_fn(|i, k| {
            let (w, u) = normal_rows[k];
            self.mass.recip() + w.cross(points[i].arm).z + u * points[i].lever.z
        });
        let normal = Normal::new(w)?;
        let solution = if mu == 0. {
            let n = normal.solve(rhs)?;
            std::array::from_fn(|i| (n[i] * Vector::Z, false))
        } else {
            let blocks = points.map(|p| points.map(|q| p.block(q, m, self.mass)));
            Friction {
                blocks,
                normal,
                before,
                rhs,
                mu,
            }
            .solve()?
        };
        let ground: Vector = solution.iter().map(|p| p.0).sum();
        if !ground.is_finite() || ground.z <= 0. {
            return Err(unresolved());
        }
        let mut center = Vector::ZERO;
        let mut moment = Vector::ZERO;
        let mut dw = Vector::ZERO;
        let mut du = 0.;
        for i in 0..4 {
            let j = solution[i].0;
            center += (j.z / ground.z) * r[i];
            moment += r[i].cross(j);
            let (w, u) = points[i].row(m, j);
            dw += w;
            du += u;
        }
        let weights = Loads::from(solution.map(|p| p.0.z / ground.z));
        let effective_mass_kg = weights.dot(&(w * weights)).recip();
        Ok(Jump {
            r: center,
            ground,
            moment,
            effective_mass_kg,
            dw,
            du,
            sticking: solution.iter().all(|&(j, stick)| j.z == 0. || stick),
            edge: None,
            sole: Some(Patch {
                r,
                before,
                inverse_mass: w.diagonal().into(),
                e,
                mu,
                solution,
            }),
        })
    }
}

#[cfg(test)]
#[path = "sole_numeric_tests.rs"]
mod numeric_tests;
