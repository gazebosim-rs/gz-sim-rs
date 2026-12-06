// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One edge, two simultaneous unilateral contacts. Every response includes
//! motion of both links and the ankle. Neither endpoint owns the first hit.
use super::*;
#[path = "grip.rs"]
mod grip;

/// One end of a striking edge, including a touching end that unloads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeContact {
    /// The angular impulse includes the moment of this end's friction.
    pub impact: BoxPlaneImpact,
    /// Horizontal world impulse on the foot, in N·s.
    pub tangential_impulse_ns: [f64; 3],
    /// Horizontal world velocities of this vertex, in m/s.
    pub incoming_tangent_m_s: [f64; 3],
    /// Horizontal world velocity immediately after the joint impulse, in m/s.
    pub outgoing_tangent_m_s: [f64; 3],
    /// A loaded endpoint where friction arrested slip at impact.
    pub sticking: bool,
}

impl BoxModel {
    pub(super) fn edge(
        &self,
        foot: State,
        hit: usize,
    ) -> Result<Option<[Vector; 2]>, PhysicsError> {
        let mut other = None;
        for (i, &corner) in self.corners.iter().enumerate() {
            if i == hit || self.gap(foot, corner) > self.tolerance {
                continue;
            }
            if other.is_some() || !(hit ^ i).is_power_of_two() {
                return Err(unresolved());
            }
            other = Some(i);
        }
        Ok(other.map(|i| [hit.min(i), hit.max(i)].map(|k| foot.q * self.corners[k])))
    }
}

#[derive(Clone, Copy)]
struct Point {
    arm: Vector,
    lever: Vector,
}

impl Point {
    fn row(self, m: &Metric, j: Vector) -> (Vector, f64) {
        m.solve(self.arm.cross(j), self.lever.dot(j))
    }
    fn block(self, source: Self, m: &Metric, mass: f64) -> Matrix {
        let column = |j| {
            let (w, u) = source.row(m, j);
            j / mass + w.cross(self.arm) + u * self.lever
        };
        Matrix::from_cols(column(Vector::X), column(Vector::Y), column(Vector::Z))
    }
}

// Solve W j >= b, j >= 0, j·(W j - b) = 0. An unloaded end must
// separate at least as fast as its restitution target.
fn normal(diag: [f64; 2], cross: f64, b: [f64; 2]) -> Result<[f64; 2], PhysicsError> {
    let [a, d] = diag;
    let det = a.mul_add(d, -cross * cross);
    if !det.is_finite() || det <= 64. * f64::EPSILON * a * d {
        return Err(unresolved());
    }
    let x = b[0] * d - b[1] * cross;
    let y = b[1] * a - b[0] * cross;
    Ok(if x <= 0. {
        [0., b[1] / d]
    } else if y <= 0. {
        [b[0] / a, 0.]
    } else {
        [x / det, y / det]
    })
}

struct Pair {
    r: [Vector; 2],
    before: [Vector; 2],
    diag: [Matrix; 2],
    cross: [Matrix; 2],
    e: f64,
    mu: f64,
}

impl Pair {
    fn solve(&self) -> Result<[(Vector, bool); 2], PhysicsError> {
        if self.before.iter().any(|v| v.z >= 0.) {
            return Err(unresolved());
        }
        let rhs = self.before.map(|v| -(1. + self.e) * v.z);
        let n = normal(self.diag.map(|w| w.z_axis.z), self.cross[0].z_axis.z, rhs)?;
        if self.mu == 0. {
            return Ok(n.map(|z| (Vector::Z * z, false)));
        }

        if let Some(both) = self.grip(rhs) {
            return Ok(both);
        }

        if let Some(both) = self.slide(rhs, n) {
            return Ok(both);
        }

        // Try each single loaded end. An apex solution must also clear
        // the other endpoint's restitution constraint.
        let mut single = None;
        for i in 0..2 {
            let k = 1 - i;
            let (impulse, stick) = coulomb::solve(self.diag[i], self.before[i], self.e, self.mu)?;
            if (self.cross[k] * impulse).z >= rhs[k] {
                if single.is_some() {
                    return Err(unresolved());
                }
                let mut result = [(Vector::ZERO, false); 2];
                result[i] = (impulse, stick);
                single = Some(result);
            }
        }
        single.ok_or_else(unresolved)
    }

    // Verify the reconstructed motion, not just the residual of the block
    // iteration. Work is summed because the endpoints can exchange energy.
    fn validate(
        &self,
        contacts: [EdgeContact; 2],
        impulses: [Vector; 2],
    ) -> Result<(), PhysicsError> {
        let speed = self.before[0].length().max(self.before[1].length());
        let tol = 1e-11 * speed;
        let mut work = 0.;
        for i in 0..2 {
            let end = contacts[i];
            let j = impulses[i];
            let slip = Vector::from(end.outgoing_tangent_m_s);
            let vz = end.impact.outgoing_speed_m_s;
            let residual = vz + self.e * self.before[i].z;
            let t = j.with_z(0.);
            let limit = self.mu * j.z;
            let cone = if end.sticking {
                slip.length()
            } else if limit > 0. {
                (slip + t / limit * slip.length()).length()
            } else {
                0.
            };
            if j.z < 0.
                || residual < -tol
                || (j.z > 0. && residual.abs() > tol)
                || t.length() > (1. + 1e-12) * limit
                || !cone.is_finite()
                || cone > tol
            {
                return Err(unresolved());
            }
            work += j.dot(self.before[i] + slip.with_z(vz));
        }
        let bound = tol * (impulses[0].length() + impulses[1].length());
        if !work.is_finite() || !bound.is_finite() || work > bound {
            return Err(unresolved());
        }
        Ok(())
    }
}

impl Ankle {
    pub(super) fn edge_jump(
        &self,
        m: &Metric,
        foot: State,
        r: [Vector; 2],
        mu: f64,
    ) -> Result<Jump, PhysicsError> {
        let point = |arm| Point {
            arm: self.fraction * m.separation + arm,
            lever: m.axis.cross(self.fraction * m.arm + arm),
        };
        let p = r.map(point);
        let cross = p[0].block(p[1], m, self.mass);
        let pair = Pair {
            r,
            before: r.map(|a| foot.v + foot.w.cross(a)),
            diag: p.map(|a| a.block(a, m, self.mass)),
            cross: [cross, cross.transpose()],
            e: self.model[1].restitution,
            mu,
        };
        let solution = pair.solve()?;
        let j = solution.map(|s| s.0);
        let ground = j[0] + j[1];
        if !ground.is_finite() || ground.z <= 0. {
            return Err(unresolved());
        }
        let [a, b] = j.map(|impulse| impulse.z / ground.z);
        let center = a * r[0] + b * r[1];
        let inverse_mass = a * a * pair.diag[0].z_axis.z
            + 2. * a * b * cross.z_axis.z
            + b * b * pair.diag[1].z_axis.z;
        let (w0, u0) = p[0].row(m, j[0]);
        let (w1, u1) = p[1].row(m, j[1]);
        Ok(Jump {
            r: center,
            ground,
            moment: r[0].cross(j[0]) + r[1].cross(j[1]),
            effective_mass_kg: inverse_mass.recip(),
            dw: w0 + w1,
            du: u0 + u1,
            sticking: solution.iter().all(|&(j, stuck)| j.z == 0. || stuck),
            edge: Some(Edge { pair, solution }),
        })
    }
}

pub(super) struct Edge {
    pair: Pair,
    solution: [(Vector, bool); 2],
}
impl Edge {
    pub(super) fn report(
        &self,
        foot: State,
        floor: f64,
        time_s: f64,
    ) -> Result<[EdgeContact; 2], PhysicsError> {
        let p = &self.pair;
        let ends = std::array::from_fn(|i| {
            let r = p.r[i];
            let (j, sticking) = self.solution[i];
            let out = foot.v + foot.w.cross(r);
            EdgeContact {
                impact: BoxPlaneImpact {
                    time_s,
                    point_m: (foot.x + r).with_z(floor).into(),
                    effective_mass_kg: p.diag[i].z_axis.z.recip(),
                    normal_impulse_ns: j.z,
                    angular_impulse_nms: r.cross(j).into(),
                    incoming_speed_m_s: p.before[i].z,
                    outgoing_speed_m_s: out.z,
                },
                tangential_impulse_ns: j.with_z(0.).into(),
                incoming_tangent_m_s: p.before[i].with_z(0.).into(),
                outgoing_tangent_m_s: out.with_z(0.).into(),
                sticking,
            }
        });
        p.validate(ends, self.solution.map(|s| s.0))?;
        Ok(ends)
    }
}
