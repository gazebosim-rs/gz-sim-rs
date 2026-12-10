// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One edge, two simultaneous unilateral contacts. Every response includes
//! motion of both links and the ankle. Neither endpoint owns the first hit.
use super::*;
#[path = "grip.rs"]
mod grip;
pub(super) use grip::static_pair;
#[path = "sole.rs"]
mod sole;

/// One vertex of a striking edge or face, including unloaded points.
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

pub(super) enum Footprint {
    Corner(Vector),
    Edge([Vector; 2]),
    Face([Vector; 4]),
}

impl BoxModel {
    pub(super) fn footprint_bits(&self, foot: State, hit: usize) -> u8 {
        let mut bits = 1u8 << hit;
        for (i, &corner) in self.corners.iter().enumerate() {
            if self.gap(foot, corner) <= self.tolerance {
                bits |= 1 << i;
            }
        }
        bits
    }

    pub(super) fn footprint(&self, foot: State, hit: usize) -> Result<Footprint, PhysicsError> {
        let bits = self.footprint_bits(foot, hit);
        // A valid box feature must be a vertex, two adjacent corners or
        // the four corners with one common sign bit. Reject near-degeneracy.
        let mut remaining = bits;
        let mut next = || {
            let i = remaining.trailing_zeros() as usize;
            remaining &= remaining - 1;
            foot.q * self.corners[i]
        };
        match bits.count_ones() {
            1 => Ok(Footprint::Corner(next())),
            2 if (bits.trailing_zeros() ^ (7 - bits.leading_zeros())).is_power_of_two() => {
                Ok(Footprint::Edge(std::array::from_fn(|_| next())))
            }
            4 if matches!(bits, 0x0f | 0xf0 | 0x33 | 0xcc | 0x55 | 0xaa) => {
                Ok(Footprint::Face(std::array::from_fn(|_| next())))
            }
            _ => Err(unresolved()),
        }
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
            edge: Some(Patch {
                r,
                before: pair.before,
                inverse_mass: pair.diag.map(|x| x.z_axis.z),
                e: pair.e,
                mu,
                solution,
            }),
            sole: None,
        })
    }
}

pub(super) struct Patch<const N: usize> {
    r: [Vector; N],
    before: [Vector; N],
    inverse_mass: [f64; N],
    e: f64,
    mu: f64,
    solution: [(Vector, bool); N],
}
impl<const N: usize> Patch<N> {
    // Verify the reconstructed motion, not just the residual of the block
    // iteration. Work is summed because the endpoints can exchange energy.
    fn validate(
        &self,
        contacts: [EdgeContact; N],
        impulses: [Vector; N],
    ) -> Result<(), PhysicsError> {
        let speed = self.before.iter().map(|v| v.length()).fold(0., f64::max);
        let tol = 1e-11 * speed;
        let mut work = 0.;
        for i in 0..N {
            let end = contacts[i];
            let j = impulses[i];
            let slip = Vector::from(end.outgoing_tangent_m_s);
            let vz = end.impact.outgoing_speed_m_s;
            let residual = vz + self.e * self.before[i].z;
            let t = j.with_z(0.);
            let limit = self.mu * j.z;
            let speed = slip.x.hypot(slip.y);
            let cone = if end.sticking {
                speed
            } else if limit > 0. {
                let residual = slip + t / limit * speed;
                residual.x.hypot(residual.y)
            } else {
                0.
            };
            if j.z < 0.
                || residual < -tol
                || (j.z > 0. && residual.abs() > tol)
                || t.x.hypot(t.y) > (1. + 1e-12) * limit
                || !cone.is_finite()
                || cone > tol
            {
                return Err(unresolved());
            }
            work += j.dot(self.before[i] + slip.with_z(vz));
        }
        let bound = tol * impulses.iter().map(|v| v.length()).sum::<f64>();
        if !work.is_finite() || !bound.is_finite() || work > bound {
            return Err(unresolved());
        }
        Ok(())
    }
    pub(super) fn report(
        &self,
        foot: State,
        floor: f64,
        time_s: f64,
    ) -> Result<[EdgeContact; N], PhysicsError> {
        let p = self;
        let ends = std::array::from_fn(|i| {
            let r = p.r[i];
            let (j, sticking) = self.solution[i];
            let out = foot.v + foot.w.cross(r);
            EdgeContact {
                impact: BoxPlaneImpact {
                    time_s,
                    point_m: (foot.x + r).with_z(floor).into(),
                    effective_mass_kg: p.inverse_mass[i].recip(),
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
