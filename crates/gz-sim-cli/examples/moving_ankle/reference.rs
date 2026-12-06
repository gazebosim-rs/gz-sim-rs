// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Maximal-coordinate jump. Neither reduced coordinates nor a trajectory
//! produced by the simulator enter this independent impulse calculation.
use super::*;

#[derive(Clone, Copy)]
pub(crate) struct Link {
    pub mass: f64,
    pub half: DVec3,
    pub pivot: DVec3,
    pub at_hit: State,
}

impl Link {
    fn moments(self) -> DVec3 {
        let [x, y, z] = (self.half * self.half).to_array();
        self.mass / 3. * DVec3::new(y + z, x + z, x + y)
    }
    pub fn spin_momentum(self, s: State) -> DVec3 {
        s.q * (self.moments() * (s.q.inverse() * s.w))
    }
    pub fn drift(self, t: f64) -> State {
        let s = self.at_hit;
        State {
            x: s.x + t * s.v + 0.5 * t * t * G,
            v: s.v + t * G,
            ..s
        }
    }
    pub(crate) fn response(self, row: Wrench) -> Wrench {
        let q = self.at_hit.q;
        Wrench(
            row.0 / self.mass,
            q * ((q.inverse() * row.1) / self.moments()),
        )
    }
}

// One row of the constraint Jacobian per body. Also represents a unit
// wrench or the velocity change caused by that wrench.
#[derive(Clone, Copy, Default)]
pub(crate) struct Wrench(pub DVec3, pub DVec3);
impl Wrench {
    pub(crate) fn at(r: DVec3, n: DVec3) -> Self {
        Self(n, r.cross(n))
    }
    pub(crate) fn dot(self, rhs: Self) -> f64 {
        self.0.dot(rhs.0) + self.1.dot(rhs.1)
    }
}
type Row = [Wrench; 2];

// Solve the augmented system by partial pivoting.
pub(crate) fn solve<const N: usize, const WIDTH: usize>(
    mut a: [[f64; WIDTH]; N],
) -> Result<[f64; N]> {
    assert_eq!(WIDTH, N + 1);
    for k in 0..N {
        let mut best = k;
        for i in k + 1..N {
            if a[i][k].abs() > a[best][k].abs() {
                best = i;
            }
        }
        a.swap(k, best);
        let d = a[k][k];
        if !d.is_finite() || d.abs() < 1e-12 {
            return Err("singular ankle impulse matrix".into());
        }
        for x in &mut a[k] {
            *x /= d;
        }
        let pivot = a[k];
        for (i, row) in a.iter_mut().enumerate() {
            if i != k {
                let factor = row[k];
                for (x, v) in row.iter_mut().zip(pivot) {
                    *x -= factor * v;
                }
            }
        }
    }
    Ok(a.map(|row| row[N]))
}

pub(crate) struct Reference {
    pub c: Case,
    pub foot: Link,
    pub shank: Link,
    pub hit: Impact,
    pub free: Impact,
    pub hinge: DVec3,
    pub couple: DVec3,
    pub outgoing_rate: f64,
    pub tangent: DVec3,
    pub slip: DVec3,
}

impl Reference {
    pub fn new(c: Case) -> Result<Self> {
        Self::with_tangent(c, DVec3::ZERO)
    }

    // Prescribe a tangential impulse at the toe. The six unknowns still
    // enforce the pin and normal restitution, including cross-coupling.
    pub fn with_tangent(c: Case, tangent: DVec3) -> Result<Self> {
        if c.rate != 0. && c.hit_ns != 0 {
            return Err("spinning cases require an initial strike".into());
        }
        let q = DQuat::from_rotation_z(c.yaw)
            * (DQuat::from_rotation_y(c.pitch) * DQuat::from_rotation_x(c.roll));
        let r = q * CORNER;
        let x = -r.z * DVec3::Z;
        let rf = q * c.foot_pivot;
        let rs = SHANK_PIVOT;
        let w = c.axis * c.rate;
        let v = c.contact_velocity - w.cross(r);
        let foot = Link {
            mass: 2.,
            half: DVec3::new(0.12, 0.06, 0.03),
            pivot: c.foot_pivot,
            at_hit: State { x, q, v, w },
        };
        let shank = Link {
            mass: c.shank_mass,
            half: DVec3::new(0.03, 0.028, 0.155),
            pivot: SHANK_PIVOT,
            at_hit: State {
                x: x + rf - rs,
                q: DQuat::IDENTITY,
                v: v + w.cross(rf),
                w: DVec3::ZERO,
            },
        };
        // Three equal point velocities, two equal off-axis angular
        // velocities, and one normal restitution law at the toe.
        let point = |n| [Wrench::at(rf, n), Wrench::at(rs, -n)];
        let twist = |n: DVec3| [Wrench(DVec3::ZERO, n), Wrench(DVec3::ZERO, -n)];
        let (b, d) = c.axis.any_orthonormal_pair();
        let toe = Wrench::at(r, DVec3::Z);
        let rows: [Row; 6] = [
            point(DVec3::X),
            point(DVec3::Y),
            point(DVec3::Z),
            twist(b),
            twist(d),
            [toe, Wrench::default()],
        ];
        let rhs = -(1. + E) * c.contact_velocity.z;
        let mut matrix = [[0.; 7]; 6];
        for (i, [f, s]) in rows.into_iter().enumerate() {
            for (j, [a, b]) in rows.into_iter().enumerate() {
                matrix[i][j] = f.dot(foot.response(a)) + s.dot(shank.response(b));
            }
        }
        matrix[5][6] = rhs;
        let free_mass = matrix[5][5].recip();
        let normal_mass = solve(matrix)?[5] / rhs;
        let external = foot.response(Wrench::at(r, tangent));
        for (i, [f, _]) in rows.into_iter().enumerate() {
            matrix[i][6] -= f.dot(external);
        }
        let [hx, hy, hz, hb, hd, j] = solve(matrix)?;
        let hinge = DVec3::new(hx, hy, hz);
        let couple = hb * b + hd * d;
        let dwf = foot
            .response(Wrench(
                DVec3::ZERO,
                rf.cross(hinge) + couple + j * toe.1 + r.cross(tangent),
            ))
            .1;
        let dws = shank
            .response(Wrench(DVec3::ZERO, -rs.cross(hinge) - couple))
            .1;
        let make_hit = |mass: f64| Impact {
            time_s: c.hit_ns as f64 * 1e-9,
            point_m: (x + r).to_array(),
            normal_impulse_ns: mass * rhs,
            effective_mass_kg: mass,
            angular_impulse_nms: (mass * rhs * toe.1).to_array(),
            incoming_speed_m_s: c.contact_velocity.z,
            outgoing_speed_m_s: -E * c.contact_velocity.z,
        };
        let mut hit = make_hit(normal_mass);
        if tangent != DVec3::ZERO {
            hit.normal_impulse_ns = j;
            hit.angular_impulse_nms = (j * toe.1 + r.cross(tangent)).into();
        }
        let outgoing =
            c.contact_velocity + (hinge + tangent + j * DVec3::Z) / foot.mass + dwf.cross(r);
        Ok(Self {
            c,
            foot,
            shank,
            hit,
            tangent,
            slip: outgoing.truncate().extend(0.),
            free: make_hit(free_mass),
            hinge,
            couple,
            outgoing_rate: c.rate + c.axis.dot(dwf - dws),
        })
    }
}
