// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent maximal-coordinate reference. The pin supplies five
//! constraints. At most three independent normal rows determine the wrench.
use super::*;
use shared::reference::{Wrench, solve};

pub(super) const SOLE: [DVec3; 4] = [
    DVec3::new(-0.12, -0.06, -0.03),
    CORNER,
    DVec3::new(-0.12, 0.06, -0.03),
    DVec3::new(0.12, 0.06, -0.03),
];

type Row = [Wrench; 2];
struct System {
    foot: Link,
    leg: Link,
    pin: [Row; 5],
    arms: [DVec3; 4],
}
impl System {
    fn new(r: &Reference) -> Self {
        let foot = r.foot;
        let leg = r.shank;
        let f = foot.at_hit.q * foot.pivot;
        let s = leg.at_hit.q * leg.pivot;
        let point = |u| [Wrench::at(f, u), Wrench::at(s, -u)];
        let twist = |u: DVec3| [Wrench(DVec3::ZERO, u), Wrench(DVec3::ZERO, -u)];
        let (b, d) = r.c.axis.any_orthonormal_pair();
        Self {
            foot,
            leg,
            pin: [
                point(DVec3::X),
                point(DVec3::Y),
                point(DVec3::Z),
                twist(b),
                twist(d),
            ],
            arms: SOLE.map(|p| foot.at_hit.q * p),
        }
    }
    fn normal(arm: DVec3) -> Row {
        [Wrench::at(arm, DVec3::Z), Wrench::default()]
    }
    fn product(&self, [f, s]: Row, [x, y]: Row) -> f64 {
        f.dot(self.foot.response(x)) + s.dot(self.leg.response(y))
    }
    // Required impulse for a unit change of normal speed at *one* point,
    // with the pin active and no other normal constraint.
    fn mass(&self, arm: DVec3) -> Result<f64> {
        let mut rows = [Self::normal(arm); 6];
        rows[..5].copy_from_slice(&self.pin);
        let mut a = [[0.; 7]; 6];
        for (i, u) in rows.into_iter().enumerate() {
            for (j, v) in rows.into_iter().enumerate() {
                a[i][j] = self.product(u, v);
            }
        }
        a[5][6] = 1.;
        Ok(solve(a)?[5])
    }

    // Any resultant within a rectangle is supported by some triangle,
    // edge or vertex. Solve those subsets directly, checking *all* four
    // restitution inequalities before accepting a candidate.
    fn jump(&self, before: [DVec3; 4]) -> Result<([f64; 4], DVec3, DVec3)> {
        let normals = self.arms.map(Self::normal);
        for mask in 1..15 {
            let mut rows = [[Wrench::default(); 2]; 8];
            rows[..5].copy_from_slice(&self.pin);
            let mut a = [[0.; 9]; 8];
            let selected = || (0..4).filter(|k| mask & (1 << k) != 0);
            let mut rank = 5;
            for k in selected() {
                rows[rank] = normals[k];
                a[rank][8] = -(1. + E) * before[k].z;
                rank += 1;
            }
            for i in 0..8 {
                if i >= rank {
                    a[i][i] = 1.;
                    continue;
                }
                for j in 0..rank {
                    a[i][j] = self.product(rows[i], rows[j]);
                }
            }
            let j = solve(a)?;
            if j[5..].iter().any(|&v| v < -1e-11) {
                continue;
            }
            let feasible = (0..4).all(|k| {
                let delta: f64 = rows
                    .iter()
                    .zip(j)
                    .map(|(&row, p)| self.product(normals[k], row) * p)
                    .sum();
                delta + (1. + E) * before[k].z >= -1e-10
            });
            if feasible {
                let mut loads = [0.; 4];
                for (k, p) in selected().zip(&j[5..]) {
                    loads[k] = p.max(0.);
                }
                let hinge = DVec3::new(j[0], j[1], j[2]);
                let couple = j[3] * self.pin[3][0].1 + j[4] * self.pin[4][0].1;
                return Ok((minimum_norm(loads), hinge, couple));
            }
        }
        Err("no admissible sole support".into())
    }
}

// Adding t to one diagonal and subtracting it from the other preserves
// both resultant and moment. Minimize the squared norm along this line,
// clipping to the interval where all four impulses are nonnegative.
pub(super) fn minimum_norm([a, b, c, d]: [f64; 4]) -> [f64; 4] {
    let t = ((b + c - a - d) * 0.25).clamp(-a.min(d), b.min(c));
    [a + t, b - t, c - t, d + t]
}

pub(super) struct Prediction {
    pub reference: Reference,
    pub points: [Impact; 4],
    pub before: [DVec3; 4],
    pub after: [DVec3; 4],
}
impl Prediction {
    pub fn new(c: Case) -> Result<Self> {
        if c.pitch != 0. || c.roll != 0. {
            return Err("sole must start parallel to the ground".into());
        }
        let mut r = Reference::new(c)?;
        let system = System::new(&r);
        let foot = r.foot.at_hit;
        let incoming = |p| foot.v + foot.w.cross(p);
        let before = system.arms.map(incoming);
        if before.iter().any(|v| v.z >= 0.) {
            return Err("all corners must approach the plane".into());
        }
        let (loads, hinge, couple) = system.jump(before)?;
        let total = loads.iter().sum::<f64>();
        let center = system
            .arms
            .into_iter()
            .zip(loads)
            .map(|(p, j)| p * j)
            .sum::<DVec3>()
            / total;
        let ground = total * DVec3::Z;
        let torque = (foot.q * r.foot.pivot).cross(hinge) + couple + center.cross(ground);
        let df = r.foot.response(Wrench(hinge + ground, torque));
        let ds = r
            .shank
            .response(Wrench(-hinge, -r.shank.pivot.cross(hinge) - couple));
        let outgoing = |p| incoming(p) + df.0 + df.1.cross(p);
        let make = |p: DVec3, j: f64| -> Result<Impact> {
            Ok(Impact {
                time_s: c.hit_ns as f64 * 1e-9,
                point_m: (foot.x + p).into(),
                normal_impulse_ns: j,
                effective_mass_kg: system.mass(p)?,
                angular_impulse_nms: (j * p.cross(DVec3::Z)).into(),
                incoming_speed_m_s: incoming(p).z,
                outgoing_speed_m_s: outgoing(p).z,
            })
        };
        let mut points = [r.hit; 4];
        for k in 0..4 {
            points[k] = make(system.arms[k], loads[k])?;
        }
        check(
            "toe effective mass (kg)",
            points[1].effective_mass_kg - r.hit.effective_mass_kg,
            1e-10,
        )?;
        if points[1].effective_mass_kg < r.free.effective_mass_kg {
            return Err("pin increased compliance".into());
        }
        r.hit = make(center, total)?;
        r.hinge = hinge;
        r.couple = couple;
        r.outgoing_rate = c.rate + c.axis.dot(df.1 - ds.1);
        r.slip = outgoing(center).with_z(0.);
        Ok(Self {
            reference: r,
            points,
            before,
            after: system.arms.map(outgoing),
        })
    }
}
