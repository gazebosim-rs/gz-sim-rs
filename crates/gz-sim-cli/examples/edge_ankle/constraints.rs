// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Maximal coordinates. Five hinge constraints and two normal rows
//! couple the shank and foot. Enumerate the load-bearing subsets.
use super::*;
use shared::reference::{Wrench, solve};

pub(super) const ENDS: [DVec3; 2] = [CORNER, DVec3::new(0.12, 0.06, -0.03)];
type Matrix = [[f64; 8]; 7];

// A disabled row imposes zero impulse. The velocity change at that
// endpoint still follows from all the other impulses.
fn active(mut a: Matrix, mask: [bool; 2]) -> Result<[f64; 7]> {
    for (k, enabled) in mask.into_iter().enumerate() {
        if !enabled {
            a[k + 5] = [0.; 8];
            a[k + 5][k + 5] = 1.;
        }
    }
    solve(a)
}

fn loads(a: Matrix) -> Result<[f64; 7]> {
    for mask in [[true, true], [true, false], [false, true]] {
        let j = active(a, mask)?;
        let feasible = (5..7).all(|k| {
            let delta: f64 = a[k].iter().zip(j).map(|(w, x)| w * x).sum();
            j[k] >= 0. && delta >= a[k][7] - 1e-11
        });
        if feasible {
            return Ok(j);
        }
    }
    Err("no feasible load-bearing subset".into())
}

// For a unit ground impulse at a prescribed point, let the pin respond
// before measuring the change in normal speed there. This quantity is
// independent of the impulse subsequently carried at the other endpoint.
fn mass(mut a: Matrix, weight: [f64; 2]) -> Result<f64> {
    let response = a;
    for (k, p) in weight.into_iter().enumerate() {
        a[5 + k] = [0.; 8];
        a[5 + k][5 + k] = 1.;
        a[5 + k][7] = p;
    }
    let j = solve(a)?;
    let compliance: f64 = weight
        .into_iter()
        .enumerate()
        .map(|(k, p)| {
            p * response[5 + k]
                .iter()
                .zip(j)
                .map(|(w, x)| w * x)
                .sum::<f64>()
        })
        .sum();
    Ok(compliance.recip())
}

pub(super) struct Prediction {
    pub reference: Reference,
    pub ends: [Impact; 2],
    pub before: [DVec3; 2],
    pub after: [DVec3; 2],
}
impl Prediction {
    pub fn new(c: Case) -> Result<Self> {
        if c.roll != 0. {
            return Err("toe must approach as a flat edge".into());
        }
        // Reuse the single-corner fixture and its independent compliance
        // check at local -Y. Solve the joint and BOTH endpoints together.
        let mut r = Reference::new(c)?;
        let (foot, shank) = (r.foot, r.shank);
        let f = foot.at_hit;
        let (rf, rs) = (f.q * foot.pivot, shank.at_hit.q * shank.pivot);
        let arms = ENDS.map(|v| f.q * v);
        let point = |n| [Wrench::at(rf, n), Wrench::at(rs, -n)];
        let twist = |n: DVec3| [Wrench(DVec3::ZERO, n), Wrench(DVec3::ZERO, -n)];
        let toe = |arm| [Wrench::at(arm, DVec3::Z), Wrench::default()];
        let (b, d) = c.axis.any_orthonormal_pair();
        let rows = [
            point(DVec3::X),
            point(DVec3::Y),
            point(DVec3::Z),
            twist(b),
            twist(d),
            toe(arms[0]),
            toe(arms[1]),
        ];
        let mut a = [[0.; 8]; 7];
        for (i, [u, v]) in rows.into_iter().enumerate() {
            for (k, [x, y]) in rows.into_iter().enumerate() {
                a[i][k] = u.dot(foot.response(x)) + v.dot(shank.response(y));
            }
        }
        let incoming = |p| f.v + f.w.cross(p);
        for (k, p) in arms.into_iter().enumerate() {
            if incoming(p).z >= 0. {
                return Err("both endpoints must approach the plane".into());
            }
            a[5 + k][7] = -(1. + E) * incoming(p).z;
        }
        let [hx, hy, hz, hb, hd, j0, j1] = loads(a)?;
        let total = j0 + j1;
        let weights = [j0 / total, j1 / total];
        let center = arms[0] * weights[0] + arms[1] * weights[1];
        r.hinge = DVec3::new(hx, hy, hz);
        r.couple = hb * b + hd * d;
        let torque = rf.cross(r.hinge) + r.couple + total * center.cross(DVec3::Z);
        let change = foot.response(Wrench(r.hinge + total * DVec3::Z, torque));
        let leg = shank.response(Wrench(-r.hinge, -rs.cross(r.hinge) - r.couple));
        let outgoing = |p| incoming(p) + change.0 + change.1.cross(p);
        r.outgoing_rate = c.rate + c.axis.dot(change.1 - leg.1);
        let impact = |arm: DVec3, j: f64, w| -> Result<Impact> {
            Ok(Impact {
                time_s: c.hit_ns as f64 * 1e-9,
                point_m: (f.x + arm).into(),
                effective_mass_kg: mass(a, w)?,
                normal_impulse_ns: j,
                angular_impulse_nms: (j * arm.cross(DVec3::Z)).into(),
                incoming_speed_m_s: incoming(arm).z,
                outgoing_speed_m_s: outgoing(arm).z,
            })
        };
        let ends = [
            impact(arms[0], j0, [1., 0.])?,
            impact(arms[1], j1, [0., 1.])?,
        ];
        check(
            "single endpoint compliance",
            ends[0].effective_mass_kg - r.hit.effective_mass_kg,
            1e-10,
        )?;
        if ends[0].effective_mass_kg < r.free.effective_mass_kg {
            return Err("pin increased compliance".into());
        }
        r.hit = impact(center, total, weights)?;
        r.slip = outgoing(center).with_z(0.);
        Ok(Self {
            reference: r,
            ends,
            before: arms.map(incoming),
            after: arms.map(outgoing),
        })
    }
}
