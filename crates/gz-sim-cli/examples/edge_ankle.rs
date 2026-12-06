// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A pitched foot lands on its toe edge. Resolve both endpoints together
//! and compare the measured impulses with a seven-row maximal-coordinate solve.
#[path = "moving_ankle/shared.rs"]
mod shared;
use shared::*;
#[path = "edge_ankle/constraints.rs"]
mod constraints;
use constraints::{ENDS, Prediction};
use gz_physics_multifidelity::EdgeContact;
use std::io::Write;
#[cfg(test)]
#[path = "edge_ankle/tests.rs"]
mod tests;

fn grid(step_us: u64) -> [Case; 9] {
    let axis = |x| DVec3::new(x, 1., 0.).normalize();
    let c = Case {
        name: "balanced",
        step_us,
        roll: 0.,
        ..SHANK
    };
    let offset = Case {
        name: "offset",
        axis: axis(0.05),
        ..c
    };
    let unloaded = Case {
        name: "unloaded",
        axis: axis(0.3),
        ..c
    };
    [
        c,
        offset,
        unloaded,
        Case {
            name: "mirrored",
            axis: axis(-0.3),
            ..c
        },
        Case {
            name: "turned",
            axis: -offset.axis,
            yaw: std::f64::consts::PI,
            ..c
        },
        Case {
            name: "early",
            hit_ns: c.hit_ns - 1,
            ..offset
        },
        Case {
            name: "late",
            hit_ns: c.hit_ns + 1,
            ..unloaded
        },
        Case {
            name: "oblique",
            hit_ns: c.hit_ns + 125_000,
            axis: DVec3::new(0.09, 1., 0.14).normalize(),
            ..c
        },
        Case {
            name: "swinging",
            hit_ns: 0,
            rate: 3.,
            ..unloaded
        },
    ]
}

impl Prediction {
    fn verify_end(&self, i: usize, h: EdgeContact, start: u64) -> Result<Impact> {
        let x = h.impact;
        if h.sticking || h.tangential_impulse_ns != [0.; 3] || x.normal_impulse_ns < 0. {
            return Err("unexpected friction or tension at an endpoint".into());
        }
        check(
            "incoming endpoint tangent (m/s)",
            DVec3::from(h.incoming_tangent_m_s).distance(self.before[i].with_z(0.)),
            1e-9,
        )?;
        check(
            "outgoing endpoint tangent (m/s)",
            DVec3::from(h.outgoing_tangent_m_s).distance(self.after[i].with_z(0.)),
            1e-9,
        )?;
        let slack = x.outgoing_speed_m_s + E * x.incoming_speed_m_s;
        if slack < -1e-10 || (x.normal_impulse_ns * slack).abs() > 1e-9 {
            return Err("endpoint violates unilateral restitution".into());
        }
        self.ends[i].verify(x, start)
    }
    fn event(&self, ns: u64, h: MovingAnkleStep) -> Result<Option<[Impact; 2]>> {
        let c = self.reference.c;
        let ends = match (c.lands(ns), h.edge) {
            (true, Some(ends)) => ends,
            (false, None) => return Ok(None),
            _ => return Err("missing or extra edge report".into()),
        };
        let start = ns - c.step_ns();
        let a = self.verify_end(0, ends[0], start)?;
        let b = self.verify_end(1, ends[1], start)?;
        let hit = h.strike.impact.ok_or("missing center of pressure")?;
        let total = a.normal_impulse_ns + b.normal_impulse_ns;
        check(
            "integrated edge impulse (N s)",
            total - hit.normal_impulse_ns,
            1e-9,
        )?;
        let center = (a.normal_impulse_ns * DVec3::from(a.point_m)
            + b.normal_impulse_ns * DVec3::from(b.point_m))
            / total;
        check(
            "center of pressure (m)",
            center.distance(hit.point_m.into()),
            1e-10,
        )?;
        Ok(Some([a, b]))
    }
}

#[derive(Serialize)]
struct Trial {
    #[serde(flatten)]
    fixture: Fixture,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    edge_local_m: [[f64; 3]; 2],
    incoming: Sample,
    incoming_shank: Sample,
    exact_impact: Impact,
    expected_edge: [Impact; 2],
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    expected_outgoing_rate_rad_s: f64,
    #[serde(flatten)]
    landing: Landing,
    edge: [Impact; 2],
    errors: Errors,
    samples: Vec<Frame>,
}

fn trial(c: Case) -> Result<Trial> {
    let prediction = Prediction::new(c)?;
    let r = &prediction.reference;
    let mut edge = None;
    let pair = Scene::ankle(r, 0., 0.)?;
    let Run {
        landing,
        errors,
        samples,
    } = record(r, pair, |ns, h| {
        if let Some(observed) = prediction.event(ns, h)? {
            edge = Some(observed);
        }
        Ok(())
    })?;
    Ok(Trial {
        fixture: Fixture::new(r),
        axis: c.axis.into(),
        anchor_m: (r.shank.at_hit.x + SHANK_PIVOT).into(),
        edge_local_m: ENDS.map(Into::into),
        incoming: Sample::new(r.foot.at_hit, r.foot, 0.),
        incoming_shank: Sample::new(r.shank.at_hit, r.shank, 0.),
        exact_impact: r.hit,
        expected_edge: prediction.ends,
        expected_hinge_impulse_ns: r.hinge.into(),
        expected_hinge_angular_impulse_nms: r.couple.into(),
        expected_outgoing_rate_rad_s: r.outgoing_rate,
        landing,
        edge: edge.ok_or("missing edge measurements")?,
        errors,
        samples,
    })
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
fn write_report(out: &mut dyn Write, cases: impl Iterator<Item = Case>) -> Result<()> {
    let trials = cases
        .map(|c| trial(c).map_err(|e| format!("{c:?}: {e}")))
        .collect::<std::result::Result<Vec<_>, _>>()?;
    serde_json::to_writer(
        &mut *out,
        &Report {
            plane_z_m: 0.,
            trials,
        },
    )?;
    writeln!(out)?;
    out.flush()?;
    Ok(())
}
fn main() -> Result<()> {
    write_report(
        &mut std::io::stdout().lock(),
        [2000, 1000, 500, 250].into_iter().flat_map(grid),
    )
}
