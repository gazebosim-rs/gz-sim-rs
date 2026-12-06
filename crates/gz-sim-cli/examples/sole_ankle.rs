// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A flat rigid foot has four touching corners but only three independent
//! normal constraints. Compare the unique resultant and motion separately
//! from the minimum-norm convention used to distribute the contact load.
#[path = "moving_ankle/shared.rs"]
mod shared;
use shared::*;
#[path = "sole_ankle/constraints.rs"]
mod constraints;
use constraints::{Prediction, SOLE};
use gz_physics_multifidelity::EdgeContact;
use std::io::Write;
#[cfg(test)]
#[path = "sole_ankle/tests.rs"]
mod tests;

fn grid(step_us: u64) -> [Case; 10] {
    let drop = |name, x, y| Case {
        name,
        step_us,
        pitch: 0.,
        roll: 0.,
        shank_mass: 6.,
        foot_pivot: DVec3::new(x, y, 0.045),
        ..SHANK
    };
    let centered = drop("balanced", 0., 0.);
    let offset = drop("offset", -0.06, 0.02);
    // A massless ankle bracket extends past the heel. The two front
    // corners then separate faster than their restitution target.
    let overhang = drop("unloaded", -0.175, 0.012);
    [
        centered,
        offset,
        overhang,
        drop("clipped", -0.10, 0.05),
        drop("vertex", -0.175, 0.09),
        Case {
            name: "turned",
            yaw: std::f64::consts::PI,
            axis: -DVec3::Y,
            ..offset
        },
        Case {
            name: "early",
            hit_ns: centered.hit_ns - 1,
            ..offset
        },
        Case {
            name: "late",
            hit_ns: centered.hit_ns + 1,
            ..overhang
        },
        Case {
            name: "oblique",
            hit_ns: centered.hit_ns + 125_000,
            axis: DVec3::new(0.12, 1., 0.21).normalize(),
            ..overhang
        },
        Case {
            name: "swinging",
            hit_ns: 0,
            rate: 1.25,
            ..offset
        },
    ]
}

impl Prediction {
    fn verify_point(&self, k: usize, h: EdgeContact, start: u64) -> Result<Impact> {
        let p = h.impact;
        if h.sticking || h.tangential_impulse_ns != [0.; 3] || p.normal_impulse_ns < 0. {
            return Err("unexpected friction or tensile force at sole".into());
        }
        check(
            "incoming corner tangent (m/s)",
            DVec3::from(h.incoming_tangent_m_s).distance(self.before[k].with_z(0.)),
            1e-9,
        )?;
        check(
            "outgoing corner tangent (m/s)",
            DVec3::from(h.outgoing_tangent_m_s).distance(self.after[k].with_z(0.)),
            1e-9,
        )?;
        let slack = p.outgoing_speed_m_s + E * p.incoming_speed_m_s;
        if slack < -1e-10 || (p.normal_impulse_ns * slack).abs() > 1e-9 {
            return Err("corner violates unilateral restitution".into());
        }
        self.points[k].verify(p, start)
    }
    fn event(&self, ns: u64, h: MovingAnkleStep) -> Result<Option<[Impact; 4]>> {
        let c = self.reference.c;
        if h.edge.is_some() || h.sticking || h.tangential_impulse_ns != [0.; 3] {
            return Err("unexpected edge or friction report".into());
        }
        let sole = match (c.lands(ns), h.sole) {
            (true, Some(s)) => s,
            (false, None) => return Ok(None),
            _ => return Err("missing or extra sole report".into()),
        };
        let hit = h.strike.impact.ok_or("missing resultant")?;
        let mut observed = self.points;
        let mut total = 0.;
        let mut weighted = DVec3::ZERO;
        let mut moment = DVec3::ZERO;
        for (k, h) in sole.into_iter().enumerate() {
            let p = self.verify_point(k, h, ns - c.step_ns())?;
            total += p.normal_impulse_ns;
            weighted += DVec3::from(p.point_m) * p.normal_impulse_ns;
            moment += DVec3::from(p.angular_impulse_nms);
            observed[k] = p;
        }
        check("resultant (N s)", total - hit.normal_impulse_ns, 1e-9)?;
        check(
            "center of pressure (m)",
            (weighted / total).distance(hit.point_m.into()),
            1e-10,
        )?;
        check(
            "total angular impulse (N m s)",
            moment.distance(hit.angular_impulse_nms.into()),
            1e-9,
        )?;
        Ok(Some(observed))
    }
}

#[derive(Serialize)]
struct Trial {
    #[serde(flatten)]
    fixture: Fixture,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    sole_local_m: [[f64; 3]; 4],
    incoming: Sample,
    incoming_shank: Sample,
    exact_impact: Impact,
    expected_sole: [Impact; 4],
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    expected_outgoing_rate_rad_s: f64,
    #[serde(flatten)]
    landing: Landing,
    sole: [Impact; 4],
    // Adding t × [1,−1,−1,1] for any t in this interval has the same
    // impulse and moment. A zero-width interval forces a unique split.
    equivalent_diagonal_shift_ns: [f64; 2],
    errors: Errors,
    samples: Vec<Frame>,
}
fn trial(c: Case) -> Result<Trial> {
    let p = Prediction::new(c)?;
    let r = &p.reference;
    let mut event = None;
    let Run {
        landing,
        errors,
        samples,
    } = record(r, Scene::ankle(r, 0., 0.)?, |ns, h| {
        if let Some(points) = p.event(ns, h)? {
            event = Some(points);
        }
        Ok(())
    })?;
    let sole = event.ok_or("missing sole measurements")?;
    let [a, b, x, y] = sole.map(|h| h.normal_impulse_ns);
    Ok(Trial {
        fixture: Fixture::new(r),
        axis: c.axis.into(),
        anchor_m: (r.shank.at_hit.x + SHANK_PIVOT).into(),
        sole_local_m: SOLE.map(Into::into),
        incoming: Sample::new(r.foot.at_hit, r.foot, 0.),
        incoming_shank: Sample::new(r.shank.at_hit, r.shank, 0.),
        exact_impact: r.hit,
        expected_sole: p.points,
        expected_hinge_impulse_ns: r.hinge.into(),
        expected_hinge_angular_impulse_nms: r.couple.into(),
        expected_outgoing_rate_rad_s: r.outgoing_rate,
        landing,
        sole,
        equivalent_diagonal_shift_ns: [-a.min(y), b.min(x)],
        errors,
        samples,
    })
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    corner_load_rule: &'static str,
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
            corner_load_rule: "minimum_l2_nonnegative",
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
