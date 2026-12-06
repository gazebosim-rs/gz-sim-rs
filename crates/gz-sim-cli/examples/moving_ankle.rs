// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A floating shank and foot strike the floor. Compare the coupled jump
//! with six independent constraint equations and release at the same pose.
//! Each frame includes the full mean force on the foot over the tick.
//! The impact equivalents describe the instantaneous jump alone.
//! The instantaneous rigid impact model makes no peak-force prediction.
#[path = "moving_ankle/shared.rs"]
mod shared;
use shared::*;
use std::io::Write;
#[cfg(test)]
#[path = "moving_ankle/tests.rs"]
mod tests;
fn grid(step_us: u64) -> [Case; 8] {
    let c = Case { step_us, ..SHANK };
    [
        c,
        Case {
            name: "heavy",
            shank_mass: 9.,
            ..c
        },
        Case {
            name: "oblique",
            axis: DVec3::new(0.18, 0.93, 0.31).normalize(),
            contact_velocity: DVec3::new(-0.25, 0.4, -1.5),
            ..c
        },
        Case {
            name: "reversed",
            axis: -DVec3::Y,
            ..c
        },
        Case {
            name: "early",
            hit_ns: c.hit_ns - 1,
            ..c
        },
        Case {
            name: "late",
            hit_ns: c.hit_ns + 1,
            ..c
        },
        Case {
            name: "within_tick",
            hit_ns: c.hit_ns + 125_000,
            ..c
        },
        Case {
            name: "swinging",
            hit_ns: 0,
            rate: 2.5,
            ..c
        },
    ]
}
#[derive(Serialize)]
struct Trial {
    #[serde(flatten)]
    fixture: Fixture,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    incoming: Sample,
    incoming_shank: Sample,
    exact_impact: Impact,
    expected_free_impact: Impact,
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    expected_outgoing_rate_rad_s: f64,
    #[serde(flatten)]
    landing: Landing,
    free_impact: Impact,
    errors: Errors,
    samples: Vec<Frame>,
}

impl Scene {
    fn new(l: Link, t: f64) -> Result<Self> {
        Self::with_materials(l, t, 0., 0.)
    }
    fn coupled(r: &Reference) -> Result<(Self, BodyId, JointId)> {
        Self::ankle(r, 0., 0.)
    }
}
fn compare(
    r: Reference,
    pair: (Scene, BodyId, JointId),
    mut free: Scene,
    mut loose: Scene,
) -> Result<Trial> {
    let c = r.c;
    let Run {
        landing,
        errors,
        mut samples,
    } = record(&r, pair, |_, _| Ok(()))?;
    let mut free_impact = None;
    let incoming = Sample::new(free.state(free.body)?, r.foot, 0.);
    let incoming_shank = Sample::new(loose.state(loose.body)?, r.shank, 0.);
    for frame in &mut samples {
        let ns = frame.time_ns;
        // Free solves start at the same incoming pose. Their first interval
        // ends on the next public clock and can be shorter than one tick.
        (frame.free, frame.free_shank) = if ns > c.hit_ns {
            let start = (ns - c.step_ns()).max(c.hit_ns);
            let h = Duration::from_nanos(ns - start);
            let result = free.world.step_box_plane(free.body, free.plane, h)?;
            let load = match (start == c.hit_ns, result.impact) {
                (true, Some(hit)) => {
                    free_impact = Some(r.free.verify(hit, start)?);
                    r.free.normal_impulse_ns
                }
                (false, None) => 0.,
                _ => return Err("missing or additional free strike".into()),
            };
            if loose
                .world
                .step_box_plane(loose.body, loose.plane, h)?
                .impact
                .is_some()
            {
                return Err("released shank hit the plane".into());
            }
            let s = loose.state(loose.body)?;
            let ballistic = r.shank.drift((ns - c.hit_ns) as f64 * 1e-9);
            check(
                "released shank position (m)",
                s.x.distance(ballistic.x),
                1e-10,
            )?;
            (
                Some(Sample::new(
                    free.state(free.body)?,
                    r.foot,
                    free.reaction(free.body, load)?,
                )),
                Some(Sample::new(s, r.shank, loose.reaction(loose.body, 0.)?)),
            )
        } else {
            (None, None)
        };
    }
    Ok(Trial {
        fixture: Fixture::new(&r),
        axis: c.axis.into(),
        anchor_m: (r.shank.at_hit.x + SHANK_PIVOT).into(),
        incoming,
        incoming_shank,
        exact_impact: r.hit,
        expected_free_impact: r.free,
        expected_hinge_impulse_ns: r.hinge.into(),
        expected_hinge_angular_impulse_nms: r.couple.into(),
        expected_outgoing_rate_rad_s: r.outgoing_rate,
        landing,
        free_impact: free_impact.ok_or("missing free strike")?,
        errors,
        samples,
    })
}
fn trial(c: Case) -> Result<Trial> {
    let run = || {
        let r = Reference::new(c)?;
        let pair = Scene::coupled(&r)?;
        let free = Scene::new(r.foot, 0.)?;
        let loose = Scene::new(r.shank, 0.)?;
        compare(r, pair, free, loose)
    };
    run().map_err(|e| format!("{c:?}: {e}").into())
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
fn write_report(out: &mut dyn Write, cases: impl Iterator<Item = Case>) -> Result<()> {
    let trials = cases.map(trial).collect::<Result<_>>()?;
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
