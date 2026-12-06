// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Matched two-link impacts under three grip conditions. Sticking describes
//! the instantaneous velocity change at the toe. The toe then rebounds.
#[path = "moving_ankle/shared.rs"]
mod shared;
use shared::*;
use std::io::Write;
#[path = "frictional_ankle/cone.rs"]
mod cone;
use cone::Cone;
#[cfg(test)]
#[path = "frictional_ankle/tests.rs"]
mod tests;

#[derive(Clone, Copy, Debug)]
struct DropCase {
    motion: Case,
    foot: f64,
    plane: f64,
}
fn grid(step_us: u64) -> Result<[DropCase; 9]> {
    let c = Case { step_us, ..SHANK };
    let threshold = Cone::new(c)?.threshold;
    let drop = |name, foot, plane, motion| DropCase {
        motion: Case { name, ..motion },
        foot,
        plane,
    };
    Ok([
        drop("frictionless", 0., 0.9, c),
        drop("sliding", 0.8, 0.22, c),
        drop("sticking", 0.75, 0.9, c),
        drop("below_threshold", threshold - 1e-6, 0.9, c),
        drop("above_threshold", 0.9, threshold + 1e-6, c),
        drop(
            "early",
            0.22,
            0.8,
            Case {
                hit_ns: c.hit_ns - 1,
                ..c
            },
        ),
        drop(
            "late",
            0.75,
            0.9,
            Case {
                hit_ns: c.hit_ns + 1,
                ..c
            },
        ),
        drop(
            "swinging",
            0.22,
            0.8,
            Case {
                hit_ns: 0,
                rate: 2.5,
                ..c
            },
        ),
        drop(
            "oblique",
            0.18,
            0.5,
            Case {
                hit_ns: c.hit_ns + 125_000,
                axis: DVec3::new(0.18, 0.93, 0.31).normalize(),
                contact_velocity: DVec3::new(-0.25, 0.4, -1.5),
                ..c
            },
        ),
    ])
}

#[derive(Serialize)]
struct Contact {
    tangential_impulse_ns: [f64; 3],
    incoming_tangent_m_s: [f64; 3],
    outgoing_tangent_m_s: [f64; 3],
    sticking: bool,
    energy_loss_j: f64,
}

fn contact(
    r: &Reference,
    mu: f64,
    stick: bool,
    ns: u64,
    h: MovingAnkleStep,
) -> Result<Option<Contact>> {
    let p = DVec3::from(h.tangential_impulse_ns);
    let before = DVec3::from(h.incoming_tangent_m_s);
    let after = DVec3::from(h.outgoing_tangent_m_s);
    if !r.c.lands(ns) {
        if p != DVec3::ZERO || before != DVec3::ZERO || after != DVec3::ZERO || h.sticking {
            return Err("stale friction report in flight".into());
        }
        return Ok(None);
    }
    let hit = h.strike.impact.ok_or("missing impact")?;
    check(
        "incoming tangent (m/s)",
        before.distance(r.c.contact_velocity.with_z(0.)),
        1e-9,
    )?;
    check("outgoing tangent (m/s)", after.distance(r.slip), 1e-9)?;
    check("tangent impulse (N s)", p.distance(r.tangent), 1e-9)?;
    let radius = mu * hit.normal_impulse_ns;
    if h.sticking != stick || p.length() > radius + 1e-10 {
        return Err("incorrect friction regime or cone violation".into());
    }
    // This form does not normalize the vanishing slip at the stick boundary.
    check(
        "post-impact Coulomb residual",
        (after.length() * p + radius * after).length(),
        1e-9,
    )?;
    let full = p.with_z(hit.normal_impulse_ns);
    let loss =
        -0.5 * full.dot((before + after).with_z(hit.incoming_speed_m_s + hit.outgoing_speed_m_s));
    check("impact energy (J)", loss - r.loss(), 1e-9)?;
    Ok(Some(Contact {
        tangential_impulse_ns: h.tangential_impulse_ns,
        incoming_tangent_m_s: h.incoming_tangent_m_s,
        outgoing_tangent_m_s: h.outgoing_tangent_m_s,
        sticking: h.sticking,
        energy_loss_j: loss,
    }))
}

#[derive(Serialize)]
struct Trial {
    #[serde(flatten)]
    fixture: Fixture,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    incoming: Sample,
    incoming_shank: Sample,
    foot_friction: f64,
    plane_friction: f64,
    friction: f64,
    stick_threshold: f64,
    exact_impact: Impact,
    expected_tangential_impulse_ns: [f64; 3],
    expected_outgoing_tangent_m_s: [f64; 3],
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    expected_outgoing_rate_rad_s: f64,
    #[serde(flatten)]
    landing: Landing,
    #[serde(flatten)]
    contact: Contact,
    errors: Errors,
    samples: Vec<Frame>,
}

fn trial(d: DropCase) -> Result<Trial> {
    let c = d.motion;
    let mu = d.foot.min(d.plane);
    let cone = Cone::new(c)?;
    let r = cone.jump(mu)?;
    let pair = Scene::ankle(&r, d.foot, d.plane)?;
    let mut event = None;
    let Run {
        landing,
        errors,
        samples,
    } = record(&r, pair, |ns, h| {
        if let Some(value) = contact(&r, mu, mu >= cone.threshold, ns, h)? {
            event = Some(value);
        }
        Ok(())
    })?;
    Ok(Trial {
        fixture: Fixture::new(&r),
        axis: c.axis.into(),
        anchor_m: (r.shank.at_hit.x + SHANK_PIVOT).into(),
        incoming: Sample::new(r.foot.at_hit, r.foot, 0.),
        incoming_shank: Sample::new(r.shank.at_hit, r.shank, 0.),
        foot_friction: d.foot,
        plane_friction: d.plane,
        friction: mu,
        stick_threshold: cone.threshold,
        exact_impact: r.hit,
        expected_tangential_impulse_ns: r.tangent.into(),
        expected_outgoing_tangent_m_s: r.slip.into(),
        expected_hinge_impulse_ns: r.hinge.into(),
        expected_hinge_angular_impulse_nms: r.couple.into(),
        expected_outgoing_rate_rad_s: r.outgoing_rate,
        landing,
        contact: event.ok_or("missing friction report")?,
        errors,
        samples,
    })
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
fn write_report(out: &mut dyn Write, steps: &[u64]) -> Result<()> {
    let mut trials = Vec::new();
    for &us in steps {
        for d in grid(us)? {
            trials.push(trial(d).map_err(|e| format!("{d:?}: {e}"))?);
        }
    }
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
    write_report(&mut std::io::stdout().lock(), &[2000, 1000, 500, 250])
}
