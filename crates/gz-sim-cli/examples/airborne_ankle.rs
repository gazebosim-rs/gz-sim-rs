// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare an immediate change in torque and a smooth loss of load.
//! Check free flight, an edge landing and renewed contact against an
//! independent maximal-coordinate model. Times are global unless noted.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PlaneSpec, RotationSpec,
    Shape,
};
use gz_physics_multifidelity::{
    AnkleSupport, BoxPlaneImpact, IsotropicFriction, MaterialLinkMotion, MovingAnkleStep,
    MultiFidelityBackend, Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};
#[path = "stance_ankle/common.rs"]
mod common;
const ML: f64 = 6.;
use common::*;
#[path = "stance_ankle/metrics.rs"]
mod metrics;
#[path = "stance_ankle/reference.rs"]
mod reference;
#[path = "friction_rocking/traction.rs"]
mod traction;
use metrics::{Errors, check};
use reference::Planar;
use traction::{Reference, flat_threshold};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const MS: u64 = 1_000_000;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Drive {
    Command,
    Natural,
    Coast,
}
#[derive(Clone, Copy, Debug)]
struct Case {
    name: &'static str,
    step_us: u64,
    mu: f64,
    drive: Drive,
    sign: f64,
}
impl Case {
    fn initial(self) -> Planar {
        Planar::rest()
    }
    fn step(self) -> u64 {
        self.step_us * 1000
    }
    fn friction(self) -> f64 {
        self.mu
    }
    fn duration(self) -> u64 {
        MS * match self.drive {
            Drive::Command => 100,
            Drive::Natural => 200,
            Drive::Coast => 150,
        }
    }
    fn effort(self, end: u64) -> f64 {
        if end == 0 {
            return 0.;
        }
        let t = (end - self.step()) / MS;
        self.sign
            * match (self.drive, t) {
                (Drive::Command, 0..30) => 12.,
                (Drive::Command, 30..42) => -5.,
                (Drive::Natural | Drive::Coast, 0..64) => 12.,
                (Drive::Natural, 70..82) => -6.,
                _ => 0.,
            }
    }
}
fn grid(step_us: u64) -> [Case; 6] {
    use Drive::*;
    [
        ("heel_command", Command, 1.),
        ("toe_command", Command, -1.),
        ("heel_natural", Natural, 1.),
        ("toe_natural", Natural, -1.),
        ("toe_coast", Coast, 1.),
        ("heel_coast", Coast, -1.),
    ]
    .map(|(name, drive, sign)| Case {
        name,
        step_us,
        drive,
        sign,
        mu: if drive == Command { 0.22 } else { 0.15 },
    })
}

#[path = "friction_rocking/compare.rs"]
mod compare;
#[path = "airborne_ankle/flight.rs"]
mod flight;
#[cfg(test)]
#[path = "airborne_ankle/tests.rs"]
mod tests;
use compare::{Landing, Traction};
use flight::{Interval, Model};

#[derive(Serialize)]
struct Touchdown {
    feature: &'static str,
    corner_impulses_ns: [f64; 4],
    expected_normal_impulse_ns: f64,
    #[serde(flatten)]
    hit: Landing,
}
impl Touchdown {
    fn new(hit: Landing, expected: traction::Jump) -> Self {
        let mut corners = [0.; 4];
        let feature = if let Some(i) = expected.lift {
            for (k, end) in hit.edge.iter().flatten().enumerate() {
                corners[1 - i + 2 * k] = end.normal_impulse_ns;
            }
            if i == 1 { "heel" } else { "toe" }
        } else {
            for (out, end) in corners.iter_mut().zip(hit.sole.iter().flatten()) {
                *out = end.normal_impulse_ns;
            }
            "flat"
        };
        Self {
            feature,
            corner_impulses_ns: corners,
            expected_normal_impulse_ns: expected.law.state.impulse.element_sum(),
            hit,
        }
    }
}

#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame<Traction>,
    loaded_at_end: bool,
    liftoff_time_s: Option<f64>,
    expected_liftoff_time_s: Option<f64>,
    airborne_duration_s: f64,
    expected_airborne_duration_s: f64,
    motor_work_j: f64,
    expected_gaps_m: [f64; 4],
    com_m: [f64; 3],
    expected_com_m: [f64; 3],
    cumulative_loss_j: f64,
    cumulative_friction_loss_j: f64,
    cumulative_slip_m: f64,
    expected_cumulative_slip_m: f64,
}

#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    friction: f64,
    // Hypothetical coefficients for a constrained flat sole. The initial
    // 12 N·m drive already exceeds the tipping threshold.
    initial_flat_grip_threshold: f64,
    frictionless_tip_threshold_nm: f64,
    foot_mass_kg: f64,
    shank_mass_kg: f64,
    foot_half_extents_m: [f64; 3],
    shank_half_extents_m: [f64; 3],
    foot_anchor_local_m: [f64; 3],
    shank_anchor_local_m: [f64; 3],
    sole_local_m: [[f64; 3]; 4],
    axis: [f64; 3],
    gravity_m_s2: f64,
    restitution: f64,
    landings: Vec<Touchdown>,
    errors: Errors,
    samples: Vec<Tick>,
}

fn timing(c: Case, ns: u64, h: MovingAnkleStep, exact: &Interval) -> Result<Option<f64>> {
    let dt = Duration::from_nanos(c.step()).as_secs_f64();
    if !(0. ..=dt * (1. + 4. * f64::EPSILON)).contains(&h.airborne_duration_s) {
        return Err("invalid airborne duration".into());
    }
    if h.support.is_some() != exact.supported {
        return Err("unexpected support phase".into());
    }
    check(
        "airborne interval (s)",
        h.airborne_duration_s - exact.air,
        1e-10,
    )?;
    let start = (ns - c.step()) as f64 * 1e-9;
    match (h.liftoff_time_s, exact.liftoff) {
        (None, None) => Ok(None),
        (Some(t), Some(expected)) if (0.0..dt).contains(&t) => {
            check("liftoff (s)", start + t - expected, 1e-10)?;
            Ok(Some(start + t))
        }
        _ => Err("missing or unexpected departure".into()),
    }
}
fn com(s: Observation) -> DVec3 {
    (DVec3::from(s.foot.position) + 3. * DVec3::from(s.leg.position)) / 4.
}
// Uniform gravity acts through the assembly COM. The motor can do work
// in flight but cannot change either the ballistic arc or angular momentum
// about that moving point.
fn free_motion(a: Observation, b: Observation, dt: f64) -> Result<()> {
    use reference::{IF, IL, MF, ML};
    let v = |s: Observation| {
        (MF * DVec3::from(s.foot.velocity) + ML * DVec3::from(s.leg.velocity)) / (MF + ML)
    };
    let angular = |s: Observation| {
        let r = DVec3::from(s.foot.position) - DVec3::from(s.leg.position);
        let u = DVec3::from(s.foot.velocity) - DVec3::from(s.leg.velocity);
        IF * s.foot.angular_velocity[1]
            + IL * s.leg.angular_velocity[1]
            + MF * ML / (MF + ML) * r.cross(u).y
    };
    check(
        "airborne COM (m)",
        (com(b) - com(a) - dt * v(a) + 0.5 * G * dt * dt * DVec3::Z).length(),
        1e-10,
    )?;
    check(
        "airborne linear momentum (N s)",
        (MF + ML) * (v(b) - v(a) + G * dt * DVec3::Z).length(),
        1e-9,
    )?;
    check(
        "airborne angular momentum (N m s)",
        angular(b) - angular(a),
        1e-10,
    )
}
fn trial(c: Case) -> Result<Trial> {
    let mut scene = Scene::new(c)?;
    let mut model = Model::new(c.mu);
    let mut errors = Errors::default();
    let mut prev = scene.read()?;
    let mut work = 0.;
    let mut friction_loss = 0.;
    let mut impact_loss = 0.;
    let mut slip = 0.;
    let mut expected_slip = 0.;
    let mut samples = Vec::new();
    let mut landings = Vec::new();
    let dt = c.step() as f64 * 1e-9;
    let mut departures = 0;
    for ns in (0..=c.duration()).step_by(c.step() as usize) {
        let torque = c.effort(ns);
        let h = scene
            .advance(c, ns)
            .map_err(|e| format!("at {ns} ns: {e}"))?;
        let obs = scene.read()?;
        let mut support = None;
        let mut liftoff = None;
        let mut phase = Interval::default();
        let loaded_at_end = scene
            .world
            .normal_reaction_on(scene.body, scene.plane)?
            .is_some_and(|r| r.loaded_at_end);
        if ns > 0 {
            phase = model.advance(c, ns, 20e-6)?;
            liftoff = timing(c, ns, h, &phase)?;
            departures += usize::from(liftoff.is_some());
            if loaded_at_end == model.airborne {
                return Err("incorrect end contact flag".into());
            }
            if let Some(hit) = compare::jump(c, ns, h, phase.jump)? {
                impact_loss += hit.energy_loss_j;
                landings.push(Touchdown::new(
                    hit,
                    phase.jump.ok_or("unpredicted landing")?,
                ));
            }
            if let Some(load) = h.support {
                let law = (!model.airborne).then(|| model.exact.end(torque));
                let checked = compare::smooth(c.mu, load, law, model.exact.sums)?;
                let force = law.map_or(glam::DVec2::ZERO, |l| l.state.impulse);
                errors.support(
                    true,
                    Some(&checked.normal),
                    dt - phase.air,
                    model.exact.state,
                    force,
                )?;
                check(
                    "supported work (J)",
                    load.motor_work_j - phase.support_work,
                    1e-9,
                )?;
                friction_loss += load.friction_loss_j;
                slip += load.slip_distance_m;
                expected_slip += model.exact.sums.distance;
                support = Some(checked);
            }
            errors.balance(c, ns, prev, obs, h)?;
            if !phase.supported || (phase.liftoff.is_some() && phase.air >= dt - 1e-15) {
                free_motion(prev, obs, dt)?;
            }
            work += h.motor_work_j;
        }
        let loss = friction_loss + impact_loss;
        let x = model.exact.state;
        check("total slip (m)", slip - expected_slip, 1e-9)?;
        errors.observe(
            x,
            obs,
            work,
            model.work,
            Planar::rest().energy() + work - loss,
        )?;
        samples.push(Tick {
            frame: Frame::new(ns, obs, h, support, torque, work),
            loaded_at_end,
            liftoff_time_s: liftoff,
            expected_liftoff_time_s: phase.liftoff,
            airborne_duration_s: h.airborne_duration_s,
            expected_airborne_duration_s: phase.air,
            motor_work_j: h.motor_work_j,
            expected_gaps_m: x.gaps(),
            com_m: com(obs).into(),
            expected_com_m: x.com().into(),
            cumulative_loss_j: loss,
            cumulative_friction_loss_j: friction_loss,
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected_slip,
        });
        prev = obs;
    }
    if departures != 1
        || landings.len() != 1 + usize::from(c.drive == Drive::Command)
        || model.airborne
    {
        return Err("incomplete flight and return".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: c.duration(),
        friction: c.mu,
        initial_flat_grip_threshold: flat_threshold(12.),
        frictionless_tip_threshold_nm: reference::threshold(),
        foot_mass_kg: 2.,
        shank_mass_kg: ML,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., A],
        shank_anchor_local_m: [0., 0., -B],
        sole_local_m: SOLE,
        axis: DVec3::Y.into(),
        gravity_m_s2: G,
        restitution: 0.,
        landings,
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
#[path = "airborne_ankle/sequence.rs"]
mod sequence;
fn main() -> Result<()> {
    if std::env::args_os().nth(1).as_deref() == Some(std::ffi::OsStr::new("--sequence")) {
        return sequence::write(&mut std::io::stdout().lock());
    }
    write_report(
        &mut std::io::stdout().lock(),
        [2000, 1000, 500, 250].into_iter().flat_map(grid),
    )
}
