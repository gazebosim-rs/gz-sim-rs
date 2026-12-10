// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare a matched flat push, slip reversal, and four rocking returns
//! over three surfaces. Measure smooth friction loss separately from
//! the plastic impact loss. Time is absolute in seconds unless marked ns.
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
const END: u64 = 390 * MS;
#[derive(Clone, Copy, Debug)]
struct Case {
    name: &'static str,
    step_us: u64,
    mu: f64,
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
    fn effort(self, end: u64) -> f64 {
        if end == 0 {
            return 0.;
        }
        let t = end - self.step();
        if t < 8 * MS {
            return 5.;
        }
        if t < 16 * MS {
            return -5.;
        }
        if t < 40 * MS {
            return 0.;
        }
        let rel = t - 40 * MS;
        let sign = if rel % (200 * MS) < 100 * MS { 1. } else { -1. };
        let phase = rel % (100 * MS);
        if phase < 16 * MS {
            sign * 12.
        } else if phase < 50 * MS {
            0.
        } else {
            -sign * 7.
        }
    }
}
fn grid(step_us: u64) -> [Case; 3] {
    [
        ("low_grip", 0.22),
        ("transition_grip", 0.4),
        ("high_grip", 1.2),
    ]
    .map(|(name, mu)| Case { name, mu, step_us })
}

#[path = "friction_rocking/compare.rs"]
mod compare;
#[cfg(test)]
#[path = "friction_rocking/tests.rs"]
mod tests;
use compare::{Landing, Traction};

#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame<Traction>,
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
    initial_grip_threshold: f64,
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
    returns: Vec<Landing>,
    errors: Errors,
    samples: Vec<Tick>,
}

fn trial(c: Case) -> Result<Trial> {
    let mut scene = Scene::new(c)?;
    let mut exact = Reference::new(c.mu);
    let mut errors = Errors::default();
    let mut prev = scene.read()?;
    let mut work = 0.;
    let mut friction_loss = 0.;
    let mut impact_loss = 0.;
    let mut slip = 0.;
    let mut expected_slip = 0.;
    let mut samples = Vec::new();
    let mut returns = Vec::new();
    let dt = c.step() as f64 * 1e-9;
    for ns in (0..=END).step_by(c.step() as usize) {
        let torque = c.effort(ns);
        let h = scene
            .advance(c, ns)
            .map_err(|e| format!("at {ns} ns: {e}"))?;
        let obs = scene.read()?;
        let mut support = None;
        if ns > 0 {
            let expected = exact.advance((ns - c.step()) as f64 * 1e-9, dt, torque, 20e-6)?;
            if let Some(hit) = compare::jump(c, ns, h, expected)? {
                impact_loss += hit.energy_loss_j;
                returns.push(hit);
            }
            let load = h.support.ok_or("missing support")?;
            let law = exact.end(torque);
            let checked = compare::smooth(c.mu, load, law, exact.sums)?;
            errors.support(
                true,
                Some(&checked.normal),
                dt,
                exact.state,
                law.state.impulse,
            )?;
            errors.balance(c, ns, prev, obs, h)?;
            work += load.motor_work_j;
            friction_loss += load.friction_loss_j;
            slip += load.slip_distance_m;
            expected_slip += exact.sums.distance;
            support = Some(checked);
        }
        let loss = friction_loss + impact_loss;
        check("total slip (m)", slip - expected_slip, 1e-9)?;
        errors.observe(
            exact.state,
            obs,
            work,
            exact.work,
            Planar::rest().energy() + work - loss,
        )?;
        samples.push(Tick {
            frame: Frame::new(ns, obs, h, support, torque, work),
            cumulative_loss_j: loss,
            cumulative_friction_loss_j: friction_loss,
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected_slip,
        });
        prev = obs;
    }
    if returns.len() != 4 {
        return Err("expected four rocking returns".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: END,
        friction: c.mu,
        initial_grip_threshold: flat_threshold(5.),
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
        returns,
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
