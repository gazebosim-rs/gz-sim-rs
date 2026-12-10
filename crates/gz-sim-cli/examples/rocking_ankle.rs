// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Drive four alternating lifts from rest. Integrate the smooth loads
//! independently and check the plastic jump at each returning edge.
//! SI units. All event times are relative to the start of the experiment.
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
#[path = "stance_ankle/frictionless.rs"]
mod frictionless;
use common::*;
#[path = "stance_ankle/metrics.rs"]
mod metrics;
#[path = "stance_ankle/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "rocking_ankle/tests.rs"]
mod tests;
use metrics::{Errors, check};
use reference::{Planar, threshold};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
#[path = "rocking_ankle/returns.rs"]
mod returns;
use returns::{Landing, Reference};
const MS: u64 = 1_000_000;
const END: u64 = 320 * MS;
const PERIOD: u64 = 90 * MS;
#[derive(Debug, Clone, Copy)]
struct Case {
    name: &'static str,
    step_us: u64,
    direction: f64,
}
impl Case {
    fn friction(self) -> f64 {
        0.
    }
    fn initial(self) -> Planar {
        Planar::rest()
    }
    fn step(self) -> u64 {
        self.step_us * 1000
    }
    // Each public interval receives one command, evaluated at its start.
    // Reverse the drive only once the heel and toe have both returned.
    fn effort(self, end: u64) -> f64 {
        if end == 0 {
            return 0.;
        }
        let start = end - self.step();
        let phase = start % PERIOD;
        let sign = if (start / PERIOD).is_multiple_of(2) {
            self.direction
        } else {
            -self.direction
        };
        if phase < 16 * MS {
            12. * sign
        } else if phase < 40 * MS || start >= 3 * PERIOD {
            0.
        } else {
            -7. * sign
        }
    }
}
fn grid(step_us: u64) -> [Case; 2] {
    [
        Case {
            name: "heel_first",
            step_us,
            direction: 1.,
        },
        Case {
            name: "toe_first",
            step_us,
            direction: -1.,
        },
    ]
}
#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame,
    cumulative_loss_j: f64,
}
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    tip_threshold_nm: f64,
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
    let mut errors = Errors::default();
    let mut previous = scene.read()?;
    let mut exact = Reference::new();
    let mut samples = Vec::new();
    let mut returns = Vec::new();
    let mut work = 0.;
    let mut loss = 0.;
    for tick in 0..=END / c.step() {
        let ns = tick * c.step();
        let torque = c.effort(ns);
        let h = scene
            .advance(c, ns)
            .map_err(|e| format!("at {ns} ns: {e}"))?;
        let s = scene.read()?;
        let support = h.support.map(Support::from);
        if ns > 0 {
            let expected = exact.advance(c, ns, 20e-6)?;
            if let Some(hit) = returns::compare(c, ns, h, expected)? {
                loss += hit.energy_loss_j;
                returns.push(hit);
            }
            errors.balance(c, ns, previous, s, h)?;
        }
        work += support.as_ref().map_or(0., |a| a.motor_work_j);
        errors.observe(
            exact.state,
            s,
            work,
            exact.work,
            Planar::rest().energy() + work - loss,
        )?;
        errors.support(
            ns > 0,
            support.as_ref(),
            c.step() as f64 * 1e-9,
            exact.state,
            exact.state.forces(torque),
        )?;
        samples.push(Tick {
            frame: Frame::new(ns, s, h, support, torque, work),
            cumulative_loss_j: loss,
        });
        previous = s;
    }
    if returns.len() != 4 {
        return Err("expected four returns".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: END,
        tip_threshold_nm: threshold(),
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
