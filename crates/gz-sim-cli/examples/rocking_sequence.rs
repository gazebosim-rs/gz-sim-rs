// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare several rocking impacts against independent momentum projections.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    AnchoredAnkleStep, AnkleSupport, BoxPlaneImpact, FreeAnkleSlide, IsotropicFriction,
    MaterialLinkMotion, MovingAnkleStep, MultiFidelityBackend, Restitution, ReturningAnkleStep,
    TippingAnkleStep,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};
#[path = "stance_ankle/common.rs"]
mod common;
use common::*;
#[path = "lateral_ankle/load.rs"]
mod load;
use load::Load;
#[path = "settling_ankle/player.rs"]
mod player;
use player::Player;
#[path = "tipping_ankle/edge.rs"]
mod edge;
#[path = "free_ankle_slide/oracle.rs"]
mod flat;
#[path = "moving_ankle/linear.rs"]
mod linear;
#[path = "free_ankle_slide/measure.rs"]
mod measure;
#[path = "tipping_ankle/oracle.rs"]
mod oracle;
use measure::{Contact, Errors};
use oracle::State;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type StepReport = ReturningAnkleStep;
const MF: f64 = 2.;
const ML: f64 = 3.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];

#[path = "free_ankle_slide/course.rs"]
mod course;
use course::*;
impl Case {
    fn solve(
        self,
        solver: &mut MultiFidelityBackend,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> std::result::Result<StepReport, PhysicsError> {
        solver.step_returning_ankle(joint, plane, dt)
    }
}
#[path = "gripping_ankle/cases.rs"]
mod fixtures;
fn horizon(_: Case) -> u64 {
    200_000_000
}
#[path = "tipping_ankle/run.rs"]
mod run;
const MAX_IMPACTS: usize = 5;
use run::Tick;
const CAPTURE: bool = true;
const ANCHOR: bool = true;
const RETURN: bool = true;
fn unpack(h: StepReport) -> (AnchoredAnkleStep, Option<MovingAnkleStep>) {
    (h.motion, h.impact)
}
fn cases() -> impl Iterator<Item = Case> {
    fixtures::grid(1000)
        .into_iter()
        .take(5)
        .map(|c| Case { mu: 0.55, ..c })
}
#[derive(Serialize)]
struct Comparison {
    #[serde(flatten)]
    trace: Trial,
    single_step: Vec<Landing>,
    total_normal_impulse_ns: f64,
    end_position_error_m: f64,
}
#[derive(Serialize)]
struct Landing {
    time_s: f64,
    normal_impulse_ns: f64,
    time_error_s: f64,
    impulse_error_ns: f64,
}

fn trial(c: Case) -> Result<Comparison> {
    use gz_physics::PhysicsBackend;
    let trace = run::trial(c)?;
    let Scene {
        mut world,
        joint,
        plane,
        leg,
        body,
    } = Scene::new(c)?;
    world.track_rocking_ankle(joint, plane)?;
    let mut sim = gz_sim_core::Simulation::new(Duration::from_nanos(horizon(c)))?;
    gz_physics::install(&mut sim, world)?;
    sim.step_exact(1)?;
    let mut owner = sim.world_mut().resource_mut::<PhysicsBackend>();
    let solver = owner
        .downcast_mut::<MultiFidelityBackend>()
        .ok_or("backend changed")?;
    let end = observe(solver, body, leg, plane, joint)?;
    let one = solver
        .take_rocking_sequence()
        .ok_or("missing public step")?;
    let (single_step, end_position_error_m) = verify(c, &trace, &one, end)?;
    Ok(Comparison {
        trace,
        single_step,
        total_normal_impulse_ns: end.normal,
        end_position_error_m,
    })
}

fn verify(
    c: Case,
    trace: &Trial,
    one: &gz_physics_multifidelity::RockingAnkleSequence,
    end: Observation,
) -> Result<(Vec<Landing>, f64)> {
    let reference: Vec<_> = trace
        .samples
        .iter()
        .filter_map(|s| {
            let r = s.rebound.as_ref()?.expected_impact?;
            Some(((s.frame.time_ns - c.step()) as f64 * 1e-9 + r.time_s, r))
        })
        .collect();
    if one.impacts.len() != MAX_IMPACTS || reference.len() != MAX_IMPACTS {
        return Err("expected five alternating landings".into());
    }
    let mut single_step = Vec::new();
    for (actual, (time, r)) in one.impacts.iter().zip(reference) {
        let hit = actual.strike.impact.ok_or("missing strike")?;
        let time_error_s = hit.time_s - time;
        let impulse_error_ns = hit.normal_impulse_ns - r.normal_impulse_ns;
        check("return time", time_error_s, 1e-9)?;
        check("normal impulse", impulse_error_ns, 1e-8)?;
        for (a, b) in actual
            .sole
            .ok_or("missing corners")?
            .iter()
            .zip(r.corner_impulses_ns)
        {
            check(
                "corner normal impulse",
                a.impact.normal_impulse_ns - b,
                1e-8,
            )?;
        }
        check(
            "friction impulse",
            DVec3::from(actual.tangential_impulse_ns).distance(r.tangential_impulse_ns.into()),
            1e-8,
        )?;
        single_step.push(Landing {
            time_s: hit.time_s,
            normal_impulse_ns: hit.normal_impulse_ns,
            time_error_s,
            impulse_error_ns,
        });
    }
    let last = trace.samples.last().ok_or("empty trace")?;
    let foot_error = DVec3::from(end.foot.position).distance(last.expected_foot_position_m.into());
    let leg_error = DVec3::from(end.leg.position).distance(last.expected_shank_position_m.into());
    check("foot endpoint", foot_error, 1e-9)?;
    check("leg endpoint", leg_error, 1e-9)?;
    let total: f64 = trace
        .samples
        .iter()
        .map(|t| t.frame.foot.normal_impulse_ns)
        .sum();
    check("integrated ground impulse", end.normal - total, 1e-8)?;
    Ok((single_step, foot_error.max(leg_error)))
}
fn main() -> Result<()> {
    write_report(&mut std::io::stdout().lock(), cases())
}

#[cfg(test)]
#[path = "rocking_sequence/tests.rs"]
mod tests;
