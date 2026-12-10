// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Continue tipping into static grip at one endpoint. The opposite
//! endpoint slides until the end of the recording.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    AnkleSupport, BoxPlaneImpact, FreeAnkleSlide, GrippingAnkleStep, IsotropicFriction,
    MaterialLinkMotion, MovingAnkleStep, MultiFidelityBackend, Restitution, TippingAnkleStep,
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
#[cfg(test)]
#[path = "gripping_ankle/tests.rs"]
mod tests;
use measure::{Contact, Errors};
use oracle::State;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type StepReport = GrippingAnkleStep;
const MF: f64 = 2.;
const ML: f64 = 6.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];
const CLOCKS: [u64; 4] = [4000, 2000, 1000, 500];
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
        solver.step_gripping_ankle(joint, plane, dt)
    }
}
#[path = "gripping_ankle/cases.rs"]
mod fixtures;
use fixtures::grid;
fn horizon(c: Case) -> u64 {
    let ms = match c.name {
        "high_grip" => 76,
        "edge_crossing" | "tipping_only" => 72,
        _ if c.step_us == 20_000 => 80,
        _ => 88,
    };
    ms * 1_000_000
}
#[path = "tipping_ankle/run.rs"]
mod run;
const MAX_IMPACTS: usize = 1;
use run::{Tick, trial};
const CAPTURE: bool = true;
const ANCHOR: bool = false;
const RETURN: bool = false;
fn unpack(
    h: StepReport,
) -> (
    gz_physics_multifidelity::AnchoredAnkleStep,
    Option<MovingAnkleStep>,
) {
    (motion(h), None)
}
fn motion(h: StepReport) -> gz_physics_multifidelity::AnchoredAnkleStep {
    gz_physics_multifidelity::AnchoredAnkleStep {
        grip: h,
        ..Default::default()
    }
}
fn cases() -> impl Iterator<Item = Case> {
    CLOCKS.into_iter().flat_map(grid).chain(
        grid(20000)
            .into_iter()
            .filter(|c| horizon(*c).is_multiple_of(c.step())),
    )
}
fn main() -> Result<()> {
    write_report(&mut std::io::stdout().lock(), cases())
}
