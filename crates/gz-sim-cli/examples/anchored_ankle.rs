// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Roll on a stationary edge after both contacts stop. Static traction
//! must fit both friction cones, and does no work.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    AnchoredAnkleStep, AnkleSupport, BoxPlaneImpact, FreeAnkleSlide, IsotropicFriction,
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
#[path = "anchored_ankle/tests.rs"]
mod tests;
use measure::{Contact, Errors};
use oracle::State;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type StepReport = AnchoredAnkleStep;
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
        solver.step_anchored_ankle(joint, plane, dt)
    }
}
#[path = "gripping_ankle/cases.rs"]
mod fixtures;
fn grid(step_us: u64) -> [Case; 11] {
    let [
        long,
        reversed,
        mirror,
        backward,
        yawed,
        crossing,
        high,
        tipping,
        flat,
    ] = fixtures::grid(step_us);
    [
        long,
        reversed,
        mirror,
        backward,
        yawed,
        crossing,
        high,
        Case {
            name: "high_grip_mirrored",
            local: DVec3::new(0.9, -0.4, 0.),
            ..high
        },
        tipping,
        flat,
        Case {
            name: "single_grip",
            ..long
        },
    ]
}
fn horizon(c: Case) -> u64 {
    let ms = match c.name {
        "high_grip" | "high_grip_mirrored" => 200,
        "tipping_only" => 72,
        "single_grip" => 88,
        _ => 144,
    };
    ms * 1_000_000
}
#[path = "tipping_ankle/run.rs"]
mod run;
const MAX_IMPACTS: usize = 1;
use run::{Tick, trial};
const CAPTURE: bool = true;
const ANCHOR: bool = true;
const RETURN: bool = false;
fn unpack(
    h: StepReport,
) -> (
    gz_physics_multifidelity::AnchoredAnkleStep,
    Option<MovingAnkleStep>,
) {
    (motion(h), None)
}
fn motion(h: StepReport) -> AnchoredAnkleStep {
    h
}
fn cases() -> impl Iterator<Item = Case> {
    CLOCKS
        .into_iter()
        .flat_map(grid)
        .chain([grid(36000)[0], grid(144000)[0], grid(100000)[6]])
}
fn main() -> Result<()> {
    write_report(&mut std::io::stdout().lock(), cases())
}
