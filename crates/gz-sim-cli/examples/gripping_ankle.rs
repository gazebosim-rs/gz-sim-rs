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
fn grid(step_us: u64) -> [Case; 9] {
    let x = Case {
        name: "long_grip",
        step_us,
        local: DVec3::new(0.7, 0.3, 0.),
        yaw: 0.,
        mu: 0.48,
        at_com: false,
        edge: true,
    };
    [
        x,
        Case {
            name: "long_grip_reversed",
            local: -x.local,
            ..x
        },
        Case {
            name: "mirrored",
            local: DVec3::new(0.7, -0.3, 0.),
            ..x
        },
        Case {
            name: "backwards",
            local: DVec3::new(-0.7, 0.3, 0.),
            ..x
        },
        Case {
            name: "yawed_edge",
            yaw: 0.43,
            ..x
        },
        Case {
            name: "edge_crossing",
            mu: 0.55,
            ..x
        },
        Case {
            name: "high_grip",
            local: DVec3::new(0.9, 0.4, 0.),
            mu: 0.67,
            ..x
        },
        Case {
            name: "tipping_only",
            ..x
        },
        Case {
            name: "free_slide",
            mu: 0.30,
            edge: false,
            local: DVec3::new(1.2, 0.9, 0.),
            ..x
        },
    ]
}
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
use run::{Tick, trial};
const CAPTURE: bool = true;
fn unpack(h: StepReport) -> (TippingAnkleStep, Option<usize>, Option<f64>) {
    (h.tipping, h.gripping_corner, h.grip_time_s)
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
