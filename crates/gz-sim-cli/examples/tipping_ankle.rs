// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Follow a freely yawing sole through a lateral edge crossing. Both
//! loaded endpoints continue sliding through the end of the public interval.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    AnkleSupport, BoxPlaneImpact, FreeAnkleSlide, IsotropicFriction, MaterialLinkMotion,
    MovingAnkleStep, MultiFidelityBackend, Restitution, TippingAnkleStep,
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
#[path = "tipping_ankle/tests.rs"]
mod tests;
use measure::{Contact, Errors};
use oracle::State;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type StepReport = TippingAnkleStep;
const MF: f64 = 2.;
const ML: f64 = 6.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];
const END: u64 = 64_000_000;
const CLOCKS: [u64; 4] = [8000, 2000, 1000, 500];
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
        solver.step_tipping_ankle(joint, plane, dt)
    }
}
fn grid(step_us: u64) -> [Case; 8] {
    let x = Case {
        name: "edge_crossing",
        step_us,
        local: DVec3::new(0.7, 0.3, 0.),
        yaw: 0.,
        mu: 0.55,
        at_com: false,
        edge: true,
    };
    let high = Case {
        name: "high_grip",
        local: DVec3::new(0.9, 0.4, 0.),
        mu: 0.67,
        ..x
    };
    let control = Case {
        name: "free_slide",
        local: DVec3::new(1.2, 0.9, 0.),
        mu: 0.3,
        edge: false,
        ..x
    };
    [
        x,
        Case {
            name: "mirrored",
            local: DVec3::new(0.7, -0.3, 0.),
            ..x
        },
        Case {
            name: "reversed",
            local: -x.local,
            ..x
        },
        Case {
            name: "yawed_edge",
            yaw: 0.43,
            mu: 0.48,
            ..x
        },
        high,
        Case {
            name: "high_grip_mirrored",
            local: DVec3::new(0.9, -0.4, 0.),
            ..high
        },
        control,
        Case {
            name: "at_com",
            at_com: true,
            ..control
        },
    ]
}
fn horizon(c: Case) -> u64 {
    if c.name == "yawed_edge" {
        72_000_000
    } else {
        END
    }
}
fn main() -> Result<()> {
    write_report(
        &mut std::io::stdout().lock(),
        CLOCKS.into_iter().flat_map(grid),
    )
}
#[path = "tipping_ankle/run.rs"]
mod run;
const MAX_IMPACTS: usize = 1;
use run::{Tick, trial};
const CAPTURE: bool = false;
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
        grip: gz_physics_multifidelity::GrippingAnkleStep {
            tipping: h,
            ..Default::default()
        },
        ..Default::default()
    }
}
