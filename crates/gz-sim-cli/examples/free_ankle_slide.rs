// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Unpowered pitch hinge and a freely yawing sole in sliding contact.
//! time_ns is the fixed Bevy clock. time_s is the physical sample clock.
//! The final support interval may end early at the first tipping boundary.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    AnkleSupport, BoxPlaneImpact, FreeAnkleSlide, IsotropicFriction, MaterialLinkMotion,
    MovingAnkleStep, MultiFidelityBackend, Restitution,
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
#[path = "free_ankle_slide/measure.rs"]
mod measure;
#[path = "free_ankle_slide/oracle.rs"]
mod oracle;
#[cfg(test)]
#[path = "free_ankle_slide/tests.rs"]
mod tests;
use measure::{Contact, Errors};
use oracle::State;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
type StepReport = FreeAnkleSlide;
impl oracle::Interval {
    fn strike_impulse(&self) -> DVec3 {
        DVec3::ZERO
    }
    fn anchored(&self) -> bool {
        false
    }
    fn fixed(&self, _: usize) -> bool {
        false
    }
}
const MF: f64 = 2.;
const ML: f64 = 6.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];
const END: u64 = 200_000_000;
const CLOCKS: [u64; 4] = [2000, 1000, 500, 250];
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
        solver.step_free_ankle_slide(joint, plane, dt)
    }
}
fn grid(step_us: u64) -> [Case; 7] {
    let x = Case {
        name: "free_slide",
        step_us,
        local: DVec3::new(1.2, 0.9, 0.),
        yaw: 0.,
        mu: 0.30,
        at_com: false,
        edge: false,
    };
    let edge = Case {
        name: "edge_crossing",
        local: DVec3::new(0.7, 0.3, 0.),
        mu: 0.55,
        edge: true,
        ..x
    };
    [
        x,
        Case {
            name: "at_com",
            at_com: true,
            ..x
        },
        Case {
            name: "yawed",
            yaw: 0.43,
            ..x
        },
        Case {
            name: "mirrored",
            local: DVec3::new(1.2, -0.9, 0.),
            ..x
        },
        Case {
            name: "reversed",
            local: -x.local,
            ..x
        },
        edge,
        Case {
            name: "yawed_edge",
            yaw: 0.43,
            mu: 0.48,
            ..edge
        },
    ]
}
#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame<Contact>,
    time_s: f64,
    expected_time_s: f64,
    reached_edge: bool,
    pitch_rad: f64,
    yaw_rad: f64,
    expected_pitch_rad: f64,
    expected_yaw_rad: f64,
    expected_foot_position_m: [f64; 3],
    expected_shank_position_m: [f64; 3],
    com_m: [f64; 3],
    expected_com_m: [f64; 3],
    cumulative_loss_j: f64,
    expected_cumulative_loss_j: f64,
    cumulative_slip_m: f64,
    expected_cumulative_slip_m: f64,
}
fn trial(c: Case) -> Result<Trial> {
    let mut p = Player::new(c)?;
    let mut state = State::initial(c);
    let mut errors = Errors::default();
    let mut prev = p.read()?;
    let initial_energy = measure::energy(prev);
    let (mut slip, mut loss, mut expected_slip, mut expected_loss) = (0., 0., 0., 0.);
    let mut samples = Vec::new();
    let mut edge = None;
    for ns in (0..=END).step_by(c.step() as usize) {
        let h = if ns == 0 {
            StepReport::default()
        } else {
            p.advance().map_err(|e| format!("at {ns} ns: {e}"))?
        };
        let s = p.read()?;
        let (mut time, mut expected_time) = (0., 0.);
        let mut support = None;
        if ns != 0 {
            let expected = state.advance(c, 20e-6)?;
            let start = (ns - c.step()) as f64 * 1e-9;
            time = start + h.support.duration_s;
            expected_time = start + expected.duration;
            if !p
                .backend()?
                .normal_reaction_on(p.body, p.plane)?
                .is_some_and(|n| n.loaded_at_end)
            {
                return Err("no support at final state".into());
            }
            support = Some(
                errors
                    .load(c, &h, prev, s, &expected)
                    .map_err(|e| format!("at {ns} ns: {e}"))?,
            );
            state = expected.end;
            if h.reached_edge {
                edge = Some((time, expected_time));
            }
            slip += h.support.slip_distance_m;
            loss += h.support.friction_loss_j;
            expected_slip += state.slip;
            expected_loss += state.loss;
            straight(c, ns, s)?;
        }
        errors.motion(c, s, state, initial_energy - loss)?;
        check("cumulative slip", slip - expected_slip, 1e-9)?;
        check("cumulative loss", loss - expected_loss, 1e-8)?;
        let q = DQuat::from_array(s.foot.orientation);
        let leg = DQuat::from_array(s.leg.orientation);
        let x = q * DVec3::X;
        let z = q.conjugate() * (leg * DVec3::Z);
        let mut frame = Frame::new(ns, s, MovingAnkleStep::default(), support, 0., 0.);
        frame.axis = (q * DVec3::Y).into();
        frame.anchor_m = (DVec3::from(s.leg.position) - c.leg_arm() * (leg * DVec3::Z)).into();
        frame.mean_hinge_force_n = h.mean_hinge_force_n;
        let [foot, shank] = state.bodies(c);
        samples.push(Tick {
            frame,
            time_s: time,
            expected_time_s: expected_time,
            reached_edge: h.reached_edge,
            pitch_rad: z.x.atan2(z.z),
            yaw_rad: x.y.atan2(x.x),
            expected_pitch_rad: state.q.z,
            expected_yaw_rad: state.q.w,
            expected_foot_position_m: foot.0.into(),
            expected_shank_position_m: shank.0.into(),
            com_m: ((MF * DVec3::from(s.foot.position) + ML * DVec3::from(s.leg.position)) / M)
                .into(),
            expected_com_m: ((MF * foot.0 + ML * shank.0) / M).into(),
            cumulative_loss_j: loss,
            expected_cumulative_loss_j: expected_loss,
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected_slip,
        });
        if h.reached_edge {
            break;
        }
        prev = s;
    }
    record(c, &p, errors, edge, samples)
}
fn main() -> Result<()> {
    write_report(
        &mut std::io::stdout().lock(),
        CLOCKS.into_iter().flat_map(grid),
    )
}
