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
const MF: f64 = 2.;
const ML: f64 = 6.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];
const END: u64 = 200_000_000;
const CLOCKS: [u64; 4] = [2000, 1000, 500, 250];
#[derive(Debug, Clone, Copy)]
struct Case {
    name: &'static str,
    step_us: u64,
    local: DVec3,
    yaw: f64,
    mu: f64,
    at_com: bool,
    edge: bool,
}
impl Case {
    fn friction(self) -> f64 {
        self.mu
    }
    fn effort(self, _: u64) -> f64 {
        0.
    }
    fn step(self) -> u64 {
        1000 * self.step_us
    }
    fn rotation(self) -> DQuat {
        DQuat::from_rotation_z(self.yaw)
    }
    fn foot_arm(self) -> f64 {
        if self.at_com { B } else { A }
    }
    fn leg_arm(self) -> f64 {
        if self.at_com { 0. } else { B }
    }
    fn leg_z(self) -> f64 {
        HZ + self.foot_arm() + self.leg_arm()
    }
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
impl Scene {
    fn new(c: Case) -> Result<Self> {
        let rot = c.rotation();
        let v = (rot * c.local).to_array();
        if !c.at_com {
            Self::with_motion(c, HZ, c.leg_z(), v, rot)
        } else {
            Self::with_anchor(c, HZ, c.leg_z(), v, rot, c.leg_z())
        }
    }
}
fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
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
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    edge_time_s: Option<f64>,
    expected_edge_time_s: Option<f64>,
    braked: bool,
    speed_m_s: f64,
    velocity_m_s: [f64; 3],
    local_velocity_m_s: [f64; 3],
    yaw_rad: f64,
    friction: f64,
    initial_com_height_m: f64,
    foot_mass_kg: f64,
    shank_mass_kg: f64,
    foot_half_extents_m: [f64; 3],
    shank_half_extents_m: [f64; 3],
    foot_anchor_local_m: [f64; 3],
    shank_anchor_local_m: [f64; 3],
    sole_local_m: [[f64; 3]; 4],
    gravity_m_s2: f64,
    restitution: f64,
    axis: [f64; 3],
    errors: Errors,
    samples: Vec<Tick>,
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
            if c.at_com && ns == c.step() {
                // With the pin exactly at the leg COM the older straight
                // translation solution also applies.
                let mut old = Scene::new(c)?;
                let q = old.advance(c, ns)?;
                if let Some(hit) = q.strike.impact {
                    return Err(
                        format!("unexpected impact at {} s", Impact::new(hit, 0).time_s).into(),
                    );
                }
                let original = old.read()?;
                check(
                    "straight translation",
                    DVec3::from(original.foot.position).distance(s.foot.position.into()),
                    1e-10,
                )?;
                check("straight normal load", original.normal - s.normal, 1e-10)?;
            }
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
    if edge.is_some() != c.edge {
        return Err("wrong edge classification".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: p.sim.elapsed().as_nanos() as u64,
        edge_time_s: edge.map(|x| x.0),
        expected_edge_time_s: edge.map(|x| x.1),
        braked: false,
        speed_m_s: c.local.length(),
        velocity_m_s: (c.rotation() * c.local).into(),
        local_velocity_m_s: c.local.into(),
        yaw_rad: c.yaw,
        friction: c.mu,
        initial_com_height_m: (MF * HZ + ML * c.leg_z()) / M,
        foot_mass_kg: MF,
        shank_mass_kg: ML,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., c.foot_arm()],
        shank_anchor_local_m: [0., 0., -c.leg_arm()],
        sole_local_m: SOLE,
        gravity_m_s2: G,
        restitution: 0.,
        axis: (c.rotation() * DVec3::Y).into(),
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
        CLOCKS.into_iter().flat_map(grid),
    )
}
