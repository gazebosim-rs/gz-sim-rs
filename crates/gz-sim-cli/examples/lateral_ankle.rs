// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Slide sideways with no motor effort. Below the tipping threshold the
//! foot stays flat. Above it, check the first return and the renewed roll
//! on the other edge. The post-impact case stops before a second return.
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
use common::*;
#[path = "lateral_ankle/measure.rs"]
mod measure;
#[path = "lateral_ankle/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "lateral_ankle/tests.rs"]
mod tests;
use measure::{Errors, Landing, Load};
use reference::{H, IF, IL, LIMIT, M, MF, ML, Reference, State, W};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const END: u64 = 380_000_000;

#[derive(Debug, Clone, Copy)]
struct Case {
    name: &'static str,
    step_us: u64,
    speed: f64,
    mu: f64,
    yaw: f64,
}
impl Case {
    fn step(self) -> u64 {
        self.step_us * 1000
    }
    fn friction(self) -> f64 {
        self.mu
    }
    fn effort(self, _: u64) -> f64 {
        0.
    }
    fn rotation(self) -> DQuat {
        DQuat::from_rotation_z(self.yaw)
    }
    fn lateral(self) -> DVec3 {
        self.rotation() * DVec3::Y
    }
    fn roll_axis(self) -> DVec3 {
        self.rotation() * DVec3::X
    }
    fn world(self, y: f64, z: f64) -> DVec3 {
        y * self.lateral() + z * DVec3::Z
    }
    fn orientation(self, s: State) -> DQuat {
        self.rotation() * DQuat::from_rotation_x(s.q.z)
    }
}
fn grid(step_us: u64) -> [Case; 7] {
    [
        ("low_grip", 0.16, 0.4, 0.),
        ("at_limit", LIMIT, 0.4, 0.),
        ("above_limit", 0.45, 0.4, 0.),
        ("low_grip_reverse", 0.16, -0.4, 0.),
        ("at_limit_reverse", LIMIT, -0.4, 0.),
        ("above_limit_reverse", 0.45, -0.4, 0.),
        ("above_limit_yaw", 0.45, 0.4, 0.43),
    ]
    .map(|(name, mu, speed, yaw)| Case {
        name,
        step_us,
        mu,
        speed,
        yaw,
    })
}
impl Scene {
    fn new(c: Case) -> Result<Self> {
        Self::with_motion(
            c,
            HZ,
            HZ + A + B,
            (c.speed * c.lateral()).to_array(),
            c.rotation(),
        )
    }
}
fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame<Load>,
    roll_rad: f64,
    expected_roll_rad: f64,
    com_m: [f64; 3],
    expected_com_m: [f64; 3],
    expected_gaps_m: [f64; 4],
    cumulative_slip_m: f64,
    expected_cumulative_slip_m: f64,
    cumulative_loss_j: f64,
    cumulative_friction_loss_j: f64,
}
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    speed_m_s: f64,
    yaw_rad: f64,
    friction: f64,
    tip_threshold: f64,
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
    expected_stop_time_s: f64,
    expected_stop_distance_m: f64,
    first_stuck_tick_ns: u64,
    returns: Vec<Landing>,
    errors: Errors,
    samples: Vec<Tick>,
}
fn trial(c: Case) -> Result<Trial> {
    let mut scene = Scene::new(c)?;
    let mut reference = Reference::new(c);
    let mut errors = Errors::default();
    let mut prev = scene.read()?;
    let mut slip = 0.;
    let mut smooth_loss = 0.;
    let mut impact_loss = 0.;
    let mut stop = None;
    let mut returns = Vec::new();
    let mut samples = Vec::new();
    let initial = reference.state.energy();
    for ns in (0..=END).step_by(c.step() as usize) {
        let h = scene
            .advance(c, ns)
            .map_err(|e| format!("at {ns} ns: {e}"))?;
        let s = scene.read()?;
        let mut support = None;
        if ns > 0 {
            let expected = reference.advance(c, ns, 20e-6)?;
            if let Some(event) = measure::impact(c, ns, h, expected)? {
                impact_loss += event.energy_loss_j;
                returns.push(event);
            }
            let a = h.support.ok_or("no lateral support")?;
            if !scene
                .world
                .normal_reaction_on(scene.body, scene.plane)?
                .is_some_and(|r| r.loaded_at_end)
            {
                return Err("lost support".into());
            }
            if a.sticking {
                stop.get_or_insert(ns);
            }
            errors.momentum(c, h, prev, s)?;
            support = Some(errors.load(c, a, &reference)?);
            slip += a.slip_distance_m;
            smooth_loss += a.friction_loss_j;
        }
        let x = reference.state;
        let loss = smooth_loss + impact_loss;
        let com = errors.pose(c, s, x, initial - loss)?;
        check("integrated slip (m)", slip - reference.distance, 1e-9)?;
        check(
            "integrated friction loss (J)",
            smooth_loss - reference.loss,
            1e-9,
        )?;
        let orientation = DQuat::from_array(s.foot.orientation);
        let vertical = orientation * DVec3::Z;
        let roll = (-vertical.dot(c.lateral())).atan2(vertical.z);
        let mut frame = Frame::new(ns, s, h, support, 0., 0.);
        frame.axis = (orientation * DVec3::Y).into();
        samples.push(Tick {
            frame,
            roll_rad: roll,
            expected_roll_rad: x.q.z,
            expected_gaps_m: x.gaps(),
            com_m: com.into(),
            expected_com_m: c.world(x.q.x, x.q.y).into(),
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: reference.distance,
            cumulative_loss_j: loss,
            cumulative_friction_loss_j: smooth_loss,
        });
        prev = s;
    }
    let first = stop.ok_or("contact did not stop sliding")?;
    let (time, distance) = reference.stop.ok_or("missing reference stop")?;
    if time > (first as f64 * 1e-9) + 1e-12
        || time < (first - c.step()) as f64 * 1e-9 - 1e-12
        || returns.len() != usize::from(c.mu > LIMIT)
    {
        return Err("incorrect stop interval or return count".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: END,
        speed_m_s: c.speed,
        yaw_rad: c.yaw,
        friction: c.mu,
        tip_threshold: LIMIT,
        initial_com_height_m: H,
        foot_mass_kg: MF,
        shank_mass_kg: ML,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., A],
        shank_anchor_local_m: [0., 0., -B],
        sole_local_m: SOLE,
        axis: c.lateral().into(),
        gravity_m_s2: G,
        restitution: 0.,
        expected_stop_time_s: time,
        expected_stop_distance_m: distance,
        first_stuck_tick_ns: first,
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
