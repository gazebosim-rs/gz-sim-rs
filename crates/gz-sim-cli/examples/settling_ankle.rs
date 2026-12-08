// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Follow an unpowered sideways slide through alternating corner pairs,
//! finite-time rest and a fresh impulse. All impact times in the report
//! use the simulation clock, including the restart.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PlaneSpec, RotationSpec,
    Shape,
};
use gz_physics_multifidelity::{
    AnkleSupport, BoxPlaneImpact, IsotropicFriction, MaterialLinkMotion, MovingAnkleSequence,
    MovingAnkleStep, MultiFidelityBackend, Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};
#[path = "stance_ankle/common.rs"]
mod common;
use common::*;
#[path = "lateral_ankle/fixture.rs"]
mod fixture;
use fixture::*;
#[path = "lateral_ankle/measure.rs"]
mod measure;
#[path = "lateral_ankle/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "settling_ankle/tests.rs"]
mod tests;
use measure::{Errors, Landing, Load};
use reference::{H, IF, IL, LIMIT, M, MF, ML, Reference, State, W};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
#[path = "settling_ankle/receipt.rs"]
mod receipt;
#[path = "settling_ankle/train.rs"]
mod train;
use receipt::{Settlement, Tail};
use train::{Oracle, RATIO};
const END: u64 = 2_800_000_000;
fn grid(step_us: u64) -> [Case; 6] {
    [
        ("low_grip", 0.16, 0.4, 0.),
        ("above_limit", 0.45, 0.4, 0.),
        ("above_limit_reverse", 0.45, -0.4, 0.),
        ("above_limit_yaw", 0.45, 0.4, 0.43),
        ("lighter_push", 0.45, 0.25, 0.),
        ("intermediate_grip", 0.34, 0.4, 0.),
    ]
    .map(|(name, mu, speed, yaw)| Case {
        name,
        step_us,
        mu,
        speed,
        yaw,
    })
}
fn restart() -> Case {
    Case {
        name: "restart",
        ..grid(10_000)[1]
    }
}
fn cases() -> impl Iterator<Item = Case> {
    [2000, 10_000, 50_000, 200_000]
        .into_iter()
        .flat_map(grid)
        .chain([restart()])
}
#[path = "settling_ankle/player.rs"]
mod player;
type StepReport = MovingAnkleSequence;
impl Case {
    fn solve(
        self,
        solver: &mut MultiFidelityBackend,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> std::result::Result<StepReport, gz_physics::PhysicsError> {
        solver.step_moving_ankle_sequence(joint, plane, dt)
    }
}

impl player::Player {
    pub fn push(&mut self, c: Case) -> Result<()> {
        let mut be = self
            .sim
            .world_mut()
            .resource_mut::<gz_physics::PhysicsBackend>();
        let solver = be
            .downcast_mut::<MultiFidelityBackend>()
            .ok_or("missing moving ankle backend")?;
        for (id, m) in [(self.body, MF), (self.leg, ML)] {
            solver.apply_impulse(id, (m * c.speed * c.lateral()).into(), [0.; 3])?;
        }
        Ok(())
    }
}
#[cfg(test)]
impl Scene {
    fn sequence(&mut self, c: Case) -> Result<MovingAnkleSequence> {
        Ok(self.world.step_moving_ankle_sequence(
            self.joint,
            self.plane,
            Duration::from_nanos(c.step()),
        )?)
    }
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
    impact_loss_j: f64,
    cumulative_impact_loss_j: f64,
    total_ground_impulse_ns: [f64; 3],
    corner_impulses_ns: [f64; 4],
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
    impact_ratio: f64,
    #[serde(flatten)]
    settlement: Settlement,
    restart: Option<Restart>,
    returns: Vec<Landing>,
    errors: Errors,
    samples: Vec<Tick>,
}
#[derive(Serialize)]
struct Restart {
    time_s: f64,
    speed_m_s: f64,
    #[serde(flatten)]
    settlement: Settlement,
}
fn trial(initial: Case) -> Result<Trial> {
    let mut c = initial;
    let mut scene = player::Player::new(c)?;
    let mut oracle = Oracle::new(c, 0.);
    let mut errors = Errors::default();
    let mut prev = scene.read()?;
    let mut slip = 0.;
    let mut prior_slip = 0.;
    let mut smooth_loss = 0.;
    let mut impact_loss = 0.;
    let mut stop = None;
    let mut predicted_stop = None;
    let mut returns = Vec::new();
    let mut samples = Vec::new();
    let mut settlement = Settlement::default();
    let mut second = None;
    let mut energy = oracle.model.state.energy();
    let end = if c.step_us == 10_000 && matches!(c.name, "restart" | "low_grip" | "above_limit") {
        END * 2
    } else {
        END
    };
    for ns in (0..=end).step_by(c.step() as usize) {
        if ns == END + c.step() && c.name == "restart" {
            settlement.require_rest(c)?;
            c.speed = -c.speed;
            scene.push(c)?;
            prev = scene.read()?;
            energy += 0.5 * M * c.speed.powi(2);
            prior_slip = oracle.model.distance;
            oracle = Oracle::new(c, oracle.model.state.q.x);
            second = Some(Restart {
                time_s: END as f64 * 1e-9,
                speed_m_s: c.speed,
                settlement: Default::default(),
            });
        }
        let h = if ns == 0 {
            MovingAnkleSequence::default()
        } else {
            scene.advance().map_err(|e| format!("at {ns} ns: {e}"))?
        };
        let s = scene.read()?;
        let mut support = None;
        let mut strike = 0.;
        if ns > 0 {
            let events = oracle.advance(c, ns)?;
            let result = match &mut second {
                Some(k) => &mut k.settlement,
                None => &mut settlement,
            };
            strike = result
                .validate(c, ns, &h, &events, &mut returns)
                .map_err(|e| format!("at {ns} ns: {e}"))?;
            let a = h.support.ok_or("no lateral support")?;
            if !scene
                .backend()?
                .normal_reaction_on(scene.body, scene.plane)?
                .is_some_and(|r| r.loaded_at_end)
            {
                return Err("lost support".into());
            }
            if a.sticking && stop.is_none() {
                stop = Some(ns);
                predicted_stop = oracle.model.stop;
            }
            check(
                "combined normal reaction (N s)",
                s.normal - h.total_ground_impulse_ns[2],
                1e-9,
            )?;
            errors.balance(
                c,
                h.total_ground_impulse_ns.into(),
                h.mean_hinge_force_n,
                prev,
                s,
            )?;
            support = Some(
                errors
                    .load(c, a, &oracle.model)
                    .map_err(|e| format!("at {ns} ns smooth {e}"))?,
            );
            slip += a.slip_distance_m;
            smooth_loss += a.friction_loss_j;
            impact_loss += h.impact_loss_j;
            if ns == c.step() {
                // One ordinary single-strike step is also valid at the start.
                let mut old = Scene::new(c)?;
                let first = old.advance(c, ns)?;
                let state = old.read()?;
                errors.momentum(c, first, prev, state)?;
                errors.pose(
                    c,
                    state,
                    oracle.model.state,
                    energy - smooth_loss - impact_loss,
                )?;
            }
        }
        let x = oracle.model.state;
        let loss = smooth_loss + impact_loss;
        let com = errors.pose(c, s, x, energy - loss)?;
        let expected = prior_slip + oracle.model.distance;
        check("integrated slip (m)", slip - expected, 1e-9)?;
        let q = DQuat::from_array(s.foot.orientation);
        let vertical = q * DVec3::Z;
        let mut frame = Frame::new(ns, s, MovingAnkleStep::default(), support, 0., 0.);
        frame.axis = (q * DVec3::Y).into();
        frame.strike_impulse_ns = strike;
        frame.mean_hinge_force_n = h.mean_hinge_force_n;
        samples.push(Tick {
            frame,
            roll_rad: (-vertical.dot(c.lateral())).atan2(vertical.z),
            expected_roll_rad: x.q.z,
            com_m: com.into(),
            expected_com_m: c.world(x.q.x, x.q.y).into(),
            expected_gaps_m: x.gaps(),
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected,
            cumulative_loss_j: loss,
            cumulative_friction_loss_j: smooth_loss,
            impact_loss_j: h.impact_loss_j,
            cumulative_impact_loss_j: impact_loss,
            total_ground_impulse_ns: h.total_ground_impulse_ns,
            corner_impulses_ns: h.corner_impulses_ns,
        });
        prev = s;
    }
    settlement.require_rest(c)?;
    if let Some(k) = &second {
        k.settlement.require_rest(c)?;
    }
    let first = stop.ok_or("did not stop sliding")?;
    let (time, distance) = predicted_stop.ok_or("missing reference stop")?;
    if time > first as f64 * 1e-9 + 1e-12 || time < (first - c.step()) as f64 * 1e-9 - 1e-12 {
        return Err("incorrect stop interval".into());
    }
    check(
        "resting energy (J)",
        energy - smooth_loss - impact_loss - M * G * H,
        1e-9,
    )?;
    let c = initial;
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: end,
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
        impact_ratio: RATIO,
        settlement,
        restart: second,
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
    write_report(&mut std::io::stdout().lock(), cases())
}
