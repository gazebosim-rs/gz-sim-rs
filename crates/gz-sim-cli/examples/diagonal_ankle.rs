// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Flat diagonal braking on the simulator clock. The ideal brake fixes
//! relative pitch and does no work. For comparison a freely turning axis
//! through the shank COM requires no pitch torque to stay upright.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PhysicsError, PlaneSpec,
    RotationSpec, Shape,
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
#[path = "lateral_ankle/load.rs"]
mod load;
use load::Load;
#[path = "settling_ankle/player.rs"]
mod player;
use player::Player;
#[path = "diagonal_ankle/analysis.rs"]
mod analysis;
use analysis::{Errors, Sliding};
#[cfg(test)]
#[path = "diagonal_ankle/tests.rs"]
mod tests;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const MF: f64 = 2.;
const ML: f64 = 6.;
const M: f64 = MF + ML;
const W: f64 = FOOT[1];
const END: u64 = 500_000_000;
const CLOCKS: [u64; 4] = [2000, 10_000, 50_000, 100_000];

#[derive(Debug, Clone, Copy)]
struct Case {
    name: &'static str,
    step_us: u64,
    local: DVec3,
    yaw: f64,
    mu: f64,
    braked: bool,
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
        if self.braked { A } else { B }
    }
    fn leg_arm(self) -> f64 {
        if self.braked { B } else { 0. }
    }
    fn leg_z(self) -> f64 {
        HZ + self.foot_arm() + self.leg_arm()
    }
    fn height(self) -> f64 {
        (MF * HZ + ML * self.leg_z()) / M
    }
    fn threshold(self) -> f64 {
        let u = self.local.normalize().abs();
        (HX / u.x).min(W / u.y) / self.height()
    }
    fn solve(
        self,
        solver: &mut MultiFidelityBackend,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> std::result::Result<StepReport, PhysicsError> {
        if self.braked {
            let h = solver.step_braked_ankle_plane(joint, plane, dt)?;
            Ok(StepReport {
                support: h.support,
                pin: h.mean_hinge_force_n,
                brake: h.mean_brake_torque_nm,
            })
        } else {
            let h = solver.step_moving_ankle_sequence(joint, plane, dt)?;
            if !h.impacts.is_empty()
                || h.airborne_duration_s != 0.
                || !h.liftoff_times_s.is_empty()
                || h.motor_work_j != 0.
                || h.tail.is_some()
                || h.settled_time_s.is_some()
            {
                return Err(PhysicsError::InvalidValue);
            }
            let support = if dt.is_zero() {
                AnkleSupport::default()
            } else {
                h.support.ok_or(PhysicsError::InvalidValue)?
            };
            Ok(StepReport {
                support,
                pin: h.mean_hinge_force_n,
                brake: 0.,
            })
        }
    }
}
#[derive(Default, Debug, Clone, Copy, PartialEq)]
struct StepReport {
    support: AnkleSupport,
    pin: [f64; 3],
    brake: f64,
}
impl Scene {
    fn new(c: Case) -> Result<Self> {
        let rot = c.rotation();
        let v = (rot * c.local).to_array();
        if c.braked {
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
fn grid(step_us: u64) -> [Case; 10] {
    let x = Case {
        name: "four_corner",
        step_us,
        local: DVec3::new(0.48, 0.36, 0.),
        yaw: 0.,
        mu: 0.16,
        braked: true,
    };
    let three = Case {
        name: "three_corner",
        mu: 0.32,
        ..x
    };
    let edge = Case {
        name: "edge_limit",
        mu: x.threshold(),
        ..x
    };
    let corner = Case {
        name: "corner_limit",
        local: 0.6 * DVec3::new(HX, W, 0.).normalize(),
        ..x
    };
    [
        x,
        three,
        edge,
        Case {
            mu: corner.threshold(),
            ..corner
        },
        Case {
            name: "reverse_x",
            local: DVec3::new(-0.48, 0.36, 0.),
            ..three
        },
        Case {
            name: "reverse_y",
            local: DVec3::new(0.48, -0.36, 0.),
            ..three
        },
        Case {
            name: "reverse_xy",
            local: -x.local,
            ..three
        },
        Case {
            name: "yawed",
            yaw: 0.43,
            ..three
        },
        Case {
            name: "yawed_edge",
            yaw: 0.43,
            ..edge
        },
        Case {
            name: "free_at_com",
            yaw: 0.43,
            braked: false,
            ..three
        },
    ]
}

#[derive(Serialize)]
struct Tick {
    #[serde(flatten)]
    frame: Frame<Load>,
    com_m: [f64; 3],
    expected_com_m: [f64; 3],
    expected_velocity_m_s: [f64; 3],
    expected_mean_hinge_force_n: [f64; 3],
    mean_brake_torque_nm: f64,
    expected_mean_brake_torque_nm: f64,
    cumulative_slip_m: f64,
    expected_cumulative_slip_m: f64,
    cumulative_loss_j: f64,
}
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    braked: bool,
    speed_m_s: f64,
    velocity_m_s: [f64; 3],
    local_velocity_m_s: [f64; 3],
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
    sliding_center_local_m: [f64; 3],
    expected_sliding_forces_n: [f64; 4],
    expected_stop_time_s: f64,
    expected_stop_distance_m: f64,
    first_stuck_tick_ns: u64,
    errors: Errors,
    samples: Vec<Tick>,
}

fn trial(c: Case) -> Result<Trial> {
    let mut p = Player::new(c)?;
    let r = Sliding::new(c)?;
    let mut samples = Vec::new();
    let mut errors = Errors::default();
    let mut prev = p.read()?;
    let mut first = None;
    let mut slip = 0.;
    let mut loss = 0.;
    for ns in (0..=END).step_by(c.step() as usize) {
        let h = if ns == 0 {
            StepReport::default()
        } else {
            p.advance()?
        };
        let s = p.read()?;
        let expected = r.at(c, ns);
        let support = if ns == 0 {
            None
        } else {
            if !p
                .backend()?
                .normal_reaction_on(p.body, p.plane)?
                .is_some_and(|n| n.loaded_at_end)
            {
                return Err("lost support".into());
            }
            if h.support.sticking {
                first.get_or_insert(ns);
            }
            slip += h.support.slip_distance_m;
            loss += h.support.friction_loss_j;
            Some(errors.load(c, h, prev, s, &expected)?)
        };
        let com = errors.motion(c, s, &expected, slip, loss)?;
        if ns == c.step() && !c.braked {
            // The older single-contact entry point must agree for this
            // strictly flat interval, including its absence of impacts.
            let mut single = Scene::new(c)?;
            let q = single.advance(c, ns)?;
            if let Some(hit) = q.strike.impact {
                return Err(
                    format!("unexpected strike at {} s", Impact::new(hit, 0).time_s).into(),
                );
            }
            if q.support != Some(h.support)
                || q.mean_hinge_force_n != h.pin
                || single.read()?.foot != s.foot
            {
                return Err("single and sequence solvers disagree".into());
            }
        }
        let mut frame = Frame::new(ns, s, MovingAnkleStep::default(), support, 0., 0.);
        frame.axis = (c.rotation() * DVec3::Y).into();
        frame.anchor_m = (DVec3::from(s.leg.position) - c.leg_arm() * DVec3::Z).into();
        frame.mean_hinge_force_n = h.pin;
        samples.push(Tick {
            frame,
            com_m: com.into(),
            expected_com_m: (expected.position + c.height() * DVec3::Z).into(),
            expected_velocity_m_s: expected.velocity.into(),
            expected_mean_hinge_force_n: expected.pin.into(),
            mean_brake_torque_nm: h.brake,
            expected_mean_brake_torque_nm: expected.brake,
            cumulative_slip_m: slip,
            expected_cumulative_slip_m: expected.distance,
            cumulative_loss_j: loss,
        });
        prev = s;
    }
    let stop = first.ok_or("did not stop in the observation window")?;
    if r.stop > (stop as f64) * 1e-9 + 1e-12 || r.stop <= ((stop - c.step()) as f64) * 1e-9 - 1e-12
    {
        return Err("wrong stop tick".into());
    }
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        duration_ns: END,
        braked: c.braked,
        speed_m_s: c.local.length(),
        velocity_m_s: (c.rotation() * c.local).into(),
        local_velocity_m_s: c.local.into(),
        yaw_rad: c.yaw,
        friction: c.mu,
        tip_threshold: c.threshold(),
        initial_com_height_m: c.height(),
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
        sliding_center_local_m: r.offset.into(),
        expected_sliding_forces_n: r.forces,
        expected_stop_time_s: r.stop,
        expected_stop_distance_m: r.stop * c.local.length() * 0.5,
        first_stuck_tick_ns: stop,
        errors,
        samples,
    })
}

#[derive(Serialize)]
struct Rejection {
    case: &'static str,
    friction: f64,
    tip_threshold: f64,
    step_us: u64,
}
fn reject(c: Case) -> Result<Rejection> {
    let mut s = Scene::new(c)?;
    let before = s.read()?;
    let result = s
        .world
        .step_braked_ankle_plane(s.joint, s.plane, Duration::from_nanos(c.step()));
    let after = s.read()?;
    if !matches!(result, Err(PhysicsError::Unsupported { .. }))
        || before.foot != after.foot
        || before.leg != after.leg
        || before.normal != after.normal
        || before.joint != after.joint
    {
        return Err("outside-sole load was accepted or changed the state".into());
    }
    Ok(Rejection {
        case: c.name,
        friction: c.mu,
        tip_threshold: c.threshold(),
        step_us: c.step_us,
    })
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
    rejected: Vec<Rejection>,
}
fn write_report(out: &mut dyn Write, cases: impl Iterator<Item = Case>) -> Result<()> {
    let trials = cases
        .map(|c| trial(c).map_err(|e| format!("{c:?}: {e}")))
        .collect::<std::result::Result<Vec<_>, _>>()?;
    let mut rejected = Vec::new();
    for step in CLOCKS {
        for c in &grid(step)[2..4] {
            rejected.push(reject(Case {
                mu: c.mu + 1e-7,
                ..*c
            })?);
        }
    }
    serde_json::to_writer(
        &mut *out,
        &Report {
            plane_z_m: 0.,
            trials,
            rejected,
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
