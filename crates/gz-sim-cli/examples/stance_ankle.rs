// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A centered ankle lands without bouncing. Hold at rest, then drive the
//! joint with a constant effort. Compare both links with an independent
//! constrained planar reference, including the motor work and support load.
//! Forces are instantaneous at tick end. Collision and support impulses are
//! separate integrals; dividing their sum by dt would give a tick mean.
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
const ML: f64 = 6.;
#[path = "stance_ankle/frictionless.rs"]
mod frictionless;
use common::*;
#[path = "stance_ankle/landing.rs"]
mod landing;
#[path = "stance_ankle/metrics.rs"]
mod metrics;
#[path = "stance_ankle/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "stance_ankle/tests.rs"]
mod tests;
use metrics::{Errors, check};
use reference::{Planar, threshold};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const SPEED: f64 = 1.8;
impl Planar {
    pub fn flight(t: f64) -> Self {
        let mut s = Self::rest();
        let z = -SPEED * t - 0.5 * G * t * t;
        s.f.y += z;
        s.l.y += z;
        s.vf.y = -SPEED - G * t;
        s.vl.y = s.vf.y;
        s
    }
}
const HIT: u64 = 20_000_000;
const COMMAND: u64 = 60_000_000;
const END: u64 = 120_000_000;
#[derive(Clone, Copy, Debug)]
struct Case {
    name: &'static str,
    step_us: u64,
    hit: u64,
    torque: f64,
}
impl Case {
    fn friction(self) -> f64 {
        0.
    }
    fn initial(self) -> Planar {
        Planar::flight(-(self.hit as f64) * 1e-9)
    }
    fn step(self) -> u64 {
        self.step_us * 1000
    }
    fn effort(self, end: u64) -> f64 {
        if end > COMMAND { self.torque } else { 0. }
    }
    fn lands(self, end: u64) -> bool {
        end >= self.hit && end - self.hit < self.step()
    }
}
fn grid(step_us: u64) -> [Case; 8] {
    let case = |name, torque| Case {
        name,
        step_us,
        hit: HIT,
        torque,
    };
    [
        case("hold", 0.),
        case("shift", 5.),
        case("heel_lift", 12.),
        case("toe_lift", -12.),
        case("below_threshold", threshold() - 0.01),
        case("above_threshold", threshold() + 0.01),
        Case {
            hit: HIT - 1,
            ..case("early", 0.)
        },
        Case {
            hit: HIT + 1,
            ..case("late", 0.)
        },
    ]
}

#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    impact_ns: u64,
    command_ns: u64,
    duration_ns: u64,
    torque_nm: f64,
    tip_threshold_nm: f64,
    foot_mass_kg: f64,
    shank_mass_kg: f64,
    foot_half_extents_m: [f64; 3],
    shank_half_extents_m: [f64; 3],
    foot_anchor_local_m: [f64; 3],
    shank_anchor_local_m: [f64; 3],
    sole_local_m: [[f64; 3]; 4],
    axis: [f64; 3],
    gravity_m_s2: f64,
    restitution: f64,
    resolved_impact: Impact,
    sole: [Impact; 4],
    errors: Errors,
    samples: Vec<Frame>,
}

fn trial(c: Case) -> Result<Trial> {
    let mut scene = Scene::new(c)?;
    let mut errors = Errors::default();
    let mut samples = Vec::new();
    let mut previous = scene.read()?;
    let mut exact = Planar::rest();
    let mut work = 0.;
    let mut strike = None;
    for tick in 0..=END / c.step() {
        let ns = tick * c.step();
        let h = scene
            .advance(c, ns)
            .map_err(|e| format!("at {ns} ns: {e}"))?;
        let s = scene.read()?;
        let torque = c.effort(ns);
        let duration = ns.saturating_sub(c.hit).min(c.step()) as f64 * 1e-9;
        if ns < c.hit {
            exact = Planar::flight((ns as f64 - c.hit as f64) * 1e-9);
        } else {
            if c.lands(ns) {
                exact = Planar::rest();
            }
            exact.advance(duration, torque, 10e-6);
        }
        if let Some(event) = landing::strike(c, ns, h)? {
            strike = Some(event);
        }
        let support = h.support.map(Support::from);
        work += support.as_ref().map_or(0., |a| a.motor_work_j);
        let energy = Planar::rest().energy() + if ns < c.hit { 4. * SPEED * SPEED } else { work };
        errors.observe(exact, s, work, torque * (exact.f.z - exact.l.z), energy)?;
        errors.support(
            ns >= c.hit,
            support.as_ref(),
            duration,
            exact,
            exact.forces(torque),
        )?;
        if ns > 0 {
            errors.balance(c, ns, previous, s, h)?;
        }
        samples.push(Frame::new(ns, s, h, support, torque, work));
        previous = s;
    }
    let (resolved_impact, sole) = strike.ok_or("missing landing")?;
    Ok(Trial {
        case: c.name,
        step_us: c.step_us,
        impact_ns: c.hit,
        command_ns: COMMAND,
        duration_ns: END,
        torque_nm: c.torque,
        tip_threshold_nm: threshold(),
        foot_mass_kg: 2.,
        shank_mass_kg: ML,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., A],
        shank_anchor_local_m: [0., 0., -B],
        sole_local_m: SOLE,
        axis: DVec3::Y.into(),
        gravity_m_s2: G,
        restitution: 0.,
        resolved_impact,
        sole,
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
