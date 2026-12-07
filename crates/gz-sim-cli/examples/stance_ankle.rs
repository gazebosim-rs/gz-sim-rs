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
const G: f64 = 9.81;
const SPEED: f64 = 1.8;
const HX: f64 = 0.12;
const HZ: f64 = 0.03;
const LX: f64 = 0.03;
const LZ: f64 = 0.155;
const A: f64 = 0.045;
const B: f64 = 0.20;
const FOOT: [f64; 3] = [HX, 0.06, HZ];
const LEG: [f64; 3] = [LX, 0.028, LZ];
const SOLE: [[f64; 3]; 4] = [
    [-HX, -0.06, -HZ],
    [HX, -0.06, -HZ],
    [-HX, 0.06, -HZ],
    [HX, 0.06, -HZ],
];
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

struct Scene {
    world: MultiFidelityBackend,
    body: BodyId,
    leg: BodyId,
    plane: BodyId,
    joint: JointId,
}
impl Scene {
    fn new(c: Case) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., 0., -G])?;
        let mu = IsotropicFriction::new(0.)?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            mu,
        )?;
        let s = Planar::flight(-(c.hit as f64) * 1e-9);
        let mut spawn = |half_extents, mass, z| {
            world.spawn_material_link(
                BodySpec {
                    shape: Shape::Box { half_extents },
                    mass: Some(mass),
                    position: [0., 0., z],
                    velocity: [0., 0., s.vf.y],
                },
                RotationSpec {
                    orientation: DQuat::IDENTITY.to_array(),
                    angular_velocity: [0.; 3],
                },
                None,
                MaterialLinkMotion::Ordinary,
                mu,
            )
        };
        let body = spawn(FOOT, 2., s.f.y)?;
        let leg = spawn(LEG, 6., s.l.y)?;
        world.set_initial_restitution(body, Restitution::new(0.)?)?;
        let joint = world.add_revolute(leg, body, [0., 0., s.f.y + A], DVec3::Y.into())?;
        Ok(Self {
            world,
            body,
            leg,
            plane,
            joint,
        })
    }
    fn advance(&mut self, c: Case, ns: u64) -> Result<MovingAnkleStep> {
        if ns == 0 {
            return Ok(MovingAnkleStep::default());
        }
        if c.effort(ns) != 0. {
            self.world.add_joint_effort(self.joint, c.effort(ns))?;
        }
        Ok(self.world.step_moving_ankle_plane(
            self.joint,
            self.plane,
            Duration::from_micros(c.step_us),
        )?)
    }
    fn read(&self) -> Result<Observation> {
        let reaction = |a, b| -> Result<DVec3> {
            Ok(self
                .world
                .normal_reaction_on(a, b)?
                .ok_or("missing measured load")?
                .impulse
                .into())
        };
        let up = reaction(self.body, self.plane)?;
        check(
            "shank ground load (N s)",
            reaction(self.leg, self.plane)?.length(),
            1e-10,
        )?;
        check(
            "horizontal sliding reaction (N s)",
            up.truncate().length(),
            1e-10,
        )?;
        check(
            "opposite reaction (N s)",
            (up + reaction(self.plane, self.body)?).length(),
            1e-9,
        )?;
        Ok(Observation {
            foot: self.world.state(self.body).ok_or("missing foot")?,
            leg: self.world.state(self.leg).ok_or("missing shank")?,
            joint: self.world.joint_state(self.joint).ok_or("missing ankle")?,
            normal: up.z,
        })
    }
}
#[derive(Clone, Copy)]
struct Observation {
    foot: BodyState,
    leg: BodyState,
    joint: JointState,
    normal: f64,
}
#[derive(Serialize)]
struct Sample {
    position_m: [f64; 3],
    orientation_xyzw: [f64; 4],
    velocity_m_s: [f64; 3],
    angular_velocity_rad_s: [f64; 3],
    normal_impulse_ns: f64,
}
impl Sample {
    fn new(s: BodyState, j: f64) -> Self {
        Self {
            position_m: s.position,
            orientation_xyzw: s.orientation,
            velocity_m_s: s.velocity,
            angular_velocity_rad_s: s.angular_velocity,
            normal_impulse_ns: j,
        }
    }
}
#[derive(Clone, Copy, Serialize)]
struct Impact {
    time_s: f64,
    point_m: [f64; 3],
    normal_impulse_ns: f64,
    angular_impulse_nms: [f64; 3],
    effective_mass_kg: f64,
    incoming_speed_m_s: f64,
    outgoing_speed_m_s: f64,
}
impl Impact {
    fn new(h: BoxPlaneImpact, start: u64) -> Self {
        Self {
            time_s: start as f64 * 1e-9 + h.time_s,
            point_m: h.point_m,
            normal_impulse_ns: h.normal_impulse_ns,
            angular_impulse_nms: h.angular_impulse_nms,
            effective_mass_kg: h.effective_mass_kg,
            incoming_speed_m_s: h.incoming_speed_m_s,
            outgoing_speed_m_s: h.outgoing_speed_m_s,
        }
    }
}
#[derive(Serialize)]
struct Support {
    duration_s: f64,
    normal_impulse_ns: f64,
    corner_impulses_ns: [f64; 4],
    corner_forces_n: [f64; 4],
    center_of_pressure_m: [f64; 3],
    motor_work_j: f64,
}
impl From<AnkleSupport> for Support {
    fn from(a: AnkleSupport) -> Self {
        Self {
            duration_s: a.duration_s,
            normal_impulse_ns: a.normal_impulse_ns,
            corner_impulses_ns: a.corner_impulses_ns,
            corner_forces_n: a.corner_forces_n,
            center_of_pressure_m: a.center_of_pressure_m,
            motor_work_j: a.motor_work_j,
        }
    }
}
#[derive(Serialize)]
struct Frame {
    time_ns: u64,
    foot: Sample,
    shank: Sample,
    angle_rad: f64,
    rate_rad_s: f64,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    torque_nm: f64,
    gaps_m: [f64; 4],
    strike_impulse_ns: f64,
    support: Option<Support>,
    mean_hinge_force_n: [f64; 3],
    cumulative_work_j: f64,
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
        if let Some(event) = metrics::strike(c, ns, h)? {
            strike = Some(event);
        }
        let support = h.support.map(Support::from);
        work += support.as_ref().map_or(0., |a| a.motor_work_j);
        errors.observe(c, ns, exact, s, work)?;
        errors.support(ns >= c.hit, support.as_ref(), duration, exact, torque)?;
        if ns > 0 {
            errors.balance(c, ns, previous, s, h)?;
        }
        let anchor =
            DVec3::from(s.leg.position) + DQuat::from_array(s.leg.orientation) * (-B * DVec3::Z);
        let gaps_m = SOLE.map(|x| {
            s.foot.position[2] + (DQuat::from_array(s.foot.orientation) * DVec3::from(x)).z
        });
        samples.push(Frame {
            time_ns: ns,
            foot: Sample::new(s.foot, s.normal),
            shank: Sample::new(s.leg, 0.),
            angle_rad: s.joint.position,
            rate_rad_s: s.joint.velocity,
            axis: DVec3::Y.into(),
            anchor_m: anchor.into(),
            torque_nm: torque,
            gaps_m,
            strike_impulse_ns: h.strike.impact.map_or(0., |i| i.normal_impulse_ns),
            support,
            mean_hinge_force_n: h.mean_hinge_force_n,
            cumulative_work_j: work,
        });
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
        shank_mass_kg: 6.,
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
