// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Common two-link drop fixture, frame recorder and balance checks.
pub(super) use glam::{DQuat, DVec3};
pub(super) use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, PlaneSpec, RotationSpec, Shape,
};
pub(super) use gz_physics_multifidelity::{
    BoxPlaneImpact, HingedBoxStep, IsotropicFriction, MaterialLinkMotion, MovingAnkleStep,
    MultiFidelityBackend, Restitution,
};
pub(super) use serde::Serialize;
pub(super) use std::{error::Error, time::Duration};
#[path = "metrics.rs"]
mod metrics;
#[path = "reference.rs"]
pub(super) mod reference;
pub(super) use metrics::{Errors, check};
pub(super) use reference::{Link, Reference};
pub(super) type Result<T> = std::result::Result<T, Box<dyn Error>>;
pub(super) const E: f64 = 0.65;
pub(super) const G: DVec3 = DVec3::new(0., 0., -9.81);
pub(super) const FOOT_PIVOT: DVec3 = DVec3::new(-0.085, 0., 0.045);
pub(super) const SHANK_PIVOT: DVec3 = DVec3::new(0., 0., -0.20);
pub(super) const CORNER: DVec3 = DVec3::new(0.12, -0.06, -0.03);
#[derive(Debug, Clone, Copy)]
pub(super) struct Case {
    pub name: &'static str,
    pub step_us: u64,
    pub shank_mass: f64,
    pub axis: DVec3,
    pub hit_ns: u64,
    pub contact_velocity: DVec3,
    pub rate: f64,
    pub roll: f64,
    pub pitch: f64,
    pub foot_pivot: DVec3,
    pub yaw: f64,
}
pub(super) const SHANK: Case = Case {
    name: "shank",
    step_us: 2000,
    shank_mass: 3.,
    axis: DVec3::Y,
    hit_ns: 20_000_000,
    contact_velocity: DVec3::new(0.4, 0., -1.8),
    rate: 0.,
    roll: 0.5,
    pitch: 0.6,
    foot_pivot: FOOT_PIVOT,
    yaw: 0.,
};
impl Case {
    pub(super) fn step_ns(self) -> u64 {
        self.step_us * 1000
    }
    pub(super) fn end_ns(self) -> u64 {
        if self.hit_ns == 0 {
            20_000_000
        } else {
            44_000_000
        }
    }
    pub(super) fn lands(self, ns: u64) -> bool {
        ns == self.hit_ns.div_ceil(self.step_ns()).max(1) * self.step_ns()
    }
}

#[derive(Clone, Copy)]
pub(super) struct State {
    pub x: DVec3,
    pub q: DQuat,
    pub v: DVec3,
    pub w: DVec3,
}
impl From<BodyState> for State {
    fn from(s: BodyState) -> Self {
        Self {
            x: s.position.into(),
            q: DQuat::from_array(s.orientation),
            v: s.velocity.into(),
            w: s.angular_velocity.into(),
        }
    }
}
#[derive(Serialize, Clone, Copy)]
pub(super) struct Sample {
    pub position_m: [f64; 3],
    pub orientation_xyzw: [f64; 4],
    pub velocity_m_s: [f64; 3],
    pub angular_velocity_rad_s: [f64; 3],
    pub corner_m: [f64; 3],
    pub normal_impulse_ns: f64,
}
impl Sample {
    pub(super) fn new(s: State, l: Link, j: f64) -> Self {
        let corner = if l.pivot != SHANK_PIVOT {
            CORNER
        } else {
            -l.half
        };
        Self {
            position_m: s.x.into(),
            orientation_xyzw: s.q.to_array(),
            velocity_m_s: s.v.into(),
            angular_velocity_rad_s: s.w.into(),
            corner_m: (s.x + s.q * corner).into(),
            normal_impulse_ns: j,
        }
    }
}
#[derive(Serialize)]
pub(super) struct Frame {
    pub time_ns: u64,
    pub foot: Sample,
    pub shank: Sample,
    pub anchor_m: [f64; 3],
    pub axis: [f64; 3],
    pub angle_rad: f64,
    pub rate_rad_s: f64,
    pub average_ground_force_n: f64,
    pub mean_hinge_force_n: [f64; 3],
    pub free: Option<Sample>,
    pub free_shank: Option<Sample>,
}
#[derive(Serialize, Clone, Copy)]
pub(super) struct Impact {
    pub time_s: f64,
    pub point_m: [f64; 3],
    pub effective_mass_kg: f64,
    pub normal_impulse_ns: f64,
    pub angular_impulse_nms: [f64; 3],
    pub incoming_speed_m_s: f64,
    pub outgoing_speed_m_s: f64,
}
#[derive(Serialize)]
pub(super) struct Landing {
    pub resolved_impact: Impact,
    pub hinge_impulse_ns: [f64; 3],
    pub hinge_angular_impulse_nms: [f64; 3],
    pub incoming_rate_rad_s: f64,
    pub outgoing_rate_rad_s: f64,
    pub average_ground_force_n: f64,
    pub impact_equivalent_force_n: [f64; 3],
    pub impact_equivalent_couple_nm: [f64; 3],
}
pub(super) struct Scene {
    pub world: MultiFidelityBackend,
    pub plane: BodyId,
    pub body: BodyId,
}
impl Scene {
    pub(super) fn with_materials(l: Link, t: f64, foot: f64, plane: f64) -> Result<Self> {
        let mut world = MultiFidelityBackend::new(G.into())?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            IsotropicFriction::new(plane)?,
        )?;
        let body = Self::spawn(&mut world, l, t, foot)?;
        Ok(Self { world, body, plane })
    }
    fn spawn(world: &mut MultiFidelityBackend, l: Link, t: f64, mu: f64) -> Result<BodyId> {
        let s = l.drift(t);
        let id = world.spawn_material_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: l.half.into(),
                },
                mass: Some(l.mass),
                position: s.x.into(),
                velocity: s.v.into(),
            },
            RotationSpec {
                orientation: s.q.to_array(),
                angular_velocity: s.w.into(),
            },
            None,
            MaterialLinkMotion::Ordinary,
            IsotropicFriction::new(mu)?,
        )?;
        world.set_initial_restitution(id, Restitution::new(E)?)?;
        Ok(id)
    }
    pub(super) fn ankle(r: &Reference, foot: f64, plane: f64) -> Result<(Self, BodyId, JointId)> {
        let t = -r.hit.time_s;
        let mut s = Self::with_materials(r.foot, t, foot, plane)?;
        let shank = Self::spawn(&mut s.world, r.shank, t, 0.)?;
        let anchor = r.shank.drift(t).x + SHANK_PIVOT;
        let j = s
            .world
            .add_revolute(shank, s.body, anchor.into(), r.c.axis.into())?;
        Ok((s, shank, j))
    }
    pub(super) fn state(&self, id: BodyId) -> Result<State> {
        Ok(self.world.state(id).ok_or("missing limb")?.into())
    }
    pub(super) fn reaction(&self, body: BodyId, expected: f64) -> Result<f64> {
        let read = |a, b| -> Result<DVec3> {
            Ok(self
                .world
                .normal_reaction_on(a, b)?
                .ok_or("missing reaction")?
                .impulse
                .into())
        };
        let up = read(body, self.plane)?;
        check(
            "ground reaction (N s)",
            up.distance(expected * DVec3::Z),
            1e-9,
        )?;
        check(
            "opposite plane reaction (N s)",
            (up + read(self.plane, body)?).length(),
            1e-9,
        )?;
        Ok(up.z)
    }
}

pub(super) struct Run {
    pub landing: Landing,
    pub errors: Errors,
    pub samples: Vec<Frame>,
}

pub(super) fn record(
    r: &Reference,
    (mut pair, shank, joint): (Scene, BodyId, JointId),
    mut observe: impl FnMut(u64, MovingAnkleStep) -> Result<()>,
) -> Result<Run> {
    let c = r.c;
    let mut landing = None;
    let mut errors = Errors::default();
    let mut samples = Vec::new();
    let dt = Duration::from_micros(c.step_us);
    for tick in 0..=c.end_ns() / c.step_ns() {
        let ns = tick * c.step_ns();
        let expected = if c.lands(ns) {
            r.hit.normal_impulse_ns
        } else {
            0.
        };
        let mut mean_hinge_force_n = [0.; 3];
        if tick > 0 {
            let before = pair.state(shank)?.v;
            let step = pair.world.step_moving_ankle_plane(joint, pair.plane, dt)?;
            observe(ns, step)?;
            mean_hinge_force_n = step.mean_hinge_force_n;
            let seconds = dt.as_secs_f64();
            let shank_balance = r.shank.mass * (G + (before - pair.state(shank)?.v) / seconds);
            let residual = DVec3::from(mean_hinge_force_n).distance(shank_balance);
            check("mean force from shank momentum (N)", residual, 1e-7)?;
            errors.max_mean_force_error_n = errors.max_mean_force_error_n.max(residual);
            // With zero incoming spin and contact at the right endpoint,
            // the entire force integral is the analytically known jump.
            if ns == c.hit_ns {
                check(
                    "mean force from the constraints (N)",
                    DVec3::from(mean_hinge_force_n).distance(r.hinge / seconds),
                    1e-7,
                )?;
            }
            if let Some(h) = r.event(ns, step.strike)? {
                landing = Some(h);
            }
        }
        let j = pair.reaction(pair.body, expected)?;
        let average = j / dt.as_secs_f64();
        check(
            "mean ground force (N)",
            average - expected / dt.as_secs_f64(),
            1e-6,
        )?;
        let a = pair.state(pair.body)?;
        let b = pair.state(shank)?;
        let joint_state = pair.world.joint_state(joint).ok_or("missing ankle")?;
        errors.observe(r, ns, a, b, joint_state)?;
        samples.push(Frame {
            time_ns: ns,
            foot: Sample::new(a, r.foot, j),
            shank: Sample::new(b, r.shank, pair.reaction(shank, 0.)?),
            anchor_m: (b.x + b.q * SHANK_PIVOT).into(),
            axis: (b.q * c.axis).into(),
            angle_rad: joint_state.position,
            rate_rad_s: joint_state.velocity,
            average_ground_force_n: average,
            mean_hinge_force_n,
            free: None,
            free_shank: None,
        });
    }
    Ok(Run {
        landing: landing.ok_or("missing coupled strike")?,
        errors,
        samples,
    })
}

#[derive(Serialize)]
pub(super) struct Fixture {
    case: &'static str,
    step_us: u64,
    impact_ns: u64,
    duration_ns: u64,
    restitution: f64,
    gravity_m_s2: f64,
    foot_mass_kg: f64,
    shank_mass_kg: f64,
    foot_half_extents_m: [f64; 3],
    shank_half_extents_m: [f64; 3],
    foot_anchor_local_m: [f64; 3],
    shank_anchor_local_m: [f64; 3],
    corner_local_m: [f64; 3],
}
impl Fixture {
    pub fn new(r: &Reference) -> Self {
        let c = r.c;
        Self {
            case: c.name,
            step_us: c.step_us,
            impact_ns: c.hit_ns,
            duration_ns: c.end_ns(),
            restitution: E,
            gravity_m_s2: -G.z,
            foot_mass_kg: r.foot.mass,
            shank_mass_kg: r.shank.mass,
            foot_half_extents_m: r.foot.half.into(),
            shank_half_extents_m: r.shank.half.into(),
            foot_anchor_local_m: r.foot.pivot.into(),
            shank_anchor_local_m: SHANK_PIVOT.into(),
            corner_local_m: CORNER.into(),
        }
    }
}
