// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A floating shank and foot strike the floor. Compare the coupled jump
//! with six independent constraint equations and release at the same pose.
//! Each frame includes the full mean force on the foot over the tick.
//! The impact equivalents describe the instantaneous jump alone.
//! The instantaneous rigid impact model makes no peak-force prediction.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, PlaneSpec, RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    BoxPlaneImpact, HingedBoxStep, IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend,
    Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};
#[path = "moving_ankle/metrics.rs"]
mod metrics;
#[path = "moving_ankle/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "moving_ankle/tests.rs"]
mod tests;
use metrics::{Errors, check};
use reference::{Link, Reference};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const E: f64 = 0.65;
const G: DVec3 = DVec3::new(0., 0., -9.81);
const FOOT_PIVOT: DVec3 = DVec3::new(-0.085, 0., 0.045);
const SHANK_PIVOT: DVec3 = DVec3::new(0., 0., -0.20);
const CORNER: DVec3 = DVec3::new(0.12, -0.06, -0.03);
#[derive(Debug, Clone, Copy)]
struct Case {
    name: &'static str,
    step_us: u64,
    shank_mass: f64,
    axis: DVec3,
    hit_ns: u64,
    contact_velocity: DVec3,
    rate: f64,
}
const SHANK: Case = Case {
    name: "shank",
    step_us: 2000,
    shank_mass: 3.,
    axis: DVec3::Y,
    hit_ns: 20_000_000,
    contact_velocity: DVec3::new(0.4, 0., -1.8),
    rate: 0.,
};
fn grid(step_us: u64) -> [Case; 8] {
    let c = Case { step_us, ..SHANK };
    [
        c,
        Case {
            name: "heavy",
            shank_mass: 9.,
            ..c
        },
        Case {
            name: "oblique",
            axis: DVec3::new(0.18, 0.93, 0.31).normalize(),
            contact_velocity: DVec3::new(-0.25, 0.4, -1.5),
            ..c
        },
        Case {
            name: "reversed",
            axis: -DVec3::Y,
            ..c
        },
        Case {
            name: "early",
            hit_ns: c.hit_ns - 1,
            ..c
        },
        Case {
            name: "late",
            hit_ns: c.hit_ns + 1,
            ..c
        },
        Case {
            name: "within_tick",
            hit_ns: c.hit_ns + 125_000,
            ..c
        },
        Case {
            name: "swinging",
            hit_ns: 0,
            rate: 2.5,
            ..c
        },
    ]
}
impl Case {
    fn step_ns(self) -> u64 {
        self.step_us * 1000
    }
    fn end_ns(self) -> u64 {
        if self.hit_ns == 0 {
            20_000_000
        } else {
            44_000_000
        }
    }
    fn lands(self, ns: u64) -> bool {
        ns == self.hit_ns.div_ceil(self.step_ns()).max(1) * self.step_ns()
    }
}

#[derive(Clone, Copy)]
struct State {
    x: DVec3,
    q: DQuat,
    v: DVec3,
    w: DVec3,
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
struct Sample {
    position_m: [f64; 3],
    orientation_xyzw: [f64; 4],
    velocity_m_s: [f64; 3],
    angular_velocity_rad_s: [f64; 3],
    corner_m: [f64; 3],
    normal_impulse_ns: f64,
}
impl Sample {
    fn new(s: State, l: Link, j: f64) -> Self {
        let corner = if l.pivot == FOOT_PIVOT {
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
struct Frame {
    time_ns: u64,
    foot: Sample,
    shank: Sample,
    anchor_m: [f64; 3],
    axis: [f64; 3],
    angle_rad: f64,
    rate_rad_s: f64,
    average_ground_force_n: f64,
    mean_hinge_force_n: [f64; 3],
    free: Option<Sample>,
    free_shank: Option<Sample>,
}
#[derive(Serialize, Clone, Copy)]
struct Impact {
    time_s: f64,
    point_m: [f64; 3],
    effective_mass_kg: f64,
    normal_impulse_ns: f64,
    angular_impulse_nms: [f64; 3],
    incoming_speed_m_s: f64,
    outgoing_speed_m_s: f64,
}
#[derive(Serialize)]
struct Landing {
    resolved_impact: Impact,
    hinge_impulse_ns: [f64; 3],
    hinge_angular_impulse_nms: [f64; 3],
    incoming_rate_rad_s: f64,
    outgoing_rate_rad_s: f64,
    average_ground_force_n: f64,
    impact_equivalent_force_n: [f64; 3],
    impact_equivalent_couple_nm: [f64; 3],
}
#[derive(Serialize)]
struct Trial {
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
    axis: [f64; 3],
    anchor_m: [f64; 3],
    incoming: Sample,
    incoming_shank: Sample,
    exact_impact: Impact,
    expected_free_impact: Impact,
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    expected_outgoing_rate_rad_s: f64,
    #[serde(flatten)]
    landing: Landing,
    free_impact: Impact,
    errors: Errors,
    samples: Vec<Frame>,
}

struct Scene {
    world: MultiFidelityBackend,
    plane: BodyId,
    body: BodyId,
}
impl Scene {
    fn new(l: Link, t: f64) -> Result<Self> {
        let mut world = MultiFidelityBackend::new(G.into())?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            IsotropicFriction::new(0.)?,
        )?;
        let body = Self::spawn(&mut world, l, t)?;
        Ok(Self { world, body, plane })
    }
    fn spawn(world: &mut MultiFidelityBackend, l: Link, t: f64) -> Result<BodyId> {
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
            IsotropicFriction::new(0.)?,
        )?;
        world.set_initial_restitution(id, Restitution::new(E)?)?;
        Ok(id)
    }
    fn coupled(r: &Reference) -> Result<(Self, BodyId, JointId)> {
        let t = -r.hit.time_s;
        let mut s = Self::new(r.foot, t)?;
        let shank = Self::spawn(&mut s.world, r.shank, t)?;
        let anchor = r.shank.drift(t).x + SHANK_PIVOT;
        let j = s
            .world
            .add_revolute(shank, s.body, anchor.into(), r.c.axis.into())?;
        Ok((s, shank, j))
    }
    fn state(&self, id: BodyId) -> Result<State> {
        Ok(self.world.state(id).ok_or("missing limb")?.into())
    }
    fn reaction(&self, body: BodyId, expected: f64) -> Result<f64> {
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

fn compare(
    r: Reference,
    (mut pair, shank, joint): (Scene, BodyId, JointId),
    mut free: Scene,
    mut loose: Scene,
) -> Result<Trial> {
    let c = r.c;
    let mut landing = None;
    let mut free_impact = None;
    let mut errors = Errors::default();
    let mut samples = Vec::new();
    let dt = Duration::from_micros(c.step_us);
    let incoming = Sample::new(free.state(free.body)?, r.foot, 0.);
    let incoming_shank = Sample::new(loose.state(loose.body)?, r.shank, 0.);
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
                    "mean force from the six constraints (N)",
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
        errors.observe(&r, ns, a, b, joint_state)?;
        // Free solves start at the same incoming pose. Their first interval
        // ends on the next public clock and can be shorter than one tick.
        let (released, unattached) = if ns > c.hit_ns {
            let start = (ns - c.step_ns()).max(c.hit_ns);
            let h = Duration::from_nanos(ns - start);
            let result = free.world.step_box_plane(free.body, free.plane, h)?;
            let load = match (start == c.hit_ns, result.impact) {
                (true, Some(hit)) => {
                    free_impact = Some(r.free.verify(hit, start)?);
                    r.free.normal_impulse_ns
                }
                (false, None) => 0.,
                _ => return Err("missing or additional free strike".into()),
            };
            if loose
                .world
                .step_box_plane(loose.body, loose.plane, h)?
                .impact
                .is_some()
            {
                return Err("released shank hit the plane".into());
            }
            let s = loose.state(loose.body)?;
            let ballistic = r.shank.drift((ns - c.hit_ns) as f64 * 1e-9);
            check(
                "released shank position (m)",
                s.x.distance(ballistic.x),
                1e-10,
            )?;
            (
                Some(Sample::new(
                    free.state(free.body)?,
                    r.foot,
                    free.reaction(free.body, load)?,
                )),
                Some(Sample::new(s, r.shank, loose.reaction(loose.body, 0.)?)),
            )
        } else {
            (None, None)
        };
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
            free: released,
            free_shank: unattached,
        });
    }
    Ok(Trial {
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
        foot_anchor_local_m: FOOT_PIVOT.into(),
        shank_anchor_local_m: SHANK_PIVOT.into(),
        corner_local_m: CORNER.into(),
        axis: c.axis.into(),
        anchor_m: (r.shank.at_hit.x + SHANK_PIVOT).into(),
        incoming,
        incoming_shank,
        exact_impact: r.hit,
        expected_free_impact: r.free,
        expected_hinge_impulse_ns: r.hinge.into(),
        expected_hinge_angular_impulse_nms: r.couple.into(),
        expected_outgoing_rate_rad_s: r.outgoing_rate,
        landing: landing.ok_or("missing coupled strike")?,
        free_impact: free_impact.ok_or("missing free strike")?,
        errors,
        samples,
    })
}
fn trial(c: Case) -> Result<Trial> {
    let run = || {
        let r = Reference::new(c)?;
        let pair = Scene::coupled(&r)?;
        let free = Scene::new(r.foot, 0.)?;
        let loose = Scene::new(r.shank, 0.)?;
        compare(r, pair, free, loose)
    };
    run().map_err(|e| format!("{c:?}: {e}").into())
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
fn write_report(out: &mut dyn Write, cases: impl Iterator<Item = Case>) -> Result<()> {
    let trials = cases.map(trial).collect::<Result<_>>()?;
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
