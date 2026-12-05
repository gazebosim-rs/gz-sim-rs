// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare an ankle strike with ordinary joint dynamics and with the same
//! foot released at the incoming contact pose. Only the latter loses its pin.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, JointId, JointState, PlaneSpec, RotationSpec,
    Shape,
};
use gz_physics_multifidelity::{
    BoxPlaneImpact, HingedBoxStep, IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend,
    Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};

#[path = "hinged_foot/metrics.rs"]
mod metrics;
#[path = "hinged_foot/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "hinged_foot/tests.rs"]
mod tests;
use metrics::Summary;
use reference::Reference;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const MASS: f64 = 2.;
const SPEED: f64 = 2.5;
const HALF: DVec3 = DVec3::new(0.12, 0.06, 0.03);
const PIVOT: DVec3 = DVec3::new(-0.105, 0., 0.018);
const END: u64 = 60_000_000;
const ANKLE: Case = Case {
    label: "ankle",
    axis: DVec3::Y,
    step_us: 2000,
    hit_ns: 30_000_000,
    gravity: 9.81,
    restitution: 0.8,
};

#[derive(Clone, Copy, Debug)]
struct Case {
    label: &'static str,
    axis: DVec3,
    step_us: u64,
    hit_ns: u64,
    gravity: f64,
    restitution: f64,
}
impl Case {
    fn step_ns(self) -> u64 {
        self.step_us * 1000
    }
}
fn cases(step_us: u64) -> [Case; 8] {
    let c = Case { step_us, ..ANKLE };
    [
        c,
        Case {
            label: "inclined",
            axis: DVec3::new(0.28, 0.93, 0.23).normalize(),
            ..c
        },
        Case {
            label: "reversed",
            axis: -DVec3::Y,
            ..c
        },
        Case {
            label: "zero_gravity",
            gravity: 0.,
            ..c
        },
        Case {
            label: "early",
            hit_ns: c.hit_ns - 1,
            ..c
        },
        Case {
            label: "late",
            hit_ns: c.hit_ns + 1,
            ..c
        },
        Case {
            label: "within_tick",
            hit_ns: 30_125_000,
            ..c
        },
        Case {
            label: "initial_tangency",
            hit_ns: 0,
            ..c
        },
    ]
}

#[derive(Clone, Copy, Serialize, Debug)]
struct Impact {
    time_s: f64,
    point_m: [f64; 3],
    effective_mass_kg: f64,
    normal_impulse_ns: f64,
    angular_impulse_nms: [f64; 3],
    incoming_speed_m_s: f64,
    outgoing_speed_m_s: f64,
}
#[derive(Clone, Copy, Serialize, Debug)]
struct Strike {
    #[serde(rename = "resolved_impact")]
    impact: Impact,
    hinge_impulse_ns: [f64; 3],
    hinge_angular_impulse_nms: [f64; 3],
    incoming_rate_rad_s: f64,
    outgoing_rate_rad_s: f64,
}
#[derive(Clone, Copy, Serialize)]
struct Sample {
    position_m: [f64; 3],
    velocity_m_s: [f64; 3],
    angular_velocity_rad_s: [f64; 3],
    orientation_xyzw: [f64; 4],
    corner_m: [f64; 3],
    normal_impulse_ns: f64,
    angle_rad: Option<f64>,
    rate_rad_s: Option<f64>,
}
impl Sample {
    fn new(s: BodyState, corner: DVec3, joint: Option<JointState>, normal_impulse_ns: f64) -> Self {
        Self {
            position_m: s.position,
            velocity_m_s: s.velocity,
            angular_velocity_rad_s: s.angular_velocity,
            orientation_xyzw: s.orientation,
            corner_m: (DVec3::from(s.position) + DQuat::from_array(s.orientation) * corner)
                .to_array(),
            normal_impulse_ns,
            angle_rad: joint.map(|j| j.position),
            rate_rad_s: joint.map(|j| j.velocity),
        }
    }
}
#[derive(Serialize)]
struct Frame {
    time_ns: u64,
    exact: Sample,
    ordinary: Sample,
    resolved: Sample,
    free: Option<Sample>,
}
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    impact_ns: u64,
    duration_ns: u64,
    half_extents_m: [f64; 3],
    mass_kg: f64,
    gravity_m_s2: f64,
    restitution: f64,
    axis: [f64; 3],
    anchor_m: [f64; 3],
    anchor_local_m: [f64; 3],
    corner_local_m: [f64; 3],
    incoming: Sample,
    exact_impact: Impact,
    expected_free_impact: Impact,
    free_impact: Impact,
    expected_hinge_impulse_ns: [f64; 3],
    expected_hinge_angular_impulse_nms: [f64; 3],
    #[serde(flatten)]
    strike: Strike,
    ordinary: Summary,
    resolved: Summary,
    samples: Vec<Frame>,
}

struct Scene {
    world: MultiFidelityBackend,
    body: BodyId,
    plane: BodyId,
}
impl Scene {
    fn new(c: Case, s: BodyState) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., 0., -c.gravity])?;
        let material = IsotropicFriction::new(0.)?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            material,
        )?;
        let body = world.spawn_material_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: HALF.to_array(),
                },
                mass: Some(MASS),
                position: s.position,
                velocity: s.velocity,
            },
            RotationSpec {
                orientation: s.orientation,
                angular_velocity: s.angular_velocity,
            },
            None,
            MaterialLinkMotion::Ordinary,
            material,
        )?;
        world.set_initial_restitution(body, Restitution::new(c.restitution)?)?;
        Ok(Self { world, body, plane })
    }
    fn pinned(r: &Reference) -> Result<(Self, JointId)> {
        let mut s = Self::new(r.c, r.state(0).0)?;
        let joint = s
            .world
            .add_world_revolute(s.body, r.anchor.to_array(), r.c.axis.to_array())?;
        Ok((s, joint))
    }
    fn read(&self, r: &Reference, joint: Option<JointId>) -> Result<Sample> {
        let state = self.world.state(self.body).ok_or("missing foot")?;
        let joint = joint
            .map(|id| self.world.joint_state(id).ok_or("missing ankle joint"))
            .transpose()?;
        let j = self
            .world
            .normal_reaction_on(self.body, self.plane)?
            .ok_or("missing ground reaction")?
            .impulse[2];
        Ok(Sample::new(state, r.corner, joint, j))
    }
}

fn compare(
    r: Reference,
    (mut ordinary, j1): (Scene, JointId),
    (mut resolved, j2): (Scene, JointId),
    mut free: Scene,
) -> Result<Trial> {
    let c = r.c;
    let mut baseline = Summary::default();
    let mut measured = Summary::default();
    let mut samples = Vec::new();
    let mut strike = None;
    let mut free_impact = None;
    let dt = Duration::from_nanos(c.step_ns());
    let incoming = free.read(&r, None)?;
    for tick in 0..=END / c.step_ns() {
        let time_ns = tick * c.step_ns();
        if tick > 0 {
            ordinary.world.step(dt)?;
            let receipt = resolved
                .world
                .step_hinged_box_plane(j2, resolved.plane, dt)?;
            if let Some(hit) = r.event(time_ns, receipt)? {
                strike = Some(hit);
            }
        }
        // Release exactly at contact. A zero-length solve cannot apply an
        // impulse. Record the first free endpoint strictly after the branch.
        let released = if time_ns > c.hit_ns {
            let start = (time_ns - c.step_ns()).max(c.hit_ns);
            let h = Duration::from_nanos(time_ns - start);
            let result = free.world.step_box_plane(free.body, free.plane, h)?;
            if let Some(hit) = r.free_event(start, result.impact)? {
                free_impact = Some(hit);
            }
            Some(free.read(&r, None)?)
        } else {
            None
        };
        let (s, j) = r.state(time_ns);
        let exact = Sample::new(
            s,
            r.corner,
            Some(j),
            if r.lands(time_ns) {
                r.strike.impact.normal_impulse_ns
            } else {
                0.
            },
        );
        let a = ordinary.read(&r, Some(j1))?;
        let b = resolved.read(&r, Some(j2))?;
        baseline.record(&r, time_ns, a, exact)?;
        measured.record(&r, time_ns, b, exact)?;
        samples.push(Frame {
            time_ns,
            exact,
            ordinary: a,
            resolved: b,
            free: released,
        });
    }
    measured.verify(&r)?;
    Ok(Trial {
        case: c.label,
        step_us: c.step_us,
        impact_ns: c.hit_ns,
        duration_ns: END,
        half_extents_m: HALF.to_array(),
        mass_kg: MASS,
        gravity_m_s2: c.gravity,
        restitution: c.restitution,
        axis: c.axis.to_array(),
        anchor_m: r.anchor.to_array(),
        anchor_local_m: PIVOT.to_array(),
        corner_local_m: r.corner.to_array(),
        incoming,
        exact_impact: r.strike.impact,
        expected_free_impact: r.free,
        free_impact: free_impact.ok_or("missing free impact")?,
        expected_hinge_impulse_ns: r.strike.hinge_impulse_ns,
        expected_hinge_angular_impulse_nms: r.strike.hinge_angular_impulse_nms,
        strike: strike.ok_or("missing ankle strike")?,
        ordinary: baseline,
        resolved: measured,
        samples,
    })
}
fn trial(c: Case) -> Result<Trial> {
    let run = || {
        let r = Reference::new(c)?;
        let free = Scene::new(c, r.incoming())?;
        let a = Scene::pinned(&r)?;
        let b = Scene::pinned(&r)?;
        compare(r, a, b, free)
    };
    run().map_err(|e| format!("{c:?}: {e}").into())
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
fn write_report(out: &mut dyn Write, grid: impl Iterator<Item = Case>) -> Result<()> {
    let trials = grid.map(trial).collect::<Result<_>>()?;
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
        [2000, 1000, 500, 250].into_iter().flat_map(cases),
    )
}
