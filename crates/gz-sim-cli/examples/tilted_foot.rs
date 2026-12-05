// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A tilted, freely moving foot strikes one horizontal plane at one corner.
//! Compare ordinary public steps and the isolated impact solve on identical clocks.
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, BodyState, DynamicBackend, Inertia, PlaneSpec, RotationSpec, Shape,
};
use gz_physics_multifidelity::{
    IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend, Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};
#[path = "tilted_foot/reference.rs"]
mod reference;
use reference::Reference;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const G: f64 = 9.81;
const TOE: Case = Case {
    label: "toe",
    mass: 2.,
    half: DVec3::new(0.12, 0.06, 0.03),
    roll: 0.25,
    pitch: 0.32,
    yaw: 0.,
    spin: DVec3::ZERO,
    speed: 2.5,
    e: 0.65,
    authored: false,
    hit_ns: 31_000_000,
    end_ns: 34_000_000,
    step_us: 2000,
};

#[derive(Clone, Copy, Debug)]
struct Case {
    label: &'static str,
    mass: f64,
    half: DVec3,
    roll: f64,
    pitch: f64,
    yaw: f64,
    spin: DVec3,
    speed: f64,
    e: f64,
    authored: bool,
    hit_ns: u64,
    end_ns: u64,
    step_us: u64,
}
impl Case {
    fn step_ns(self) -> u64 {
        self.step_us * 1000
    }
}

fn cases(step_us: u64) -> Vec<Case> {
    let c = Case { step_us, ..TOE };
    let mut scenarios = vec![
        c,
        Case {
            label: "heel",
            roll: -0.34,
            pitch: -0.47,
            yaw: 0.18,
            e: 0.88,
            ..c
        },
        Case {
            label: "spinning",
            roll: 0.36,
            pitch: 0.43,
            yaw: -0.25,
            spin: DVec3::new(2., -1.3, 3.),
            ..c
        },
        Case {
            label: "weighted",
            roll: -0.27,
            pitch: 0.3,
            spin: DVec3::new(-1., 2., -3.),
            authored: true,
            ..c
        },
        Case {
            label: "steep_rebound",
            roll: 0.65,
            pitch: 0.82,
            e: 0.95,
            end_ns: 60_000_000,
            ..c
        },
        Case {
            label: "initial_tangency",
            hit_ns: 0,
            end_ns: 4_000_000,
            ..c
        },
    ];
    for hit_ns in [29_999_999, 30_000_000, 30_000_001] {
        scenarios.push(Case {
            label: "boundary",
            hit_ns,
            ..c
        });
    }
    scenarios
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
struct Sample {
    position_m: [f64; 3],
    velocity_m_s: [f64; 3],
    angular_velocity_rad_s: [f64; 3],
    orientation_xyzw: [f64; 4],
    corner_m: [f64; 3],
    normal_impulse_ns: f64,
}
impl Sample {
    fn new(s: BodyState, corner: DVec3, j: f64) -> Self {
        Self {
            position_m: s.position,
            velocity_m_s: s.velocity,
            angular_velocity_rad_s: s.angular_velocity,
            orientation_xyzw: s.orientation,
            corner_m: (DVec3::from(s.position) + DQuat::from_array(s.orientation) * corner)
                .to_array(),
            normal_impulse_ns: j,
        }
    }
}

#[path = "tilted_foot/metrics.rs"]
mod metrics;
use metrics::{Summary, check};
#[cfg(test)]
#[path = "tilted_foot/tests.rs"]
mod tests;

struct Scene {
    world: MultiFidelityBackend,
    body: BodyId,
    plane: BodyId,
}
impl Scene {
    fn new(c: Case, state: BodyState) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., 0., -G])?;
        let material = IsotropicFriction::new(0.)?;
        let plane = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            material,
        )?;
        let [xx, yy, zz] = c.moments().to_array();
        let inertia = c.authored.then_some(Inertia {
            center: [0.; 3],
            orientation: c.inertial_frame().to_array(),
            tensor: [xx, yy, zz, 0., 0., 0.],
        });
        let body = world.spawn_material_link(
            BodySpec {
                shape: Shape::Box {
                    half_extents: c.half.to_array(),
                },
                position: state.position,
                velocity: state.velocity,
                mass: Some(c.mass),
            },
            RotationSpec {
                orientation: state.orientation,
                angular_velocity: state.angular_velocity,
            },
            inertia,
            MaterialLinkMotion::Ordinary,
            material,
        )?;
        world.set_initial_restitution(body, Restitution::new(c.e)?)?;
        Ok(Self { world, body, plane })
    }
    fn read(&self, corner: DVec3) -> Result<Sample> {
        let state = self.world.state(self.body).ok_or("missing foot")?;
        let impulse = |a, b| -> Result<_> {
            Ok(self
                .world
                .normal_reaction_on(a, b)?
                .ok_or("missing reaction")?
                .impulse[2])
        };
        let j = impulse(self.body, self.plane)?;
        check(
            "action and reaction (N s)",
            j + impulse(self.plane, self.body)?,
            1e-10,
        )?;
        Ok(Sample::new(state, corner, j))
    }
}

#[derive(Serialize)]
struct Frame {
    time_ns: u64,
    exact: Sample,
    ordinary: Sample,
    resolved: Sample,
}
#[derive(Serialize)]
struct Trial {
    case: &'static str,
    step_us: u64,
    impact_ns: u64,
    duration_ns: u64,
    half_extents_m: [f64; 3],
    mass_kg: f64,
    principal_inertia_kg_m2: [f64; 3],
    inertial_frame_xyzw: [f64; 4],
    restitution: f64,
    gravity_m_s2: f64,
    corner_local_m: [f64; 3],
    exact_impact: Impact,
    resolved_impact: Impact,
    ordinary: Summary,
    resolved: Summary,
    samples: Vec<Frame>,
}

fn compare(c: Case, r: Reference, mut ordinary: Scene, mut resolved: Scene) -> Result<Trial> {
    let mut baseline = Summary::default();
    let mut measured = Summary::default();
    let mut samples = Vec::new();
    let mut hit = None;
    let dt = Duration::from_micros(c.step_us);
    for tick in 0..=c.end_ns / c.step_ns() {
        let time_ns = tick * c.step_ns();
        if tick > 0 {
            ordinary.world.step(dt)?;
            let receipt = resolved
                .world
                .step_box_plane(resolved.body, resolved.plane, dt)?;
            if let Some(event) = r.event(time_ns, receipt.impact)? {
                hit = Some(event);
            }
        }
        let exact = r.sample(time_ns);
        let a = ordinary.read(r.corner)?;
        let b = resolved.read(r.corner)?;
        baseline.record(time_ns, a, exact)?;
        measured.record(time_ns, b, exact)?;
        samples.push(Frame {
            time_ns,
            exact,
            ordinary: a,
            resolved: b,
        });
    }
    measured.verify()?;
    check(
        "integrated reaction (N s)",
        measured.total_normal_impulse_ns - r.impact.normal_impulse_ns,
        1e-10,
    )?;
    Ok(Trial {
        case: c.label,
        step_us: c.step_us,
        impact_ns: c.hit_ns,
        duration_ns: c.end_ns,
        half_extents_m: c.half.to_array(),
        mass_kg: c.mass,
        principal_inertia_kg_m2: c.moments().to_array(),
        inertial_frame_xyzw: c.inertial_frame().to_array(),
        restitution: c.e,
        gravity_m_s2: G,
        corner_local_m: r.corner.to_array(),
        exact_impact: r.impact,
        resolved_impact: hit.ok_or("no strike in trial")?,
        ordinary: baseline,
        resolved: measured,
        samples,
    })
}

fn trial(c: Case) -> Result<Trial> {
    let run = || {
        let r = Reference::new(c)?;
        let state = r.state(0);
        compare(c, r, Scene::new(c, state)?, Scene::new(c, state)?)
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
