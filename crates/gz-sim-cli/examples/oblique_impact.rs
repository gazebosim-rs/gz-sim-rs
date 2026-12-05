// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare oblique sphere landings to a manufactured impact and Coulomb rolling solution.
//! Every tick contributes to the errors. Samples share a 2 ms playback grid,
//! with impulses for the final public interval only. Ordinary tangential impulses come
//! from horizontal momentum changes because that solver reports only the normal.
use glam::{DQuat, DVec3};
use gz_physics::{BodyId, BodySpec, BodyState, DynamicBackend, PlaneSpec, RotationSpec, Shape};
use gz_physics_multifidelity::{
    IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend, Restitution,
};
use serde::Serialize;
use std::{error::Error, io::Write, time::Duration};

#[path = "oblique_impact/metrics.rs"]
mod metrics;
#[path = "oblique_impact/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "oblique_impact/tests.rs"]
mod tests;
use metrics::{Summary, check};
use reference::Reference;
type Result<T> = std::result::Result<T, Box<dyn Error>>;

const MASS: f64 = 2.;
const RADIUS: f64 = 0.1;
const INERTIA: f64 = 0.4 * MASS * RADIUS * RADIUS;
const ARM: DVec3 = DVec3::new(0., 0., -RADIUS);
const SPEED: f64 = 2.5;
const G: f64 = 9.81;
const END_NS: u64 = 300_000_000;
const DEFAULT: Case = Case {
    case: "supported_slide",
    step_us: 2000,
    impact_ns: 1_000_000,
    restitution: 0.,
    friction: 0.25,
    horizontal: DVec3::new(3.85, 0., 0.),
    spin: DVec3::ZERO,
};

#[derive(Clone, Copy, Debug)]
struct Case {
    case: &'static str,
    step_us: u64,
    impact_ns: u64,
    restitution: f64,
    friction: f64,
    horizontal: DVec3,
    spin: DVec3,
}

#[derive(Clone, Copy, Serialize, Debug)]
struct Sample {
    position_m: [f64; 3],
    velocity_m_s: [f64; 3],
    angular_velocity_rad_s: [f64; 3],
    orientation_xyzw: [f64; 4],
    slip_m_s: [f64; 3],
    normal_impulse_ns: f64,
    tangential_impulse_ns: [f64; 3],
    energy_j: f64,
}

impl Sample {
    fn new(state: BodyState, normal: f64, tangent: DVec3) -> Self {
        let v = DVec3::from(state.velocity);
        let w = DVec3::from(state.angular_velocity);
        let slip = (v + w.cross(ARM)).with_z(0.);
        Self {
            position_m: state.position,
            velocity_m_s: state.velocity,
            angular_velocity_rad_s: state.angular_velocity,
            orientation_xyzw: state.orientation,
            slip_m_s: slip.to_array(),
            normal_impulse_ns: normal,
            tangential_impulse_ns: tangent.to_array(),
            energy_j: 0.5 * (MASS * v.length_squared() + INERTIA * w.length_squared())
                + MASS * G * (state.position[2] - RADIUS),
        }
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
    gravity_m_s2: f64,
    restitution: f64,
    friction: f64,
    rolling_ns: Option<f64>,
    ordinary: Summary,
    resolved: Summary,
    samples: Vec<Frame>,
}
#[derive(Serialize)]
struct Report {
    mass_kg: f64,
    sphere_radius_m: f64,
    plane_z_m: f64,
    duration_ns: u64,
    trials: Vec<Trial>,
}

struct Scene {
    world: MultiFidelityBackend,
    ball: BodyId,
    floor: BodyId,
}
impl Scene {
    fn new(c: Case) -> Result<Self> {
        let mut world = MultiFidelityBackend::new([0., 0., -G])?;
        let material = IsotropicFriction::new(c.friction)?;
        let floor = world.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: DQuat::IDENTITY.to_array(),
                size: [10.; 2],
            },
            material,
        )?;
        let t = c.impact_ns as f64 * 1e-9;
        let ball = world.spawn_material_link(
            BodySpec {
                shape: Shape::Sphere { radius: RADIUS },
                mass: Some(MASS),
                position: [0., 0., RADIUS + t * (SPEED - 0.5 * G * t)],
                velocity: c.horizontal.with_z(G * t - SPEED).to_array(),
            },
            RotationSpec {
                angular_velocity: c.spin.to_array(),
                ..Default::default()
            },
            None,
            MaterialLinkMotion::Ordinary,
            material,
        )?;
        world.set_initial_restitution(ball, Restitution::new(c.restitution)?)?;
        Ok(Self { world, ball, floor })
    }
    fn state(&self) -> Result<BodyState> {
        self.world
            .state(self.ball)
            .ok_or_else(|| "missing sphere".into())
    }
    fn normal(&self) -> Result<f64> {
        Ok(self
            .world
            .normal_reaction_on(self.ball, self.floor)?
            .ok_or("missing reaction")?
            .impulse[2])
    }
    fn ordinary(&mut self, dt: Duration) -> Result<Sample> {
        let before = DVec3::from(self.state()?.velocity);
        if !dt.is_zero() {
            self.world.step(dt)?;
        }
        let state = self.state()?;
        let tangent = MASS * (DVec3::from(state.velocity) - before).with_z(0.);
        Ok(Sample::new(state, self.normal()?, tangent))
    }
    fn resolved(&mut self, dt: Duration) -> Result<(Sample, Option<f64>)> {
        let response = self.world.step_sphere_plane(self.ball, self.floor, dt)?;
        check(
            "published normal impulse",
            self.normal()? - response.normal_impulse_ns,
            1e-10,
        )?;
        let sample = Sample::new(
            self.state()?,
            response.normal_impulse_ns,
            response.tangential_impulse_ns.into(),
        );
        Ok((sample, response.first_impact_s))
    }
}

fn compare(c: Case, mut ordinary: Scene, mut resolved: Scene) -> Result<Trial> {
    if ordinary.state()? != resolved.state()? {
        return Err("unmatched incoming sphere states".into());
    }
    let reference = Reference::new(c);
    let mut trial = Trial {
        case: c.case,
        step_us: c.step_us,
        impact_ns: c.impact_ns,
        gravity_m_s2: G,
        restitution: c.restitution,
        friction: c.friction,
        rolling_ns: reference.rolling_ns(),
        ordinary: Summary::default(),
        resolved: Summary::default(),
        samples: Vec::new(),
    };
    let step_ns = c.step_us * 1000;
    for tick in 0..=END_NS / step_ns {
        let time_ns = tick * step_ns;
        let dt = if tick == 0 {
            Duration::ZERO
        } else {
            Duration::from_nanos(step_ns)
        };
        let exact = reference.sample(time_ns);
        let a = ordinary.ordinary(dt)?;
        let (b, hit) = resolved.resolved(dt)?;
        trial.resolved.clock(c, time_ns, hit)?;
        trial.ordinary.record(c, time_ns, a, exact)?;
        trial.resolved.record(c, time_ns, b, exact)?;
        if time_ns.is_multiple_of(2_000_000) {
            trial.samples.push(Frame {
                time_ns,
                exact,
                ordinary: a,
                resolved: b,
            });
        }
    }
    trial.resolved.verify(&reference)?;
    Ok(trial)
}

fn trial(c: Case) -> Result<Trial> {
    let run = || compare(c, Scene::new(c)?, Scene::new(c)?);
    run().map_err(|e| format!("{c:?}: {e}").into())
}

fn cases(step_us: u64) -> Vec<Case> {
    let c = Case { step_us, ..DEFAULT };
    let mut cases = vec![
        c,
        Case {
            case: "glancing_rebound",
            restitution: 0.6,
            ..c
        },
        Case {
            case: "backspin",
            spin: -7. * DVec3::Y,
            ..c
        },
        Case {
            case: "overspin",
            horizontal: 1.6 * DVec3::X,
            spin: 43. * DVec3::Y,
            ..c
        },
        Case {
            case: "diagonal",
            horizontal: DVec3::new(-3., 2.4, 0.),
            ..c
        },
        Case {
            case: "impact_stick",
            horizontal: DVec3::new(-0.6, -0.8, 0.),
            ..c
        },
        Case {
            case: "rolling_entry",
            horizontal: 1.5 * DVec3::X,
            spin: 15. * DVec3::Y,
            ..c
        },
        Case {
            case: "frictionless",
            friction: 0.,
            spin: -7. * DVec3::Y,
            ..c
        },
        Case {
            case: "axial_spin",
            horizontal: DVec3::ZERO,
            spin: 9. * DVec3::Z,
            ..c
        },
        Case {
            case: "mixed_spin",
            spin: DVec3::new(2., -5., 7.),
            ..c
        },
        Case {
            case: "initial_tangency",
            impact_ns: 0,
            ..c
        },
    ];
    for delta in [-1_i64, 0, 1] {
        let impact_ns = (step_us * 1000).checked_add_signed(delta).unwrap();
        cases.push(Case {
            case: "impact_boundary",
            impact_ns,
            ..c
        });
        // Choose the incoming speed so the last bit of slip is exhausted
        // at 100 ms ± 1 ns, a shared endpoint on all four grids.
        let slide_s = (100_000_000_i64 + delta - c.impact_ns as i64) as f64 * 1e-9;
        let speed = 3.5 * c.friction * (SPEED + G * slide_s);
        cases.push(Case {
            case: "rolling_boundary",
            horizontal: speed * DVec3::X,
            ..c
        });
    }
    cases
}

fn write_report(out: &mut dyn Write, grid: impl Iterator<Item = Case>) -> Result<()> {
    let report = Report {
        mass_kg: MASS,
        sphere_radius_m: RADIUS,
        plane_z_m: 0.,
        duration_ns: END_NS,
        trials: grid.map(trial).collect::<Result<_>>()?,
    };
    serde_json::to_writer(&mut *out, &report)?;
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
