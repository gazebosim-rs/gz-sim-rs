// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare ordinary rigid steps and time-resolved sphere impacts on a fixed public clock.
//! All states are center heights and velocities in SI units. Each upward impulse
//! is integrated over the interval ending at that sample, including any support.
use gz_physics::{BodyId, BodySpec, DynamicBackend, PlaneSpec, RotationSpec, Shape};
use gz_physics_multifidelity::{
    IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend, Restitution,
};
use serde::Serialize;
use serde_json::{Value, json};
use std::{error::Error, io::Write, time::Duration};

#[path = "plane_impact/reference.rs"]
mod reference;
#[cfg(test)]
#[path = "plane_impact/tests.rs"]
mod tests;
type Result<T> = std::result::Result<T, Box<dyn Error>>;

const MASS: f64 = 2.;
const RADIUS: f64 = 0.1;
const SPEED: f64 = 2.5;
const END_NS: u64 = 20_000_000;
const STEPS_US: [u64; 4] = [2000, 1000, 500, 250];
const IMPULSE_TOL: f64 = 1e-10;

#[derive(Clone, Copy, Debug)]
struct Case {
    step_us: u64,
    impact_ns: u64,
    gravity: f64,
    restitution: f64,
}

#[derive(Clone, Copy, Serialize, Default, Debug)]
struct Sample {
    z_m: f64,
    vz_m_s: f64,
    impulse_ns: f64,
}

#[derive(Default, Serialize)]
struct Summary {
    max_position_error_m: f64,
    max_velocity_error_m_s: f64,
    max_impulse_error_ns: f64,
    total_impulse_ns: f64,
    first_impulse_tick_end_ns: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    first_impact_ns: Option<f64>,
}

impl Summary {
    fn record(&mut self, time_ns: u64, sample: Sample, exact: Sample) -> Result<()> {
        if !sample.z_m.is_finite()
            || !sample.vz_m_s.is_finite()
            || !sample.impulse_ns.is_finite()
            || sample.impulse_ns < 0.
        {
            return Err(format!("invalid observation at {time_ns} ns: {sample:?}").into());
        }
        if sample.impulse_ns > 0. {
            self.first_impulse_tick_end_ns.get_or_insert(time_ns);
        }
        self.max_position_error_m = self
            .max_position_error_m
            .max((sample.z_m - exact.z_m).abs());
        self.max_velocity_error_m_s = self
            .max_velocity_error_m_s
            .max((sample.vz_m_s - exact.vz_m_s).abs());
        self.max_impulse_error_ns = self
            .max_impulse_error_ns
            .max((sample.impulse_ns - exact.impulse_ns).abs());
        self.total_impulse_ns += sample.impulse_ns;
        Ok(())
    }
}

struct Scene {
    backend: MultiFidelityBackend,
    ball: BodyId,
    floor: BodyId,
}

impl Scene {
    fn new(case: Case) -> Result<Self> {
        let mut backend = MultiFidelityBackend::new([0., 0., -case.gravity])?;
        let material = IsotropicFriction::new(0.)?;
        let floor = backend.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
                size: [10.; 2],
            },
            material,
        )?;
        let initial = case.exact(0);
        let ball = backend.spawn_material_link(
            BodySpec {
                shape: Shape::Sphere { radius: RADIUS },
                position: [0., 0., initial.z_m],
                velocity: [0., 0., initial.vz_m_s],
                mass: Some(MASS),
            },
            RotationSpec::default(),
            None,
            MaterialLinkMotion::Ordinary,
            material,
        )?;
        backend.set_initial_restitution(ball, Restitution::new(case.restitution)?)?;
        Ok(Self {
            backend,
            ball,
            floor,
        })
    }

    fn read(&self, receipt: Option<f64>) -> Result<Sample> {
        let state = self.backend.state(self.ball).ok_or("missing sphere")?;
        let reaction = |a, b| -> Result<_> {
            Ok(self
                .backend
                .normal_reaction_on(a, b)?
                .ok_or("missing public reaction")?
                .impulse[2])
        };
        let impulse_ns = reaction(self.ball, self.floor)?;
        if let Some(impulse) = receipt {
            check("sphere impulse", impulse_ns, impulse, IMPULSE_TOL)?;
            check(
                "plane impulse",
                reaction(self.floor, self.ball)?,
                -impulse,
                IMPULSE_TOL,
            )?;
        }
        Ok(Sample {
            z_m: state.position[2],
            vz_m_s: state.velocity[2],
            impulse_ns,
        })
    }
}

fn trial(case: Case) -> Result<Value> {
    let pair = || compare(case, Scene::new(case)?, Scene::new(case)?);
    pair().map_err(|e| format!("{case:?}: {e}").into())
}

fn compare(case: Case, mut ordinary: Scene, mut resolved: Scene) -> Result<Value> {
    let (mut baseline, mut measured) = (Summary::default(), Summary::default());
    let mut samples = Vec::new();
    let dt = Duration::from_micros(case.step_us);
    for tick in 0..=END_NS / case.step_ns() {
        let time_ns = tick * case.step_ns();
        let receipt = if tick == 0 {
            None
        } else {
            ordinary.backend.step(dt)?;
            let r = resolved
                .backend
                .step_sphere_plane(resolved.ball, resolved.floor, dt)?;
            if let Some(hit) = case.verify_clock(time_ns, r.first_impact_s)? {
                measured.first_impact_ns = Some(hit);
            }
            Some(r.normal_impulse_ns)
        };
        let exact = case.exact(time_ns);
        let a = ordinary.read(None)?;
        let b = resolved.read(receipt)?;
        baseline.record(time_ns, a, exact)?;
        measured.record(time_ns, b, exact)?;
        samples.push(json!({"time_ns":time_ns,"exact":exact,"ordinary":a,"resolved":b}));
    }
    case.verify(&measured)?;
    Ok(json!({
        "step_us": case.step_us, "impact_ns": case.impact_ns,
        "gravity_m_s2": case.gravity, "restitution": case.restitution,
        "impulse_ns": case.impact_impulse(), "expected_total_impulse_ns": case.total_impulse(),
        "ordinary": baseline, "resolved": measured, "samples": samples
    }))
}

fn check(metric: &str, value: f64, expected: f64, tolerance: f64) -> Result<()> {
    let error = (value - expected).abs();
    if !error.is_finite() || error > tolerance {
        return Err(
            format!("{metric}: measured {value}, expected {expected} ± {tolerance}").into(),
        );
    }
    Ok(())
}

fn write_report(out: &mut dyn Write) -> Result<()> {
    let mut phases = vec![0, 125_000];
    for step in STEPS_US {
        let ns = step * 1000;
        phases.extend([ns - 1, ns, ns + 1]);
    }
    phases.sort_unstable();
    let mut trials = Vec::new();
    for step_us in STEPS_US {
        for &impact_ns in &phases {
            for gravity in [0., 9.81] {
                for restitution in [0., 0.6, 1.] {
                    let case = Case {
                        step_us,
                        impact_ns,
                        gravity,
                        restitution,
                    };
                    trials.push(trial(case)?);
                }
            }
        }
    }
    emit(
        out,
        &json!({
            "mass_kg": MASS, "sphere_radius_m": RADIUS, "plane_z_m": 0.,
            "duration_ns": END_NS, "approach_m_s": SPEED, "trials": trials
        }),
    )
}

fn emit(out: &mut dyn Write, result: &Value) -> Result<()> {
    serde_json::to_writer(&mut *out, result)?;
    writeln!(out)?;
    out.flush()?;
    Ok(())
}

fn main() -> Result<()> {
    write_report(&mut std::io::stdout().lock())
}
