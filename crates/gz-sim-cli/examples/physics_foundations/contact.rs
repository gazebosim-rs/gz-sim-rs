// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A uniform solid sphere on a horizontal plane. Each trial starts at exact tangency.
use gz_physics::{BodyId, BodySpec, BodyState, DynamicBackend, PlaneSpec, RotationSpec, Shape};
use gz_physics_multifidelity::{
    IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend, Restitution,
};
use serde_json::{Value, json};
use std::{error::Error, time::Duration};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

const MASS: f64 = 2.;
const RADIUS: f64 = 0.1;
const G: f64 = 10.;
const MU: f64 = 0.4;
const APPROACH: f64 = 2.5;
const SLIDE: f64 = 2.1;
const END_US: u64 = 400_000;

struct Trial {
    backend: MultiFidelityBackend,
    ball: BodyId,
    floor: BodyId,
    dt: Duration,
}

impl Trial {
    fn new(dt_us: u64, gravity: f64, velocity: [f64; 3], restitution: f64) -> Result<Self> {
        if dt_us == 0 || 20_000 % dt_us != 0 {
            return Err("contact timestep must divide the 20 ms observation interval".into());
        }
        let mut backend = MultiFidelityBackend::new([0., 0., -gravity])?;
        let material = IsotropicFriction::new(MU)?;
        let floor = backend.spawn_material_plane(
            PlaneSpec {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
                size: [10.; 2],
            },
            material,
        )?;
        let ball = backend.spawn_material_link(
            BodySpec {
                shape: Shape::Sphere { radius: RADIUS },
                position: [0., 0., RADIUS],
                velocity,
                mass: Some(MASS),
            },
            RotationSpec::default(),
            None,
            MaterialLinkMotion::Ordinary,
            material,
        )?;
        backend.set_initial_restitution(ball, Restitution::new(restitution)?)?;
        Ok(Self {
            backend,
            ball,
            floor,
            dt: Duration::from_micros(dt_us),
        })
    }

    fn step(&mut self) -> Result<(BodyState, f64)> {
        self.backend.step(self.dt)?;
        let state = self
            .backend
            .state(self.ball)
            .ok_or("missing contact sphere")?;
        let normal = self
            .backend
            .normal_reaction_on(self.ball, self.floor)?
            .ok_or("missing contact measurement")?
            .impulse[2];
        measurement(state, normal)
    }
}

// Validate before peak reductions, since f64::max silently skips a single NaN.
fn measurement(state: BodyState, normal: f64) -> Result<(BodyState, f64)> {
    if !normal.is_finite() || normal < 0. {
        return Err(format!("invalid upward impulse {normal} N s").into());
    }
    if !state
        .position
        .into_iter()
        .chain(state.orientation)
        .chain(state.velocity)
        .chain(state.angular_velocity)
        .all(f64::is_finite)
    {
        return Err("nonfinite sphere state".into());
    }
    Ok((state, normal))
}

fn compare(metrics: &[(&str, f64, f64, f64)]) -> Result<Value> {
    let mut report = serde_json::Map::new();
    for &(name, measured, expected, tolerance) in metrics {
        let error = (measured - expected).abs();
        if !tolerance.is_finite() || !error.is_finite() || error > tolerance {
            return Err(
                format!("{name} measured {measured}, expected {expected} ± {tolerance}").into(),
            );
        }
        report.insert(
            name.to_owned(),
            json!({
                "measured":measured, "expected":expected, "abs_error":error, "tolerance":tolerance,
            }),
        );
    }
    Ok(Value::Object(report))
}

fn impact(dt_us: u64, e: f64) -> Result<Value> {
    // Gravity is off so that the first signed reaction is the isolated collision impulse.
    let mut trial = Trial::new(dt_us, 0., [0., 0., -APPROACH], e)?;
    let (hit, impulse) = trial.step()?;
    let mut after = hit;
    let mut subsequent_impulse = 0.;
    for _ in 1..20_000 / dt_us {
        let (state, normal) = trial.step()?;
        after = state;
        subsequent_impulse += normal;
    }
    let outgoing = e * APPROACH;
    // Restitution is applied at the end of the native solve. Compare the actual pose
    // to instantaneous rebound, allowing one tick of travel plus 0.3 mm compliance.
    let rise = outgoing * trial.dt.as_secs_f64();
    let mut result = compare(&[
        (
            "normal_impulse_ns",
            impulse,
            MASS * (1. + e) * APPROACH,
            1e-10,
        ),
        ("outgoing_z_m_s", hit.velocity[2], outgoing, 1e-10),
        (
            "first_height_m",
            hit.position[2],
            RADIUS + rise,
            rise + 0.0003,
        ),
        (
            "height_at_20ms_m",
            after.position[2],
            RADIUS + outgoing * 0.02,
            rise + 0.0003,
        ),
        ("subsequent_impulse_ns", subsequent_impulse, 0., 1e-10),
    ])?;
    result["restitution"] = json!(e);
    Ok(result)
}

fn support(dt_us: u64) -> Result<Value> {
    let mut trial = Trial::new(dt_us, G, [0.; 3], 0.)?;
    let mut impulse = 0.;
    let mut worst_force = 0_f64;
    let mut drift = 0_f64;
    for _ in 0..END_US / dt_us {
        let (state, normal) = trial.step()?;
        impulse += normal;
        worst_force = worst_force.max((normal / trial.dt.as_secs_f64() - MASS * G).abs());
        drift = drift.max((state.position[2] - RADIUS).abs());
    }
    compare(&[
        (
            "total_impulse_ns",
            impulse,
            MASS * G * END_US as f64 * 1e-6,
            1e-9,
        ),
        ("max_force_error_n", worst_force, 0., 1e-8),
        ("max_height_drift_m", drift, 0., 0.0001),
    ])
}

fn sliding(dt_us: u64) -> Result<Value> {
    let mut trial = Trial::new(dt_us, G, [SLIDE, 0., 0.], 0.)?;
    // I = 2 m r²/5. While slipping, a = -μg and α = 5μg/(2r).
    // Solving v = rω gives the transition time and a constant rolling speed.
    let deceleration = MU * G;
    let roll_s = 2. * SLIDE / (7. * deceleration);
    let rolling_speed = SLIDE - deceleration * roll_s;
    let end_s = END_US as f64 * 1e-6;
    let distance = rolling_speed * end_s + 0.5 * deceleration * roll_s.powi(2);
    let mut previous = SLIDE;
    let mut cone_excess = 0_f64;
    let mut sample = None;
    let mut final_state = None;
    let mut rolling_start = None;
    for i in 1..=END_US / dt_us {
        let (state, normal) = trial.step()?;
        // The only horizontal force is friction. Infer its signed impulse from
        // translation and check rotation independently against the solid-sphere law.
        let tangent = MASS * (state.velocity[0] - previous);
        cone_excess = cone_excess.max(tangent.abs() - MU * normal);
        previous = state.velocity[0];
        if i * dt_us == 100_000 {
            sample = Some(state);
        }
        // Record the first sample from which the contact stays within 1 mm/s of rolling.
        if (state.velocity[0] - RADIUS * state.angular_velocity[1]).abs() > 0.001 {
            rolling_start = None;
        } else {
            rolling_start.get_or_insert(i * dt_us);
        }
        final_state = Some(state);
    }
    let (Some(slip), Some(rolling), Some(onset_us)) = (sample, final_state, rolling_start) else {
        return Err("missing sliding sample or transition to persistent rolling".into());
    };
    let t = 0.1;
    compare(&[
        (
            "rolling_start_us",
            onset_us as f64,
            roll_s * 1e6,
            dt_us as f64,
        ),
        (
            "tangent_impulse_at_100ms_ns",
            MASS * (slip.velocity[0] - SLIDE),
            -MASS * deceleration * t,
            1e-9,
        ),
        (
            "spin_at_100ms_rad_s",
            slip.angular_velocity[1],
            2.5 * deceleration * t / RADIUS,
            0.005,
        ),
        ("max_friction_cone_excess_ns", cone_excess, 0., 1e-10),
        (
            "rolling_speed_m_s",
            rolling.velocity[0],
            rolling_speed,
            0.0005,
        ),
        (
            "rolling_slip_m_s",
            rolling.velocity[0] - RADIUS * rolling.angular_velocity[1],
            0.,
            0.001,
        ),
        ("distance_m", rolling.position[0], distance, 0.0003),
    ])
}

pub(super) fn run() -> Result<Value> {
    let mut steps = Vec::new();
    for dt_us in [2000, 1000, 500, 250] {
        let mut row = json!({"dt_us":dt_us});
        for (case, result) in [
            ("impact", impact(dt_us, 0.)),
            ("rebound", impact(dt_us, 0.6)),
            ("sliding", sliding(dt_us)),
            ("support", support(dt_us)),
        ] {
            row[case] = result.map_err(|error| format!("{case} at {dt_us} us, {error}"))?;
        }
        steps.push(row);
    }
    Ok(json!({
        "mass_kg":MASS, "radius_m":RADIUS, "friction_coefficient":MU,
        "impact_gravity_m_s2":0., "approach_speed_m_s":APPROACH,
        "support_and_sliding_gravity_m_s2":G, "initial_slide_m_s":SLIDE,
        "support_and_sliding_duration_us":END_US, "steps":steps,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_laws_hold_and_rebound_height_converges() {
        let report = run().unwrap();
        let rows = report["steps"].as_array().unwrap();
        assert_eq!(rows.len(), 4);
        for row in rows {
            let measured = |case: &str, field: &str| row[case][field]["measured"].as_f64().unwrap();
            assert!((measured("impact", "normal_impulse_ns") - 5.).abs() < 1e-10);
            assert!((measured("rebound", "normal_impulse_ns") - 8.).abs() < 1e-10);
            assert!((measured("support", "total_impulse_ns") - 8.).abs() < 1e-9);
            assert!((measured("sliding", "distance_m") - 0.645).abs() < 0.0003);
        }
        let height_error = |i: usize| {
            rows[i]["rebound"]["height_at_20ms_m"]["abs_error"]
                .as_f64()
                .unwrap()
        };
        assert!(height_error(3) <= 0.25 * height_error(0) + 1e-12);
    }

    #[test]
    fn invalid_materials_and_incompatible_sample_clocks_are_rejected() {
        assert!(impact(1000, 1.01).is_err());
        assert!(impact(0, 0.).is_err());
        assert!(support(3000).is_err());
        assert!(sliding(8000).is_err());
        assert!(Trial::new(1000, f64::NAN, [0.; 3], 0.).is_err());
        assert!(Trial::new(1000, G, [f64::INFINITY, 0., 0.], 0.).is_err());
    }

    #[test]
    fn missing_bodies_and_reversed_reaction_are_not_zero_loads() {
        let trial = || Trial::new(1000, G, [0.; 3], 0.).unwrap();
        let mut missing_ball = trial();
        assert!(missing_ball.backend.remove(missing_ball.ball));
        assert!(missing_ball.step().is_err());

        let mut missing_floor = trial();
        assert!(missing_floor.backend.remove(missing_floor.floor));
        assert!(missing_floor.step().is_err());

        let mut reversed = trial();
        std::mem::swap(&mut reversed.ball, &mut reversed.floor);
        let error = reversed.step().unwrap_err();
        assert!(error.to_string().contains("invalid upward impulse"));
    }

    #[test]
    fn transient_nonfinite_observations_fail_before_peak_reduction() {
        let mut trial = Trial::new(1000, G, [0.; 3], 0.).unwrap();
        let (mut state, normal) = trial.step().unwrap();
        assert!(measurement(state, f64::NAN).is_err());
        state.position[2] = f64::NAN;
        assert!(measurement(state, normal).is_err());
        state.position[2] = RADIUS;
        state.velocity[0] = f64::INFINITY;
        assert!(measurement(state, normal).is_err());
    }

    #[test]
    fn comparison_rejects_nonfinite_or_out_of_budget_values() {
        assert!(compare(&[("reaction", 0., 0., f64::NAN)]).is_err());
        assert!(compare(&[("reaction", 0., 0., -1.)]).is_err());
        assert!(compare(&[("reaction", f64::NAN, 0., 1.)]).is_err());
        assert!(compare(&[("reaction", -2., 0., 1.)]).is_err());
        assert!(compare(&[("reaction", -1., 0., 1.)]).is_ok());
    }
}
