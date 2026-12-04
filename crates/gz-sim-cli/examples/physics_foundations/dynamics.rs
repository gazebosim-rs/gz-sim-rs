// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Check the advancing backend against equations that do not call its solver.
use glam::{DQuat, DVec3};
use gz_physics::{BodySpec, BodyState, DynamicBackend, Inertia, RotationSpec, Shape};
use gz_physics_multifidelity::MultiFidelityBackend;
use serde_json::{Value, json};
use std::{error::Error, time::Duration};

#[path = "dynamics/accuracy.rs"]
mod accuracy;
#[path = "dynamics/arm.rs"]
mod arm;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn bound(metric: &str, error: f64, limit: f64) -> Result<()> {
    if !(0.0..=limit).contains(&error) {
        return Err(format!("{metric}: {error} outside [0, {limit}]").into());
    }
    Ok(())
}

fn inertia([xx, yy, zz]: [f64; 3]) -> Inertia {
    Inertia {
        center: [0.; 3],
        orientation: DQuat::IDENTITY.to_array(),
        tensor: [xx, yy, zz, 0., 0., 0.],
    }
}

const MASS: f64 = 2.5;
const MOMENTS: DVec3 = DVec3::new(0.19, 0.28, 0.35);
const VELOCITY: DVec3 = DVec3::new(-0.4, 0.3, 0.7);
const ORIGIN: DVec3 = DVec3::new(0.1, -0.3, 0.2);

fn initial_pose() -> DQuat {
    DQuat::from_rotation_y(0.7) * DQuat::from_rotation_x(-0.4)
}

fn body(world: &mut MultiFidelityBackend, omega: DVec3) -> Result<gz_physics::BodyId> {
    Ok(world.spawn_link(
        BodySpec {
            shape: Shape::Box {
                half_extents: [0.4, 0.3, 0.2],
            },
            mass: Some(MASS),
            position: ORIGIN.to_array(),
            velocity: VELOCITY.to_array(),
        },
        RotationSpec {
            orientation: initial_pose().to_array(),
            angular_velocity: omega.to_array(),
        },
        Some(inertia(MOMENTS.to_array())),
    )?)
}

fn angle_error(observed: DQuat, expected: DQuat) -> Result<f64> {
    bound(
        "quaternion norm error",
        (observed.length_squared() - 1.).abs(),
        1e-10,
    )?;
    let dq = observed * expected.inverse();
    // q and -q represent the same rotation. atan2 keeps small angles resolved.
    Ok(2. * dq.xyz().length().atan2(dq.w.abs()))
}

#[derive(Clone, Copy)]
struct EndpointError {
    position: f64,
    angle: f64,
    velocity: f64,
    angular_velocity: f64,
}

fn endpoint_error(
    state: BodyState,
    exact: BodyState,
    limits: [f64; 2],
    previous: Option<EndpointError>,
) -> Result<EndpointError> {
    let distance = |a: [f64; 3], b: [f64; 3]| DVec3::from(a).distance(DVec3::from(b));
    let error = EndpointError {
        position: distance(state.position, exact.position),
        angle: angle_error(
            DQuat::from_array(state.orientation),
            DQuat::from_array(exact.orientation),
        )?,
        velocity: distance(state.velocity, exact.velocity),
        angular_velocity: distance(state.angular_velocity, exact.angular_velocity),
    };
    bound("forced velocity error (m/s)", error.velocity, 1e-10)?;
    bound(
        "forced angular rate error (rad/s)",
        error.angular_velocity,
        1e-10,
    )?;
    bound(
        "forced position error (m)",
        error.position,
        limits[0] + 1e-12,
    )?;
    bound(
        "forced orientation error (rad)",
        error.angle,
        limits[1] + 1e-12,
    )?;
    if let Some(old) = previous {
        bound(
            "position error after halving dt",
            error.position,
            0.55 * old.position + 1e-12,
        )?;
        bound(
            "angle error after halving dt",
            error.angle,
            0.55 * old.angle + 1e-12,
        )?;
    }
    Ok(error)
}

fn forced_motion() -> Result<Value> {
    // A torque along a tilted principal axis leaves it fixed in world space.
    // Compare both pose and rate to continuous time at the same physical end time.
    let axis = initial_pose() * DVec3::Z;
    let force = DVec3::new(4., -2., 3.);
    let gravity = DVec3::new(0., 0., -9.81);
    let acceleration = gravity + force / MASS;
    let torque = 0.84;
    let alpha = torque / MOMENTS.z;
    let spin = -0.3;
    let t = 0.4;
    let position = ORIGIN + (VELOCITY + acceleration * (0.5 * t)) * t;
    let angle = t * (spin + 0.5 * alpha * t);
    let rotation = DQuat::from_axis_angle(axis, angle) * initial_pose();
    let exact = BodyState {
        position: position.to_array(),
        velocity: (VELOCITY + acceleration * t).to_array(),
        orientation: rotation.to_array(),
        angular_velocity: (axis * (spin + alpha * t)).to_array(),
    };
    let mut trials = Vec::new();
    let mut previous = None;
    for us in [4000, 2000, 1000, 500] {
        let dt = Duration::from_micros(us);
        let mut world = MultiFidelityBackend::new(gravity.to_array())?;
        let id = body(&mut world, spin * axis)?;
        for _ in 0..400_000 / us {
            world.add_world_wrench(id, force.to_array(), (torque * axis).to_array())?;
            world.step(dt)?;
        }
        let state = world.state(id).ok_or("missing driven body")?;
        // The first-order semi-implicit update incurs a*t*dt/2 for constant
        // acceleration without internal subdivision. Allow roundoff.
        let scale = 0.5 * t * dt.as_secs_f64();
        let limits = [acceleration.length() * scale, alpha * scale];
        let error = endpoint_error(state, exact, limits, previous)?;
        previous = Some(error);
        trials.push(json!({
            "step_us": us,
            "position_error_m": error.position,
            "orientation_error_rad": error.angle,
            "velocity_error_m_s": error.velocity,
            "angular_velocity_error_rad_s": error.angular_velocity
        }));
    }
    Ok(json!({
        "duration_s": t,
        "acceleration_m_s2": acceleration.to_array(),
        "angular_acceleration_rad_s2": (alpha * axis).to_array(),
        "trials": trials
    }))
}

fn conservation(omega: DVec3) -> Result<Value> {
    // Torque-free asymmetric top. Recompute L = R I Rᵀ ω about the center of
    // mass from each public state, including changes of the spin direction.
    let momentum = |q: DQuat, w: DVec3| q * (MOMENTS * (q.inverse() * w));
    let l0 = momentum(initial_pose(), omega);
    let p0 = MASS * VELOCITY;
    let kinetic = |p: DVec3, l: DVec3, w: DVec3| 0.5 * (p.length_squared() / MASS + w.dot(l));
    let e0 = kinetic(p0, l0, omega);
    let mut world = MultiFidelityBackend::new([0.; 3])?;
    let id = body(&mut world, omega)?;
    let mut peak = [0.0_f64; 3];
    let mut spin_change = 0.0_f64;
    for _ in 0..1000 {
        world.step(Duration::from_millis(1))?;
        let s = world.state(id).ok_or("missing free body")?;
        let p = MASS * DVec3::from(s.velocity);
        let w = DVec3::from(s.angular_velocity);
        let l = momentum(DQuat::from_array(s.orientation), w);
        let errors = [
            p.distance(p0) / p0.length(),
            l.distance(l0) / l0.length(),
            (kinetic(p, l, w) - e0).abs() / e0,
        ];
        for ((high, error), (name, limit)) in peak.iter_mut().zip(errors).zip([
            ("linear momentum drift", 1e-11),
            ("angular momentum drift", 5e-4),
            ("energy drift", 1e-4),
        ]) {
            bound(name, error, limit)?;
            *high = high.max(error);
        }
        spin_change = spin_change.max(w.distance(omega));
    }
    if spin_change < 0.1 {
        return Err("nonprincipal spin failed to precess".into());
    }
    Ok(json!({
        "duration_s": 1.,
        "step_us": 1000,
        "initial_kinetic_energy_j": e0,
        "peak_relative_linear_momentum_error": peak[0],
        "peak_relative_angular_momentum_error": peak[1],
        "peak_relative_kinetic_energy_error": peak[2],
        "peak_spin_change_rad_s": spin_change
    }))
}

pub(super) fn run() -> Result<Value> {
    Ok(json!({
        "forced_motion": forced_motion()?,
        "step_doubling": accuracy::check()?,
        "coupled_arm": arm::check()?,
        "conservation": conservation(DVec3::new(1.7, -0.6, 2.4))?
    }))
}

#[cfg(test)]
#[path = "dynamics/tests.rs"]
mod tests;
