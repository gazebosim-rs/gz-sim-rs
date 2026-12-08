// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const M: f64 = 5.;
const W: f64 = HALF[1].y;
const H: f64 = HALF[1].z + 0.6 * 0.245;

fn slide(mu: f64, velocity: Vector) -> Rig {
    let mut rig = Rig::with_offset(0., 0., Rotation::IDENTITY, 0.2, 0.045 * Vector::Z);
    rig.w.world.gravity.z = -G;
    rig.materials(mu, mu);
    for id in rig.ids {
        rig.w
            .set_world_velocity(id, velocity.into(), [0.; 3])
            .unwrap();
    }
    rig
}

#[test]
fn sideways_arrest_integrates_each_corner_through_the_instant_of_stop() {
    for direction in [-1., 1.] {
        for mu in [0.16, W / H] {
            for ns in [1_999_999, 2_000_000, 2_000_001, 20_000_000] {
                let dt = Duration::from_nanos(ns);
                let t = dt.as_secs_f64();
                let stop = 0.002;
                let u = direction * mu * G * stop;
                let v = direction * mu * G * (stop - t).max(0.);
                let mut rig = slide(mu, u * Vector::Y);
                let step = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
                let load = step.support.unwrap();
                let dy = (u * u - v * v) / (2. * direction * mu * G);
                assert_eq!(load.sticking, t >= stop);
                near(load.slip_distance_m, dy.abs());
                near(load.friction_loss_j, 0.5 * M * (u * u - v * v));
                near(load.tangential_impulse_ns[1], M * (v - u));
                near(step.mean_hinge_force_n[1], MASS[0] * (u - v) / t);
                let shift = direction * mu * H;
                near(
                    load.center_of_pressure_m[1],
                    dy + if t < stop { shift } else { 0. },
                );
                for k in 0..4 {
                    let fraction = if k < 2 { -shift / W } else { shift / W };
                    near(
                        load.corner_impulses_ns[k],
                        M * G / 4. * (t + fraction * t.min(stop)),
                    );
                    near(
                        load.corner_forces_n[k],
                        M * G / 4. * if t < stop { 1. + fraction } else { 1. },
                    );
                }
                for s in rig.states() {
                    near(s.x.y, dy);
                    small(s.v - v * Vector::Y);
                    small(s.w);
                }
                if t >= stop {
                    rig.step(DT).unwrap();
                    near(rig.states()[1].x.y, dy);
                }
            }
        }
    }
}

#[test]
fn side_return_preserves_angular_momentum_about_the_new_pivot() {
    // Incoming rigid rotation around the old edge. About the arriving
    // edge the impulse moment is zero. Solve for the outgoing roll rate.
    let i = roll_inertia();
    for dir in [-1., 1.] {
        let mut rig = slide(0.55, Vector::ZERO);
        let omega = 1.25 * dir;
        for (id, state) in rig.ids.into_iter().zip(rig.states()) {
            let v = [0., -state.x.z * omega, -W * omega.abs()];
            rig.w.set_world_velocity(id, v, [omega, 0., 0.]).unwrap();
        }
        let r = rig.w.step_moving_ankle_plane(rig.j, rig.plane, DT).unwrap();
        let out = omega * (i + M * (H * H - W * W)) / (i + M * (H * H + W * W));
        let j = M * W * (out.abs() + omega.abs());
        assert!(r.sticking);
        near(r.strike.impact.unwrap().normal_impulse_ns, j);
        near(r.tangential_impulse_ns[1], M * H * (omega - out));
        for (k, c) in r.sole.unwrap().into_iter().enumerate() {
            if (k < 2) == (dir > 0.) {
                near(c.impact.normal_impulse_ns, 0.5 * j);
                near(c.impact.outgoing_speed_m_s, 0.);
            } else {
                near(c.impact.normal_impulse_ns, 0.);
                near(c.impact.outgoing_speed_m_s, 2. * W * out.abs());
            }
        }
        near(rig.w.joint_state(rig.j).unwrap().velocity, 0.);
    }
}

#[test]
fn mixed_motion_and_unloading_the_last_side_fail_atomically() {
    slide(0.25, Vector::X + Vector::Y).unchanged_after_rejection(DT);
    let mut rig = slide(0., Vector::ZERO);
    // The required normal load is tensile even at the initial instant.
    for (id, s) in rig.ids.into_iter().zip(rig.states()) {
        rig.w
            .set_world_velocity(id, [0., -10. * s.x.z, 10. * W], [10., 0., 0.])
            .unwrap();
    }
    rig.unchanged_after_rejection(DT);
}

fn roll_inertia() -> f64 {
    MASS[0] * (HALF[0].y.powi(2) + HALF[0].z.powi(2)) / 3.
        + MASS[1] * (W * W + HALF[1].z.powi(2)) / 3.
        + 1.2 * 0.245_f64.powi(2)
}

#[test]
fn crossing_the_pressure_limit_starts_roll_and_changes_normal_load() {
    let mu = 1.001 * W / H;
    let i = roll_inertia();
    let denom = i + M * W * (W - mu * H);
    let normal = M * G * i / denom;
    let alpha = normal * (W - mu * H) / i;
    let mut rig = slide(mu, Vector::Y);
    let dt = Duration::from_micros(1);
    let step = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
    let load = step.support.unwrap();
    assert!(normal > M * G && alpha < 0.);
    near(load.corner_forces_n[0], 0.);
    near(load.corner_forces_n[2], normal / 2.);
    near(load.tangential_force_n[1], -mu * normal);
    for state in rig.states() {
        near(state.w.x / dt.as_secs_f64(), alpha);
    }
    // No finite sliding solution when the friction moment cancels
    // the angular inertia term in the simultaneous force balance.
    let singular = (i + M * W * W) / (M * W * H);
    slide(singular, Vector::Y).unchanged_after_rejection(dt);
}
