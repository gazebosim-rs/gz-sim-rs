// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const M: f64 = MASS[0] + MASS[1];
const H: f64 = 0.03 + 0.6 * (0.2 + 0.045);
const U: Vector = Vector::new(0.8, 0.6, 0.);

fn rig(mu: f64, velocity: Vector, axis: Vector, offset: Vector) -> Rig {
    let mut r = Rig::with_axis(0., 0., Rotation::IDENTITY, 0.2, offset, axis);
    r.w.world.gravity.z = -G;
    r.materials(mu, mu);
    for id in r.ids {
        r.w.set_world_velocity(id, velocity.into(), [0.; 3])
            .unwrap();
    }
    r
}
fn centered(mu: f64, v: Vector) -> Rig {
    rig(mu, v, Vector::Y, 0.045 * Vector::Z)
}
fn brake(r: &mut Rig, dt: Duration) -> BrakedAnkleStep {
    r.w.step_braked_ankle_plane(r.j, r.plane, dt).unwrap()
}

#[test]
fn the_cone_limits_total_traction_and_each_corner_balances_moment() {
    let half = HALF[1];
    for direction in [
        U,
        -U,
        Vector::new(-0.8, 0.6, 0.),
        Vector::new(0.8, -0.6, 0.),
    ] {
        for (mu, contacts) in [(0.16, 4), (0.4, 3), (half.y / (H * 0.6), 2)] {
            let mut r = centered(mu, direction);
            let step = brake(&mut r, DT);
            let a = step.support;
            let force = Vector::from(a.tangential_force_n);
            small(force + mu * M * G * direction);
            near(force.length(), mu * M * G);
            near(
                step.mean_brake_torque_nm,
                0.2 * MASS[0] * mu * G * direction.x,
            );
            let [s, f] = r.states();
            let com = f.x + MASS[0] / M * (s.x - f.x);
            let mut moment = Vector::ZERO;
            let mut total = 0.;
            for (k, n) in a.corner_forces_n.into_iter().enumerate() {
                assert!(n >= 0.);
                total += n;
                let offset = Vector::new(
                    if k & 1 == 0 { -half.x } else { half.x },
                    if k & 2 == 0 { -half.y } else { half.y },
                    -half.z,
                );
                moment += (f.x + offset - com).cross(n * (Vector::Z - mu * direction));
            }
            near(total, M * G);
            small(moment);
            assert_eq!(
                a.corner_forces_n.iter().filter(|&&n| n > 1e-10).count(),
                contacts
            );
            small(Vector::from(a.center_of_pressure_m) - (com + H * (mu * direction - Vector::Z)));
            small(
                Vector::from(step.mean_hinge_force_n) - MASS[0] * G * (mu * direction - Vector::Z),
            );
        }
    }
}

#[test]
fn a_corner_limit_slide_transfers_weight_once_at_the_stop() {
    let offset = HALF[1].with_z(0.);
    let dir = offset.normalize();
    let mu = offset.length() / H;
    let t = 0.002;
    let v = mu * G * t;
    for ns in [1_999_999, 2_000_000, 2_000_001, 20_000_000] {
        let mut r = centered(mu, dir * v);
        let dt = Duration::from_nanos(ns);
        let span = dt.as_secs_f64();
        let moving = span.min(t);
        let speed = mu * G * (t - moving);
        let step = brake(&mut r, dt);
        let a = step.support;
        let distance = (v * v - speed * speed) / (2. * mu * G);
        assert_eq!(a.sticking, span >= t);
        near(a.slip_distance_m, distance);
        near(a.friction_loss_j, 0.5 * M * (v * v - speed * speed));
        small(Vector::from(a.tangential_impulse_ns) + M * (v - speed) * dir);
        small(Vector::from(a.slip_velocity_m_s) - dir * speed);
        near(
            step.mean_brake_torque_nm,
            0.2 * MASS[0] * mu * G * dir.x * moving / span,
        );
        for k in 0..4 {
            let portion = if k == 3 { 1. } else { 0. };
            near(
                a.corner_forces_n[k],
                M * G * (if span >= t { 0.25 } else { portion }),
            );
            near(
                a.corner_impulses_ns[k],
                M * G * (moving * portion + (span - moving) * 0.25),
            );
        }
        for state in r.states() {
            small(state.x.with_z(0.) - dir * distance);
            small(state.v - dir * speed);
            small(state.w);
        }
        if span >= t {
            let rest = brake(&mut r, DT);
            assert!(rest.support.sticking);
            near(rest.mean_brake_torque_nm, 0.);
            near(rest.support.slip_distance_m, 0.);
        }
    }
}

#[test]
fn brake_is_opt_in_and_a_hinge_through_the_mass_center_needs_none() {
    let mut free = Rig::with_offset(0., 0., Rotation::IDENTITY, 0., 0.2 * Vector::Z);
    free.w.world.gravity.z = -G;
    free.materials(0.3, 0.3);
    for id in free.ids {
        free.w.set_world_velocity(id, U.into(), [0.; 3]).unwrap();
    }
    let step = free
        .w
        .step_moving_ankle_sequence(free.j, free.plane, DT)
        .unwrap();
    let a = step.support.unwrap();
    small(Vector::from(a.tangential_force_n) + 0.3 * M * G * U);
    small(Vector::from(a.center_of_pressure_m) - free.states()[1].x.with_z(0.) - 0.15 * 0.3 * U);
    near(free.w.joint_state(free.j).unwrap().velocity, 0.);
    let mut r = centered(0.3, U);
    brake(&mut r, DT);
    r.unchanged_after_rejection(DT);
    let mut reversed = rig(0.3, U, -Vector::Y, 0.045 * Vector::Z);
    near(
        brake(&mut reversed, DT).mean_brake_torque_nm,
        -0.2 * MASS[0] * 0.3 * G * U.x,
    );
}

#[test]
fn pressure_outside_the_sole_or_nonzero_spin_cannot_start_a_braked_step() {
    let mut r = centered(HALF[1].y / (H * U.y) * 1.000001, U);
    let reject = |r: &mut Rig| {
        let before = r.ids.map(|id| r.w.state(id));
        let joint = r.w.joint_state(r.j);
        assert!(r.w.step_braked_ankle_plane(r.j, r.plane, DT).is_err());
        assert_eq!(before, r.ids.map(|id| r.w.state(id)));
        assert_eq!(joint, r.w.joint_state(r.j));
    };
    reject(&mut r);
    r.materials(0.2, 0.2);
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(brake(&mut r, Duration::ZERO), BrakedAnkleStep::default());
    reject(&mut r);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
    let mut rotating = rig(0.2, U, Vector::Y, OFFSET);
    rotating.spin(Vector::ZERO, 0.1);
    reject(&mut rotating);
    reject(&mut Rig::new(0.001, 0.));
}

#[test]
fn an_offset_hinge_shifts_static_pressure_and_a_smooth_floor_preserves_speed() {
    let mut r = rig(0.3, Vector::ZERO, Vector::Y, OFFSET);
    let a = brake(&mut r, DT);
    near(a.support.center_of_pressure_m[0], OFFSET.x * MASS[0] / M);
    near(a.support.center_of_pressure_m[1], 0.);
    near(a.mean_brake_torque_nm, 0.);
    let mut coast = centered(0., U);
    let step = brake(&mut coast, DT);
    assert!(!step.support.sticking);
    near(step.support.friction_loss_j, 0.);
    near(step.support.slip_distance_m, 0.);
    small(coast.states()[1].v - U);
    small(coast.states()[1].x.with_z(0.) - DT.as_secs_f64() * U);
}

#[test]
fn a_leaning_shank_needs_holding_torque_even_after_slip_ends() {
    let mu = 0.25;
    let pitch = 0.31;
    let mut r = centered(mu, U * (mu * G * 0.001));
    let [mut s, f] = r.states();
    s.q = Rotation::from_rotation_y(pitch);
    let arm = s.q * (0.2 * Vector::Z);
    s.x = f.x + 0.045 * Vector::Z + arm;
    r.w.write_links(r.ids, [s, f]);
    r.w.publish_plane_hinge(r.j, -pitch);
    let start = r.w.joint_state(r.j).unwrap();
    let step = brake(&mut r, DT);
    let hold = MASS[0] * G * arm.x;
    let drag = MASS[0] * G * mu * U.x * arm.z;
    near(step.mean_brake_torque_nm, hold + 0.5 * drag);
    assert!(step.support.sticking);
    let rest = brake(&mut r, DT);
    near(rest.mean_brake_torque_nm, hold);
    near(
        rest.support.center_of_pressure_m[0],
        r.states()[1].x.x + MASS[0] * arm.x / M,
    );
    assert_eq!(r.w.joint_state(r.j).unwrap(), start);
    let [leg, foot] = r.states();
    small(leg.x - arm - foot.x - 0.045 * Vector::Z);
}
