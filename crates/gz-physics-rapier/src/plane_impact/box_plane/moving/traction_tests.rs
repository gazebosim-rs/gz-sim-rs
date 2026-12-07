// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const M: f64 = 5.;
const MU: f64 = 0.25;

fn flat(b: f64, mu: f64, v: Vector) -> Rig {
    let a = if b == 0. { 0.18 } else { 0.045 };
    let mut rig = Rig::with_offset(0., 0., Rotation::IDENTITY, b, a * Vector::Z);
    rig.w.world.gravity.z = -G;
    rig.materials(mu, mu);
    for id in rig.ids {
        rig.w.set_world_velocity(id, v.into(), [0.; 3]).unwrap();
    }
    rig
}

#[test]
fn a_free_slider_stops_once_even_at_the_step_boundary() {
    // Place the shank center at the hinge. Neither link rotates, so the
    // whole system decelerates at mu*g until the analytical stop time.
    for direction in [-1., 1.] {
        for ns in [1_999_999, 2_000_000, 2_000_001, 20_000_000] {
            let dt = Duration::from_nanos(ns);
            let t = dt.as_secs_f64();
            let stop = 0.002;
            let u = direction * MU * G * stop;
            let v = direction * MU * G * (stop - t).max(0.);
            let mut rig = flat(0., MU, u * Vector::X);
            let step = rig.w.step_moving_ankle_plane(rig.j, rig.plane, dt).unwrap();
            let load = step.support.unwrap();
            let distance = (u * u - v * v) / (2. * MU * G);
            assert_eq!(load.sticking, t >= stop, "time {t}, {load:?}");
            near(load.slip_velocity_m_s[0], v);
            near(load.slip_distance_m, distance);
            near(load.friction_loss_j, 0.5 * M * (u * u - v * v));
            near(load.tangential_impulse_ns[0], M * (v - u));
            near(step.mean_hinge_force_n[0], -MASS[0] * (v - u) / t);
            let force = if t >= stop {
                0.
            } else {
                -direction * MU * M * G
            };
            near(load.tangential_force_n[0], force);
            near(
                load.center_of_pressure_m[0],
                direction * distance - (0.6 * 0.18 + 0.03) * force / (M * G),
            );
            for s in rig.states() {
                near(s.x.x, direction * distance);
                small(s.v - v * Vector::X);
                small(s.w);
            }
            if t >= stop {
                for _ in 0..20 {
                    let load = rig.landing().support.unwrap();
                    assert!(load.sticking);
                    near(load.slip_distance_m, 0.);
                    near(load.tangential_impulse_ns[0], 0.);
                }
            }
        }
    }
}

#[test]
fn motor_breakaway_depends_on_the_loaded_shank_inertia() {
    // At rest with the sole held fixed the leg pivots about its ankle.
    // The floor supplies the full horizontal acceleration of the leg COM.
    let b = 0.2;
    let inertia = MASS[0] * ((HALF[0].x.powi(2) + HALF[0].z.powi(2)) / 3. + b * b);
    for torque in [-2., 2.] {
        let hold = -torque * MASS[0] * b / inertia;
        let threshold = hold.abs() / (M * G);
        for ratio in [0.9999, 1.0001] {
            let mu = threshold * ratio;
            let mut rig = flat(b, mu, Vector::ZERO);
            rig.w.add_joint_effort(rig.j, torque).unwrap();
            let load = rig
                .w
                .step_moving_ankle_plane(rig.j, rig.plane, Duration::from_micros(1))
                .unwrap()
                .support
                .unwrap();
            assert_eq!(load.sticking, ratio > 1.);
            if load.sticking {
                near(load.tangential_force_n[0], hold);
                near(load.slip_velocity_m_s[0], 0.);
                near(load.friction_loss_j, 0.);
            } else {
                near(
                    load.tangential_force_n[0],
                    hold.signum() * mu * load.corner_forces_n.iter().sum::<f64>(),
                );
                assert!(load.slip_velocity_m_s[0] * hold < 0.);
                assert!(load.friction_loss_j > 0.);
            }
        }
    }
}

#[test]
fn lateral_sliding_does_not_consume_motor_effort_or_publish_partial_motion() {
    let mut rig = flat(0.2, MU, Vector::Y);
    rig.w.add_joint_effort(rig.j, 1.).unwrap();
    rig.unchanged_after_rejection(DT);
    assert_eq!(rig.w.pending_joint_effort(rig.j), Some(1.));
    rig.materials(0., 0.);
    let load = rig.landing().support.unwrap();
    assert!(!load.sticking);
    near(load.slip_velocity_m_s[1], 1.);
    near(load.tangential_impulse_ns[0], 0.);
}

#[test]
fn sliding_can_stop_and_restart_between_two_positive_speed_samples() {
    // Gravity on the tilting shank changes the sign of the tangential
    // acceleration at 25 us. Continuing the old slide gives positive
    // slip at 0, 50, 100 and 200 us, hiding a brief period of grip.
    const TORQUE: f64 = 2.925475054153125;
    let setup = || {
        let mut rig = flat(0.2, MU, 2e-9 * Vector::X);
        rig.w
            .set_world_velocity(rig.ids[0], [2e-9 - 0.2, 0., 0.], [0., -1., 0.])
            .unwrap();
        rig
    };
    let drive = |r: &mut Rig, us| {
        r.w.add_joint_effort(r.j, TORQUE).unwrap();
        r.w.step_moving_ankle_plane(r.j, r.plane, Duration::from_micros(us))
            .unwrap()
            .support
            .unwrap()
    };
    let mut fine = setup();
    let mut coarse = setup();
    let whole = drive(&mut coarse, 200);
    let mut impulse = 0.;
    for i in 1..=200 {
        let part = drive(&mut fine, 1);
        if [1, 7, 8, 20, 30, 200].contains(&i) {
            assert_eq!(part.sticking, (8..=20).contains(&i), "sample {i}");
        }
        impulse += part.tangential_impulse_ns[0];
    }
    assert!(whole.slip_velocity_m_s[0] > 0.);
    near(impulse, whole.tangential_impulse_ns[0]);
    for (a, b) in fine.states().into_iter().zip(coarse.states()) {
        small(a.w - b.w);
        small(a.v - b.v);
    }
}

#[test]
fn arrest_at_the_boundary_can_unload_the_heel_immediately() {
    // At rest the torque needs more pressure at the toe than the flat
    // constraint allows. Before arrest the friction moment holds it flat.
    let b = 0.2;
    let force = 0.5 * M * G;
    let k = 0.024925 + 1.2 * b * b;
    let acceleration = force / M + 0.6 * b * (5. + 0.6 * b * force) / k;
    for ns in [999, 1000, 1001] {
        let mut rig = flat(b, 0.5, -1e-6 * acceleration * Vector::X);
        rig.w.add_joint_effort(rig.j, 5.).unwrap();
        let load = rig
            .w
            .step_moving_ankle_plane(rig.j, rig.plane, Duration::from_nanos(ns))
            .unwrap()
            .support
            .unwrap();
        assert_eq!(load.corner_forces_n[0] == 0., ns >= 1000);
        assert_eq!(rig.states()[1].w.y > 1e-12, ns > 1000);
    }
}

#[test]
fn flat_landing_accounts_for_impact_and_continuous_friction_once_each() {
    let t = 0.001;
    let speed = 1.8;
    for u in [0.1_f64, 0.451, 0.9] {
        let gap = (speed - 0.5 * G * t) * t;
        let mut r = Rig::with_offset(gap, 0., Rotation::IDENTITY, 0., 0.18 * Vector::Z);
        r.materials(MU, MU);
        r.w.world.gravity.z = -G;
        for id in r.ids {
            r.w.set_world_velocity(id, [u, 0., -speed + G * t], [0.; 3])
                .unwrap();
        }
        let step = r.landing();
        let support = step.support.unwrap();
        let incoming = (u - MU * speed).max(0.);
        let v = (incoming - MU * G * t).max(0.);
        near(step.strike.impact.unwrap().time_s, t);
        near(step.tangential_impulse_ns[0], M * (incoming - u));
        near(step.outgoing_tangent_m_s[0], incoming);
        assert_eq!(step.sticking, incoming == 0.);
        assert_eq!(support.sticking, v == 0.);
        near(support.duration_s, t);
        near(support.tangential_impulse_ns[0], M * (v - incoming));
        near(
            support.friction_loss_j,
            M * (incoming * incoming - v * v) / 2.,
        );
        near(step.mean_hinge_force_n[0] * (2. * t), MASS[0] * (u - v));
        for state in r.states() {
            near(state.v.x, v);
            near(state.x.x, u * t + support.slip_distance_m);
        }
    }
}

#[test]
fn singular_sliding_load_leaves_the_step_available_for_retry() {
    // With a high ankle and forward slip, friction tips the sole onto
    // its toe. At mu=2 the sliding branch requires a tensile reaction.
    let mut rig = flat(0., 2., Vector::X);
    rig.unchanged_after_rejection(DT);
    rig.materials(MU, MU);
    let load = rig.landing().support.unwrap();
    near(load.tangential_force_n[0], -MU * M * G);
}

#[test]
fn a_positive_minimum_of_slip_does_not_cause_a_false_stop() {
    let mut r = flat(0.2, MU, 2e-8 * Vector::X);
    r.w.set_world_velocity(r.ids[0], [2e-8 - 0.2, 0., 0.], [0., -1., 0.])
        .unwrap();
    r.w.add_joint_effort(r.j, 2.925475054153125).unwrap();
    let load =
        r.w.step_moving_ankle_plane(r.j, r.plane, Duration::from_micros(200))
            .unwrap()
            .support
            .unwrap();
    assert!(!load.sticking);
    assert!(load.slip_velocity_m_s[0] > 2e-7);
    near(load.tangential_impulse_ns[0], -MU * load.normal_impulse_ns);
}
