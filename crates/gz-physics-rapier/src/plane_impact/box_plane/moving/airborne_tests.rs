// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const A: f64 = 0.18;
const H: f64 = 0.6 * A + 0.03;
const L: f64 = 0.12;
const THETA: f64 = 0.6;
const K: f64 = 0.0102 + 1.2 * A * A;
const I: f64 = 0.024925;

fn height(q: f64) -> f64 {
    H * q.cos() + L * q.sin()
}
fn slope(q: f64) -> f64 {
    H * q.sin() - L * q.cos()
}

// When the hinge passes through the shank COM the two absolute angular
// accelerations are constant in flight. Choose a toe at rest with zero
// normal force. The leading term of the opening gap is cubic in time.
fn launch(torque: f64) -> (Rig, f64) {
    let w = ((G - slope(THETA) * torque / K) / height(THETA)).sqrt();
    (pivot(THETA, w), w)
}
fn pivot(theta: f64, w: f64) -> Rig {
    let q = Rotation::from_rotation_y(theta);
    let mut rig = Rig::with_offset(0., 0., q, 0., A * Vector::Z);
    rig.w.world.gravity.z = -G;
    let velocity = -slope(theta) * w * Vector::Z;
    let spin = w * Vector::Y;
    let dv = spin.cross(q * (-A * Vector::Z));
    rig.w
        .set_world_velocity(rig.ids[0], (velocity - 0.4 * dv).into(), [0.; 3])
        .unwrap();
    rig.w
        .set_world_velocity(rig.ids[1], (velocity + 0.6 * dv).into(), spin.into())
        .unwrap();
    rig
}
fn drive(r: &mut Rig, torque: f64, dt: Duration) -> MovingAnkleStep {
    r.w.add_joint_effort(r.j, torque).unwrap();
    r.w.step_moving_ankle_plane(r.j, r.plane, dt).unwrap()
}

#[test]
fn zero_speed_zero_load_launch_is_ballistic_with_exact_motor_work() {
    for torque in [0., 0.03, -0.08] {
        let (mut r, w) = launch(torque);
        for i in 1..=5 {
            let h = drive(&mut r, torque, DT);
            let t = i as f64 * DT.as_secs_f64();
            let q = THETA + w * t + 0.5 * t * t * torque / K;
            let [s, f] = r.states();
            if i == 1 {
                near(h.liftoff_time_s.unwrap(), 0.);
                near(h.support.unwrap().normal_impulse_ns, 0.);
            } else {
                assert!(h.liftoff_time_s.is_none() && h.support.is_none());
            }
            near(h.airborne_duration_s, DT.as_secs_f64());
            assert!(h.strike.impact.is_none());
            near(f.w.y, w + torque * t / K);
            near(s.w.y, -torque * t / I);
            near(
                (f.x + f.q * TOE).z,
                height(THETA) - slope(THETA) * w * t - 0.5 * G * t * t - height(q),
            );
            near(
                h.motor_work_j,
                torque * 0.002 * (w + torque * (1. / K + 1. / I) * (t - 0.001)),
            );
        }
    }
}

#[test]
fn takeoff_and_return_inside_one_step_have_distinct_clocks() {
    let torque = -0.08;
    let (mut r, w) = launch(torque);
    let gap = |t: f64| {
        height(THETA)
            - slope(THETA) * w * t
            - 0.5 * G * t * t
            - height(THETA + w * t + 0.5 * torque * t * t / K)
    };
    let (mut a, mut b) = (0.01, 0.015);
    assert!(gap(a) > 0. && gap(b) < 0.);
    for _ in 0..48 {
        let mid = (a + b) * 0.5;
        if gap(mid) > 0. {
            a = mid;
        } else {
            b = mid;
        }
    }
    let hit = drive(&mut r, torque, Duration::from_millis(15));
    let event = hit.strike.impact.unwrap();
    near(event.time_s, b);
    near(hit.liftoff_time_s.unwrap(), 0.);
    near(hit.airborne_duration_s, b);
    let load = hit.support.unwrap();
    near(load.duration_s, 0.015 - b);
    assert!(load.normal_impulse_ns > 0.);
    let obs = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap().unwrap();
    assert!(obs.loaded_at_end);
    near(
        obs.magnitude,
        event.normal_impulse_ns + load.normal_impulse_ns,
    );
}

#[test]
fn the_same_unloaded_pose_with_reversed_motion_regains_compression() {
    for torque in [0., 0.03, -0.08] {
        let (mut r, _) = launch(torque);
        for (id, state) in r.ids.into_iter().zip(r.states()) {
            r.w.set_world_velocity(id, (-state.v).into(), (-state.w).into())
                .unwrap();
        }
        let h = drive(&mut r, torque, DT);
        assert_eq!(h.liftoff_time_s, None);
        assert_eq!(h.airborne_duration_s, 0.);
        let support = h.support.unwrap();
        assert!(support.normal_impulse_ns > 0. && support.corner_forces_n[1] > 0.);
    }
}

#[test]
fn a_shallow_touchdown_after_an_initially_stationary_departure_is_not_lost() {
    let (mut r, _) = launch(-0.1);
    let h = drive(&mut r, -0.1, DT);
    let hit = h.strike.impact.unwrap();
    assert!((hit.time_s - 0.001377107).abs() < 5e-9, "{hit:?}");
    assert!((hit.incoming_speed_m_s + 5.83e-8).abs() < 1e-10);
    assert!(hit.normal_impulse_ns > 0.);
    assert!(h.support.unwrap().corner_forces_n[1] > 0.);
}

#[test]
fn release_at_a_step_boundary_belongs_to_the_next_motor_command() {
    let (mut r, _) = launch(0.);
    let reverse = |r: &mut Rig| {
        for (id, s) in r.ids.into_iter().zip(r.states()) {
            r.w.set_world_velocity(id, (-s.v).into(), (-s.w).into())
                .unwrap();
        }
    };
    reverse(&mut r);
    drive(&mut r, 0., DT);
    reverse(&mut r);
    let first = drive(&mut r, 0., DT);
    assert_eq!(first.liftoff_time_s, None);
    assert_eq!(first.airborne_duration_s, 0.);
    let load = first.support.unwrap();
    assert!(load.normal_impulse_ns > 0.);
    near(load.corner_forces_n.iter().sum(), 0.);
    let second = drive(&mut r, 0., DT);
    assert_eq!(second.liftoff_time_s, Some(0.));
    assert_eq!(second.airborne_duration_s, DT.as_secs_f64());
    assert!(r.states()[1].v.z.is_finite());
}

#[test]
fn an_interior_loss_of_compression_cannot_pass_as_continuous_support() {
    // Fastest descent of the load occurs just before the COM passes
    // over the toe. Compression is positive at 0, 50, 100 and 200 us.
    let w = ((G + 5e-8) / L.hypot(H)).sqrt();
    let q = L.atan2(H) - w * 25e-6;
    let mut r = pivot(q, w);
    let old = r.states();
    let step =
        r.w.step_moving_ankle_plane(r.j, r.plane, Duration::from_micros(200));
    match step {
        Ok(step) => assert!(step.liftoff_time_s.is_some_and(|t| t > 0. && t < 25e-6)),
        // The gap at the apex is below one floating-point spacing.
        Err(_) => {
            for (a, b) in old.into_iter().zip(r.states()) {
                assert_eq!(a.x, b.x);
                assert_eq!(a.v, b.v);
            }
        }
    }
}
