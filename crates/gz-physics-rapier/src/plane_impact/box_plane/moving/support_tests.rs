// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const G: f64 = 9.81;
const CENTER: Vector = Vector::new(0., 0., 0.045);

fn supported(offset: Vector, arrival: f64) -> Rig {
    let mut r = Rig::with_offset(
        1.8 * arrival - 0.5 * G * arrival.powi(2),
        0.,
        Rotation::IDENTITY,
        0.2,
        offset,
    );
    r.w.world.gravity.z = -G;
    for id in r.ids {
        let vz = if arrival == 0. {
            0.
        } else {
            -1.8 + G * arrival
        };
        r.w.set_world_velocity(id, [0., 0., vz], [0.; 3]).unwrap();
    }
    r
}

fn energy(links: Links) -> f64 {
    totals(links).2 + G * (MASS[0] * links[0].x.z + MASS[1] * links[1].x.z)
}

#[test]
fn landing_and_weight_have_separate_intervals_and_one_pair_reaction() {
    for arrival in [0.0005, 0.001999999, 0.002] {
        let mut r = supported(OFFSET, arrival);
        let report = r.landing();
        let load = report.support.unwrap();
        let hit = report.strike.impact.unwrap();
        near(hit.time_s, arrival);
        near(hit.normal_impulse_ns, 9.);
        near(load.duration_s, 0.002 - arrival);
        near(load.normal_impulse_ns, 5. * G * load.duration_s);
        near(load.corner_impulses_ns.iter().sum(), load.normal_impulse_ns);
        near(load.center_of_pressure_m[0], 0.6 * OFFSET.x);
        let observation = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap().unwrap();
        near(observation.impulse[2], 9. + load.normal_impulse_ns);
        assert!(observation.loaded_at_end);
        near(
            report.mean_hinge_force_n[2],
            -3. * (1.8 + G * load.duration_s) / 0.002,
        );
        r.anchors();
        let next = r.landing();
        assert!(next.strike.impact.is_none());
        near(next.mean_hinge_force_n[2], -3. * G);
        near(next.support.unwrap().normal_impulse_ns, 5. * G * 0.002);
        r.anchors();
    }
}

#[test]
fn standing_after_impact_has_no_creep_or_repeated_strikes() {
    let mut r = supported(CENTER, 0.001);
    r.landing();
    let initial = r.states();
    for _ in 0..1000 {
        let step = r.landing();
        assert_eq!(step.strike, HingedBoxStep::default());
        for n in step.support.unwrap().corner_forces_n {
            near(n, 5. * G / 4.);
        }
    }
    for (a, b) in initial.into_iter().zip(r.states()) {
        small(a.x - b.x);
        small(b.w);
        small(b.v);
    }
}

fn drive(r: &mut Rig, torque: f64, dt: Duration) -> AnkleSupport {
    let initial = r.states();
    let (p, _, _) = totals(initial);
    let before = r.w.joint_state(r.j).unwrap().position;
    r.w.add_joint_effort(r.j, torque).unwrap();
    let step = r.w.step_moving_ankle_plane(r.j, r.plane, dt).unwrap();
    let load = step.support.unwrap();
    assert!(step.strike.impact.is_none() && step.sole.is_none() && step.edge.is_none());
    assert_eq!(r.w.pending_joint_effort(r.j), None);
    let after = r.states();
    let (p1, _, _) = totals(after);
    let travel = r.w.joint_state(r.j).unwrap().position - before;
    near(energy(after) - energy(initial), load.motor_work_j);
    near(load.motor_work_j, torque * travel);
    near(load.duration_s, dt.as_secs_f64());
    small(p1 - p - Vector::Z * (load.normal_impulse_ns - 5. * G * load.duration_s));
    near(load.corner_impulses_ns.iter().sum(), load.normal_impulse_ns);
    let foot = after[1];
    for i in 0..4 {
        let local = Vector::new(
            if i & 1 == 0 { -0.12 } else { 0.12 },
            if i & 2 == 0 { -0.06 } else { 0.06 },
            -0.03,
        );
        let gap = (foot.x + foot.q * local).z;
        assert!(gap >= -1e-12 && load.corner_forces_n[i] >= 0. && load.corner_impulses_ns[i] >= 0.);
        near(load.corner_forces_n[i] * gap, 0.);
    }
    small(
        MASS[0] * (after[0].v - initial[0].v + load.duration_s * G * Vector::Z)
            + Vector::from(step.mean_hinge_force_n) * load.duration_s,
    );
    load
}

#[test]
fn signed_torque_moves_pressure_before_tipping_and_accounts_for_work() {
    let pitch_mass = 0.024925 + 1.2 * 0.2 * 0.2;
    let gain = 1. + 0.045 * 1.2 * 0.2 / pitch_mass;
    let threshold = 5. * G * 0.12 / gain;
    for sign in [-1., 1.] {
        for scale in [0.5, 0.9999, 1.0001, 1.5] {
            let mut r = supported(CENTER, 0.);
            let torque = sign * threshold * scale;
            let load = drive(&mut r, torque, Duration::from_nanos(100));
            let [leg, foot] = r.states();
            if scale < 1. {
                near(load.center_of_pressure_m[0], 0.12 * sign * scale);
                near(leg.w.y, -1e-7 * torque / pitch_mass);
                small(foot.w);
            } else {
                let free = usize::from(sign < 0.);
                assert_eq!(load.corner_forces_n[free], 0.);
                assert!(foot.w.y * sign > 0.);
            }
            for _ in 0..10 {
                drive(&mut r, torque, DT);
            }
        }
    }
}

#[test]
fn a_delayed_lift_keeps_the_partial_impulse_on_the_released_edge() {
    let mut a = supported(CENTER, 0.);
    let mut b = supported(CENTER, 0.);
    let torque = 5. * G * 0.12 / (1. + 0.045 * 1.2 * 0.2 / 0.072925) - 0.01;
    let coarse = drive(&mut a, torque, Duration::from_millis(10));
    let mut unloaded = 0.;
    for _ in 0..40 {
        unloaded += drive(&mut b, torque, Duration::from_micros(250)).corner_impulses_ns[0];
    }
    assert_eq!(coarse.corner_forces_n[0], 0.);
    assert!(unloaded > 0.);
    near(coarse.corner_impulses_ns[0], unloaded);
    for (x, y) in a.states().into_iter().zip(b.states()) {
        small(x.x - y.x);
        small(x.v - y.v);
        small(x.w - y.w);
    }
}

#[test]
fn planar_effort_is_consumed_only_on_success_and_can_launch_the_foot() {
    let mut flight = supported(CENTER.with_y(0.01), 0.001);
    flight.w.add_joint_effort(flight.j, 0.).unwrap();
    flight.unchanged_after_rejection(DT);
    assert_eq!(flight.w.pending_joint_effort(flight.j), Some(0.));
    let mut r = supported(CENTER, 0.);
    for _ in 0..2 {
        r.w.add_joint_effort(r.j, 4.).unwrap();
    }
    assert_eq!(r.step(Duration::ZERO).unwrap(), HingedBoxStep::default());
    assert_eq!(r.w.pending_joint_effort(r.j), Some(8.));
    assert!(r.landing().support.is_some());
    r.w.add_joint_effort(r.j, -20.).unwrap();
    let lift = r.landing();
    assert_eq!(lift.liftoff_time_s, Some(0.));
    assert_eq!(r.w.pending_joint_effort(r.j), None);
    assert!(r.states()[1].x.z > 0.03);
    let mut skew = supported(CENTER.with_y(0.01), 0.);
    skew.unchanged_after_rejection(DT);
    let mut moving = supported(CENTER, 0.);
    moving.w.world.gravity.x = 1.;
    moving.unchanged_after_rejection(DT);
}

#[test]
fn a_nonplanar_plastic_strike_at_the_right_boundary_still_completes() {
    let t = DT.as_secs_f64();
    let mut r = Rig::new(1.8 * t + 0.5 * G * t * t, 0.);
    r.w.world.gravity.z = -G;
    let event = r.landing();
    assert!(event.support.is_none());
    near(event.strike.impact.unwrap().time_s, t);
    r.unchanged_after_rejection(DT);
}

#[test]
fn reversing_the_axis_and_effort_preserves_the_world_reaction() {
    let mut a = supported(CENTER, 0.);
    let mut b = Rig::with_axis(0., 0., Rotation::IDENTITY, 0.2, CENTER, -Vector::Y);
    b.w.world.gravity.z = -G;
    for id in b.ids {
        b.w.set_world_velocity(id, [0.; 3], [0.; 3]).unwrap();
    }
    for _ in 0..20 {
        let x = drive(&mut a, 8., DT);
        let y = drive(&mut b, -8., DT);
        near(x.motor_work_j, y.motor_work_j);
        near(x.normal_impulse_ns, y.normal_impulse_ns);
        small(Vector::from(x.center_of_pressure_m) - Vector::from(y.center_of_pressure_m));
        near(
            a.w.joint_state(a.j).unwrap().position,
            -b.w.joint_state(b.j).unwrap().position,
        );
        for (u, v) in a.states().into_iter().zip(b.states()) {
            small(u.x - v.x);
            small(u.w - v.w);
            small(u.v - v.v);
        }
    }
}

#[test]
fn a_horizontal_boost_preserves_support_and_does_no_work() {
    let mut r = supported(OFFSET, 0.);
    let v = Vector::new(-0.8, 0.4, 0.);
    for id in r.ids {
        r.w.set_world_velocity(id, v.into(), [0.; 3]).unwrap();
    }
    let before = r.states();
    let time = Duration::from_secs(2);
    let load = drive(&mut r, 0., time);
    near(load.normal_impulse_ns, 10. * G);
    near(load.motor_work_j, 0.);
    small(Vector::from(load.center_of_pressure_m) - 2. * v - 0.6 * OFFSET.x * Vector::X);
    for (s, t) in before.into_iter().zip(r.states()) {
        small(t.v - v);
        small(t.x - s.x - 2. * v);
    }
}
