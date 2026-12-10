// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use free_slide::Limit;
use rapier3d_f64::na::SVector;

fn anchor(r: &mut Rig, dt: Duration) -> Result<AnchoredAnkleStep, PhysicsError> {
    r.w.step_anchored_ankle(r.j, r.plane, dt)
}

#[test]
fn a_symmetric_leg_rolls_like_a_compound_pendulum() {
    // The off-axis hinge cannot couple to pure roll in this mirror plane.
    let r = rig(Vector::ZERO, 1.);
    let (pair, mut start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let q = Rotation::from_rotation_x(-0.12);
    let foot = q * Vector::new(0., -HALF[1].y, HALF[1].z);
    let radii = [foot + q * Vector::Z * 0.245, foot];
    for (body, x) in start.iter_mut().zip(radii) {
        body.q = q;
        body.x = x;
    }
    let mut moment = 0.;
    let mut torque = 0.;
    for i in 0..2 {
        moment +=
            MASS[i] * (radii[i].length_squared() + (HALF[i].y.powi(2) + HALF[i].z.powi(2)) / 3.);
        torque -= G * MASS[i] * radii[i].y;
    }
    let alpha = torque / moment;
    let dt = 1e-7;
    let (end, _, step) = pair.advance_edge(start, dt, Limit::Both).unwrap();
    assert!(step.anchored && step.anchor_time_s.is_none());
    for body in end {
        small(body.w / dt - alpha * Vector::X);
    }
    let total =
        M * G * Vector::Z + alpha * Vector::X.cross(MASS[0] * radii[0] + MASS[1] * radii[1]);
    let slide = step.grip.tipping.slide;
    for i in [2, 3] {
        let f = Vector::from(slide.corner_tractions_n[i]).with_z(slide.support.corner_forces_n[i]);
        small(f - 0.5 * total);
    }
}

#[test]
fn both_corners_hold_as_roll_reverses_without_friction_work() {
    for v in [V, -V, V.with_y(-V.y), V.with_x(-V.x)] {
        let mut r = rig(v, MU);
        let hit = anchor(&mut r, Duration::from_millis(95)).unwrap();
        assert!(hit.anchored);
        let grip = hit.grip;
        assert!(grip.tipping.edge_time_s.unwrap() < grip.grip_time_s.unwrap());
        assert!(grip.grip_time_s.unwrap() < hit.anchor_time_s.unwrap());
        assert!(grip.tipping.slide.support.friction_loss_j > 0.);
        assert!(grip.tipping.slide.support.slip_distance_m > 0.);
        let ids = grip.tipping.edge_corners.unwrap();
        let start = r.states();
        for _ in 0..150 {
            let step = anchor(&mut r, Duration::from_micros(100)).unwrap();
            assert!(step.anchored);
            assert_eq!(step.grip.gripping_corner, None);
            assert_eq!(step.grip.grip_time_s, None);
            assert_eq!(step.anchor_time_s, None);
            let slide = step.grip.tipping.slide;
            let support = slide.support;
            assert!(support.sticking);
            assert_eq!(support.friction_loss_j, 0.);
            assert_eq!(support.slip_distance_m, 0.);
            small(support.slip_velocity_m_s.into());
            let foot = r.states()[1];
            for i in ids {
                let (x, v) = vertex(foot, i);
                small(x - vertex(start[1], i).0);
                small(v);
                let f = Vector::from(slide.corner_tractions_n[i]);
                assert!(f.length() <= MU * support.corner_forces_n[i]);
            }
        }
        let end = r.states();
        assert!(start[1].w.x * end[1].w.x < 0.);
        let rise: f64 = (0..2)
            .map(|i| G * MASS[i] * (end[i].x.z - start[i].x.z))
            .sum();
        near(totals(start).2 - totals(end).2, rise);
    }
}

#[test]
fn the_second_stop_belongs_to_the_ending_step_even_at_low_acceleration() {
    let mut r = rig(V, MU);
    grip(&mut r, Duration::from_millis(94)).unwrap();
    let (mut pair, mut start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    for scale in [1., 0.01] {
        for m in &mut pair.model {
            m.acceleration.z = -G * scale * scale;
        }
        for state in &mut start {
            state.v *= scale;
            state.w *= scale;
        }
        let solve = |s, t| pair.advance_edge(s, t, Limit::Both).unwrap();
        let (_, _, long) = solve(start, 0.001 / scale);
        let t = long.anchor_time_s.unwrap();
        near(t * scale, 0.00044502552256);
        let (early, _, pre) = solve(start, t - 1e-9 / scale);
        assert!(!pre.anchored);
        assert!(pre.grip.gripping_corner.is_some());
        let (at, _, hit) = solve(start, t);
        assert!(hit.anchored);
        near(hit.anchor_time_s.unwrap(), t);
        let (after, _, cross) = solve(early, 2e-9 / scale);
        near(cross.anchor_time_s.unwrap() * scale, 1e-9);
        for i in [2, 3] {
            small(vertex(after[1], i).0 - vertex(at[1], i).0);
        }
    }
}

#[test]
fn a_return_strike_or_slip_rejects_the_whole_command() {
    let mut r = rig(V, MU);
    let reject = |r: &mut Rig, dt| {
        let before = r.ids.map(|id| r.w.state(id));
        let joint = r.w.joint_state(r.j);
        let last = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap();
        assert!(anchor(r, dt).is_err());
        assert_eq!(r.ids.map(|id| r.w.state(id)), before);
        assert_eq!(r.w.joint_state(r.j), joint);
        assert_eq!(r.w.normal_reaction_on(r.ids[1], r.plane).unwrap(), last);
    };
    reject(&mut r, Duration::from_millis(120));
    anchor(&mut r, Duration::from_millis(100)).unwrap();
    reject(&mut r, Duration::from_millis(20));
    r.materials(0.001, 0.001);
    reject(&mut r, DT);
    r.materials(MU, MU);
    assert!(anchor(&mut r, DT).unwrap().anchored);
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(
        anchor(&mut r, Duration::ZERO).unwrap(),
        AnchoredAnkleStep::default()
    );
    reject(&mut r, DT);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
}

#[test]
fn axial_reaction_uses_only_the_remaining_capacity_of_each_contact() {
    let split = |p| edge::static_pair(SVector::from(p), Vector::X, Vector::Y, 1.);
    for total in [1., -1.] {
        let [weak, strong] = split([1e-8, 2., 0., 0., total]).unwrap().0;
        assert_eq!(weak.x, total * 1e-8);
        assert_eq!(strong.x, total - weak.x);
        assert_eq!(split([2., 1e-8, 0., 0., total]).unwrap().0, [strong, weak]);
    }
    for scale in [1e-180, 1., 1e155] {
        let f = |a: [f64; 5]| split(a.map(|x| x * scale)).unwrap().0.map(|x| x / scale);
        let [a, b] = f([5., 10., 4., 0., 8.]);
        small(a - Vector::new(3., 4., 5.));
        small(b - Vector::new(5., 0., 10.));
        let [b2, a2] = f([10., 5., 0., 4., 8.]);
        small(a - a2);
        small(b - b2);
    }
    assert!(split([5., 10., 4., 0., 13.]).is_some());
    assert!(split([5., 10., 4., 0., 13.00001]).is_none());
    assert!(split([5., 10., 5.00001, 0., 0.]).is_none());
    assert!(split([0., 10., 0., 0., 0.]).is_none());
    assert!(split([1e308, 1., 1e308, 0., 1.]).is_some());
    assert!(split([1e308, 1e308, 0., 0., 1.]).is_none());
    assert!(split([f64::NAN, 10., 0., 0., 0.]).is_none());
}
