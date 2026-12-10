// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
const V: Vector = Vector::new(0.7, 0.3, 0.);
const G: f64 = 9.81;
fn rig(v: Vector, mu: f64) -> Rig {
    let mut r = Rig::with_axis(
        0.,
        0.,
        Rotation::IDENTITY,
        0.2,
        0.045 * Vector::Z,
        Vector::Y,
    );
    r.w.world.gravity.z = -G;
    r.materials(mu, mu);
    for id in r.ids {
        r.w.set_world_velocity(id, v.into(), [0.; 3]).unwrap();
    }
    r
}
fn grip(r: &mut Rig, dt: Duration) -> Result<GrippingAnkleStep, PhysicsError> {
    r.w.step_gripping_ankle(r.j, r.plane, dt)
}
const MU: f64 = 0.55;
const M: f64 = MASS[0] + MASS[1];
fn vertex(s: State, i: usize) -> (Vector, Vector) {
    let h = HALF[1];
    let d = s.q
        * Vector::new(
            if i & 1 == 0 { -h.x } else { h.x },
            if i & 2 == 0 { -h.y } else { h.y },
            -h.z,
        );
    (s.x + d, s.v + s.w.cross(d))
}

fn reject(r: &mut Rig, dt: Duration) {
    let before = r.ids.map(|id| r.w.state(id));
    let joint = r.w.joint_state(r.j);
    let last = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap();
    assert!(grip(r, dt).is_err());
    assert_eq!(before, r.ids.map(|id| r.w.state(id)));
    assert_eq!(joint, r.w.joint_state(r.j));
    assert_eq!(last, r.w.normal_reaction_on(r.ids[1], r.plane).unwrap());
}

#[test]
fn the_static_corner_does_no_work_while_the_other_corner_slides() {
    for (v, i) in [(V, 2), (-V, 1), (V.with_y(-V.y), 0), (V.with_x(-V.x), 3)] {
        let mut r = rig(v, MU);
        let first = grip(&mut r, Duration::from_millis(83)).unwrap();
        assert_eq!(first.gripping_corner, Some(i));
        let start = r.states();
        let (pivot, speed) = vertex(start[1], i);
        small(speed);
        let (moving, _) = vertex(start[1], i ^ 1);
        let mut loss = 0.;
        for _ in 0..100 {
            let report = grip(&mut r, Duration::from_micros(100)).unwrap();
            assert_eq!(report.grip_time_s, None);
            assert_eq!(report.gripping_corner, Some(i));
            let s = report.tipping.slide;
            let a = s.support;
            assert!(!a.sticking);
            let foot = r.states()[1];
            let (point, slip) = vertex(foot, i);
            let pin = Vector::from(s.corner_tractions_n[i]);
            assert!(pin.length() > 0. && pin.length() < MU * a.corner_forces_n[i]);
            small(point - pivot);
            small(slip);
            near(pin.dot(slip), 0.);
            let j = i ^ 1;
            let (other, u) = vertex(foot, j);
            near(other.z, 0.);
            assert!(u.length() > 0.001);
            small(
                Vector::from(s.corner_tractions_n[j]) + MU * a.corner_forces_n[j] * u.normalize(),
            );
            loss += a.friction_loss_j;
            assert!(a.friction_loss_j > 0.);
        }
        let end = r.states();
        let displacement = vertex(end[1], i ^ 1).0 - moving;
        assert!(displacement.length() > 0.0001);
        near((vertex(end[1], i ^ 1).0 - pivot).length(), 2. * HALF[1].x);
        let potential: f64 = (0..2)
            .map(|k| MASS[k] * G * (end[k].x.z - start[k].x.z))
            .sum();
        near(totals(start).2 - totals(end).2 - potential, loss);
    }
}

#[test]
fn flat_roll_and_grip_in_one_command_preserve_the_complete_impulse() {
    let mut r = rig(V, MU);
    let initial = r.states();
    let h = grip(&mut r, Duration::from_millis(90)).unwrap();
    let t = h.grip_time_s.unwrap();
    assert!((0.082..0.083).contains(&t));
    assert!(h.tipping.edge_time_s.unwrap() < t);
    let slide = h.tipping.slide;
    let a = slide.support;
    let end = r.states();
    let ground = Vector::from(a.tangential_impulse_ns).with_z(a.normal_impulse_ns);
    small(totals(end).0 - totals(initial).0 + 0.09 * M * G * Vector::Z - ground);
    small(
        MASS[0] * (end[0].v - V + 0.09 * G * Vector::Z)
            + 0.09 * Vector::from(slide.mean_hinge_force_n),
    );
    let mut fine = rig(V, MU);
    let mut impulses = [Vector::ZERO; 4];
    let mut events = 0;
    let mut distance = 0.;
    let mut loss = 0.;
    for k in 0..90 {
        let part = grip(&mut fine, Duration::from_millis(1)).unwrap();
        if let Some(local) = part.grip_time_s {
            near(k as f64 * 0.001 + local, t);
            events += 1;
        }
        let step = part.tipping.slide;
        for (i, sum) in impulses.iter_mut().enumerate() {
            *sum += Vector::from(step.corner_tangential_impulses_ns[i])
                .with_z(step.support.corner_impulses_ns[i]);
        }
        loss += step.support.friction_loss_j;
        distance += step.support.slip_distance_m;
    }
    assert_eq!(events, 1);
    near(distance, a.slip_distance_m);
    near(loss, a.friction_loss_j);
    for (i, sum) in impulses.into_iter().enumerate() {
        small(
            sum - Vector::from(slide.corner_tangential_impulses_ns[i])
                .with_z(a.corner_impulses_ns[i]),
        );
    }
    for (x, y) in end.into_iter().zip(fine.states()) {
        small(x.x - y.x);
        small(x.v - y.v);
        small(x.w - y.w);
    }
}

#[test]
fn a_stop_on_the_right_boundary_belongs_to_the_ending_tick() {
    let mut r = rig(V, MU);
    grip(&mut r, Duration::from_millis(82)).unwrap();
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let solve = |s, t| {
        let (end, sweep, step) = pair.advance_edge(s, t, free_slide::Limit::One).unwrap();
        (end, sweep, step.grip)
    };
    let (_, _, long) = solve(start, 0.002);
    let t = long.grip_time_s.unwrap();
    let (before, _, pre) = solve(start, t - 1e-9);
    assert_eq!(pre.gripping_corner, None);
    assert!(vertex(before[1], 2).1.length() > 1e-10);
    let (exact, _, hit) = solve(start, t);
    assert_eq!(hit.gripping_corner, Some(2));
    near(hit.grip_time_s.unwrap(), t);
    let (after, _, cross) = solve(before, 2e-9);
    assert!((cross.grip_time_s.unwrap() - 1e-9).abs() < 1e-13);
    small(vertex(exact[1], 2).0 - vertex(after[1], 2).0);
    let (end, _, next) = solve(after, 0.001);
    assert_eq!(next.grip_time_s, None);
    assert_eq!(next.gripping_corner, Some(2));
    small(vertex(exact[1], 2).0 - vertex(end[1], 2).0);
}

#[test]
fn a_second_stop_or_insufficient_static_friction_rolls_back_everything() {
    let mut r = rig(V, MU);
    reject(&mut r, Duration::from_millis(100));
    grip(&mut r, Duration::from_millis(85)).unwrap();
    reject(&mut r, Duration::from_millis(20));
    assert!(r.w.step_tipping_ankle(r.j, r.plane, DT).is_err());
    r.materials(0.001, 0.001);
    reject(&mut r, DT);
    r.materials(MU, MU);
    assert_eq!(grip(&mut r, DT).unwrap().gripping_corner, Some(2));
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(
        grip(&mut r, Duration::ZERO).unwrap(),
        GrippingAnkleStep::default()
    );
    reject(&mut r, DT);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
}

#[test]
fn small_nonzero_slip_still_uses_kinetic_friction_until_arrest() {
    let mut r = rig(V, MU);
    grip(&mut r, Duration::from_millis(85)).unwrap();
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    for direction in [Vector::X, -Vector::Y] {
        let mut perturbed = start;
        for link in &mut perturbed {
            link.v += 5e-10 * direction;
        }
        let (end, _, early) = pair
            .advance_edge(perturbed, 1e-12, free_slide::Limit::One)
            .unwrap();
        assert_eq!(early.grip.gripping_corner, None);
        let v = vertex(end[1], 2).1;
        assert!(v.dot(direction) > 4e-10);
        let slide = early.grip.tipping.slide;
        let traction = Vector::from(slide.corner_tractions_n[2]);
        near(traction.length(), MU * slide.support.corner_forces_n[2]);
        assert!(traction.dot(v) < 0.);
        let (_, _, later) = pair
            .advance_edge(perturbed, 1e-9, free_slide::Limit::One)
            .unwrap();
        assert_eq!(later.grip.gripping_corner, Some(2));
        assert!(later.grip.grip_time_s.unwrap() > 1e-12);
    }
}

#[path = "anchored_tests.rs"]
mod anchored_tests;

#[path = "recontact_tests.rs"]
mod recontact_tests;
