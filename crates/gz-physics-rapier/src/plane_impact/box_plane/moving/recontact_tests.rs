// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use free_slide::Limit;

fn step(r: &mut Rig, dt: Duration) -> Result<ReturningAnkleStep, PhysicsError> {
    r.w.step_returning_ankle(r.j, r.plane, dt)
}

fn closing(mut state: Links, omega: f64) -> Links {
    for (s, z) in state.iter_mut().zip([0.275, 0.03]) {
        s.q = Rotation::IDENTITY;
        s.x = z * Vector::Z;
        s.w = omega * Vector::X;
        s.v = s.w.cross(s.x - omega.signum() * HALF[1].y * Vector::Y);
    }
    state
}

#[test]
fn upright_impact_conserves_angular_momentum_about_the_new_edge() {
    let r = rig(Vector::ZERO, MU);
    let (pair, state, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let width = HALF[1].y;
    let z = [0.275, 0.03];
    let mut inertia = 0.;
    let mut height = 0.;
    for i in 0..2 {
        inertia +=
            MASS[i] * (width * width + z[i] * z[i] + (HALF[i].y.powi(2) + HALF[i].z.powi(2)) / 3.);
        height += MASS[i] * z[i];
    }
    for omega in [1., -1., 0.01, -0.01] {
        let before = closing(state, omega);
        let (after, _, report) = pair.edge_motion(before, 1e-10, Limit::Return).unwrap();
        let impact = report.impact.unwrap();
        let hit = impact.strike.impact.unwrap();
        let ratio = 1. - 2. * M * width * width / inertia;
        let normal = M * width * omega.abs() * (1. + ratio);
        let tangent = height * omega * (1. - ratio);
        assert_eq!(hit.time_s, 0.);
        near(hit.normal_impulse_ns, normal);
        small(Vector::from(impact.tangential_impulse_ns) - tangent * Vector::Y);
        let mut work = 0.;
        for (i, corner) in impact.sole.unwrap().into_iter().enumerate() {
            let on_new = (i < 2) == (omega > 0.);
            assert_eq!(corner.sticking, on_new);
            let j = corner.impact.normal_impulse_ns;
            near(j, if on_new { 0.5 * normal } else { 0. });
            small(
                Vector::from(corner.tangential_impulse_ns)
                    - if on_new {
                        0.5 * tangent * Vector::Y
                    } else {
                        Vector::ZERO
                    },
            );
            near(
                corner.impact.outgoing_speed_m_s,
                if on_new {
                    0.
                } else {
                    2. * width * omega.abs() * ratio
                },
            );
            work += 0.5 * j * corner.impact.incoming_speed_m_s;
        }
        near(-work, 0.5 * inertia * omega * omega * (1. - ratio * ratio));
        assert!(after[1].w.x * omega > 0.);
    }
}

#[test]
fn a_right_boundary_return_cannot_repeat_at_the_next_opening() {
    let mut r = rig(V, MU);
    step(&mut r, Duration::from_millis(116)).unwrap();
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let solve = |s, dt| pair.edge_motion(s, dt, Limit::Return).unwrap();
    let (_, _, cross) = solve(start, 0.002);
    let t = cross.impact.unwrap().strike.impact.unwrap().time_s;
    assert!((0.0004..0.0005).contains(&t));
    let (before, _, pre) = solve(start, t - 1e-9);
    assert!(pre.impact.is_none());
    assert!(vertex(before[1], 0).0.z > 0.);
    let (at, _, exact) = solve(start, t);
    let hit = exact.impact.unwrap().strike.impact.unwrap();
    assert_eq!(hit.time_s, t);
    assert_eq!(exact.motion.grip.tipping.edge_corners, Some([0, 1]));
    assert_eq!((at[1].q.x, at[1].q.y), (0., 0.));
    let (after, _, next) = solve(at, 1e-9);
    assert!(next.impact.is_none());
    let (split, _, span) = solve(before, 2e-9);
    assert!((span.impact.unwrap().strike.impact.unwrap().time_s - 1e-9).abs() < 1e-13);
    for (i, j) in after.into_iter().zip(split) {
        small(i.x - j.x);
        small(i.v - j.v);
        small(i.w - j.w);
    }
    for i in [0, 1] {
        small(vertex(after[1], i).1);
    }
    for i in [2, 3] {
        assert!(vertex(after[1], i).0.z > 0.);
    }
}

#[test]
fn the_world_observes_the_whole_reaction_exactly_once() {
    for v in [V, -V, V.with_y(-V.y), V.with_x(-V.x)] {
        let mut r = rig(v, MU);
        let before = r.states();
        let dt = Duration::from_millis(125);
        let report = step(&mut r, dt).unwrap();
        let after = r.states();
        let slide = report.motion.grip.tipping.slide;
        let hit = report.impact.unwrap();
        let ground = hit.strike.impact.unwrap();
        assert!(report.motion.anchored && slide.support.sticking);
        assert!(report.motion.anchor_time_s.unwrap() < ground.time_s);
        let n = ground.normal_impulse_ns + slide.support.normal_impulse_ns;
        let force = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap().unwrap();
        near(force.magnitude, n);
        let total = Vector::from(hit.tangential_impulse_ns)
            + Vector::from(slide.support.tangential_impulse_ns)
            + n * Vector::Z;
        small(totals(after).0 - totals(before).0 + M * G * dt.as_secs_f64() * Vector::Z - total);
        small(
            MASS[0] * (after[0].v - before[0].v + G * dt.as_secs_f64() * Vector::Z)
                + dt.as_secs_f64() * Vector::from(slide.mean_hinge_force_n),
        );
        let rise: f64 = (0..2)
            .map(|i| MASS[i] * G * (after[i].x.z - before[i].x.z))
            .sum();
        let loss = -0.5 * ground.normal_impulse_ns * ground.incoming_speed_m_s;
        near(
            totals(before).2 - totals(after).2 - rise,
            slide.support.friction_loss_j + loss,
        );
    }
}

#[test]
fn repeated_returns_switch_edges_and_reject_a_second_strike_in_one_command() {
    let mut r = rig(V, MU);
    step(&mut r, Duration::from_millis(110)).unwrap();
    let unchanged = |r: &mut Rig, dt| {
        let state = r.ids.map(|id| r.w.state(id));
        let angle = r.w.joint_state(r.j);
        let reaction = r.w.normal_reaction_on(r.ids[1], r.plane);
        assert!(step(r, dt).is_err());
        assert_eq!(state, r.ids.map(|id| r.w.state(id)));
        assert_eq!(angle, r.w.joint_state(r.j));
        assert_eq!(reaction, r.w.normal_reaction_on(r.ids[1], r.plane));
    };
    unchanged(&mut r, Duration::from_millis(40));
    assert!(
        r.w.step_anchored_ankle(r.j, r.plane, Duration::from_millis(10))
            .is_err()
    );
    let mut expected = [0, 1];
    let mut impacts = 0;
    for _ in 110..200 {
        let report = step(&mut r, Duration::from_millis(1)).unwrap();
        if let Some(hit) = report.impact {
            assert_eq!(report.motion.grip.tipping.edge_corners, Some(expected));
            assert!(hit.sticking);
            for i in expected {
                assert!(hit.sole.unwrap()[i].sticking);
            }
            expected = expected.map(|i| i ^ 2);
            impacts += 1;
        }
    }
    assert_eq!(impacts, 5);
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(
        step(&mut r, Duration::ZERO).unwrap(),
        ReturningAnkleStep::default()
    );
    unchanged(&mut r, DT);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
}

#[test]
fn a_second_strike_on_the_right_is_rejected_without_hiding_the_first() {
    let mut r = rig(V, MU);
    step(&mut r, Duration::from_millis(116)).unwrap();
    let (pair, start, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let solve = |s, t| pair.edge_motion(s, t, Limit::Return);
    let (_, _, one) = solve(start, 0.002).unwrap();
    let first = one.impact.unwrap().strike.impact.unwrap().time_s;
    let (at, _, _) = solve(start, first).unwrap();
    let (_, _, two) = solve(at, 0.025).unwrap();
    let second = two.impact.unwrap().strike.impact.unwrap().time_s;
    assert!(solve(start, first + second - 1e-9).is_ok());
    assert!(solve(start, first + second).is_err());
    assert!(solve(start, first + second + 1e-9).is_err());
}

#[test]
fn holding_the_old_edge_does_not_guarantee_grip_on_landing() {
    let r = rig(Vector::ZERO, MU);
    let (mut pair, state, _) = r.w.ankle_pair(r.j, r.plane, DT).unwrap();
    let flat = closing(state, 3.);
    // Ratio of transverse to normal impulse from the upright solution.
    let mut first = 0.;
    let mut second = 0.;
    for (i, link) in flat.iter().enumerate() {
        first += MASS[i] * link.x.z;
        second += MASS[i] * (link.x.z.powi(2) + (HALF[i].y.powi(2) + HALF[i].z.powi(2)) / 3.);
    }
    let threshold = HALF[1].y * first / second;
    for sign in [-1., 1.] {
        pair.mu = threshold * (1. + sign * 1e-4);
        let mut approach = flat;
        let pivot = HALF[1].y * Vector::Y;
        let q = Rotation::from_rotation_x(-3e-6);
        for body in &mut approach {
            body.q = q;
            body.x = pivot + q * (body.x - pivot);
            body.v = q * body.v;
        }
        let (_, _, prior) = pair.advance_edge(approach, 0.5e-6, Limit::Both).unwrap();
        assert!(prior.anchored);
        assert_eq!(prior.grip.tipping.edge_corners, Some([2, 3]));
        let (_, hit) = pair.strike(flat, 0., Arrival::Rocking, pair.mu).unwrap();
        assert_eq!(hit.sticking, sign > 0.);
        let result = pair.edge_motion(flat, 1e-6, Limit::Return);
        assert_eq!(result.is_ok(), sign > 0.);
    }
}

#[test]
fn an_invalid_plane_does_not_consume_the_command() {
    let mut r = rig(V, MU);
    let initial = r.ids.map(|id| r.w.state(id));
    assert!(r.w.step_returning_ankle(r.j, r.ids[0], DT).is_err());
    assert_eq!(initial, r.ids.map(|id| r.w.state(id)));
    assert!(step(&mut r, DT).is_ok());
}

#[test]
fn repeated_impacts_conserve_momentum_and_account_for_each_loss() {
    for v in [V, -V, V.with_y(-V.y), V.with_x(-V.x)] {
        let mut r = rig(v, MU);
        let before = r.states();
        let dt = Duration::from_millis(200);
        let sequence = r.w.step_rocking_sequence(r.j, r.plane, dt).unwrap();
        let after = r.states();
        let slide = sequence.motion.grip.tipping.slide;
        let mut ground = Vector::from(slide.support.tangential_impulse_ns)
            + slide.support.normal_impulse_ns * Vector::Z;
        let mut loss = slide.support.friction_loss_j;
        let mut last = sequence.motion.anchor_time_s.unwrap();
        let mut side = usize::from(v.y < 0.);
        assert_eq!(sequence.impacts.len(), 5);
        for event in sequence.impacts {
            let strike = event.strike.impact.unwrap();
            assert!(strike.time_s > last && strike.time_s <= dt.as_secs_f64());
            last = strike.time_s;
            let mut normal = 0.;
            for (i, contact) in event.sole.unwrap().iter().enumerate() {
                let hit = contact.impact;
                assert_eq!(hit.normal_impulse_ns > 0., i / 2 == side);
                assert_eq!(contact.sticking, i / 2 == side);
                normal += hit.normal_impulse_ns;
                loss -= 0.5 * hit.normal_impulse_ns * hit.incoming_speed_m_s;
            }
            near(normal, strike.normal_impulse_ns);
            ground += normal * Vector::Z + Vector::from(event.tangential_impulse_ns);
            side ^= 1;
        }
        let published = r.w.normal_reaction_on(r.ids[1], r.plane).unwrap().unwrap();
        near(published.magnitude, ground.z);
        small(totals(after).0 - totals(before).0 + M * G * dt.as_secs_f64() * Vector::Z - ground);
        small(
            MASS[0] * (after[0].v - before[0].v + G * dt.as_secs_f64() * Vector::Z)
                + dt.as_secs_f64() * Vector::from(slide.mean_hinge_force_n),
        );
        let rise: f64 = (0..2)
            .map(|i| MASS[i] * G * (after[i].x.z - before[i].x.z))
            .sum();
        near(totals(before).2 - totals(after).2 - rise, loss);
    }
}

#[test]
fn unresolved_late_motion_never_commits_a_partial_sequence() {
    let mut r = rig(V, MU);
    let scope = |r: &Rig| {
        (
            r.ids.map(|i| r.w.state(i)),
            r.w.joint_state(r.j),
            r.w.normal_reaction_on(r.ids[1], r.plane),
        )
    };
    let initial = scope(&r);
    assert!(
        r.w.step_rocking_sequence(r.j, r.plane, Duration::from_secs(1))
            .is_err()
    );
    assert_eq!(scope(&r), initial);
    r.w.step_rocking_sequence(r.j, r.plane, Duration::from_millis(160))
        .unwrap();
    let previous = scope(&r);
    r.w.add_joint_effort(r.j, 1.).unwrap();
    assert_eq!(
        r.w.step_rocking_sequence(r.j, r.plane, Duration::ZERO)
            .unwrap(),
        Default::default()
    );
    assert!(r.w.step_rocking_sequence(r.j, r.plane, DT).is_err());
    assert_eq!(scope(&r), previous);
    assert_eq!(r.w.pending_joint_effort(r.j), Some(1.));
}
