// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn tolerance() -> StepTolerance {
    StepTolerance {
        position_m: 1.,
        angle_rad: 1.,
        velocity_m_s: 1.,
        angular_velocity_rad_s: 1.,
        normal_impulse_ns: 1.,
    }
}
fn ball(w: &mut RapierBackend) -> BodyId {
    w.spawn(BodySpec {
        mass: Some(2.),
        position: [0.; 3],
        velocity: [0.; 3],
        shape: Shape::Sphere { radius: 0.2 },
    })
    .unwrap()
}

#[test]
fn estimates_use_the_same_force_and_do_not_consume_it() {
    let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let id = ball(&mut w);
    let dt = Duration::from_nanos(10_000_001);
    w.apply_impulse(id, [0.4, 0., 0.], [0.; 3]).unwrap();
    w.add_world_wrench(id, [8., 0., 0.], [0., 0., 0.012])
        .unwrap();
    let start = w.state(id).unwrap();
    let large = w.estimate_contact_grid(dt, 16, tolerance()).unwrap();
    assert_eq!(large.substeps, 2);
    assert!(large.difference.position_m > 0. && large.difference.angle_rad > 0.);
    assert!(large.difference.velocity_m_s < 1e-13);
    let mut t = tolerance();
    t.position_m = large.difference.position_m * 0.3;
    let refined = w.estimate_contact_grid(dt, 16, t).unwrap();
    assert_eq!(refined.substeps, 8);
    assert!(refined.max_ratio <= 1.);
    assert_eq!(refined, w.estimate_contact_grid(dt, 16, t).unwrap());
    let capped = w.estimate_contact_grid(dt, 4, t).unwrap();
    assert!(capped.max_ratio > 1. && capped.substeps == 4);
    assert_eq!(w.state(id), Some(start));
    w.step(dt).unwrap();
    assert!((w.state(id).unwrap().velocity[0] - 0.2 - 4. * dt.as_secs_f64()).abs() < 1e-13);
    let before = w.state(id).unwrap().velocity;
    w.step(dt).unwrap();
    assert_eq!(before, w.state(id).unwrap().velocity);
}

#[test]
fn invalid_grids_and_invalid_budgets_fail_before_the_live_solve() {
    let mut w = RapierBackend::new_multifidelity([0., 0., -10.]).unwrap();
    let dt = Duration::from_millis(1);
    assert!(w.estimate_contact_grid(dt, 4, tolerance()).is_err());
    let id = ball(&mut w);
    for (time, n) in [
        (dt, 0),
        (dt, 1),
        (dt, 3),
        (dt, 128),
        (Duration::ZERO, 4),
        (Duration::from_nanos(3), 4),
    ] {
        assert_eq!(
            w.estimate_contact_grid(time, n, tolerance()),
            Err(PhysicsError::InvalidValue)
        );
    }
    for position_m in [0., -1., f64::NAN, f64::INFINITY, f64::from_bits(1)] {
        let t = StepTolerance {
            position_m,
            ..tolerance()
        };
        assert_eq!(
            w.estimate_contact_grid(dt, 2, t),
            Err(PhysicsError::InvalidValue)
        );
    }
    w.support_watch.awaiting_solve.insert(w.bodies[&id].0);
    assert!(matches!(
        w.estimate_contact_grid(dt, 2, tolerance()),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(w.state(id).unwrap().velocity, [0.; 3]);
}

#[test]
fn pressure_is_compared_for_the_union_of_pairs_and_warm_contacts_stay_live() {
    let mut w = RapierBackend::new_multifidelity([0., 0., -10.]).unwrap();
    let b = ball(&mut w);
    let a = w
        .spawn(BodySpec {
            mass: None,
            position: [0., 0., -0.3],
            velocity: [0.; 3],
            shape: Shape::Box {
                half_extents: [2., 2., 0.1],
            },
        })
        .unwrap();
    let dt = Duration::from_millis(1);
    for _ in 0..10 {
        w.step(dt).unwrap();
    }
    let state = w.state(b);
    let reaction = w.normal_reaction_on(b, a).unwrap().unwrap().impulse;
    let trial = w.grid_trial(dt, 4).unwrap();
    let mut empty = w.grid_trial(dt, 4).unwrap();
    let measured = trial.normal_reaction_on(b, a).unwrap().unwrap().magnitude;
    assert!((measured - 0.02).abs() < 1e-6);
    empty.exchange_reactions.as_mut().unwrap().clear();
    for d in [trial.grid_difference(&empty), empty.grid_difference(&trial)] {
        assert_eq!(d.unwrap().normal_impulse_ns, measured);
    }
    let e = w.estimate_contact_grid(dt, 8, tolerance()).unwrap();
    assert!(e.difference.normal_impulse_ns < 1e-6);
    assert_eq!(state, w.state(b));
    assert_eq!(
        reaction,
        w.normal_reaction_on(b, a).unwrap().unwrap().impulse
    );
}

#[test]
fn joint_efforts_are_held_and_preserved_through_trials() {
    let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let b = ball(&mut w);
    let j = w
        .add_reduced_revolute(None, b, [0.; 3], [0., 1., 0.])
        .unwrap();
    w.add_joint_effort(j, 0.08).unwrap();
    let dt = Duration::from_millis(2);
    let t = w.grid_trial(dt, 8).unwrap();
    assert!((t.joint_state(j).unwrap().velocity - 0.005).abs() < 1e-12);
    assert_eq!(w.pending_joint_effort(j), Some(0.08));
    assert_eq!(w.joint_state(j).unwrap().velocity, 0.);
}

#[test]
fn opposite_quaternion_representations_have_no_distance() {
    let q = [0., 0., 0., 1.];
    assert_eq!(angle(q, q.map(|v| -v)), 0.);
    let a = 1e-11_f64;
    assert!((angle(q, [a.sin(), 0., 0., a.cos()]) - 2. * a).abs() < 1e-25);
    assert!(update(&mut 0., f64::NAN).is_err());
}

#[test]
fn axial_cap_trials_retain_cold_impact_centering_and_restitution() {
    let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let b = w
        .spawn(BodySpec {
            mass: Some(2.),
            position: [0., 0., 0.1],
            velocity: [0., 0., -2.],
            shape: Shape::Cylinder {
                radius: 0.2,
                half_height: 0.1,
            },
        })
        .unwrap();
    let a = w
        .spawn(BodySpec {
            mass: None,
            position: [0., 0., -0.1],
            velocity: [0.; 3],
            shape: Shape::Box {
                half_extents: [2., 2., 0.1],
            },
        })
        .unwrap();
    for id in [a, b] {
        w.set_initial_restitution(id, Restitution::new(0.6).unwrap())
            .unwrap();
    }
    w.set_axial_cap_impact(true);
    let dt = Duration::from_millis(1);
    let trial = w.grid_trial(dt, 2).unwrap();
    assert!(trial.axial_caps.is_some());
    let mut held = w.exchange_inputs(dt, 2).unwrap();
    for i in 0..2 {
        if i != 0 {
            w.repeat_exchange_inputs(&held).unwrap();
        }
        w.step(dt / 2).unwrap();
        w.observe_exchange(&mut held).unwrap();
    }
    w.finish_exchanges(held).unwrap();
    assert_eq!(w.state(b), trial.state(b));
    assert!((trial.state(b).unwrap().velocity[2] - 1.2).abs() < 1e-6);
    assert_eq!(trial.grid_difference(&w).unwrap(), StepTolerance::default());
}

#[test]
fn reject_incomplete_and_nonfinite_trial_observations() {
    let mut w = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let id = ball(&mut w);
    let dt = Duration::from_millis(1);
    let fine = w.grid_trial(dt, 2).unwrap();
    assert!(w.grid_difference(&fine).is_err());
    assert!(fine.grid_difference(&w).is_err());
    let mut broken = w.grid_trial(dt, 1).unwrap();
    let h = broken.bodies[&id].0;
    for field in 0..4 {
        let rb = &mut broken.world.bodies[h];
        let bad = Vector::new(f64::NAN, 0., 0.);
        match field {
            0 => rb.set_translation(bad, false),
            1 => rb.set_rotation(Rotation::from_xyzw(0., 0., 0., f64::NAN), false),
            2 => rb.set_linvel(bad, false),
            _ => rb.set_angvel(bad, false),
        }
        assert_eq!(
            fine.grid_difference(&broken),
            Err(PhysicsError::InvalidValue)
        );
        broken = w.grid_trial(dt, 1).unwrap();
    }
    broken.bodies.remove(&id);
    assert_eq!(
        fine.grid_difference(&broken),
        Err(PhysicsError::MissingBody)
    );
}

#[test]
fn malformed_reactions_and_parked_inputs_cannot_be_reported_as_converged() {
    let mut w = RapierBackend::new_multifidelity([0., 0., -10.]).unwrap();
    let a = ball(&mut w);
    let b = w
        .spawn(BodySpec {
            mass: None,
            position: [0., 0., -0.3],
            velocity: [0.; 3],
            shape: Shape::Box {
                half_extents: [2., 2., 0.1],
            },
        })
        .unwrap();
    let dt = Duration::from_millis(1);
    let mut bad = w.grid_trial(dt, 1).unwrap();
    let reference = w.grid_trial(dt, 2).unwrap();
    for i in 0..2 {
        let reaction = &mut bad
            .exchange_reactions
            .as_mut()
            .unwrap()
            .get_mut(&(a.min(b), a.max(b)))
            .unwrap()
            .1;
        if i == 0 {
            reaction.magnitude = f64::NAN;
        } else {
            reaction.magnitude = 0.;
            reaction.impulse[0] = f64::INFINITY;
        }
        assert_eq!(
            reference.grid_difference(&bad),
            Err(PhysicsError::InvalidValue)
        );
    }
    w.held_wrenches.insert(a, (Vector::X, Vector::ZERO));
    assert!(matches!(
        w.estimate_contact_grid(dt, 8, tolerance()),
        Err(PhysicsError::Unsupported { .. })
    ));
}
