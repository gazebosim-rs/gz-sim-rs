// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{BodyId, BodySpec, DynamicBackend, Inertia, PhysicsError, RotationSpec, Shape};
use gz_physics_rapier::{BoxContactActions, IsotropicFriction, MaterialLinkMotion, RapierBackend};
use rapier3d_f64::prelude::{Rotation, Vector};
use std::time::Duration;

const MASS: f64 = 2.0;
const MOMENT: f64 = 0.05;
const FOOT_SPEED: f64 = 1.25;
const LOWER_SPEED: f64 = 1.75;
const UPPER_SPEED: f64 = 0.25;

fn moving_supports(lower_gap: f64, upper_gap: f64) -> (RapierBackend, [BodyId; 3], Vector) {
    let mut world = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let half = Vector::new(0.18, 0.10, 0.06);
    let orientation = Rotation::from_rotation_y(0.2) * Rotation::from_rotation_x(0.3);
    let upper_corner = orientation * Vector::new(-half.x, half.y, half.z);
    let mut spawn = |half: Vector, z, speed, mass: Option<f64>, rotation: Rotation| {
        world
            .spawn_material_link(
                BodySpec {
                    shape: Shape::Box {
                        half_extents: half.to_array(),
                    },
                    position: [0., 0., z],
                    velocity: [0., 0., speed],
                    mass,
                },
                RotationSpec {
                    orientation: rotation.to_array(),
                    angular_velocity: [0.; 3],
                },
                mass.map(|_| Inertia {
                    center: [0.; 3],
                    orientation: [0., 0., 0., 1.],
                    tensor: [MOMENT, MOMENT, MOMENT, 0., 0., 0.],
                }),
                if mass.is_some() {
                    MaterialLinkMotion::Ordinary
                } else {
                    MaterialLinkMotion::Prescribed
                },
                IsotropicFriction::new(0.).unwrap(),
            )
            .unwrap()
    };
    let foot = spawn(half, 0.5, FOOT_SPEED, Some(MASS), orientation);
    let deck = Vector::new(1., 1., 0.05);
    let low = spawn(
        deck,
        0.5 - upper_corner.z - lower_gap - deck.z,
        LOWER_SPEED,
        None,
        Rotation::IDENTITY,
    );
    let high = spawn(
        deck,
        0.5 + upper_corner.z + upper_gap + deck.z,
        UPPER_SPEED,
        None,
        Rotation::IDENTITY,
    );
    (world, [foot, low, high], upper_corner)
}

fn opposing_contacts<'a>(
    lower: &'a [(BodyId, BodyId)],
    both: &'a [(BodyId, BodyId, BodyId)],
) -> BoxContactActions<'a> {
    BoxContactActions {
        guard_separated_flight: lower,
        integrate_free_rotation: lower,
        opposing_box_guards: both,
        project_opposing_corners: both,
        project_opposing_returns: both,
        project_opposing_normals: both,
        ..Default::default()
    }
}

#[test]
fn tilted_foot_hits_both_translating_supports_within_one_native_budget() {
    let (mut world, [foot, low, high], arm) = moving_supports(100e-6, 50e-6);
    let pair = [(foot, low)];
    let triple = [(foot, low, high)];
    let actions = BoxContactActions {
        integrate_ballistic_translation: &pair,
        ..opposing_contacts(&pair, &triple)
    };
    // With two nominal 10 ms solves, both collisions fall inside the first one.
    let tick = Duration::from_millis(20);
    let before = world.state(foot).unwrap();
    let mut cuts = Vec::new();
    let out = world
        .advance_box_contacts(
            tick,
            2,
            4.into(),
            actions,
            Some(&mut |s| cuts.push((s.elapsed, s.duration, s.state(foot).unwrap()))),
        )
        .unwrap();
    let interval = &out.interval;
    assert_eq!(cuts.len(), 2);
    assert_eq!(interval.opposing_corner_impacts.len(), 1);
    assert_eq!(interval.opposing_return_impacts.len(), 1);
    let upper = &interval.opposing_corner_impacts[0].point;
    let lower = &interval.opposing_return_impacts[0].lower.point;
    assert_eq!(upper.impact.support, high);
    assert_eq!(lower.impact.support, low);
    let expected =
        (FOOT_SPEED - UPPER_SPEED) / (1. / MASS + (arm.x * arm.x + arm.y * arm.y) / MOMENT);
    assert!((upper.impact.impulse_on_foot[2] + expected).abs() < 1e-10);
    // The lower platform catches the rotating foot; include the contact point's
    // vertical angular velocity when predicting its reaction.
    let incoming = interval.opposing_return_impacts[0].lower.incoming;
    let r = Vector::from_array(lower.impact.point) - Vector::from_array(incoming.position);
    let corner_v = incoming.velocity[2] + Vector::from_array(incoming.angular_velocity).cross(r).z;
    let lower_expected = (LOWER_SPEED - corner_v) / (1. / MASS + (r.x * r.x + r.y * r.y) / MOMENT);
    assert!(lower_expected > 0.);
    assert!((lower.impact.impulse_on_foot[2] - lower_expected).abs() < 1e-10);
    assert_eq!(upper.impact.elapsed, Duration::from_micros(50));
    assert!(lower.impact.elapsed > upper.impact.elapsed);
    assert!(lower.impact.elapsed <= cuts[0].0);
    let combined = upper.impact.impulse_on_foot[2] + lower.impact.impulse_on_foot[2];
    assert!((MASS * (cuts[0].2.velocity[2] - before.velocity[2]) - combined).abs() < 1e-10);
    assert_eq!(cuts[0].0, cuts[0].1);
    assert!(cuts[0].1 < tick / 2);
    assert_eq!(cuts[1].0 - cuts[0].0, cuts[1].1);
    assert_eq!(cuts[1].0, tick);
}

#[test]
fn invalid_return_registration_keeps_the_tangential_foot_load_for_native_contact() {
    let (mut world, ids, _) = moving_supports(3e-6, 60e-6);
    let (mut reference, expected_ids, _) = moving_supports(3e-6, 60e-6);
    let [foot, low, high] = ids;
    let pair = [(foot, low)];
    let triple = [(foot, low, high)];
    for (world, id) in [(&mut world, foot), (&mut reference, expected_ids[0])] {
        world.add_world_wrench(id, [80., 0., 0.], [0.; 3]).unwrap();
    }
    let before = ids.map(|id| world.state(id).unwrap());
    let tick = Duration::from_micros(200);
    let valid = opposing_contacts(&pair, &triple);
    let returning = BoxContactActions {
        project_opposing_corners: &[],
        project_opposing_normals: &[],
        ..valid
    };
    assert!(matches!(
        world.advance_box_contacts(tick, 2, 4.into(), returning, None),
        Err(PhysicsError::InvalidValue)
    ));
    assert_eq!(before, ids.map(|id| world.state(id).unwrap()));
    let r = world
        .advance_box_contacts(tick, 2, 4.into(), valid, None)
        .unwrap()
        .interval;
    let ref_r = reference.step_contact_interval(tick, 2, 4).unwrap();
    assert_eq!(r.pairs, ref_r.pairs);
    assert_eq!(world.state(foot), reference.state(expected_ids[0]));
    assert!(
        (world.state(foot).unwrap().velocity[0] - 80. * tick.as_secs_f64() / MASS).abs() < 1e-12
    );
    assert!(r.pairs.iter().any(|p| p.normal_impulse > 0.));
    assert_eq!(r.opposing_normal_declines.len(), 2);
    for d in r.opposing_normal_declines {
        assert_eq!(d.stage, gz_physics_rapier::OpposingNormalStage::World);
    }
}

#[test]
fn near_simultaneous_upper_and_lower_contacts_use_native_pair_reactions() {
    // Both nominal vertex-to-plane arrivals are at 50 µs.
    let (mut world, [foot, low, high], _) = moving_supports(25e-6, 50e-6);
    let (mut ordinary, reference_ids, _) = moving_supports(25e-6, 50e-6);
    let pair = [(foot, low)];
    let triple = [(foot, low, high)];
    let actions = opposing_contacts(&pair, &triple);
    let tick = Duration::from_micros(200);
    let interval = world
        .advance_box_contacts(tick, 1, 4.into(), actions, None)
        .unwrap()
        .interval;
    let reference = ordinary.step_contact_interval(tick, 1, 4).unwrap();
    assert!(interval.opposing_corner_impacts.is_empty());
    assert!(interval.opposing_return_impacts.is_empty());
    assert!(interval.opposing_normal_series.is_empty());
    assert_eq!(interval.opposing_normal_declines.len(), 1);
    assert_eq!(
        interval.opposing_normal_declines[0].stage,
        gz_physics_rapier::OpposingNormalStage::LowerIsolation
    );
    assert_eq!(interval.pairs, reference.pairs);
    assert_eq!(interval.pairs.len(), 2);
    for (support, direction) in [(low, 1.), (high, -1.)] {
        let pair = interval
            .pairs
            .iter()
            .find(|pair| pair.a == foot && pair.b == support)
            .unwrap();
        assert!(direction * pair.normal_impulse_on_a[2] > 0.);
    }
    assert_eq!(
        [foot, low, high].map(|id| world.state(id).unwrap()),
        reference_ids.map(|id| ordinary.state(id).unwrap())
    );
}

#[test]
fn passing_outside_the_upper_support_carries_only_the_lower_reaction() {
    let (mut world, [foot, low, high], _) = moving_supports(100e-6, 50e-6);
    let (mut ordinary, [ref_foot, _, ref_high], _) = moving_supports(100e-6, 50e-6);
    for (backend, roof) in [(&mut world, high), (&mut ordinary, ref_high)] {
        let mut state = backend.state(roof).unwrap();
        state.position[0] = 1.3;
        backend.set_body_state(roof, state).unwrap();
    }
    let pair = [(foot, low)];
    let triple = [(foot, low, high)];
    let actions = opposing_contacts(&pair, &triple);
    let tick = Duration::from_micros(400);
    let interval = world
        .advance_box_contacts(tick, 2, 4.into(), actions, None)
        .unwrap()
        .interval;
    let reference = ordinary.step_contact_interval(tick, 2, 4).unwrap();
    assert!(interval.opposing_corner_impacts.is_empty());
    assert!(interval.opposing_return_impacts.is_empty());
    assert!(interval.opposing_normal_series.is_empty());
    assert_eq!(interval.pairs, reference.pairs);
    assert_eq!(interval.pairs.len(), 1);
    let contact = &interval.pairs[0];
    assert_eq!((contact.a, contact.b), (foot, low));
    assert!(contact.normal_impulse_on_a[2] > 0.);
    assert_eq!(world.state(foot), ordinary.state(ref_foot));
}

#[test]
fn spinning_foot_delivers_the_same_upper_impulse_in_a_translating_frame() {
    let observations = [Vector::ZERO, Vector::new(2., -3., 0.5)].map(|boost| {
        let (mut world, [foot, low, high], _) = moving_supports(0.1, 50e-6);
        for id in [foot, low, high] {
            let mut state = world.state(id).unwrap();
            state.velocity = (Vector::from_array(state.velocity) + boost).to_array();
            if id == foot {
                state.angular_velocity = [0.5, -0.25, 0.75];
            }
            world.set_body_state(id, state).unwrap();
        }
        let pair = [(foot, low)];
        let both = [(foot, low, high)];
        let tick = Duration::from_micros(100);
        let outcome = world
            .advance_box_contacts(tick, 1, 4.into(), opposing_contacts(&pair, &both), None)
            .unwrap();
        let hits = outcome.interval.opposing_corner_impacts;
        assert_eq!(hits.len(), 1);
        let hit = &hits[0];
        assert_eq!(hit.point.impact.support, high);
        assert!(hit.point.impact.impulse_on_foot[2] < 0.);
        let lever =
            Vector::from_array(hit.point.impact.point) - Vector::from_array(hit.outgoing.position);
        let after = Vector::from_array(hit.outgoing.velocity)
            + Vector::from_array(hit.outgoing.angular_velocity).cross(lever);
        assert!((after.z - (UPPER_SPEED + boost.z)).abs() < 1e-10);
        let state = world.state(foot).unwrap();
        (
            hit.point.impact.elapsed,
            hit.point.impact.impulse_on_foot[2],
            Vector::from_array(state.position) - boost * tick.as_secs_f64(),
            Vector::from_array(state.velocity) - boost,
            Vector::from_array(state.angular_velocity),
        )
    });
    let (time, impulse, position, velocity, spin) = observations[0];
    let (boosted_time, boosted_impulse, boosted_position, boosted_velocity, boosted_spin) =
        observations[1];
    assert_eq!(time, boosted_time);
    assert!((impulse - boosted_impulse).abs() < 1e-10);
    for error in [
        position - boosted_position,
        velocity - boosted_velocity,
        spin - boosted_spin,
    ] {
        assert!(error.length() < 1e-10);
    }
}
