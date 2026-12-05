// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "partition-checkpoint")]
use gz_physics::{BodySpec, DynamicBackend, PhysicsError, Shape};
use gz_physics_multifidelity::{MultiFidelityBackend, NativeSolverProfile};
use std::time::Duration;

const COARSE: Duration = Duration::from_millis(10);
const FINE: Duration = Duration::from_millis(1);

fn box_at(x: f64, z: f64) -> BodySpec {
    BodySpec {
        shape: Shape::Box {
            half_extents: [0.1; 3],
        },
        mass: Some(1.),
        position: [x, 0., z],
        velocity: [0.; 3],
    }
}
#[test]
fn ground_reaction_and_warm_geometry_survive_restoring_a_loaded_partition()
-> Result<(), PhysicsError> {
    let profile = NativeSolverProfile::Standard32;
    let mut w = MultiFidelityBackend::new_with_profile([0.; 3], profile)?;
    w.set_partition_step(FINE)?;
    w.set_partition_ground_material(0., 0.4)?;
    let lo = w.spawn_partition_box(box_at(0., 0.101), Default::default(), false, 0.4)?;
    let hi = w.spawn_partition_primitive(box_at(0., 0.330), Default::default(), false, 0.4)?;
    assert_eq!(w.partition_box(lo), Some(([0.2; 3], 1.)));
    let Some((Shape::Box { half_extents }, mass)) = w.partition_shape(hi) else {
        panic!("lost box geometry")
    };
    assert_eq!((half_extents, mass), ([0.1; 3], 1.));
    assert_eq!(w.partition_friction(hi), Some(0.4));
    assert_eq!(w.partition_ground_height()?, Some(0.));
    assert_eq!(w.partition_ground_material()?, Some((0., 0.4)));
    w.set_partition_gravity([0., 0., -9.81])?;
    for _ in 0..200 {
        w.step(FINE)?;
    }
    let mut pairs = Vec::new();
    let mut support = Vec::new();
    w.read_partition_contacts(&mut pairs, Some(&mut support));
    assert_eq!(pairs.len(), 1);
    assert_eq!(support.len(), 1);
    assert_eq!(support[0].body, lo);
    let vertical = support[0].normal_impulse;
    assert!((vertical - 2. * 9.81 * FINE.as_secs_f64()).abs() < 0.0002);
    let patch = w.partition_ground_patches();
    assert_eq!(patch.len(), 1);
    assert_eq!(patch[0].body, lo);
    assert!(
        (patch[0]
            .points
            .iter()
            .map(|p| p.normal_impulse)
            .sum::<f64>()
            - vertical)
            .abs()
            < 1e-10
    );
    assert_eq!(w.partition_ground_contacts()[0].body, lo);
    w.set_partition_gravity([0.; 3])?;
    w.finish_refined_partition_step();
    assert!(w.partition_step_matches(COARSE));
    let image = w.checkpoint_boxes()?;
    assert_eq!(image, w.checkpoint_solver()?);
    let mut restored = MultiFidelityBackend::restore_trusted_boxes(&image)?;
    assert_eq!(restored.partition_box_count(), 2);
    assert_eq!(restored.partition_ground_patches(), patch);
    assert_eq!(restored.partition_warmstart(), w.partition_warmstart());
    for b in [&mut w, &mut restored] {
        b.set_partition_gravity([0., 0., -9.81])?;
        b.step(COARSE)?;
    }
    assert_eq!(w.state(lo), restored.state(lo));
    assert_eq!(w.state(hi), restored.state(hi));
    assert_eq!(
        w.partition_ground_patches(),
        restored.partition_ground_patches()
    );
    Ok(())
}

#[test]
fn join_preserves_each_donors_shape_and_remaps_its_local_id() -> Result<(), PhysicsError> {
    for profile in [
        NativeSolverProfile::Standard32,
        NativeSolverProfile::Extended64PerPoint,
    ] {
        let build = |x| -> Result<_, PhysicsError> {
            let mut w = MultiFidelityBackend::new_with_profile([0.; 3], profile)?;
            w.set_partition_step(COARSE)?;
            w.set_partition_plane([0.; 3], [0., 0., 1.], 0.)?;
            let id = w.spawn_awake_frictionless_box(box_at(x, 0.5), Default::default(), false)?;
            Ok((w, id))
        };
        let (resident, a) = build(0.)?;
        let (donor, b) = build(1.)?;
        assert_eq!(a, b);
        let image = donor.checkpoint_solver_with_profile(profile)?;
        let copy = MultiFidelityBackend::restore_solver_with_profile(&image, profile)?;
        assert_eq!(copy.state(b), donor.state(b));
        if profile == NativeSolverProfile::Standard32 {
            assert_eq!(
                MultiFidelityBackend::restore_trusted_solver(&image)?.state(b),
                copy.state(b)
            );
        }
        let (mut joined, ids) = if profile == NativeSolverProfile::Standard32 {
            resident.join_box_solvers(&[&donor])?
        } else {
            resident.join_box_solvers_with_profile(&[&donor], profile)?
        };
        let peer = ids[0][&b];
        assert_ne!(a, peer);
        assert_eq!(joined.state(a), resident.state(a));
        assert_eq!(joined.state(peer), donor.state(b));
        assert_eq!(joined.partition_plane()?.unwrap().normal, [0., 0., 1.]);
        joined.step(COARSE)?;
        assert_eq!(joined.active_contact_pairs(), 0);
        assert!(
            resident
                .join_box_solvers_with_profile(&[&resident], profile)
                .is_err()
        );
    }
    Ok(())
}

#[test]
fn predicted_free_velocity_matches_the_native_solve_with_opposing_forces()
-> Result<(), PhysicsError> {
    let dt = Duration::from_millis(1);
    for (mass, gravity, force) in [
        (2.0, [0., 0., -9.81], [0.2, -1., 19.62]),
        (
            3.7,
            [1e9, -1e9, -9.81],
            [-3_700_000_000.01, 3_699_999_999.99, 37.],
        ),
    ] {
        let mut world = MultiFidelityBackend::new([0.; 3])?;
        let mut spec = box_at(0., 4.);
        spec.mass = Some(mass);
        world.set_partition_step(dt)?;
        let id = world.spawn_partition_box(spec, Default::default(), false, 0.)?;
        world.set_partition_gravity(gravity)?;
        world.add_world_wrench(id, force, [0.; 3])?;
        let predicted = gz_physics_multifidelity::partition_velocity_change(
            mass,
            gravity,
            force,
            dt.as_secs_f64(),
        );
        let initial = world.state(id).unwrap();
        world.step(dt)?;
        let velocity = world.state(id).unwrap().velocity;
        for axis in 0..3 {
            assert!(
                (velocity[axis] - initial.velocity[axis] - predicted[axis]).abs() < 1e-12,
                "axis {axis}, native {velocity:?}, predicted {predicted:?}"
            );
        }
        assert!(velocity[0] != 0. && velocity[1] != 0.);
    }
    Ok(())
}

#[test]
fn published_partition_speed_limit_matches_native_impulse_clamping() -> Result<(), PhysicsError> {
    let limit = gz_physics_multifidelity::partition_linear_speed_limit();
    assert!(limit.is_finite() && limit > 0.);
    for factor in [0.99, 1.01] {
        let mut world = MultiFidelityBackend::new([0.; 3])?;
        world.set_partition_step(FINE)?;
        world.set_partition_ground(0.)?;
        let id = world.spawn_partition_box(box_at(0., 4.), Default::default(), false, 0.)?;
        let speed: f64 = limit * factor;
        world.apply_impulse(id, [0.6 * speed, 0.8 * speed, 0.], [0.; 3])?;
        world.step(FINE)?;
        let actual = world.state(id).unwrap().velocity;
        let expected = speed.min(limit);
        for (observed, direction) in actual.into_iter().zip([0.6, 0.8, 0.]) {
            assert!(
                (observed - expected * direction).abs() < 1e-10,
                "{actual:?} vs {expected}"
            );
        }
    }
    Ok(())
}

#[test]
fn a_loaded_box_keeps_its_queued_wrench_when_joined_just_before_the_solve()
-> Result<(), PhysicsError> {
    for profile in [
        NativeSolverProfile::Standard32,
        NativeSolverProfile::Standard32PerPoint,
    ] {
        let source = |x| -> Result<_, PhysicsError> {
            let mut world = MultiFidelityBackend::new_with_profile([0.; 3], profile)?;
            world.set_partition_step(FINE)?;
            world.set_partition_ground_material(0., 0.45)?;
            let id =
                world.spawn_partition_box(box_at(x, 0.101), Default::default(), false, 0.45)?;
            world.set_partition_gravity([0., 0., -9.81])?;
            for _ in 0..150 {
                world.step(FINE)?;
            }
            world.set_partition_gravity([0.; 3])?;
            Ok((world, id))
        };
        let (resident, _) = source(-2.)?;
        let (mut donor, body) = source(2.)?;
        let (mut idle, idle_body) = source(2.)?;
        donor.add_world_wrench(body, [16., -1., -4.], [0., 0., 1.8])?;
        let (mut merged, maps) = resident.join_box_solvers_with_profile(&[&donor], profile)?;
        let moved = maps[0][&body];
        assert_eq!(merged.state(moved), donor.state(body));
        // The first ordinary tick has to rebind the warm contact. Refusing alternate
        // time integration must preserve the lateral force and the queued yaw torque.
        assert!(merged.step_contact_interval(FINE, 2, 4).is_err());
        assert_eq!(merged.state(moved), donor.state(body));
        for world in [&mut merged, &mut donor, &mut idle] {
            world.set_partition_gravity([0., 0., -9.81])?;
        }
        for tick in 0..24 {
            merged.step(FINE)?;
            donor.step(FINE)?;
            idle.step(FINE)?;
            assert_eq!(merged.state(moved), donor.state(body));
            let mut joined_ground = Vec::new();
            merged.read_partition_contacts(&mut Vec::new(), Some(&mut joined_ground));
            let ground = joined_ground
                .iter()
                .find(|c| c.body == moved)
                .unwrap()
                .normal_impulse;
            let mut donor_ground = Vec::new();
            donor.read_partition_contacts(&mut Vec::new(), Some(&mut donor_ground));
            assert_eq!(ground, donor_ground[0].normal_impulse);
            if tick == 0 {
                let driven = merged.state(moved).unwrap();
                let unforced = idle.state(idle_body).unwrap();
                assert!(driven.velocity[0] > unforced.velocity[0] + 0.004);
                assert!(driven.angular_velocity[2] > unforced.angular_velocity[2] + 0.001);
                assert!(ground > 0.011);
            }
        }
    }
    Ok(())
}
