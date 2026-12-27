// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bodies welded together after the first step.
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, Shape};
use gz_physics_rapier::RapierBackend;
use std::time::Duration;

fn sphere(world: &mut RapierBackend, x: f64, velocity: f64, mass: Option<f64>) -> BodyId {
    let body = BodySpec {
        shape: Shape::Sphere { radius: 0.1 },
        position: [x, 0., 0.],
        velocity: [velocity, 0., 0.],
        mass,
    };
    world.spawn(body).unwrap()
}

fn step(world: &mut RapierBackend, steps: usize) {
    for _ in 0..steps {
        world.step(Duration::from_millis(1)).unwrap();
    }
}

#[test]
fn a_weld_shares_momentum_until_it_is_removed_or_reset() {
    let mut world = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let pusher = sphere(&mut world, 0., 1., Some(1.));
    let held = sphere(&mut world, 0.5, 0., Some(3.));
    let speed = |world: &RapierBackend, id| world.state(id).unwrap().velocity[0];
    for _ in 0..2 {
        step(&mut world, 10);
        assert_eq!(speed(&world, held), 0.);
        let weld = world.weld(pusher, held).unwrap();
        step(&mut world, 10);
        for id in [pusher, held] {
            assert!((speed(&world, id) - 0.25).abs() < 1e-6);
        }
        assert!(world.remove_joint(weld));
        assert_eq!(world.is_jointed(held), Some(false));
        world.set_world_velocity(pusher, [0.; 3], [0.; 3]).unwrap();
        step(&mut world, 10);
        assert!((speed(&world, held) - 0.25).abs() < 1e-6);

        world.weld(pusher, held).unwrap();
        world.reset().unwrap();
        assert_eq!(world.is_jointed(held), Some(false));
        assert_eq!(speed(&world, pusher), 1.);
    }
}

#[test]
fn a_weld_needs_two_dynamic_bodies() {
    let mut world = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let free = sphere(&mut world, 0., 0., Some(1.));
    let fixed = sphere(&mut world, 1., 0., None);
    step(&mut world, 1);
    for (parent, child) in [(fixed, free), (free, fixed), (free, free)] {
        let refused = world.weld(parent, child);
        assert_eq!(refused, Err(PhysicsError::InvalidJoint));
    }
    // A refused weld does not reopen the construction of ordinary joints.
    let other = sphere(&mut world, 2., 0., Some(1.));
    let fixed = gz_physics_rapier::RobotJoint::Fixed;
    let late = world.add_robot_joint(Some(free), other, [0.; 3], fixed);
    assert_eq!(late, Err(PhysicsError::JointConstructionClosed));
}

#[test]
fn touching_bodies_are_those_in_contact() {
    let mut world = RapierBackend::new_multifidelity([0.; 3]).unwrap();
    let middle = sphere(&mut world, 0., 0., Some(1.));
    let right = sphere(&mut world, 0.199, 0., None);
    let left = sphere(&mut world, -0.199, 0., Some(1.));
    // The solver already foresees this contact.
    let near = sphere(&mut world, 0.401, 0., Some(1.));
    step(&mut world, 1);
    assert_eq!(world.touching_bodies(middle), Some(vec![right, left]));
    assert_eq!(world.touching_bodies(near), Some(vec![]));
    assert_eq!(world.active_contact_pairs(), 3);
    // At rest, a pair of spheres keeps its contact until a weld decides otherwise.
    let weld = world.weld(middle, left).unwrap();
    step(&mut world, 1);
    assert_eq!(world.touching_bodies(middle), Some(vec![right]));
    assert!(world.remove_joint(weld));
    step(&mut world, 1);
    assert_eq!(world.touching_bodies(middle), Some(vec![right, left]));
}
