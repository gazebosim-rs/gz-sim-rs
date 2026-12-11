// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn live_unparented_native_counterpart_cannot_invent_a_public_identity() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let body = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Sphere { radius: 0.5 },
            position: [0., 0., 0.45],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    // A real native ground collider has no public BodyId. Exercise that identity
    // boundary without requiring the optional partition-checkpoint API.
    let ground = world
        .world
        .colliders
        .insert(ColliderBuilder::new(SharedShape::halfspace(Vector::Z)).build());
    world.step(Duration::from_millis(1)).unwrap();
    assert_eq!(world.active_contact_pairs(), 1);
    let before = world.state(body).unwrap();
    let ground_position = *world.world.colliders[ground].position();
    assert_eq!(
        world.contact_geometry(body, 64),
        Err(PhysicsError::Unsupported {
            engine: "rapier",
            capability: "contact geometry requires two finite public bodies",
        })
    );
    assert_eq!(world.state(body).unwrap(), before);
    assert_eq!(*world.world.colliders[ground].position(), ground_position);
}

#[test]
fn invalid_native_anchor_faults_without_advancing_or_repairing_physics() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Box {
                half_extents: [2., 2., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let body = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Sphere { radius: 0.5 },
            position: [0., 0., 0.95],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    world.step(Duration::from_millis(1)).unwrap();
    assert_eq!(world.contact_geometry(body, 64).unwrap().len(), 1);
    let before = world.state(body).unwrap();
    let handle = world.bodies[&body].0;
    let collider = world.world.bodies[handle].colliders()[0];
    let position = *world.world.colliders[collider].position();
    // Fault injection at the native observation boundary, after a real solved
    // contact. No solver call may consume or silently repair this invalid anchor.
    world.world.colliders[collider].set_translation(Vector::new(f64::NAN, 0., 0.95));
    for _ in 0..2 {
        assert_eq!(
            world.contact_geometry(body, 64),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(world.state(body).unwrap(), before);
        assert!(
            world.world.colliders[collider]
                .position()
                .translation
                .x
                .is_nan()
        );
    }
    world.world.colliders[collider].set_position(position);
    assert_eq!(world.contact_geometry(body, 64).unwrap().len(), 1);
    assert_eq!(world.state(body).unwrap(), before);
}
