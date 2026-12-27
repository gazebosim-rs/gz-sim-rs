// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links whose collision parts each have their own friction.
use gz_physics::{BodyId, BodySpec, CollisionSpec, DynamicBackend, Inertia, PhysicsError, Shape};
use gz_physics_rapier::{IsotropicFriction, RapierBackend};
use std::time::Duration;

const GRAVITY: f64 = 10.;
const INERTIA: f64 = 0.1;

/// A point of contact. The solver overstates how much a patch resists turning, and so
/// does a long wheelbase.
fn castor(x: f64, y: f64) -> CollisionSpec {
    CollisionSpec {
        shape: Shape::Sphere { radius: 0.05 },
        position: [x, y, 0.],
        orientation: [0., 0., 0., 1.],
    }
}

fn foot(position: [f64; 3]) -> CollisionSpec {
    CollisionSpec {
        shape: Shape::Box {
            half_extents: [0.3, 0.05, 0.05],
        },
        position,
        orientation: [0., 0., 0., 1.],
    }
}

fn slide(
    parts: &[CollisionSpec],
    friction: &[Option<f64>],
) -> Result<(RapierBackend, BodyId), PhysicsError> {
    let mut world = RapierBackend::new_multifidelity([0., 0., -GRAVITY])?;
    let shape = Shape::Box {
        half_extents: [50., 50., 0.5],
    };
    let ground = BodySpec {
        shape,
        position: [0., 0., -0.5],
        velocity: [0.; 3],
        mass: None,
    };
    let inertia = Inertia {
        center: [0.; 3],
        orientation: [0., 0., 0., 1.],
        tensor: [INERTIA, INERTIA, INERTIA, 0., 0., 0.],
    };
    let rough = IsotropicFriction::new(5.)?;
    let ordinary = gz_physics_rapier::MaterialLinkMotion::Ordinary;
    world.spawn_material_link(ground, Default::default(), None, ordinary, rough)?;
    let friction: Vec<_> = friction
        .iter()
        .map(|mu| mu.map(|mu| IsotropicFriction::new(mu).unwrap()))
        .collect();
    let link = world.spawn_mixed_friction_link(
        parts,
        BodySpec {
            shape,
            position: [0., 0., 0.05],
            velocity: [1., 0., 0.],
            mass: Some(1.),
        },
        Default::default(),
        inertia,
        ordinary,
        &friction,
    )?;
    Ok((world, link))
}

fn run(world: &mut RapierBackend, link: BodyId) -> ([f64; 3], [f64; 3]) {
    for _ in 0..40 {
        world.step(Duration::from_millis(1)).unwrap();
    }
    let state = world.state(link).unwrap();
    (state.velocity, state.angular_velocity)
}

#[test]
fn castors_side_by_side_brake_with_their_own_friction() -> Result<(), PhysicsError> {
    let castors =
        [(0.02, 0.2), (-0.02, 0.2), (0.02, -0.2), (-0.02, -0.2)].map(|(x, y)| castor(x, y));
    for friction in [
        [Some(0.), Some(0.4)],
        [Some(0.4), Some(0.)],
        [None, Some(0.1)],
    ] {
        // A part without friction of its own has the engine's 0.5.
        let [left, right] = friction.map(|mu| mu.unwrap_or(0.5));
        let (mut world, link) = slide(
            &castors,
            &[friction[0], friction[0], friction[1], friction[1]],
        )?;
        for _ in 0..2 {
            let (velocity, turn) = run(&mut world, link);
            // Each side carries half the weight, 0.2 m from the center.
            let brake = (left + right) * 0.5 * GRAVITY * 0.04;
            let yaw = (left - right) * 0.5 * GRAVITY * 0.2 / INERTIA * 0.04;
            assert!((velocity[0] - 1. + brake).abs() < 0.01, "{velocity:?}");
            assert!((turn[2] - yaw).abs() < 0.03, "{turn:?} {yaw}");
            world.reset()?;
        }
    }
    Ok(())
}

#[test]
fn the_part_that_touches_sets_the_friction() -> Result<(), PhysicsError> {
    let parts = [foot([0.; 3]), foot([0., 0., 0.12])];
    for (friction, expected) in [([Some(0.), Some(0.8)], 1.), ([Some(0.8), Some(0.)], 0.68)] {
        let (mut world, link) = slide(&parts, &friction)?;
        let (velocity, _) = run(&mut world, link);
        assert!((velocity[0] - expected).abs() < 0.01, "{velocity:?}");
    }
    Ok(())
}

#[test]
fn a_mixed_link_needs_one_friction_per_part() {
    let parts = [foot([0.; 3]), foot([0., 0.2, 0.])];
    for (parts, friction) in [(&parts[..], &[Some(1.)][..]), (&[], &[])] {
        assert!(matches!(
            slide(parts, friction),
            Err(PhysicsError::InvalidValue)
        ));
    }
}
