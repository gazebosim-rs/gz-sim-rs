// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links whose collision parts each have their own friction.
use gz_physics::{
    BodyId, BodySpec, CollisionPart, CollisionSpec, DynamicBackend, Inertia, PartGeometry,
    PhysicsError, Shape,
};
use gz_physics_rapier::{IsotropicFriction, NativeFrictionModel, RapierBackend};
use std::time::Duration;

const GRAVITY: f64 = 10.;
const INERTIA: f64 = 0.1;

/// A point of contact. The solver overstates how much a patch resists turning, and so
/// does a long wheelbase.
fn castor(x: f64, y: f64) -> CollisionPart {
    CollisionSpec {
        shape: Shape::Sphere { radius: 0.05 },
        position: [x, y, 0.],
        orientation: [0., 0., 0., 1.],
    }
    .into()
}

fn foot(position: [f64; 3]) -> CollisionPart {
    CollisionSpec {
        shape: Shape::Box {
            half_extents: [0.3, 0.05, 0.05],
        },
        position,
        orientation: [0., 0., 0., 1.],
    }
    .into()
}

fn slide(
    parts: &[CollisionPart],
    friction: &[Option<f64>],
    model: NativeFrictionModel,
    ground_first: bool,
) -> Result<(RapierBackend, BodyId), PhysicsError> {
    let mut world = RapierBackend::new_multifidelity_with_friction([0., 0., -GRAVITY], model)?;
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
    let floor = |world: &mut RapierBackend| {
        world.spawn_material_link(ground, Default::default(), None, ordinary, rough)
    };
    if ground_first {
        floor(&mut world)?;
    }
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
    if !ground_first {
        floor(&mut world)?;
    }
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
    let places = [(0.02, 0.2), (-0.02, 0.2), (0.02, -0.2), (-0.02, -0.2)];
    let castors = places.map(|(x, y)| castor(x, y));
    let pads = |geometry: PartGeometry| {
        places.map(|(x, y)| CollisionPart {
            geometry: geometry.clone(),
            position: [x, y, -0.04],
            ..castor(x, y)
        })
    };
    let half_extents = [0.01; 3];
    let corner = |i: usize| [0, 1, 2].map(|axis| if i >> axis & 1 == 0 { -0.01 } else { 0.01 });
    let hulls = pads(PartGeometry::ConvexHull((0..8).map(corner).collect()));
    let pads = pads(PartGeometry::Primitive(Shape::Box { half_extents }));
    let (grouped, per_point) = (NativeFrictionModel::Grouped, NativeFrictionModel::PerPoint);
    for (parts, model, ground_first, friction) in [
        (&castors, grouped, true, [Some(0.), Some(0.4)]),
        (&castors, grouped, true, [Some(0.4), Some(0.)]),
        (&castors, grouped, false, [Some(0.4), Some(0.)]),
        (&castors, grouped, true, [None, Some(0.1)]),
        (&pads, per_point, true, [Some(0.3), Some(0.4)]),
        (&pads, per_point, false, [Some(0.3), Some(0.4)]),
        (&hulls, per_point, true, [Some(0.3), Some(0.4)]),
    ] {
        // A part without friction of its own has the engine's 0.5.
        let [left, right] = friction.map(|mu| mu.unwrap_or(0.5));
        let (mut world, link) = slide(
            parts,
            &[friction[0], friction[0], friction[1], friction[1]],
            model,
            ground_first,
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
        let (mut world, link) = slide(&parts, &friction, NativeFrictionModel::Grouped, true)?;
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
            slide(parts, friction, NativeFrictionModel::Grouped, true),
            Err(PhysicsError::InvalidValue)
        ));
    }
}
