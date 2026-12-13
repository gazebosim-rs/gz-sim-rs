// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{
    BodyId, BodySpec, CollisionSpec, DynamicBackend, Inertia, PhysicsError, RotationSpec, Shape,
};
use gz_physics_rapier::{MaterialLinkMotion, RapierBackend};
use rapier3d_f64::math::{Rotation, Vector};
use std::time::Duration;

fn part(shape: Shape, position: [f64; 3], rotation: Rotation) -> CollisionSpec {
    CollisionSpec {
        shape,
        position,
        orientation: rotation.to_array(),
    }
}

fn compound(
    world: &mut RapierBackend,
    parts: &[CollisionSpec],
    position: [f64; 3],
    rotation: Rotation,
    mass: Option<f64>,
) -> BodyId {
    world
        .spawn_compound_link(
            parts,
            BodySpec {
                shape: Shape::Sphere { radius: 0.5 },
                position,
                velocity: [0.; 3],
                mass,
            },
            RotationSpec {
                orientation: rotation.to_array(),
                angular_velocity: [0.; 3],
            },
            Inertia {
                center: [0.; 3],
                orientation: Rotation::IDENTITY.to_array(),
                tensor: [1., 1., 1., 0., 0., 0.],
            },
            MaterialLinkMotion::Ordinary,
            None,
        )
        .unwrap()
}

fn floor(world: &mut RapierBackend) -> BodyId {
    world
        .spawn(BodySpec {
            shape: Shape::Box {
                half_extents: [3., 3., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap()
}

fn near(actual: [f64; 3], expected: [f64; 3]) {
    for axis in 0..3 {
        assert!(
            (actual[axis] - expected[axis]).abs() < 1e-12,
            "axis={axis}, actual={actual:?}, expected={expected:?}"
        );
    }
}

#[test]
fn selected_children_survive_clustering_without_charging_other_parts_to_the_bound() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let ground = floor(&mut world);
    let shape = Shape::Box {
        half_extents: [0.5; 3],
    };
    let body = compound(
        &mut world,
        &[
            part(shape, [-1., 0., 0.], Rotation::IDENTITY),
            part(shape, [1., 0., 0.], Rotation::IDENTITY),
        ],
        [0., 0., 0.95],
        Rotation::IDENTITY,
        Some(1.),
    );
    assert!(
        world
            .contact_geometry_for_part(body, 1, 4)
            .unwrap()
            .is_empty()
    );
    world.step(Duration::from_millis(1)).unwrap();
    let before = world.state(body).unwrap();
    let mut all = Vec::new();
    for child in [0, 1] {
        let points = world.contact_geometry_for_part(body, child, 4).unwrap();
        assert_eq!(points.len(), 4, "child={child}: {points:?}");
        assert_eq!(
            world.contact_geometry_for_part(body, child, 3),
            Err(PhysicsError::InvalidValue)
        );
        for point in &points {
            assert_eq!(point.bodies, [body, ground]);
            assert_eq!(point.parts, [child, 0]);
            assert_eq!(point.normal, [0., 0., 1.]);
            assert!((point.depth - 0.05).abs() < 1e-12);
            assert_eq!(point.position[0].is_sign_positive(), child == 1);
        }
        assert_eq!(
            world.contact_geometry_for_part(body, child, 4).unwrap(),
            points
        );
        all.extend(points);
    }
    // A primitive observer must see both actual counterpart children, rather
    // than the representative identity copied into a merged solver manifold.
    let opposite = world.contact_geometry_for_part(ground, 0, 8).unwrap();
    assert_eq!(opposite.len(), 8);
    assert_eq!(
        world.contact_geometry_for_part(ground, 0, 7),
        Err(PhysicsError::InvalidValue)
    );
    for point in &all {
        let matches: Vec<_> = opposite
            .iter()
            .filter(|other| other.parts == [0, point.parts[0]] && other.position == point.position)
            .collect();
        assert_eq!(matches.len(), 1);
        assert_eq!(matches[0].bodies, [ground, body]);
        assert_eq!(matches[0].depth, point.depth);
        assert_eq!(matches[0].normal, [0., 0., -1.]);
    }
    assert!(matches!(
        world.contact_geometry(body, 64),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(world.state(body).unwrap(), before);
    world.reset().unwrap();
    for child in [0, 1] {
        assert!(
            world
                .contact_geometry_for_part(body, child, 4)
                .unwrap()
                .is_empty()
        );
    }
    world.step(Duration::from_millis(1)).unwrap();
    let mut restored = world.contact_geometry_for_part(body, 0, 4).unwrap();
    restored.extend(world.contact_geometry_for_part(body, 1, 4).unwrap());
    assert_eq!(restored, all);
}

#[test]
fn offset_rotated_anchors_and_both_compound_child_identities_are_preserved() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let body_rotation = Rotation::from_rotation_z(0.41);
    let child_rotation = Rotation::from_rotation_z(std::f64::consts::FRAC_PI_2);
    let fixed_position = Vector::new(0.2, -0.3, 0.1);
    let fixed_offset = Vector::new(1., 0., 0.);
    let fixed_anchor = fixed_position
        + body_rotation * (fixed_offset + child_rotation * Vector::new(0.1, -0.1, 0.3));
    let fixed = compound(
        &mut world,
        &[
            part(
                Shape::Box {
                    half_extents: [0.4, 0.2, 0.3],
                },
                fixed_offset.to_array(),
                child_rotation,
            ),
            part(
                Shape::Sphere { radius: 0.2 },
                [10., 0., -10.],
                Rotation::IDENTITY,
            ),
        ],
        fixed_position.to_array(),
        body_rotation,
        None,
    );
    let moving_offset = Vector::new(0.2, 0., 0.);
    let sphere_center = fixed_anchor + Vector::Z * 0.45;
    let moving = compound(
        &mut world,
        &[
            part(
                Shape::Sphere { radius: 0.2 },
                [-10., 0., 10.],
                Rotation::IDENTITY,
            ),
            part(
                Shape::Sphere { radius: 0.5 },
                moving_offset.to_array(),
                Rotation::from_rotation_x(0.37),
            ),
        ],
        (sphere_center - moving_offset).to_array(),
        Rotation::IDENTITY,
        Some(1.),
    );
    world.step(Duration::from_millis(1)).unwrap();
    let state = world.state(moving).unwrap();
    let expected_moving = Vector::from_array(state.position)
        + Rotation::from_array(state.orientation) * (moving_offset - Vector::Z * 0.5);
    let a = world.contact_geometry_for_part(fixed, 0, 1).unwrap();
    let b = world.contact_geometry_for_part(moving, 1, 1).unwrap();
    assert_eq!(a.len(), 1);
    assert_eq!(b.len(), 1);
    near(
        a[0].position,
        ((fixed_anchor + expected_moving) * 0.5).to_array(),
    );
    assert_eq!(a[0].position, b[0].position);
    assert_eq!(a[0].bodies, [fixed, moving]);
    assert_eq!(a[0].parts, [0, 1]);
    assert_eq!(b[0].bodies, [moving, fixed]);
    assert_eq!(b[0].parts, [1, 0]);
    near(a[0].normal, [0., 0., -1.]);
    near(b[0].normal, [0., 0., 1.]);
    assert!((a[0].depth - 0.05).abs() < 1e-12);
    assert_eq!(a[0].depth, b[0].depth);
    assert!(
        world
            .contact_geometry_for_part(fixed, 1, 1)
            .unwrap()
            .is_empty()
    );
    assert!(
        world
            .contact_geometry_for_part(moving, 0, 1)
            .unwrap()
            .is_empty()
    );
    assert_eq!(world.state(moving).unwrap(), state);
}

#[test]
fn primitive_queries_match_legacy_and_positive_gap_witnesses_are_omitted() {
    for height in [0.95, 1.0001] {
        let mut world = RapierBackend::new([0.; 3]).unwrap();
        floor(&mut world);
        let sphere = world
            .spawn(BodySpec {
                shape: Shape::Sphere { radius: 0.5 },
                position: [0., 0., height],
                velocity: [0.; 3],
                mass: Some(1.),
            })
            .unwrap();
        world.step(Duration::from_millis(1)).unwrap();
        assert_eq!(
            world.contact_geometry_for_part(sphere, 0, 64).unwrap(),
            world.contact_geometry(sphere, 64).unwrap()
        );
        let before = world.state(sphere).unwrap();
        assert_eq!(
            world.contact_geometry_for_part(sphere, 1, 64),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(world.state(sphere).unwrap(), before);
    }
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    floor(&mut world);
    let body = compound(
        &mut world,
        &[part(
            Shape::Sphere { radius: 0.5 },
            [0.; 3],
            Rotation::IDENTITY,
        )],
        [0., 0., 1.0001],
        Rotation::IDENTITY,
        Some(1.),
    );
    world.step(Duration::from_millis(1)).unwrap();
    assert!(
        world
            .contact_geometry_for_part(body, 0, 1)
            .unwrap()
            .is_empty()
    );
}

#[test]
fn bounds_removed_and_recycled_identity_do_not_leak_old_child_contacts() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let ground = floor(&mut world);
    let child = part(Shape::Sphere { radius: 0.5 }, [0.; 3], Rotation::IDENTITY);
    let body = compound(
        &mut world,
        &[child],
        [0., 0., 0.95],
        Rotation::IDENTITY,
        Some(1.),
    );
    for cap in [0, 4097, usize::MAX] {
        assert_eq!(
            world.contact_geometry_for_part(body, 0, cap),
            Err(PhysicsError::InvalidValue)
        );
    }
    assert_eq!(
        world.contact_geometry_for_part(body, 1, 1),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(
        world.contact_geometry_for_part(BodyId::from_raw(u64::MAX), 0, 1),
        Err(PhysicsError::MissingBody)
    );
    world.step(Duration::from_millis(1)).unwrap();
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 1).unwrap().len(),
        1
    );
    world.remove(body);
    let replacement = compound(
        &mut world,
        &[child],
        [0., 0., 8.],
        Rotation::IDENTITY,
        Some(1.),
    );
    assert_ne!(replacement, body);
    let state = world.state(replacement).unwrap();
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 1),
        Err(PhysicsError::MissingBody)
    );
    assert!(
        world
            .contact_geometry_for_part(ground, 0, 64)
            .unwrap()
            .is_empty()
    );
    assert!(
        world
            .contact_geometry_for_part(replacement, 0, 1)
            .unwrap()
            .is_empty()
    );
    assert_eq!(world.state(replacement).unwrap(), state);
    world.remove(ground);
    world.step(Duration::from_millis(1)).unwrap();
    assert!(
        world
            .contact_geometry_for_part(replacement, 0, 1)
            .unwrap()
            .is_empty()
    );
}

#[test]
fn over_two_children_are_refused_for_selected_and_contacting_bodies() {
    for select_large in [true, false] {
        let mut world = RapierBackend::new([0.; 3]).unwrap();
        let large = compound(
            &mut world,
            &[
                part(Shape::Sphere { radius: 0.5 }, [0.; 3], Rotation::IDENTITY),
                part(
                    Shape::Sphere { radius: 0.2 },
                    [3., 0., 0.],
                    Rotation::IDENTITY,
                ),
                part(
                    Shape::Sphere { radius: 0.2 },
                    [-3., 0., 0.],
                    Rotation::IDENTITY,
                ),
            ],
            [0., 0., 0.95],
            Rotation::IDENTITY,
            Some(1.),
        );
        let ground = floor(&mut world);
        let query = if select_large { large } else { ground };
        if select_large {
            assert!(matches!(
                world.contact_geometry_for_part(query, 0, 64),
                Err(PhysicsError::Unsupported { .. })
            ));
        }
        world.step(Duration::from_millis(1)).unwrap();
        let before = world.state(large).unwrap();
        assert!(matches!(
            world.contact_geometry_for_part(query, 0, 64),
            Err(PhysicsError::Unsupported { .. })
        ));
        assert_eq!(world.state(large).unwrap(), before);
    }
}
