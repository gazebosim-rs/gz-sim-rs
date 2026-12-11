// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::{BodyId, BodySpec, DynamicBackend, PhysicsError, PlaneSpec, Shape};
use gz_physics_rapier::RapierBackend;
use rapier3d_f64::math::{Rotation, Vector};
use std::time::Duration;
fn solver(z: f64) -> (RapierBackend, BodyId, BodyId) {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let floor = world
        .spawn(BodySpec {
            shape: Shape::Box {
                half_extents: [2., 2., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let sphere = world
        .spawn(BodySpec {
            shape: Shape::Sphere { radius: 0.5 },
            position: [0., 0., z],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    (world, sphere, floor)
}
#[test]
fn genuine_geometry_has_selected_body_identity_opposing_unit_normals_and_positive_depth() {
    let (mut world, sphere, floor) = solver(0.95);
    assert!(world.contact_geometry(sphere, 64).unwrap().is_empty());
    world.step(Duration::from_millis(1)).unwrap();
    let before = world.state(sphere).unwrap();
    let first = world.contact_geometry(sphere, 64).unwrap();
    let second = world.contact_geometry(floor, 64).unwrap();
    assert_eq!(first.len(), 1);
    assert_eq!(second.len(), 1);
    assert_eq!(first[0].bodies, [sphere, floor]);
    assert_eq!(second[0].bodies, [floor, sphere]);
    assert_eq!(first[0].position, second[0].position);
    assert_eq!(first[0].depth, second[0].depth);
    assert!((first[0].depth - 0.05).abs() < 1e-12);
    assert!(first[0].normal[2] > 0.999999);
    for axis in 0..3 {
        assert_eq!(first[0].normal[axis], -second[0].normal[axis]);
    }
    assert_eq!(first, world.contact_geometry(sphere, 64).unwrap());
    assert_eq!(before, world.state(sphere).unwrap());
    world.remove(floor);
    let remaining = world.state(sphere).unwrap();
    assert!(world.contact_geometry(sphere, 64).unwrap().is_empty());
    assert_eq!(remaining, world.state(sphere).unwrap());
}
#[test]
fn separated_speculation_is_not_fabricated_as_zero_depth_contact() {
    let (mut world, sphere, _) = solver(1.0001);
    world.step(Duration::from_millis(1)).unwrap();
    assert!(world.contact_geometry(sphere, 64).unwrap().is_empty());
}
#[test]
fn invalid_identity_and_allocation_bounds_fail_without_changing_solver_state() {
    let (world, sphere, _) = solver(0.95);
    let before = world.state(sphere).unwrap();
    for cap in [0, 4097, usize::MAX] {
        assert_eq!(
            world.contact_geometry(sphere, cap),
            Err(PhysicsError::InvalidValue)
        );
    }
    assert_eq!(
        world.contact_geometry(BodyId::from_raw(u64::MAX), 64),
        Err(PhysicsError::MissingBody)
    );
    assert_eq!(before, world.state(sphere).unwrap());
}

#[test]
fn multi_point_faces_are_complete_ordered_and_never_silently_truncated() {
    // Horizontal and vertical faces exercise ordering in all three world axes.
    for axis in [0, 2] {
        let mut world = RapierBackend::new([0.; 3]).unwrap();
        let mut half_extents = [2.; 3];
        half_extents[axis] = 0.5;
        let floor = world
            .spawn(BodySpec {
                shape: Shape::Box { half_extents },
                position: [0.; 3],
                velocity: [0.; 3],
                mass: None,
            })
            .unwrap();
        let mut position = [0.; 3];
        position[axis] = 0.95;
        let body = world
            .spawn(BodySpec {
                shape: Shape::Box {
                    half_extents: [0.5; 3],
                },
                position,
                velocity: [0.; 3],
                mass: Some(1.),
            })
            .unwrap();
        let unrelated = world
            .spawn(BodySpec {
                shape: Shape::Sphere { radius: 0.5 },
                position: [10.; 3],
                velocity: [0.; 3],
                mass: Some(1.),
            })
            .unwrap();
        world.step(Duration::from_millis(1)).unwrap();
        let before = world.state(body).unwrap();
        let points = world.contact_geometry(body, 4096).unwrap();
        assert_eq!(points.len(), 4);
        assert_eq!(world.contact_geometry(body, 4).unwrap(), points);
        assert_eq!(
            world.contact_geometry(body, 3),
            Err(PhysicsError::InvalidValue)
        );
        assert!(world.contact_geometry(unrelated, 64).unwrap().is_empty());
        let rotation = Rotation::from_array(before.orientation);
        let translation = Vector::from_array(before.position);
        let mut expected_positions = Vec::new();
        for u in [-0.5, 0.5] {
            for v in [-0.5, 0.5] {
                let mut fixed = [0.; 3];
                let mut local = [0.; 3];
                fixed[axis] = 0.5;
                local[axis] = -0.5;
                fixed[(axis + 1) % 3] = u;
                local[(axis + 1) % 3] = u;
                fixed[(axis + 2) % 3] = v;
                local[(axis + 2) % 3] = v;
                // Native anchors were acquired on these opposing faces. The
                // solved body may then translate AND rotate before observation.
                let moving = translation + rotation * Vector::from_array(local);
                expected_positions.push(((Vector::from_array(fixed) + moving) * 0.5).to_array());
            }
        }
        for pair in points.windows(2) {
            let order = pair[0]
                .bodies
                .cmp(&pair[1].bodies)
                .then_with(|| pair[0].position[0].total_cmp(&pair[1].position[0]))
                .then_with(|| pair[0].position[1].total_cmp(&pair[1].position[1]))
                .then_with(|| pair[0].position[2].total_cmp(&pair[1].position[2]))
                .then_with(|| pair[0].depth.total_cmp(&pair[1].depth));
            assert_ne!(
                order,
                std::cmp::Ordering::Greater,
                "axis={axis}, pair={pair:?}, state={before:?}"
            );
        }
        // Match geometry bijectively, independent of ordering: near-equal
        // coordinates can change their exact lexicographic order after rotation.
        for point in &points {
            assert_eq!(point.bodies, [body, floor]);
            let matching: Vec<_> = expected_positions
                .iter()
                .enumerate()
                .filter(|(_, expected)| {
                    point
                        .position
                        .iter()
                        .zip(expected.iter())
                        .all(|(actual, expected)| (actual - expected).abs() < 1e-12)
                })
                .map(|(index, _)| index)
                .collect();
            assert_eq!(
                matching.len(),
                1,
                "axis={axis}, point={point:?}, unmatched={expected_positions:?}, state={before:?}"
            );
            expected_positions.remove(matching[0]);
            assert!((point.depth - 0.05).abs() < 1e-12);
            let mut normal = [0.; 3];
            normal[axis] = 1.;
            assert_eq!(point.normal, normal);
        }
        assert!(
            expected_positions.is_empty(),
            "axis={axis}, state={before:?}"
        );
        assert_eq!(world.state(body).unwrap(), before);
        world.reset().unwrap();
        assert!(world.contact_geometry(body, 4).unwrap().is_empty());
        world.step(Duration::from_millis(1)).unwrap();
        assert_eq!(world.contact_geometry(body, 4).unwrap(), points);
    }
}

#[test]
fn rounded_primitives_retain_actual_geometry_and_selected_side_identity() {
    for shape in [
        Shape::Capsule {
            radius: 0.25,
            half_length: 0.25,
        },
        Shape::Cylinder {
            radius: 0.25,
            half_height: 0.5,
        },
    ] {
        let (mut world, removed, floor) = solver(0.95);
        world.remove(removed);
        let body = world
            .spawn(BodySpec {
                shape,
                position: [0., 0., 0.95],
                velocity: [0.; 3],
                mass: Some(1.),
            })
            .unwrap();
        assert_ne!(body, removed);
        world.step(Duration::from_millis(1)).unwrap();
        let before = world.state(body).unwrap();
        let points = world.contact_geometry(body, 64).unwrap();
        assert!(!points.is_empty());
        let opposite = world.contact_geometry(floor, 64).unwrap();
        assert_eq!(points.len(), opposite.len());
        for (one, two) in points.iter().zip(opposite) {
            assert_eq!(one.bodies, [body, floor]);
            assert_eq!(two.bodies, [floor, body]);
            assert_eq!(one.position, two.position);
            assert_eq!(one.depth, two.depth);
            assert!((one.depth - 0.05).abs() < 1e-12);
            assert!(one.normal[2] > 0.999999);
            for axis in 0..3 {
                assert_eq!(one.normal[axis], -two.normal[axis]);
            }
        }
        assert_eq!(world.state(body).unwrap(), before);
        assert_eq!(
            world.contact_geometry(removed, 64),
            Err(PhysicsError::MissingBody)
        );
        world.remove(body);
        assert!(world.contact_geometry(floor, 64).unwrap().is_empty());
    }
}

#[test]
fn unbounded_public_counterpart_is_refused_without_solver_effects() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    world
        .spawn_horizontal_halfspace(PlaneSpec {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
            size: [10.; 2],
        })
        .unwrap();
    let body = world
        .spawn(BodySpec {
            shape: Shape::Sphere { radius: 0.5 },
            position: [0., 0., 0.45],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    world.step(Duration::from_millis(1)).unwrap();
    let before = world.state(body).unwrap();
    assert_eq!(
        world.contact_geometry(body, 64),
        Err(PhysicsError::Unsupported {
            engine: "rapier",
            capability: "finite primitive contact geometry",
        })
    );
    assert_eq!(world.state(body).unwrap(), before);
}

#[test]
fn overlapping_broad_phase_bounds_do_not_invent_geometric_contact() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let mut ids = Vec::new();
    for (position, mass) in [([0.; 3], None), ([0.8, 0.8, 0.], Some(1.))] {
        ids.push(
            world
                .spawn(BodySpec {
                    shape: Shape::Sphere { radius: 0.5 },
                    position,
                    velocity: [0.; 3],
                    mass,
                })
                .unwrap(),
        );
    }
    world.step(Duration::from_millis(1)).unwrap();
    // Their axis-aligned boxes overlap, but the centre distance exceeds the
    // sum of the radii. A broad-phase pair alone is not a contact witness.
    assert_eq!(world.active_contact_pairs(), 0);
    for id in ids {
        let before = world.state(id).unwrap();
        assert!(world.contact_geometry(id, 64).unwrap().is_empty());
        assert_eq!(world.state(id).unwrap(), before);
    }
}
