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
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64),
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

fn two_part_native_world() -> (RapierBackend, BodyId, BodyId) {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let floor = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Box {
                half_extents: [3., 3., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let parts = [-1., 1.].map(|x| gz_physics::CollisionSpec {
        shape: gz_physics::Shape::Box {
            half_extents: [0.5; 3],
        },
        position: [x, 0., 0.],
        orientation: Rotation::IDENTITY.to_array(),
    });
    let body = world
        .spawn_compound_link(
            &parts,
            gz_physics::BodySpec {
                shape: gz_physics::Shape::Sphere { radius: 0.5 },
                position: [0., 0., 0.95],
                velocity: [0.; 3],
                mass: Some(1.),
            },
            gz_physics::RotationSpec::default(),
            gz_physics::Inertia {
                center: [0.; 3],
                orientation: Rotation::IDENTITY.to_array(),
                tensor: [1., 1., 1., 0., 0., 0.],
            },
            MaterialLinkMotion::Ordinary,
            None,
        )
        .unwrap();
    (world, body, floor)
}

#[test]
fn raw_child_witnesses_are_not_solver_cluster_representative_indices() {
    let (mut world, body, _) = two_part_native_world();
    world.world.integration_parameters.contact_clustering = true;
    world.step(Duration::from_millis(1)).unwrap();
    let pair = world.world.narrow_phase.contact_pairs().next().unwrap();
    assert!(pair.has_any_active_contact());
    assert_eq!(pair.manifolds().len(), 2);
    assert_eq!(pair.solver_manifolds().len(), 1);
    assert!(
        pair.manifolds()
            .iter()
            .all(|manifold| manifold.data.solver_contacts.is_empty())
    );
    assert_eq!(
        pair.manifolds()
            .iter()
            .map(|manifold| manifold.points.len())
            .sum::<usize>(),
        8
    );
    for part in [0, 1] {
        let points = world.contact_geometry_for_part(body, part, 4).unwrap();
        assert_eq!(points.len(), 4);
        assert!(points.iter().all(|point| point.parts == [part, 0]));
    }
}

#[test]
fn part_observation_rejects_invalid_native_frames_and_unsupported_leaf_shapes_without_repair() {
    let (mut world, body, _) = two_part_native_world();
    world.step(Duration::from_millis(1)).unwrap();
    let handle = world.bodies[&body].0;
    let collider = world.world.bodies[handle].colliders()[0];
    let before = world.state(body).unwrap();
    let position = *world.world.colliders[collider].position();
    let original = world.world.colliders[collider].shared_shape().clone();
    world.world.colliders[collider].set_translation(Vector::new(f64::NAN, 0., 0.95));
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64),
        Err(PhysicsError::InvalidValue)
    );
    assert!(
        world.world.colliders[collider]
            .position()
            .translation
            .x
            .is_nan()
    );
    assert_eq!(world.state(body).unwrap(), before);
    world.world.colliders[collider].set_position(position);
    // This real non-composite native shape is not an admitted primitive leaf.
    let unsupported = SharedShape::compound(vec![(
        Pose::identity(),
        SharedShape::triangle(Vector::ZERO, Vector::X, Vector::Y),
    )]);
    world.world.colliders[collider].set_shape(unsupported);
    assert!(matches!(
        world.contact_geometry_for_part(body, 0, 64),
        Err(PhysicsError::Unsupported { .. })
    ));
    assert_eq!(world.state(body).unwrap(), before);
    world.world.colliders[collider].set_shape(original);
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 4).unwrap().len(),
        4
    );
    // Parry refuses construction of nested compounds. A real compound must
    // also be refused when offered at our primitive-child admission boundary.
    let composite = SharedShape::compound(vec![(Pose::identity(), SharedShape::ball(0.5))]);
    assert!(!contact_primitive_finite(composite.as_ref()));
}

#[test]
fn native_slot_reuse_and_empty_observations_preserve_generations_sleep_and_topology() {
    let (mut world, body, floor) = two_part_native_world();
    let old_body = world.bodies[&body].0;
    let old_collider = world.world.bodies[old_body].colliders()[0];
    world.step(Duration::from_millis(1)).unwrap();
    world.remove(body);
    let fresh = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Sphere { radius: 0.5 },
            position: [0., 0., 10.],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    let handle = world.bodies[&fresh].0;
    let collider = world.world.bodies[handle].colliders()[0];
    assert_eq!(old_body.into_raw_parts().0, handle.into_raw_parts().0);
    assert_ne!(old_body, handle);
    assert_eq!(old_collider.into_raw_parts().0, collider.into_raw_parts().0);
    assert_ne!(old_collider, collider);
    world.world.bodies[handle].sleep();
    let before = world.state(fresh).unwrap();
    let counts = (
        world.world.bodies.len(),
        world.world.colliders.len(),
        world.world.narrow_phase.contact_pairs().count(),
    );
    assert!(
        world
            .contact_geometry_for_part(floor, 0, 64)
            .unwrap()
            .is_empty()
    );
    assert!(
        world
            .contact_geometry_for_part(fresh, 0, 64)
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64),
        Err(PhysicsError::MissingBody)
    );
    assert!(world.world.bodies[handle].is_sleeping());
    assert_eq!(world.state(fresh).unwrap(), before);
    assert_eq!(
        (
            world.world.bodies.len(),
            world.world.colliders.len(),
            world.world.narrow_phase.contact_pairs().count()
        ),
        counts
    );
}

#[test]
fn compound_manifold_headers_require_the_actual_native_child_frame_and_index() {
    let (world, body, floor) = two_part_native_world();
    let (_, collider) = world.contact_geometry_collider(body).unwrap();
    let (_, primitive) = world.contact_geometry_collider(floor).unwrap();
    let before = world.state(body).unwrap();
    let mut manifold = rapier3d_f64::geometry::ContactManifold::new();
    // A default header has no subshape pose; that cannot stand for this
    // compound's offset child. Only the actual native copied pose is admitted.
    assert_eq!(
        contact_part_world_pose(collider, 0, manifold.subshape_pos1()),
        Err(PhysicsError::InvalidValue)
    );
    let expected = collider.shape().as_compound().unwrap().shapes()[0].0;
    manifold.set_subshape_pos1(Some(expected));
    assert_eq!(
        contact_part_world_pose(collider, 0, manifold.subshape_pos1()).unwrap(),
        *collider.position() * expected
    );
    assert_eq!(
        contact_part_world_pose(collider, 1, manifold.subshape_pos1()),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(
        contact_part_world_pose(collider, 2, manifold.subshape_pos1()),
        Err(PhysicsError::InvalidValue)
    );
    let mut changed = expected;
    changed.translation.x += 0.01;
    manifold.set_subshape_pos1(Some(changed));
    assert_eq!(
        contact_part_world_pose(collider, 0, manifold.subshape_pos1()),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(
        contact_part_world_pose(primitive, 0, None).unwrap(),
        *primitive.position()
    );
    assert_eq!(
        contact_part_world_pose(primitive, 1, None),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(
        contact_part_world_pose(primitive, 0, Some(&Pose::identity())),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(world.state(body).unwrap(), before);
}

fn rounded_child_raw_native_oracle(shape: gz_physics::Shape) {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    let ground = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Box {
                half_extents: [3., 3., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let body = world
        .spawn_compound_link(
            &[
                gz_physics::CollisionSpec {
                    shape: gz_physics::Shape::Sphere { radius: 0.2 },
                    position: [0., 0., 10.],
                    orientation: Rotation::IDENTITY.to_array(),
                },
                gz_physics::CollisionSpec {
                    shape,
                    position: [0.; 3],
                    orientation: Rotation::IDENTITY.to_array(),
                },
            ],
            gz_physics::BodySpec {
                shape: gz_physics::Shape::Sphere { radius: 0.5 },
                position: [0., 0., 0.95],
                velocity: [0.; 3],
                mass: Some(1.),
            },
            gz_physics::RotationSpec::default(),
            gz_physics::Inertia {
                center: [0.; 3],
                orientation: Rotation::IDENTITY.to_array(),
                tensor: [1., 1., 1., 0., 0., 0.],
            },
            MaterialLinkMotion::Ordinary,
            None,
        )
        .unwrap();
    let body_handle = world.bodies[&body].0;
    let ground_handle = world.bodies[&ground].0;
    let [body_collider] = world.world.bodies[body_handle].colliders() else {
        panic!("one body collider")
    };
    let [ground_collider] = world.world.bodies[ground_handle].colliders() else {
        panic!("one ground collider")
    };
    let (body_collider, ground_collider) = (*body_collider, *ground_collider);
    let authored_child_pose = match shape {
        gz_physics::Shape::Capsule { .. } => Pose::identity(),
        gz_physics::Shape::Cylinder { .. } => Pose::from_parts(
            Vector::ZERO,
            Rotation::from_scaled_axis(Vector::X * std::f64::consts::FRAC_PI_2),
        ),
        _ => panic!("rounded fixture only"),
    };
    {
        let collider = &world.world.colliders[body_collider];
        assert_eq!(collider.parent(), Some(body_handle));
        let children = collider.shape().as_compound().unwrap().shapes();
        assert_eq!(children.len(), 2);
        assert_eq!(children[0].0.translation, Vector::new(0., 0., 10.));
        assert_eq!(children[0].1.as_ball().unwrap().radius, 0.2);
        let (pose, leaf) = &children[1];
        assert_eq!(*pose, authored_child_pose, "shape={shape:?}");
        match shape {
            gz_physics::Shape::Capsule { .. } => {
                let capsule = leaf.as_capsule().unwrap();
                assert_eq!(capsule.radius, 0.25);
                assert_eq!(capsule.segment.a, Vector::new(0., 0., -0.25));
                assert_eq!(capsule.segment.b, Vector::new(0., 0., 0.25));
            }
            gz_physics::Shape::Cylinder { .. } => {
                let cylinder = leaf.as_cylinder().unwrap();
                assert_eq!(cylinder.radius, 0.25);
                assert_eq!(cylinder.half_height, 0.5);
            }
            _ => unreachable!(),
        }
        // Check the authored leaf, not the distant child's whole-compound AABB.
        let leaf_pose = *collider.position() * authored_child_pose;
        let bounds = leaf.compute_aabb(&leaf_pose);
        let expected_min = Vector::new(-0.25, -0.25, 0.45);
        let expected_max = Vector::new(0.25, 0.25, 1.45);
        for axis in 0..3 {
            assert!(
                (bounds.mins[axis] - expected_min[axis]).abs() < 1e-12,
                "shape={shape:?}, bounds={bounds:?}, axis={axis}"
            );
            assert!(
                (bounds.maxs[axis] - expected_max[axis]).abs() < 1e-12,
                "shape={shape:?}, bounds={bounds:?}, axis={axis}"
            );
            for sign in [-1., 1.] {
                let mut direction = Vector::ZERO;
                direction[axis] = sign;
                let support = leaf
                    .as_support_map()
                    .unwrap()
                    .support_point(&leaf_pose, direction);
                let expected = if sign < 0. {
                    -expected_min[axis]
                } else {
                    expected_max[axis]
                };
                assert!(
                    (support.dot(direction) - expected).abs() < 1e-12,
                    "shape={shape:?}, direction={direction:?}, support={support:?}"
                );
            }
        }
    }
    world.step(Duration::from_millis(1)).unwrap();
    let before = [world.state(body).unwrap(), world.state(ground).unwrap()];
    let poses = [
        *world.world.colliders[body_collider].position(),
        *world.world.colliders[ground_collider].position(),
    ];
    let mut native = Vec::new();
    let mut pairs = 0;
    for pair in world.world.narrow_phase.contact_pairs() {
        let selected_first = pair.collider1 == body_collider;
        if !selected_first && pair.collider2 != body_collider {
            continue;
        }
        assert_eq!(
            if selected_first {
                pair.collider2
            } else {
                pair.collider1
            },
            ground_collider
        );
        assert!(pair.has_any_active_contact(), "shape={shape:?}");
        pairs += 1;
        for manifold in pair.manifolds() {
            let (selected_part, other_part, selected_pose, other_pose) = if selected_first {
                (
                    manifold.subshape1,
                    manifold.subshape2,
                    manifold.subshape_pos1(),
                    manifold.subshape_pos2(),
                )
            } else {
                (
                    manifold.subshape2,
                    manifold.subshape1,
                    manifold.subshape_pos2(),
                    manifold.subshape_pos1(),
                )
            };
            assert!(selected_part < 2);
            assert_eq!(other_part, 0);
            assert!(other_pose.is_none());
            if selected_part != 1 {
                continue;
            }
            assert_eq!(selected_pose, Some(&authored_child_pose), "shape={shape:?}");
            let selected_frame = poses[0] * authored_child_pose;
            let ground_frame = poses[1];
            let normal = if selected_first {
                -manifold.data.normal
            } else {
                manifold.data.normal
            };
            for point in &manifold.points {
                assert!(point.dist.is_finite(), "shape={shape:?}, point={point:?}");
                if point.dist > 0. {
                    continue;
                }
                assert!(normal.is_finite());
                assert!(
                    (normal.length_squared() - 1.).abs() < 1e-12,
                    "shape={shape:?}, point={point:?}, normal={normal:?}"
                );
                // Dist/normal belong to acquisition; only anchors use current poses.
                let (one, two) = if selected_first {
                    (
                        selected_frame * point.local_p1,
                        ground_frame * point.local_p2,
                    )
                } else {
                    (
                        ground_frame * point.local_p1,
                        selected_frame * point.local_p2,
                    )
                };
                assert!(one.is_finite() && two.is_finite());
                native.push(ContactGeometry {
                    bodies: [body, ground],
                    parts: [1, 0],
                    position: ((one + two) * 0.5).to_array(),
                    normal: normal.to_array(),
                    depth: -point.dist,
                });
            }
        }
    }
    assert_eq!(pairs, 1, "shape={shape:?}");
    assert!(
        !native.is_empty() && native.len() <= 64,
        "shape={shape:?}, native={native:?}"
    );
    assert!(
        native.iter().any(|point| point.depth > 0.),
        "shape={shape:?}, native={native:?}"
    );
    let points = world
        .contact_geometry_for_part(body, 1, native.len())
        .unwrap();
    assert_eq!(
        points.len(),
        native.len(),
        "shape={shape:?}, points={points:?}, native={native:?}"
    );
    let mut opposite = world.contact_geometry_for_part(ground, 0, 64).unwrap();
    assert_eq!(points.len(), opposite.len(), "shape={shape:?}");
    for point in points {
        assert_eq!(point.parts, [1, 0]);
        assert_eq!(point.bodies, [body, ground]);
        let index = native
            .iter()
            .position(|other| *other == point)
            .unwrap_or_else(|| {
                panic!("shape={shape:?}, missing API row={point:?}, native remaining={native:?}")
            });
        native.remove(index);
        let expected = ContactGeometry {
            bodies: [ground, body],
            parts: [0, 1],
            position: point.position,
            normal: point.normal.map(|value| -value),
            depth: point.depth,
        };
        let index = opposite
            .iter()
            .position(|other| *other == expected)
            .unwrap_or_else(|| {
                panic!("shape={shape:?}, missing reverse={expected:?}, remaining={opposite:?}")
            });
        let matched = opposite.remove(index);
        assert_eq!(matched.parts, [0, 1]);
        assert_eq!(matched.depth, point.depth);
    }
    assert!(
        native.is_empty() && opposite.is_empty(),
        "shape={shape:?}, native={native:?}, opposite={opposite:?}"
    );
    assert!(
        world
            .contact_geometry_for_part(body, 0, 1)
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        [world.state(body).unwrap(), world.state(ground).unwrap()],
        before
    );
    assert_eq!(
        [
            *world.world.colliders[body_collider].position(),
            *world.world.colliders[ground_collider].position()
        ],
        poses
    );
}

#[test]
fn capsule_child_preserves_authored_axis_and_every_native_raw_witness() {
    rounded_child_raw_native_oracle(gz_physics::Shape::Capsule {
        radius: 0.25,
        half_length: 0.25,
    });
}

#[test]
fn cylinder_child_preserves_authored_axis_and_every_native_raw_witness() {
    rounded_child_raw_native_oracle(gz_physics::Shape::Cylinder {
        radius: 0.25,
        half_height: 0.5,
    });
}

#[test]
fn part_query_refuses_zero_multiple_and_mismatched_native_collider_ownership() {
    let (mut world, body, floor) = two_part_native_world();
    let handle = world.bodies[&body].0;
    let collider = world.world.bodies[handle].colliders()[0];
    let before = world.state(body).unwrap();
    let unsupported = PhysicsError::Unsupported {
        engine: "rapier",
        capability: "one collider per contact geometry body",
    };
    // Detaching through Rapier retires the body's actual collider membership.
    world
        .world
        .colliders
        .set_parent(collider, None, &mut world.world.bodies);
    assert!(world.world.bodies[handle].colliders().is_empty());
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64),
        Err(unsupported.clone())
    );
    assert_eq!(world.state(body).unwrap(), before);
    world
        .world
        .colliders
        .set_parent(collider, Some(handle), &mut world.world.bodies);
    let extra = world.world.colliders.insert_with_parent(
        ColliderBuilder::ball(0.1)
            .translation(Vector::new(0., 0., 10.))
            .build(),
        handle,
        &mut world.world.bodies,
    );
    assert_eq!(world.world.bodies[handle].colliders().len(), 2);
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64),
        Err(unsupported)
    );
    assert_eq!(world.state(body).unwrap(), before);
    world
        .world
        .colliders
        .set_parent(extra, None, &mut world.world.bodies);
    assert_eq!(world.world.bodies[handle].colliders(), &[collider]);
    assert!(
        world
            .contact_geometry_for_part(body, 0, 64)
            .unwrap()
            .is_empty()
    );

    let floor_handle = world.bodies[&floor].0;
    let floor_collider = world.world.bodies[floor_handle].colliders()[0];
    let original = world.world.colliders[collider].clone();
    // Fault injection preserves the handle/list entry but supplies another
    // real collider's parent. Read-only admission must not repair that mismatch.
    world.world.colliders[collider] = world.world.colliders[floor_collider].clone();
    assert_eq!(world.world.bodies[handle].colliders(), &[collider]);
    assert_eq!(world.world.colliders[collider].parent(), Some(floor_handle));
    for _ in 0..2 {
        assert_eq!(
            world.contact_geometry_for_part(body, 0, 64),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(world.world.colliders[collider].parent(), Some(floor_handle));
        assert_eq!(world.state(body).unwrap(), before);
    }
    world.world.colliders[collider] = original;
    assert!(
        world
            .contact_geometry_for_part(body, 0, 64)
            .unwrap()
            .is_empty()
    );
    assert_eq!(world.state(body).unwrap(), before);
}

#[test]
fn part_query_refuses_a_retained_raw_index_after_the_native_child_domain_shrinks() {
    let (mut world, body, _) = two_part_native_world();
    world.world.integration_parameters.contact_clustering = false;
    world.step(Duration::from_millis(1)).unwrap();
    let handle = world.bodies[&body].0;
    let collider = world.world.bodies[handle].colliders()[0];
    let pair = world.world.narrow_phase.contact_pairs().next().unwrap();
    assert!(pair.has_any_active_contact());
    let first = pair.collider1 == collider;
    let indices: std::collections::BTreeSet<_> = pair
        .manifolds()
        .iter()
        .map(|m| if first { m.subshape1 } else { m.subshape2 })
        .collect();
    assert_eq!(indices, [0, 1].into_iter().collect());
    let original = world.world.colliders[collider].shared_shape().clone();
    let admitted = world.contact_geometry_for_part(body, 0, 64).unwrap();
    assert!(!admitted.is_empty());
    let before = world.state(body).unwrap();
    let child = original.as_compound().unwrap().shapes()[0].clone();
    world.world.colliders[collider].set_shape(SharedShape::compound(vec![child]));
    // No step repairs the old per-child headers. Index 1 must be rejected even
    // when the caller selected still-valid child 0 and its frame is unchanged.
    for _ in 0..2 {
        assert_eq!(
            world.contact_geometry_for_part(body, 0, 64),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(
            world.world.colliders[collider]
                .shape()
                .as_compound()
                .unwrap()
                .shapes()
                .len(),
            1
        );
        assert_eq!(world.state(body).unwrap(), before);
    }
    world.world.colliders[collider].set_shape(original);
    assert_eq!(
        world.contact_geometry_for_part(body, 0, 64).unwrap(),
        admitted
    );
    assert_eq!(world.state(body).unwrap(), before);
}

#[test]
fn part_query_refuses_unsupported_and_nonfinite_primitive_domains_without_repair() {
    let (mut world, body, _) = two_part_native_world();
    let handle = world.bodies[&body].0;
    let collider = world.world.bodies[handle].colliders()[0];
    let original = world.world.colliders[collider].shared_shape().clone();
    let before = world.state(body).unwrap();
    for shape in [
        SharedShape::triangle(Vector::ZERO, Vector::X, Vector::Y),
        SharedShape::ball(f64::NAN),
        SharedShape::ball(f64::MAX),
    ] {
        world.world.colliders[collider].set_shape(shape.clone());
        for _ in 0..2 {
            assert_eq!(
                world.contact_geometry_for_part(body, 0, 64),
                Err(PhysicsError::Unsupported {
                    engine: "rapier",
                    capability: "contact geometry requires at most two finite primitive parts",
                })
            );
            assert_eq!(world.state(body).unwrap(), before);
        }
        // Invalid observations leave the supplied unsupported/invalid leaf intact.
        if let Some(ball) = world.world.colliders[collider].shape().as_ball() {
            assert_eq!(
                ball.radius.to_bits(),
                shape.as_ball().unwrap().radius.to_bits()
            );
        } else {
            assert!(
                world.world.colliders[collider]
                    .shape()
                    .as_triangle()
                    .is_some()
            );
        }
    }
    world.world.colliders[collider].set_shape(original);
    assert!(
        world
            .contact_geometry_for_part(body, 0, 64)
            .unwrap()
            .is_empty()
    );
    assert_eq!(world.state(body).unwrap(), before);
}

#[test]
fn primitive_part_query_uses_the_actual_solver_subset_of_cylinder_raw_witnesses() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    world.world.integration_parameters.contact_clustering = false;
    let floor = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Box {
                half_extents: [3., 3., 0.5],
            },
            position: [0.; 3],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let body = world
        .spawn(gz_physics::BodySpec {
            shape: gz_physics::Shape::Cylinder {
                radius: 0.25,
                half_height: 0.5,
            },
            position: [0., 0., 0.95],
            velocity: [0.; 3],
            mass: Some(1.),
        })
        .unwrap();
    world.step(Duration::from_millis(1)).unwrap();
    let body_handle = world.bodies[&body].0;
    let collider = world.world.bodies[body_handle].colliders()[0];
    let pair = world.world.narrow_phase.contact_pairs().next().unwrap();
    assert!(pair.has_any_active_contact());
    assert_eq!(pair.solver_manifolds().len(), 1);
    let manifold = &pair.solver_manifolds()[0];
    let selected: std::collections::BTreeSet<_> = manifold
        .data
        .solver_contacts
        .iter()
        .map(|row| (row.contact_id[0] & !rapier3d_f64::geometry::NEW_CONTACT_BIT) as usize)
        .collect();
    // The native cap square supplies four clipped points plus its extra GJK
    // witness; solver reduction retains at most four, without deduplicating raw.
    assert!(
        !selected.is_empty() && selected.len() < manifold.points.len(),
        "selected={selected:?}, raw={:?}",
        manifold.points
    );
    assert!(selected.iter().all(|&index| index < manifold.points.len()));
    let first = pair.collider1 == collider;
    let one = &world.world.colliders[pair.collider1];
    let two = &world.world.colliders[pair.collider2];
    let normal = if first {
        -manifold.data.normal
    } else {
        manifold.data.normal
    };
    let mut expected = Vec::new();
    for index in selected {
        let point = &manifold.points[index];
        assert!(point.dist.is_finite());
        if point.dist > 0. {
            continue;
        }
        expected.push(ContactGeometry {
            bodies: [body, floor],
            parts: [0, 0],
            position: ((*one.position() * point.local_p1 + *two.position() * point.local_p2) * 0.5)
                .to_array(),
            normal: normal.to_array(),
            depth: -point.dist,
        });
    }
    assert!(!expected.is_empty());
    let before = [world.state(body).unwrap(), world.state(floor).unwrap()];
    let actual = world.contact_geometry_for_part(body, 0, 64).unwrap();
    assert_eq!(actual, world.contact_geometry(body, 64).unwrap());
    assert_eq!(actual.len(), expected.len());
    for point in actual {
        let index = expected
            .iter()
            .position(|other| *other == point)
            .unwrap_or_else(|| panic!("unexpected={point:?}, expected={expected:?}"));
        expected.remove(index);
    }
    assert!(expected.is_empty());
    assert_eq!(
        [world.state(body).unwrap(), world.state(floor).unwrap()],
        before
    );
}
