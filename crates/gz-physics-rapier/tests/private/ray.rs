// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn casts_use_current_body_and_local_pose_without_refreshing_stale_collider_cache() {
    let mut backend = RapierBackend::new([0.0; 3]).unwrap();
    let id = backend
        .spawn(BodySpec {
            shape: Shape::Box {
                half_extents: [0.5, 1.0, 0.25],
            },
            position: [5.0, 0.0, 0.0],
            velocity: [0.0; 3],
            mass: None,
        })
        .unwrap();
    let handle = backend.bodies[&id].0;
    let collider = backend.world.bodies[handle].colliders()[0];
    let stale = *backend.world.colliders[collider].position();
    let s = std::f64::consts::FRAC_1_SQRT_2;
    backend.world.colliders[collider].set_position_wrt_parent(Pose::from_parts(
        Vector::X,
        Rotation::from_xyzw(0.0, 0.0, s, s),
    ));
    backend.world.bodies[handle].set_position(
        Pose::from_parts(
            Vector::new(0.0, 5.0, 0.0),
            Rotation::from_xyzw(0.0, 0.0, s, s),
        ),
        false,
    );
    assert_eq!(*backend.world.colliders[collider].position(), stale);
    let before = backend.state(id);
    let hit = backend
        .cast_ray([0.0; 3], [0.0, 1.0, 0.0], 10.0, None)
        .unwrap()
        .unwrap();
    assert!((hit - 5.0).abs() < 1e-12);
    assert_eq!(backend.state(id), before);
    assert_eq!(*backend.world.colliders[collider].position(), stale);
    assert!(
        backend
            .world
            .broad_phase
            .as_query_pipeline(
                backend.world.narrow_phase.query_dispatcher(),
                &backend.world.bodies,
                &backend.world.colliders,
                QueryFilter::default(),
            )
            .cast_ray(&Ray::new(Vector::ZERO, Vector::Y), 10.0, true)
            .is_none()
    );
}

#[test]
fn standalone_shapes_are_included_and_nonfinite_current_poses_are_refused() {
    let mut backend = RapierBackend::new([0.0; 3]).unwrap();
    let collider = backend.world.insert_collider(
        ColliderBuilder::ball(0.5).translation(Vector::new(3.0, 0.0, 0.0)),
        None,
    );
    assert_eq!(
        backend.cast_ray([0.0; 3], [1.0, 0.0, 0.0], 10.0, None),
        Ok(Some(2.5))
    );
    backend.world.colliders[collider].set_position(Pose::from_parts(
        Vector::new(f64::NAN, 0.0, 0.0),
        Rotation::IDENTITY,
    ));
    assert_eq!(
        backend.cast_ray([0.0; 3], [1.0, 0.0, 0.0], 10.0, None),
        Err(PhysicsError::InvalidValue)
    );
}

#[test]
fn finite_cylinder_barrel_flat_caps_tangency_and_finite_ray_endpoints() {
    let hit = |o: [f64; 3], d: [f64; 3], limit: f64| {
        finite_cylinder_hit(
            &Ray::new(Vector::from(o), Vector::from(d)),
            0.5,
            0.25,
            limit,
        )
        .unwrap()
    };
    assert_eq!(hit([0.; 3], [1., 0., 0.], 2.), Some(0.));
    assert_eq!(hit([0.1, 1., 0.], [0., -1., 0.], 0.75), Some(0.75));
    assert_eq!(hit([0.1, 1., 0.], [0., -1., 0.], 0.749), None);
    assert_eq!(hit([0.51, 1., 0.], [0., -1., 0.], 2.), None);
    assert_eq!(hit([-2., 0.25, 0.5], [1., 0., 0.], 2.), Some(2.));
    assert_eq!(hit([-2., 0.2501, 0.], [1., 0., 0.], 4.), None);
    assert_eq!(hit([-2., 0., 0.501], [1., 0., 0.], 4.), None);
    assert_eq!(hit([-1e8, 0., 0.3], [1., 0., 0.], 1e8), Some(1e8 - 0.4));
    assert_eq!(hit([1., 0., 0.], [1., 0., 0.], 10.), None);
}

#[test]
fn pending_support_impulse_discard_preserves_clearance_queries_and_the_pending_pair() {
    use crate::contact_dispatcher::{DiscardPairs, NativeContacts};
    // Include the generation: these are live, independently allocated supports.
    let mut robot = RapierBackend::new([0.; 3]).unwrap();
    let bodies = [0., 1.].map(|x| {
        let id = robot
            .spawn(BodySpec {
                shape: Shape::Sphere { radius: 0.25 },
                mass: Some(1.),
                position: [x, 0., 1.],
                velocity: [0.; 3],
            })
            .unwrap();
        robot.bodies[&id].0
    });
    let pending = DiscardPairs::new(vec![(bodies[0], bodies[1])]);
    crate::query_parity::assert_native_queries(&NativeContacts(pending.clone()));
    assert_eq!(pending.remaining(), [(bodies[0], bodies[1])]);
}

#[test]
fn terrain_height_at_checks_live_collider_pose_and_enabled_state() {
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    backend.world.insert_collider(
        ColliderBuilder::new(SharedShape::halfspace(Vector::Z)).translation(-Vector::Z),
        None,
    );
    let id = backend
        .spawn(BodySpec {
            shape: Shape::Sphere { radius: 0.5 },
            position: [2., 0., 1.],
            velocity: [0.; 3],
            mass: None,
        })
        .unwrap();
    let body = backend.bodies[&id].0;
    let shape = backend.world.bodies[body].colliders()[0];
    // Shift only the collider's local origin. Its cached broad-phase pose may lag.
    backend.world.colliders[shape].set_position_wrt_parent(Pose::translation(1., 0., 0.5));
    let height =
        |backend: &RapierBackend| backend.terrain_height_at(3.3, 0., 3., 5.).unwrap().unwrap();
    // Section through a radius-0.5 sphere at offset 0.3 has half-height 0.4.
    assert!((height(&backend) - 1.9).abs() < 1e-12);
    assert_eq!(backend.terrain_height_at(2., 0., 3., 5.), Ok(Some(-1.)));
    backend.world.colliders[shape].set_sensor(true);
    assert_eq!(height(&backend), -1.);
    backend.world.colliders[shape].set_sensor(false);
    backend.world.colliders[shape].set_enabled(false);
    assert_eq!(height(&backend), -1.);
    backend.world.colliders[shape].set_enabled(true);
    backend.world.colliders[shape].set_collision_groups(InteractionGroups::none());
    assert_eq!(height(&backend), -1.);
    backend.world.colliders[shape].set_collision_groups(InteractionGroups::all());
    backend.world.bodies[body].set_enabled(false);
    assert_eq!(height(&backend), -1.);
    backend.world.bodies[body].set_enabled(true);
    assert!((height(&backend) - 1.9).abs() < 1e-12);
}

#[test]
fn terrain_height_at_rejects_corrupt_fixed_world_poses() {
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    let handle = backend
        .world
        .insert_collider(ColliderBuilder::ball(0.5), None);
    backend.world.colliders[handle].set_position(Pose::translation(0., 0., f64::NAN));
    assert_eq!(
        backend.terrain_height_at(0., 0., 1., 5.),
        Err(PhysicsError::InvalidValue)
    );
}

#[test]
fn terrain_height_at_includes_the_vertical_halfspace_boundary() {
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    backend.world.insert_collider(
        ColliderBuilder::new(SharedShape::halfspace(Vector::X)),
        None,
    );
    for x in [0., -f64::EPSILON] {
        assert_eq!(backend.terrain_height_at(x, 0., 2., 3.), Ok(Some(2.)));
    }
    assert_eq!(
        backend.terrain_height_at(f64::EPSILON, 0., 2., 3.),
        Ok(None)
    );
}

/// A repeatable value in [-1, 1).
fn unit(state: &mut u64) -> f64 {
    *state = state
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (*state >> 11) as f64 / (1_u64 << 52) as f64 - 1.
}

#[test]
fn indexed_rays_answer_exactly_as_the_exhaustive_cast_does() {
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    let mut seed = 7;
    let mut ids = Vec::new();
    for index in 0..120 {
        let shape = match index % 4 {
            0 => Shape::Box {
                half_extents: [0.5, 0.3, 0.8],
            },
            1 => Shape::Sphere { radius: 0.4 },
            2 => Shape::Cylinder {
                radius: 0.3,
                half_height: 0.7,
            },
            _ => Shape::Capsule {
                radius: 0.2,
                half_length: 0.5,
            },
        };
        let position = [
            20. * unit(&mut seed),
            20. * unit(&mut seed),
            unit(&mut seed),
        ];
        let id = backend
            .spawn(BodySpec {
                shape,
                position,
                velocity: [0.; 3],
                mass: None,
            })
            .unwrap();
        let turn = Rotation::from_rotation_z(3. * unit(&mut seed))
            * Rotation::from_rotation_x(unit(&mut seed));
        let handle = backend.bodies[&id].0;
        backend.world.bodies[handle].set_position(Pose::from_parts(position.into(), turn), false);
        ids.push(id);
    }
    backend.world.insert_collider(
        ColliderBuilder::new(SharedShape::new(
            rapier3d_f64::parry::shape::HalfSpace::new(Vector::Z),
        ))
        .translation(-Vector::Z),
        None,
    );
    let index = backend.ray_caster(usize::MAX).unwrap();
    let (mut hits, mut misses, mut own) = (0, 0, 0);
    let (mut named, mut scenery) = (0, 0);
    for beam in 0..4000 {
        let id = ids[beam % ids.len()];
        let origin = if beam % 2 == 0 {
            backend.state(id).unwrap().position
        } else {
            [
                25. * unit(&mut seed),
                25. * unit(&mut seed),
                2. * unit(&mut seed),
            ]
        };
        let angle = std::f64::consts::PI * unit(&mut seed);
        // Level beams, as a planar scanner casts, and tilted ones that meet the plane.
        let tilt = if beam % 3 == 0 {
            0.3 * unit(&mut seed)
        } else {
            0.
        };
        let direction = [
            angle.cos() * tilt.cos(),
            angle.sin() * tilt.cos(),
            tilt.sin(),
        ];
        let limit = 15. + 10. * unit(&mut seed);
        for exclude in [None, Some(id)] {
            let expected = backend.cast_ray(origin, direction, limit, exclude);
            assert_eq!(
                index.cast_ray(origin, direction, limit, exclude),
                expected,
                "beam {beam} without {exclude:?}"
            );
            let hit = backend
                .cast_ray_hit(origin, direction, limit, exclude)
                .unwrap();
            let indexed = index
                .cast_ray_hit(origin, direction, limit, exclude)
                .unwrap();
            assert_eq!(hit.map(|hit| hit.distance), expected.clone().unwrap());
            assert_eq!(indexed.map(|hit| hit.distance), expected.clone().unwrap());
            if let Some(hit) = hit.filter(|hit| hit.distance > 0.) {
                assert_eq!(indexed, Some(hit));
                assert_eq!(hit.part, 0);
                // Only the named body can hold the closest hit.
                if let Some(body) = hit.body {
                    let past = backend
                        .cast_ray(origin, direction, limit, Some(body))
                        .unwrap();
                    let behind = past.is_none_or(|past| past > hit.distance);
                    assert!(behind || exclude.is_some(), "beam {beam}: {hit:?}");
                    named += 1;
                } else {
                    scenery += 1;
                }
            }
            match expected.unwrap() {
                Some(0.) => own += 1,
                Some(_) => hits += 1,
                None => misses += 1,
            }
        }
    }
    assert!(
        hits > 1000 && misses > 100 && own > 1000,
        "{hits} {misses} {own}"
    );
    assert!(named > 500 && scenery > 100, "{named} {scenery}");
}

#[test]
fn a_hit_names_the_part_of_a_turned_compound_link() {
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    let parts = [-2., 0., 2.].map(|x| gz_physics::CollisionSpec {
        shape: Shape::Sphere { radius: 0.5 },
        position: [x, 0., 0.],
        orientation: [0., 0., 0., 1.],
    });
    // A quarter turn about Z puts the parts along world Y.
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let id = backend
        .spawn_compound_link(
            &parts,
            BodySpec {
                shape: parts[0].shape,
                position: [5., 0., 0.],
                velocity: [0.; 3],
                mass: None,
            },
            RotationSpec {
                orientation: [0., 0., half, half],
                ..Default::default()
            },
            Inertia {
                center: [0.; 3],
                orientation: [0., 0., 0., 1.],
                tensor: [1., 1., 1., 0., 0., 0.],
            },
            MaterialLinkMotion::Ordinary,
            None,
        )
        .unwrap();
    let index = backend.ray_caster(usize::MAX).unwrap();
    for (y, part) in [(-2., 0), (0., 1), (2., 2)] {
        let origin = [0., y, 0.];
        for hit in [
            backend.cast_ray_hit(origin, [1., 0., 0.], 10., None),
            index.cast_ray_hit(origin, [1., 0., 0.], 10., None),
        ] {
            let hit = hit.unwrap().unwrap();
            assert_eq!((hit.body, hit.part), (Some(id), part));
            assert!((hit.distance - 4.5).abs() < 1e-12);
        }
    }
    assert_eq!(
        index.cast_ray_hit([0., 5., 0.], [1., 0., 0.], 10., None),
        Ok(None)
    );
}

#[test]
fn indexed_rays_keep_the_inclusive_limit_far_origins_and_every_refusal() {
    let down = [0., 0., -1.];
    let empty = RapierBackend::new([0.; 3]).unwrap();
    assert_eq!(
        empty
            .ray_caster(usize::MAX)
            .unwrap()
            .cast_ray([0.; 3], down, 5., None),
        Ok(None)
    );
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    let cube = |position| BodySpec {
        shape: Shape::Box {
            half_extents: [0.5; 3],
        },
        position,
        velocity: [0.; 3],
        mass: None,
    };
    let near = backend.spawn(cube([0.; 3])).unwrap();
    let far = backend.spawn(cube([2e6, 0., 0.])).unwrap();
    let gone = backend.spawn(cube([9., 0., 0.])).unwrap();
    assert!(backend.remove(gone));
    let index = backend.ray_caster(usize::MAX).unwrap();
    let cast = |origin, limit, exclude| index.cast_ray(origin, down, limit, exclude);
    assert_eq!(cast([0., 0., 2.5], 2., None), Ok(Some(2.)));
    assert_eq!(cast([0., 0., 2.5], 1.999, None), Ok(None));
    assert_eq!(cast([0., 0., 2.5], 2., Some(near)), Ok(None));
    assert_eq!(cast([2e6, 0., 2.5], 4., None), Ok(Some(2.)));
    assert_eq!(cast([2e6, 0., 2.5], 4., Some(far)), Ok(None));
    assert_eq!(
        cast([0., 0., 2.5], 2., Some(gone)),
        Err(PhysicsError::MissingBody)
    );
    assert_eq!(
        cast([f64::NAN, 0., 0.], 2., None),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(cast([0.; 3], 0., None), Err(PhysicsError::InvalidValue));
    drop(index);
    // A broken pose refuses every ray, as it does without the index.
    let stray = backend
        .world
        .insert_collider(ColliderBuilder::ball(0.5), None);
    backend.world.colliders[stray].set_position(Pose::from_parts(
        Vector::new(f64::NAN, 0., 0.),
        Rotation::IDENTITY,
    ));
    assert_eq!(
        backend
            .ray_caster(usize::MAX)
            .unwrap()
            .cast_ray([5., 5., 5.], down, 1., None),
        Err(PhysicsError::InvalidValue)
    );
}

#[test]
fn indexed_rays_keep_the_grazing_hits_that_rounding_gives_long_beams() {
    let ball = |radius, position| BodySpec {
        shape: Shape::Sphere { radius },
        position,
        velocity: [0.; 3],
        mass: None,
    };
    // The beam passes just outside this ball, and the exhaustive cast reports a hit.
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    backend
        .spawn(ball(
            0.007330351111116294,
            [-0.4991888238784228, -0.306241361190428, -0.5460054202370623],
        ))
        .unwrap();
    let origin = [-76.88878461115061, -290.24211661374665, -0.5386750672220154];
    let direction = [0.2547761421348625, 0.9670000607026229, 0.];
    let hit = backend.cast_ray(origin, direction, 330., None).unwrap();
    assert!(hit.is_some());
    let index = backend.ray_caster(usize::MAX).unwrap();
    assert_eq!(index.cast_ray(origin, direction, 330., None), Ok(hit));

    // Level beams along the top of every shape, out to past the index's own bounds.
    let mut seed = 11;
    for radius in [0.005, 0.05, 0.5] {
        for shape in [
            Shape::Sphere { radius },
            Shape::Box {
                half_extents: [radius; 3],
            },
            Shape::Cylinder {
                radius,
                half_height: radius,
            },
            Shape::Capsule {
                radius,
                half_length: radius,
            },
        ] {
            let mut backend = RapierBackend::new([0.; 3]).unwrap();
            let center = [unit(&mut seed), unit(&mut seed), unit(&mut seed)];
            backend
                .spawn(BodySpec {
                    shape,
                    ..ball(radius, center)
                })
                .unwrap();
            let top = match shape {
                Shape::Capsule { .. } => 2. * radius,
                _ => radius,
            };
            let index = backend.ray_caster(usize::MAX).unwrap();
            for beam in 0..4000 {
                let distance = 10_f64.powi(1 + beam % 7);
                let angle = std::f64::consts::PI * unit(&mut seed);
                let direction = [angle.cos(), angle.sin(), 0.];
                let rise = top * (1. + 1e-6 * unit(&mut seed).powi(9));
                let origin = [
                    center[0] - distance * direction[0],
                    center[1] - distance * direction[1],
                    center[2] + rise,
                ];
                let limit = 1.1 * distance;
                assert_eq!(
                    index.cast_ray(origin, direction, limit, None),
                    backend.cast_ray(origin, direction, limit, None),
                    "{shape:?} at {distance} m, beam {beam}"
                );
            }
        }
    }
}

#[test]
fn equal_distances_name_the_lowest_body_and_part_on_every_path() {
    let part = |y: f64| gz_physics::CollisionSpec {
        shape: Shape::Box {
            half_extents: [0.5, 1., 0.5],
        },
        position: [0., y, 0.],
        orientation: [0., 0., 0., 1.],
    };
    let mut backend = RapierBackend::new([0.; 3]).unwrap();
    let mut link = |parts: &[gz_physics::CollisionSpec], position| {
        let body = BodySpec {
            shape: parts[0].shape,
            position,
            velocity: [0.; 3],
            mass: None,
        };
        let inertia = Inertia {
            center: [0.; 3],
            orientation: [0., 0., 0., 1.],
            tensor: [1., 1., 1., 0., 0., 0.],
        };
        let motion = MaterialLinkMotion::Ordinary;
        backend
            .spawn_compound_link(parts, body, Default::default(), inertia, motion, None)
            .unwrap()
    };
    // Twelve links share each front face, and the parts of each overlap.
    let groups = [0., 10., 20., 30.].map(|y| {
        let ids = [(); 12].map(|()| link(&[part(-0.25), part(0.25), part(0.)], [5., y, 0.]));
        (y, ids)
    });
    let check = |backend: &RapierBackend, skip: usize| {
        let index = backend.ray_caster(usize::MAX).unwrap();
        for (y, ids) in &groups {
            // From outside, and from inside every solid at once.
            for (x, distance) in [(0., 4.5), (5., 0.)] {
                for (exclude, body) in [(None, ids[skip]), (Some(ids[skip]), ids[skip + 1])] {
                    let expected = Ok(Some(RayHit {
                        distance,
                        body: Some(body),
                        part: 0,
                    }));
                    let (origin, along) = ([x, *y, 0.], [1., 0., 0.]);
                    assert_eq!(backend.cast_ray_hit(origin, along, 9., exclude), expected);
                    assert_eq!(index.cast_ray_hit(origin, along, 9., exclude), expected);
                }
            }
        }
    };
    check(&backend, 0);
    for (_, ids) in &groups {
        assert!(backend.remove(ids[0]));
    }
    check(&backend, 1);
    // A slot freed by a removal must not name a later body as the first.
    let late = backend.spawn(BodySpec {
        shape: part(0.).shape,
        position: [5., 0., 0.],
        velocity: [0.; 3],
        mass: None,
    });
    assert!(late.unwrap() > groups[3].1[11]);
    check(&backend, 1);
}
