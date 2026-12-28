// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{IsotropicFriction, RapierBackend};
use gz_physics::{
    BodyId, BodySpec, CollisionPart, DynamicBackend, Inertia, PartGeometry, Shape as Primitive,
};
use std::{f64::consts::TAU, time::Duration};

/// Corners of an upright prism, with `rings` of them along its height.
fn prism(sides: usize, radius: f64, height: f64, rings: usize) -> Vec<[f64; 3]> {
    (0..rings)
        .flat_map(|ring| (0..sides).map(move |side| (ring, side)))
        .map(|(ring, side)| {
            let angle = TAU * side as f64 / sides as f64;
            let z = height * (ring as f64 / (rings - 1) as f64 - 0.5);
            [radius * angle.cos(), radius * angle.sin(), z]
        })
        .collect()
}

fn cuboid(size: [f64; 3]) -> Vec<[f64; 3]> {
    let signs = [-0.5, 0.5];
    let corners =
        signs.map(|x| signs.map(|y| signs.map(|z| [x * size[0], y * size[1], z * size[2]])));
    corners.into_iter().flatten().flatten().collect()
}

fn part(geometry: PartGeometry) -> CollisionPart {
    CollisionPart {
        geometry,
        position: [0.; 3],
        orientation: [0., 0., 0., 1.],
    }
}

fn hull(points: Vec<[f64; 3]>) -> PartGeometry {
    PartGeometry::ConvexHull(points.into())
}

fn spawn(world: &mut RapierBackend, geometry: PartGeometry, z: f64, mass: Option<f64>) -> BodyId {
    let body = BodySpec {
        shape: Primitive::Sphere { radius: 1. },
        position: [0., 0., z],
        velocity: [0.; 3],
        mass,
    };
    let inertia = Inertia {
        center: [0.; 3],
        orientation: [0., 0., 0., 1.],
        tensor: [0.01, 0.01, 0.01, 0., 0., 0.],
    };
    let friction = Some(IsotropicFriction::new(0.5).unwrap());
    let motion = crate::MaterialLinkMotion::Ordinary;
    world
        .spawn_link_of_parts(
            &[part(geometry)],
            body,
            Default::default(),
            inertia,
            motion,
            friction,
        )
        .unwrap()
}

#[test]
fn a_hull_stands_on_a_face_of_many_corners() {
    let half_extents = [1., 1., 0.5];
    let ground = PartGeometry::Primitive(Primitive::Box { half_extents });
    let prisms = [
        (24, 0.05, 0.3),
        (8, 0.2, 0.1),
        (128, 0.2, 0.1),
        (5, 0.1, 0.2),
    ];
    for (sides, radius, height) in prisms {
        for floor in [ground.clone(), hull(prism(7, 2., 1., 2))] {
            let mut world = RapierBackend::new([0., 0., -9.8]).unwrap();
            spawn(&mut world, floor, -0.5, None);
            let points = prism(sides, radius, height, 2);
            let body = spawn(&mut world, hull(points), height / 2., Some(1.));
            for _ in 0..3000 {
                world.step(Duration::from_millis(1)).unwrap();
            }
            let state = world.state(body).unwrap();
            let [x, y, z] = state.position;
            assert!(x.hypot(y) < 1e-4, "{sides} {state:?}");
            assert!((z - height / 2.).abs() < 1e-3, "{sides} {state:?}");
            let tilt = state.orientation[0].hypot(state.orientation[1]);
            assert!(tilt < 1e-3, "{sides} {state:?}");
        }
    }
}

/// The volume of the hull of points that a turn about a skew axis moved.
fn volume(points: &[[f64; 3]], turn: f64) -> Result<f64, PhysicsError> {
    let turn = Rotation::from_scaled_axis(Vector::new(turn, 0.3 * turn, -turn));
    let turned = points.iter().map(|&point| turn * Vector::from(point));
    let points: Vec<_> = turned.map(|point| point.to_array()).collect();
    collider(&points).map(|hull| hull.shape.mass_properties(1.).mass())
}

#[test]
fn a_hull_is_exact_at_any_angle_however_thin() {
    let sizes = [[1.; 3], [1e-6; 3], [1., 1., 1e-5], [1., 5e-4, 5e-4]];
    for size in sizes {
        for turn in [0., 0.7, 1.9] {
            let volume = volume(&cuboid(size), turn).unwrap() / size.iter().product::<f64>();
            assert!((volume - 1.).abs() < 1e-9, "{size:?} {turn} {volume}");
        }
    }
    let error = volume(&cuboid([1., 1., 0.]), 0.7).unwrap_err().to_string();
    assert!(error.contains("enclose a volume"), "{error}");
    // The rings between the ends lie in the faces.
    let rings = prism(32, 0.5, 1., 5);
    let exact = 16. * 0.5 * 0.5 * (TAU / 32.).sin();
    for turn in 0..200 {
        let volume = volume(&rings, 0.01 * f64::from(turn)).unwrap();
        assert!((volume / exact - 1.).abs() < 1e-9, "{turn} {volume}");
    }
}

#[test]
fn a_ray_finds_the_face_of_a_hull() {
    let mut world = RapierBackend::new([0.; 3]).unwrap();
    spawn(&mut world, hull(prism(24, 0.5, 1., 2)), 0., Some(1.));
    world.step(Duration::from_millis(1)).unwrap();
    let distance = world
        .cast_ray([0.1, 0., 5.], [0., 0., -1.], 10., None)
        .unwrap();
    assert!((distance.unwrap() - 4.5).abs() < 1e-9, "{distance:?}");
}

#[test]
fn a_hull_of_many_corners_answers_as_its_polyhedron() {
    let shape = collider(&prism(24, 0.5, 1., 2)).unwrap().shape;
    assert_eq!(shape.shape_type(), ShapeType::Custom);
    assert!(matches!(shape.as_typed_shape(), TypedShape::Custom(_)));
    let doubled = shape.scale_dyn(Vector::splat(2.), 0).unwrap();
    assert!(
        (doubled.mass_properties(1.).mass() / shape.mass_properties(1.).mass() - 8.).abs() < 1e-9
    );
    for (shape, size) in [(shape.clone_dyn(), 0.5), (doubled, 1.)] {
        assert!(shape.is_convex() && shape.as_support_map().is_some());
        let (features, border) = shape.as_polygonal_feature_map().unwrap();
        assert!(features.is_convex_polyhedron() && border == 0.);
        assert!((shape.ccd_thickness() - size).abs() < 1e-9);
        assert_eq!(shape.ccd_angular_thickness(), std::f64::consts::FRAC_PI_4);
        assert!((shape.compute_local_aabb().maxs.z - size).abs() < 1e-9);
        let radius = shape.compute_local_bounding_sphere().radius();
        assert!(
            (radius - size * 2_f64.sqrt()).abs() < 0.01 * size,
            "{radius}"
        );
        let below = Vector::new(0.1, 0., -3.);
        let nearest = Vector::new(0.1, 0., -size);
        assert!((shape.project_local_point(below, true).point - nearest).length() < 1e-9);
        let (projection, feature) = shape.project_local_point_and_get_feature(below);
        assert!((projection.point - nearest).length() < 1e-9);
        let normal = shape.feature_normal_at_point(0, feature, nearest);
        assert!(
            normal.is_none_or(|normal| normal.dot(below) > 0.),
            "{normal:?}"
        );
    }
}

#[test]
fn a_hull_admits_the_rounding_of_a_mesh_file() {
    let mut points = Vec::new();
    for i in 0..216 {
        let at = [i % 6, i / 6 % 6, i / 36].map(|n| f64::from(n) / 5.);
        points.push([0.3 * at[0], 0.2 * at[1], 0.1 * at[2]]);
    }
    let sets = [
        (points, 0.006),
        (prism(32, 0.5, 1., 5), 16. * 0.25 * (TAU / 32.).sin()),
    ];
    for (points, exact) in sets {
        for turn in 0..200 {
            let turn = 0.0157 * f64::from(turn);
            let turn = Rotation::from_scaled_axis(Vector::new(turn, 0.3 * turn, -turn));
            let turned = points.iter().map(|&point| turn * Vector::from(point));
            #[allow(clippy::cast_possible_truncation)]
            let rounded = turned.map(|p| p.to_array().map(|v| f64::from(v as f32)));
            let hull = collider(&rounded.collect::<Vec<_>>()).unwrap();
            let volume = hull.shape.mass_properties(1.).mass();
            assert!((volume / exact - 1.).abs() < 1e-5, "{turn:?} {volume}");
        }
    }
}

#[test]
fn a_hull_admits_uneven_corners_of_a_mesh_file() {
    // Two rims, whose corners a file has in micrometers: some nearly lie on a line between
    // others, or nearly coincide.
    for (seed, count) in (0..200_u64).zip([100, 200, 400, 800].into_iter().cycle()) {
        let mut state = seed;
        let angles: Vec<_> = std::iter::repeat_with(|| {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1);
            TAU * (state >> 32) as f64 / f64::from(u32::MAX)
        })
        .take(count)
        .collect();
        for turn in [0.0, 0.3] {
            let turn = Rotation::from_scaled_axis(Vector::new(turn, 0.5 * turn, 0.0));
            let rim = |radius: f64, z: f64| {
                let points = angles.iter().map(move |angle| {
                    turn * Vector::new(radius * angle.cos(), radius * angle.sin(), z)
                });
                points.map(|point| point.to_array().map(|meters| (meters * 1e6).round() * 1e-6))
            };
            let points: Vec<_> = rim(0.097, -0.115).chain(rim(0.09, 0.1)).collect();
            if let Err(error) = collider(&points) {
                panic!("{seed} {count} {turn:?}: {error}");
            }
        }
    }
}
