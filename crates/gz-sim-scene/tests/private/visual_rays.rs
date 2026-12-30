// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Directions and points spread over a ball, the same on every run.
fn spread(count: u32) -> impl Iterator<Item = DVec3> {
    (0..count).map(move |index| {
        let step = f64::from(index) + 0.5;
        let up = 1.0 - 2.0 * step / f64::from(count);
        let (sin, cos) = (step * 2.399_963_229_728_653).sin_cos();
        let out = (1.0 - up * up).sqrt();
        DVec3::new(out * cos, out * sin, up)
    })
}

fn posed(geometry: &Geometry, translation: DVec3) -> (Surface, Pose) {
    let surface = Surface::of(geometry).unwrap();
    let turn = Rotation::from_euler(parry3d_f64::glamx::EulerRot::XYZ, 0.4, -0.7, 1.1);
    let pose = Pose::from_parts(translation, turn) * surface.frame;
    (surface, pose)
}

#[test]
fn a_ray_from_inside_a_solid_does_not_meet_it() {
    let (radius, length) = (12.0, 30.0);
    for geometry in [
        Geometry::Box {
            size: [24.0, 24.0, 30.0],
        },
        Geometry::Sphere { radius },
        Geometry::Ellipsoid {
            radii: [12.0, 13.0, 15.0],
        },
        Geometry::Cylinder { radius, length },
        Geometry::Capsule { radius, length },
        Geometry::Cone { radius, length },
    ] {
        let (surface, pose) = posed(&geometry, DVec3::ZERO);
        for start in spread(20) {
            for direction in spread(500) {
                let ray = Ray::new(start * 3.0, direction);
                assert_eq!(
                    surface.enter(&pose, &ray, 100.0),
                    None,
                    "{geometry:?} {ray:?}"
                );
            }
        }
    }
}

#[test]
fn a_ray_enters_a_cylinder_or_cone_on_its_surface_from_near_and_far() {
    let (radius, length) = (10.0, 6.0);
    let points: Vec<_> = spread(4000).collect();
    for (geometry, top) in [
        (Geometry::Cylinder { radius, length }, radius),
        (Geometry::Cone { radius, length }, 0.0),
    ] {
        for (away, precision) in [(30.0, 1e-9), (1e6, 1e-7)] {
            let (surface, pose) = posed(&geometry, DVec3::ZERO);
            let mut met = 0;
            for (index, aim) in points.iter().enumerate() {
                let start = points[index * 1237 % points.len()] * away;
                let direction = (*aim * 14.0 - start).normalize();
                let ray = Ray::new(start, direction);
                // How far outside the solid a point along the ray is; 0 or less is inside.
                let outside = |t: f64| {
                    let point = pose.inverse() * ray.point_at(t);
                    let half = 0.5 * length;
                    let edge = radius + (top - radius) * (point.y + half) / length;
                    (point.x.hypot(point.z) - edge).max(point.y.abs() - half)
                };
                let Some(distance) = surface.enter(&pose, &ray, 2.0 * away) else {
                    let samples = (0..=2000).map(|i| away - 30.0 + 0.03 * f64::from(i));
                    let deepest = samples.map(outside).fold(f64::MAX, f64::min);
                    assert!(deepest > -precision, "{geometry:?} missed by {deepest}");
                    continue;
                };
                met += 1;
                assert!(outside(distance).abs() < precision, "{}", outside(distance));
                assert!(outside(distance - 0.001) > -precision);
                assert_eq!(surface.enter(&pose, &ray, distance - 0.001), None);
            }
            assert!(met > 500 && met < 3500, "{met}");
        }
    }
}

#[test]
fn a_ray_along_an_axis_or_a_side_of_a_tapered_solid_has_one_entry() {
    let enter = |origin: [f64; 3], dir: [f64; 3], middle, taper| {
        let ray = Ray::new(Vector::from(origin), Vector::from(dir));
        enter_tapered(&ray, 1.0, middle, taper)
    };
    // A cylinder of radius 1, from above, beside it, and across it at both heights.
    assert_eq!(
        enter([0.5, 5.0, 0.0], [0.0, -1.0, 0.0], 1.0, 0.0),
        Some(4.0)
    );
    assert_eq!(enter([1.5, 5.0, 0.0], [0.0, -1.0, 0.0], 1.0, 0.0), None);
    assert_eq!(
        enter([-5.0, 0.5, 0.0], [1.0, 0.0, 0.0], 1.0, 0.0),
        Some(4.0)
    );
    assert_eq!(enter([-5.0, 1.5, 0.0], [1.0, 0.0, 0.0], 1.0, 0.0), None);
    // A cone of radius 1: on its tip, up through its base, and along its slope.
    assert_eq!(
        enter([0.0, 5.0, 0.0], [0.0, -1.0, 0.0], 0.5, 0.5),
        Some(4.0)
    );
    assert_eq!(
        enter([0.0, -5.0, 0.0], [0.0, 1.0, 0.0], 0.5, 0.5),
        Some(4.0)
    );
    assert_eq!(enter([2.0, -5.0, 0.0], [0.0, 1.0, 0.0], 0.5, 0.5), None);
    assert_eq!(enter([-0.5, 2.0, 1.0], [0.5, -1.0, 0.0], 0.5, 0.5), None);
    assert_eq!(
        enter([-1.0, 1.0, 0.0], [0.5, -1.0, 0.0], 0.5, 0.5),
        Some(1.0)
    );
}
