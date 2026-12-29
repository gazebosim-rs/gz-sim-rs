// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Convex hulls of points, on which a body stands whatever the corners of its faces.
use super::mesh::invalid;
use gz_physics::PhysicsError;
use rapier3d_f64::{
    parry::{
        bounding_volume::{Aabb, BoundingSphere},
        mass_properties::MassProperties,
        query::{PointProjection, PointQuery, Ray, RayCast, RayIntersection},
        shape::{
            ConvexPolyhedron, FeatureId, PolygonalFeature, PolygonalFeatureMap, Shape, ShapeType,
            SubShapeId, SupportMap, TypedShape,
        },
        transformation::try_convex_hull,
    },
    prelude::*,
};
use std::collections::{BTreeSet, HashMap, HashSet};

/// A tenth of a millimeter on a link of a meter.
const TOLERANCE: f64 = 1e-4;
/// Attempts at a hull, each without the flaws of the one before.
const MAX_PASSES: u64 = 32;
/// Points times faces, which checking a hull visits: about a second.
const MAX_CHECKS: usize = 1 << 30;
/// The same over all attempts.
const MAX_TOTAL_CHECKS: usize = 4 * MAX_CHECKS;

/// Build the convex hull of points in meters, which may repeat or lie inside it.
pub(super) fn collider(points: &[[f64; 3]]) -> Result<ColliderBuilder, PhysicsError> {
    if points.len() > super::mesh::MAX_VERTICES || !points.iter().copied().all(super::finite) {
        return Err(invalid(
            "hull points must be finite and within their budget",
        ));
    }
    let mut points = points.to_vec();
    points.sort_unstable_by(|a, b| a.partial_cmp(b).expect("finite points"));
    points.dedup();
    let points: Vec<_> = points.into_iter().map(Vector::from).collect();
    let turned = spread(&points)
        .ok_or_else(|| invalid("points must enclose a volume to have a convex hull"))?;
    let inexact = || invalid("the convex hull of the points is inexact");
    let (corners, triangles) = joggled_hull(&turned, 0).ok_or_else(inexact)?;
    let mut corners = sharp(&turned, &corners, &triangles);
    let mut checks = 0_usize;
    for seed in 1..=MAX_PASSES {
        let left: Vec<_> = corners.iter().map(|&corner| turned[corner]).collect();
        let (chosen, triangles) = joggled_hull(&left, seed).ok_or_else(inexact)?;
        corners = chosen.iter().map(|&corner| corners[corner]).collect();
        let shape = corners.iter().map(|&corner| points[corner]).collect();
        let hull = ConvexPolyhedron::from_convex_mesh(shape, &triangles).ok_or_else(inexact)?;
        let pass = points.len().saturating_mul(hull.faces().len());
        if pass > MAX_CHECKS {
            return Err(invalid("mesh is too detailed for a convex hull"));
        }
        checks = checks.saturating_add(pass);
        if checks > MAX_TOTAL_CHECKS {
            break;
        }
        let (spare, mut missing) = flaws(&hull, &points);
        if spare.is_empty() && missing.is_empty() {
            let mut faces = hull.faces().iter();
            let shape = if faces.any(|face| face.num_vertices_or_edges > 4) {
                SharedShape::new(Hull(hull))
            } else {
                SharedShape::new(hull)
            };
            return Ok(ColliderBuilder::new(shape));
        }
        missing.retain(|point| !corners.contains(point));
        let mut at = 0..;
        corners.retain(|_| !spare.contains(&at.next().expect("endless")));
        corners.extend(missing);
    }
    Err(inexact())
}

/// What makes faces leave a point outside by more than the tolerance: corners of the hull that
/// are nearly on the line between their neighbors, as the normal of a sliver is noise, and
/// points that should be corners.
fn flaws(hull: &ConvexPolyhedron, points: &[Vector]) -> (HashSet<u32>, BTreeSet<usize>) {
    let slack = TOLERANCE * hull.local_aabb().extents().length();
    let (mut spare, mut missing) = (HashSet::new(), BTreeSet::new());
    for face in hull.faces() {
        let first = face.first_vertex_or_edge as usize;
        let count = face.num_vertices_or_edges as usize;
        let corners = &hull.vertices_adj_to_face()[first..first + count];
        let at = |index: usize| hull.points()[corners[index % count] as usize];
        let outside = |point: Vector| face.normal.dot(point - at(0));
        let furthest = points.iter().map(|&point| outside(point)).enumerate();
        let Some((furthest, distance)) = furthest.max_by(|a, b| a.1.total_cmp(&b.1)) else {
            continue;
        };
        if distance <= slack {
            continue;
        }
        let heights = (0..count).map(|index| {
            let (from, to) = (at(index + count - 1), at(index + 1));
            (at(index) - from).cross(to - from).length() / (to - from).length()
        });
        match heights.enumerate().min_by(|a, b| a.1.total_cmp(&b.1)) {
            Some((index, height)) if height < slack => {
                spare.insert(corners[index]);
            }
            _ => {
                missing.insert(furthest);
            }
        }
    }
    (spare, missing)
}

/// The points turned and scaled to spread as far in every direction, unless they lie in a
/// plane. The solver drops features that are thin beside the size of its input. This is an
/// affine map, which keeps the hull.
fn spread(points: &[Vector]) -> Option<Vec<Vector>> {
    let furthest = |score: &dyn Fn(Vector) -> f64| {
        let points = points.iter().copied();
        points.max_by(|&a, &b| score(a).total_cmp(&score(b)))
    };
    let center = points.iter().sum::<Vector>() / points.len() as f64;
    let start = furthest(&|point| (point - center).length_squared())?;
    let end = furthest(&|point| (point - start).length_squared())?;
    let length = (end - start).try_normalize()?;
    let side = furthest(&|point| (point - start).cross(length).length_squared())?;
    let normal = (side - start).cross(length).try_normalize()?;
    let width = normal.cross(length);
    let mut turned: Vec<_> = points
        .iter()
        .map(|&point| point - center)
        .map(|arm| Vector::new(arm.dot(length), arm.dot(width), arm.dot(normal)))
        .collect();
    let widths = Aabb::from_points(turned.iter().copied()).extents();
    // Points in a plane spread across it by their rounding errors alone.
    if widths.min_element() <= 1e-9 * widths.max_element() {
        return None;
    }
    turned.iter_mut().for_each(|point| *point /= widths);
    Some(turned)
}

/// The corners of the hull of points of unit spread, and its triangles as indices of those.
/// The solver misses corners among coplanar points, so none are: each moves a little, by a
/// `seed`.
fn joggled_hull(points: &[Vector], mut seed: u64) -> Option<(Vec<usize>, Vec<[u32; 3]>)> {
    let mut joggle = || {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        1e-7 * ((seed >> 32) as f64 / f64::from(u32::MAX) - 0.5)
    };
    let points: Vec<_> = points
        .iter()
        .map(|&point| point + Vector::new(joggle(), joggle(), joggle()))
        .collect();
    let key = |point: &Vector| point.to_array().map(f64::to_bits);
    let given: HashMap<_, _> = points.iter().map(key).zip(0..).collect();
    let (corners, faces) = try_convex_hull(&points).ok()?;
    let corners: Option<Vec<_>> = corners
        .iter()
        .map(|corner| given.get(&key(corner)).copied())
        .collect();
    Some((corners?, faces))
}

/// The corners of a hull of unit spread where three faces meet, whose normals differ by more
/// than the joggle and the solver leave. Points along an edge or in a face add slivers of triangles,
/// whose normals point anywhere.
fn sharp(points: &[Vector], corners: &[usize], faces: &[[u32; 3]]) -> Vec<usize> {
    let mut normals = vec![Vec::new(); corners.len()];
    for face in faces {
        let [a, b, c] = face.map(|corner| points[corners[corner as usize]]);
        let across = (b - a).cross(c - a);
        let longest = (b - a).length().max((c - b).length()).max((a - c).length());
        if across.length() > 1e-6 * longest {
            for &corner in face {
                normals[corner as usize].push(across.normalize());
            }
        }
    }
    let meet = |normals: &[Vector]| {
        let sine = |a: &Vector, b: &Vector| a.cross(*b).length();
        let first = normals.first()?;
        let second = normals
            .iter()
            .max_by(|a, b| sine(first, a).total_cmp(&sine(first, b)))?;
        let edge = first.cross(*second);
        let mut normals = normals.iter();
        Some(normals.any(|normal| edge.dot(*normal).abs() > 1e-8))
    };
    let corners = corners.iter().zip(&normals);
    corners
        .filter(|(_, normals)| meet(normals) == Some(true))
        .map(|(&corner, _)| corner)
        .collect()
}

/// A polyhedron whose faces may have more corners than a contact manifold takes. The library
/// takes the first four of a face, which lie to one side of a round one.
#[derive(Clone)]
struct Hull(ConvexPolyhedron);

impl Hull {
    /// Up to four corners of the face towards `dir` that cover it: the furthest one along
    /// `dir` or towards `hint`, the one opposite and the widest between them.
    fn support(&self, dir: Vector, hint: Option<Vector>, out: &mut PolygonalFeature) {
        self.0.local_support_feature(dir, out);
        let face = &self.0.faces()[out.fid.unpack().unwrap_face() as usize];
        let first = face.first_vertex_or_edge as usize;
        let count = face.num_vertices_or_edges as usize;
        if count <= 4 {
            return;
        }
        let corners = &self.0.vertices_adj_to_face()[first..first + count];
        let at = |corner: usize| self.0.points()[corners[corner] as usize];
        let furthest = |score: &dyn Fn(Vector) -> f64| {
            let scores = (0..count).map(|corner| (corner, score(at(corner))));
            scores
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .expect("corners")
                .0
        };
        let towards = hint.map_or(dir, |hint| {
            hint - (0..count).map(at).sum::<Vector>() / count as f64
        });
        let start = furthest(&|point| point.dot(towards));
        let end = furthest(&|point| (point - at(start)).length_squared());
        let across = face.normal.cross(at(end) - at(start));
        let mut chosen = [
            start,
            end,
            furthest(&|point| point.dot(across)),
            furthest(&|point| -point.dot(across)),
        ];
        chosen.sort_unstable_by_key(|corner| (corner + count - start) % count);
        out.num_vertices = 0;
        for (slot, corner) in chosen.into_iter().enumerate() {
            if slot > 0 && chosen[slot - 1] == corner {
                continue;
            }
            // The ids stay those of the first corners, so that contacts keep their impulses
            // as the chosen ones move round the face.
            out.vertices[out.num_vertices] = at(corner);
            out.num_vertices += 1;
        }
    }
}

impl SupportMap for Hull {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.0.local_support_point(dir)
    }
}

impl PolygonalFeatureMap for Hull {
    fn local_support_feature(&self, dir: Vector, out: &mut PolygonalFeature) {
        self.support(dir, None, out);
    }

    fn local_support_feature_toward(&self, dir: Vector, hint: Vector, out: &mut PolygonalFeature) {
        self.support(dir, Some(hint), out);
    }

    fn is_convex_polyhedron(&self) -> bool {
        true
    }
}

impl RayCast for Hull {
    fn cast_local_ray_and_get_normal(
        &self,
        ray: &Ray,
        max_time_of_impact: f64,
        solid: bool,
    ) -> Option<RayIntersection> {
        self.0
            .cast_local_ray_and_get_normal(ray, max_time_of_impact, solid)
    }
}

impl PointQuery for Hull {
    fn project_local_point(&self, point: Vector, solid: bool) -> PointProjection {
        self.0.project_local_point(point, solid)
    }

    fn project_local_point_and_get_feature(&self, point: Vector) -> (PointProjection, FeatureId) {
        self.0.project_local_point_and_get_feature(point)
    }
}

impl Shape for Hull {
    fn compute_local_aabb(&self) -> Aabb {
        self.0.local_aabb()
    }

    fn compute_local_bounding_sphere(&self) -> BoundingSphere {
        self.0.local_bounding_sphere()
    }

    fn compute_aabb(&self, position: &Pose) -> Aabb {
        self.0.aabb(position)
    }

    fn clone_dyn(&self) -> Box<dyn Shape> {
        Box::new(self.clone())
    }

    fn scale_dyn(&self, scale: Vector, _subdivisions: u32) -> Option<Box<dyn Shape>> {
        Some(Box::new(Self(self.0.clone().scaled(scale)?)))
    }

    fn mass_properties(&self, density: f64) -> MassProperties {
        self.0.mass_properties(density)
    }

    fn shape_type(&self) -> ShapeType {
        ShapeType::Custom
    }

    fn as_typed_shape(&self) -> TypedShape<'_> {
        TypedShape::Custom(self)
    }

    fn ccd_thickness(&self) -> f64 {
        self.0.ccd_thickness()
    }

    fn ccd_angular_thickness(&self) -> f64 {
        self.0.ccd_angular_thickness()
    }

    fn is_convex(&self) -> bool {
        true
    }

    fn as_support_map(&self) -> Option<&dyn SupportMap> {
        Some(self)
    }

    fn as_polygonal_feature_map(&self) -> Option<(&dyn PolygonalFeatureMap, f64)> {
        Some((self, 0.))
    }

    fn feature_normal_at_point(
        &self,
        _subshape: SubShapeId,
        feature: FeatureId,
        _point: Vector,
    ) -> Option<Vector> {
        self.0.feature_normal(feature)
    }
}

#[cfg(test)]
#[path = "../tests/private/hull.rs"]
mod tests;
