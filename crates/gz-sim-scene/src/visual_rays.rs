// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Ray casts against visuals, which meet the faces a renderer would draw.
use super::*;
use parry3d_f64::{
    bounding_volume::{Aabb, BoundingVolume},
    math::{Pose, Rotation, Vector},
    partitioning::{Bvh, BvhBuildStrategy, BvhNode},
    query::{Ray, RayCast, RayCullingMode},
    shape::{Ball, Capsule, Cone, Cuboid, Cylinder, Shape, TriMesh},
};
use std::cell::Cell;

/// What a ray can meet of one visual, in the visual's axes. Made as the world
/// loads, and only for a world whose lidar sees visuals.
#[derive(Component, Clone)]
pub(super) struct Surface {
    shape: Arc<dyn Shape>,
    frame: Pose,
    /// The shape's stretch along each of its axes.
    scale: Vector,
}

impl Surface {
    fn new(shape: impl Shape, frame: Rotation) -> Self {
        Self {
            shape: Arc::new(shape),
            frame: Pose::from_rotation(frame),
            scale: Vector::ONE,
        }
    }

    /// None for a geometry that no ray can meet yet.
    fn of(geometry: &Geometry) -> Option<Self> {
        let positive = |lengths: &[f64]| lengths.iter().all(|v| v.is_finite() && *v > 0.0);
        // These shapes stand along +Y.
        let upright = Rotation::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let surface = match *geometry {
            Geometry::Box { size } if positive(&size) => {
                Self::new(Cuboid::new(Vector::from(size) * 0.5), Rotation::IDENTITY)
            }
            Geometry::Sphere { radius } if positive(&[radius]) => {
                Self::new(Ball::new(radius), Rotation::IDENTITY)
            }
            Geometry::Ellipsoid { radii } if positive(&radii) => Self {
                scale: Vector::from(radii),
                ..Self::new(Ball::new(1.0), Rotation::IDENTITY)
            },
            Geometry::Cylinder { radius, length } if positive(&[radius, length]) => {
                Self::new(Cylinder::new(length * 0.5, radius), upright)
            }
            Geometry::Cone { radius, length } if positive(&[radius, length]) => {
                Self::new(Cone::new(length * 0.5, radius), upright)
            }
            Geometry::Capsule { radius, length } if positive(&[radius, length]) => {
                Self::new(Capsule::new_z(length * 0.5, radius), Rotation::IDENTITY)
            }
            Geometry::Plane { normal, size } if positive(&size) => {
                let [x, y] = size.map(|side| side * 0.5);
                let corners = [[-x, -y], [x, -y], [x, y], [-x, y]];
                let quad = TriMesh::new(
                    corners.map(|[x, y]| Vector::new(x, y, 0.0)).to_vec(),
                    vec![[0, 1, 2], [0, 2, 3]],
                );
                let normal = Vector::from(normal).try_normalize()?;
                Self::new(quad.ok()?, Rotation::from_rotation_arc(Vector::Z, normal))
            }
            _ => return None,
        };
        Some(surface)
    }

    /// The bounds of the surface whose frame stands at `pose`.
    fn bounds(&self, pose: &Pose) -> Aabb {
        let local = self.shape.compute_local_aabb();
        let stretched = Aabb::new(local.mins * self.scale, local.maxs * self.scale);
        stretched.transform_by(pose)
    }

    /// Where a ray enters the surface through a front face. A ray that starts
    /// inside a solid leaves through a back face, which is not drawn.
    fn enter(&self, pose: &Pose, ray: &Ray, limit: f64) -> Option<f64> {
        let mut ray = ray.inverse_transform_by(pose);
        ray.origin /= self.scale;
        ray.dir /= self.scale;
        if let Some(mesh) = self.shape.as_trimesh() {
            let front = RayCullingMode::IgnoreBackfaces;
            let hit = mesh.cast_local_ray_with_culling(&ray, limit, front)?;
            return Some(hit.time_of_impact);
        }
        // The library's cast of these two is iterative.
        let distance = if let Some(solid) = self.shape.as_cylinder() {
            enter_tapered(&ray, solid.half_height, solid.radius, 0.0)
                .filter(|distance| *distance <= limit)?
        } else if let Some(solid) = self.shape.as_cone() {
            let taper = 0.5 * solid.radius / solid.half_height;
            enter_tapered(&ray, solid.half_height, 0.5 * solid.radius, taper)
                .filter(|distance| *distance <= limit)?
        } else {
            self.shape.cast_local_ray(&ray, limit, true)?
        };
        (distance > 0.0).then_some(distance)
    }
}

/// Where the line of `ray` enters a solid that stands along Y, whose radius is
/// `middle` halfway up and shrinks by `taper` per metre to zero or more at the top.
fn enter_tapered(ray: &Ray, half_height: f64, middle: f64, taper: f64) -> Option<f64> {
    let dir = ray.dir;
    // Measured from the point nearest the middle, so a far origin loses nothing.
    let nearest = -ray.origin.dot(dir) / dir.length_squared();
    let origin = ray.origin + dir * nearest;
    let (mut enter, mut leave) = (f64::NEG_INFINITY, f64::INFINITY);
    if dir.y == 0.0 {
        if origin.y.abs() > half_height {
            return None;
        }
    } else {
        let ends = [-half_height, half_height].map(|y| (y - origin.y) / dir.y);
        (enter, leave) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
    }
    // Inside the side: a t² + 2 b t + c <= 0.
    let (radius, shrink) = (middle - taper * origin.y, taper * dir.y);
    let a = dir.x * dir.x + dir.z * dir.z - shrink * shrink;
    let b = origin.x * dir.x + origin.z * dir.z + radius * shrink;
    let c = origin.x * origin.x + origin.z * origin.z - radius * radius;
    if a == 0.0 {
        if b == 0.0 {
            if c > 0.0 {
                return None;
            }
        } else if b > 0.0 {
            leave = leave.min(-0.5 * c / b);
        } else {
            enter = enter.max(-0.5 * c / b);
        }
    } else {
        let square = b * b - a * c;
        if a > 0.0 && square < 0.0 {
            return None;
        }
        // This order of the two roots subtracts nothing.
        let sum = -(b + square.max(0.0).sqrt().copysign(b));
        let roots = [sum / a, if sum == 0.0 { 0.0 } else { c / sum }];
        let (first, last) = (roots[0].min(roots[1]), roots[0].max(roots[1]));
        if a > 0.0 {
            (enter, leave) = (enter.max(first), leave.min(last));
        } else if dir.y > 0.0 {
            // Steeper than the side: up through the solid, then its mirror image.
            leave = leave.min(first);
        } else {
            enter = enter.max(last);
        }
    }
    (enter <= leave).then_some(nearest + enter)
}

/// Give each visual the surface a ray meets, reading the meshes they name.
pub(super) fn prepare(sim: &mut Simulation) -> Result<(), LoadError> {
    let mut meshes = BTreeMap::new();
    let mut surfaces = Vec::new();
    for entity in sim.world().iter_entities() {
        let Some(geometry) = entity.get::<VisualGeometry>() else {
            continue;
        };
        let name = || entity.get::<Name>().expect("loaded visual name").0.clone();
        let surface = match &*geometry.0 {
            Geometry::Empty => continue,
            Geometry::Mesh(mesh) => {
                // A fleet of one robot reads its files once.
                match meshes.entry(mesh_key(mesh)) {
                    Entry::Occupied(surface) => Surface::clone(surface.get()),
                    Entry::Vacant(slot) => {
                        let surface = read(mesh).map_err(|source| LoadError::VisualMesh {
                            entity: name(),
                            source,
                        })?;
                        slot.insert(surface).clone()
                    }
                }
            }
            other => Surface::of(other).ok_or_else(|| LoadError::Unsupported {
                entity: name(),
                feature: "visual geometry in a world with a gpu_lidar",
            })?,
        };
        surfaces.push((entity.id(), surface));
    }
    for (entity, surface) in surfaces {
        sim.world_mut().entity_mut(entity).insert(surface);
    }
    Ok(())
}

fn read(mesh: &sdformat::Mesh) -> Result<Surface, gz_assets::mesh::MeshError> {
    let mesh = gz_assets::mesh::load(mesh)?;
    let vertices = mesh.vertices.into_iter().map(Vector::from).collect();
    TriMesh::new(vertices, mesh.triangles)
        .map(|mesh| Surface::new(mesh, Rotation::IDENTITY))
        .map_err(|error| gz_assets::mesh::MeshError(error.to_string()))
}

pub(super) type Visual<'a> = (
    &'a EntityId,
    &'a WorldPose,
    &'a VisualProperties,
    &'a Surface,
);

/// Upstream keeps this visibility bit for particles, and clears it from a lidar's mask.
const PARTICLES: u32 = 0x0010_0000;

struct Seen<'a> {
    id: u64,
    /// Where the surface's frame stands in the world.
    pose: Pose,
    properties: &'a sdformat::VisualProperties,
    surface: &'a Surface,
}

/// Every visual where it stands now, indexed by its bounds.
pub(super) struct VisualRays<'a> {
    tree: Bvh,
    visuals: Vec<Seen<'a>>,
}

impl<'a> VisualRays<'a> {
    pub(super) fn new(visuals: impl Iterator<Item = Visual<'a>>) -> Self {
        let visuals: Vec<_> = visuals
            .map(|(id, pose, properties, surface)| Seen {
                id: id.get(),
                pose: Pose::from_parts(
                    Vector::from(pose.translation),
                    Rotation::from_array(pose.rotation),
                ) * surface.frame,
                properties: &properties.0,
                surface,
            })
            .collect();
        let leaves = visuals.iter().enumerate().map(|(index, visual)| {
            let bounds = visual.surface.bounds(&visual.pose);
            // The bounds and the shape cast round differently.
            let reach = bounds.mins.abs().max(bounds.maxs.abs()).max_element();
            (index, bounds.loosened(1e-9 * (1.0 + reach)))
        });
        Self {
            tree: Bvh::from_iter(BvhBuildStrategy::Binned, leaves),
            visuals,
        }
    }

    /// The closest front face of a visual that shares a bit with `mask`, and that
    /// visual's `laser_retro`. The visual loaded first answers for equal distances.
    pub(super) fn cast(
        &self,
        origin: DVec3,
        direction: DVec3,
        limit: f64,
        mask: u32,
    ) -> Option<(f64, f64)> {
        let ray = Ray::new(origin, direction);
        let nearest = Cell::new(None::<(f64, u64, usize)>);
        let enter = |node: &BvhNode, best| {
            node.aabb()
                .cast_local_ray(&ray, best, true)
                .unwrap_or(f64::MAX)
        };
        // The search skips what costs as much as the best so far, but a tie counts.
        self.tree.find_best(limit.next_up(), enter, |leaf, best| {
            let index = leaf as usize;
            let visual = &self.visuals[index];
            if visual.properties.visibility_flags & mask & !PARTICLES != 0
                && let Some(distance) = visual.surface.enter(&visual.pose, &ray, best.min(limit))
            {
                let hit = (distance, visual.id, index);
                if nearest.get().is_none_or(|best| hit < best) {
                    nearest.set(Some(hit));
                }
            }
            nearest.get().map(|(distance, ..)| distance.next_up())
        });
        let (distance, _, index) = nearest.get()?;
        let retro = self.visuals[index].properties.laser_retro.unwrap_or(0.0);
        Some((distance, retro))
    }
}

#[cfg(test)]
#[path = "../tests/private/visual_rays.rs"]
mod tests;
