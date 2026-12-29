// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Read-only solid casts against current collision poses.
use super::*;
use gz_physics::RayHit;
use rapier3d_f64::parry::bounding_volume::BoundingVolume;
use rapier3d_f64::parry::partitioning::{Bvh, BvhBuildStrategy, BvhNode};
use std::cmp::Ordering;

/// Closest solid hit on a finite world-space ray, using the solver's f64
/// Parry primitive geometry. Both endpoints are included.
#[derive(Clone, Copy)]
pub struct SolidRay {
    ray: Ray,
    limit: f64,
    closest: Option<f64>,
}

impl SolidRay {
    pub fn new(origin: [f64; 3], direction: [f64; 3], limit: f64) -> Result<Self, PhysicsError> {
        let origin = Vector::from(origin);
        let direction = Vector::from(direction);
        if !origin.is_finite()
            || !direction.is_finite()
            || (direction.length_squared() - 1.0).abs() > 1e-12
            || !limit.is_finite()
            || limit <= 0.0
            || !(origin + direction * limit).is_finite()
        {
            return Err(PhysicsError::InvalidValue);
        }
        Ok(Self {
            ray: Ray::new(origin, direction),
            limit,
            closest: None,
        })
    }

    /// Accumulate a centered box from one committed pose and full side lengths.
    /// The geometry lives on the stack and needs no collider or solver insertion.
    pub fn include_box(
        &mut self,
        size: [f64; 3],
        position: [f64; 3],
        orientation: [f64; 4],
    ) -> Result<(), PhysicsError> {
        let half_extents = Vector::from(size) * 0.5;
        if !half_extents.is_finite() || half_extents.min_element() <= 0.0 {
            return Err(PhysicsError::InvalidValue);
        }
        let pose = Pose::from_parts(Vector::from(position), rotation(orientation)?);
        self.accumulate(
            &pose,
            &rapier3d_f64::parry::shape::Cuboid::new(half_extents),
        )
    }

    /// Include a solid finite sphere at its current world center.
    pub fn include_sphere(
        &mut self,
        radius: f64,
        center: [f64; 3],
        orientation: [f64; 4],
    ) -> Result<(), PhysicsError> {
        if !radius.is_finite() || radius <= 0. {
            return Err(PhysicsError::InvalidValue);
        }
        self.accumulate(
            &Pose::from_parts(Vector::from(center), rotation(orientation)?),
            &rapier3d_f64::parry::shape::Ball::new(radius),
        )
    }

    /// Include a finite Z-axis cylinder with planar end caps.
    pub fn include_cylinder(
        &mut self,
        radius: f64,
        half_height: f64,
        center: [f64; 3],
        orientation: [f64; 4],
    ) -> Result<(), PhysicsError> {
        if !radius.is_finite() || radius <= 0. || !half_height.is_finite() || half_height <= 0. {
            return Err(PhysicsError::InvalidValue);
        }
        let pose = Pose::from_parts(Vector::from(center), rotation(orientation)?)
            * super::cylinder_frame();
        self.accumulate(
            &pose,
            &rapier3d_f64::parry::shape::Cylinder::new(half_height, radius),
        )
    }

    /// Include a solid capsule whose centerline is aligned with its local Z axis.
    pub fn include_capsule(
        &mut self,
        radius: f64,
        half_length: f64,
        center: [f64; 3],
        orientation: [f64; 4],
    ) -> Result<(), PhysicsError> {
        if !radius.is_finite() || radius <= 0. || !half_length.is_finite() || half_length <= 0. {
            return Err(PhysicsError::InvalidValue);
        }
        self.accumulate(
            &Pose::from_parts(Vector::from(center), rotation(orientation)?),
            &rapier3d_f64::parry::shape::Capsule::new_z(half_length, radius),
        )
    }

    /// Accumulate a solid horizontal half-space below its world-space elevation.
    pub fn include_horizontal_ground(&mut self, height: f64) -> Result<(), PhysicsError> {
        self.accumulate(
            &Pose::translation(0., 0., height),
            &rapier3d_f64::parry::shape::HalfSpace::new(Vector::Z),
        )
    }

    /// Accumulate an immutable halfspace at a world-space point with a unit outward normal.
    pub fn include_halfspace(
        &mut self,
        point: [f64; 3],
        normal: [f64; 3],
    ) -> Result<(), PhysicsError> {
        let n = Vector::from(normal);
        if !n.is_finite() || (n.length_squared() - 1.).abs() > 1e-12 {
            return Err(PhysicsError::InvalidValue);
        }
        self.accumulate(
            &Pose::from_translation(Vector::from(point)),
            &rapier3d_f64::parry::shape::HalfSpace::new(n),
        )
    }

    /// Bounds of the complete beam in the indexed decks' starting frame.
    /// The padding covers world/frame arithmetic and the permitted roundoff
    /// when a previously native deck returns to this translation interval.
    pub(super) fn moving_bounds(&self, offset: Vector) -> Option<Aabb> {
        let bound = fleet_isolation::MAX_COORDINATE;
        if self.ray.origin.abs().max_element() > bound
            || self.limit > bound
            || !offset.is_finite()
            || offset.abs().max_element() > bound
        {
            return None;
        }
        let from = self.ray.origin - offset;
        let to = (self.ray.origin + self.ray.dir * self.limit) - offset;
        let pad = Vector::splat(128. * f64::EPSILON * bound);
        Some(Aabb::new(from.min(to) - pad, from.max(to) + pad))
    }

    pub fn distance(&self) -> Option<f64> {
        self.closest
    }

    fn include_collider(
        &mut self,
        backend: &RapierBackend,
        collider: &Collider,
    ) -> Result<Option<Ordering>, PhysicsError> {
        self.include(&collider_pose(backend, collider), collider.shape())
    }

    fn accumulate(
        &mut self,
        pose: &Pose,
        shape: &dyn rapier3d_f64::parry::shape::Shape,
    ) -> Result<(), PhysicsError> {
        self.include(pose, shape).map(|_| ())
    }

    /// How a hit on this shape compares with the closest before it, if it is no farther.
    fn include(
        &mut self,
        pose: &Pose,
        shape: &dyn rapier3d_f64::parry::shape::Shape,
    ) -> Result<Option<Ordering>, PhysicsError> {
        if !pose.translation.is_finite() || !pose.rotation.is_finite() {
            return Err(PhysicsError::InvalidValue);
        }
        let distance = if let Some(cylinder) = shape.as_cylinder() {
            finite_cylinder_hit(
                &self.ray.inverse_transform_by(pose),
                cylinder.radius,
                cylinder.half_height,
                self.limit,
            )?
        } else if shape.as_halfspace().is_some() && shape.contains_point(pose, self.ray.origin) {
            // Parry divides by the normal speed for a ray on the boundary.
            // A coplanar ray already touches the closed solid at its origin.
            Some(0.)
        } else {
            shape.cast_ray(pose, &self.ray, self.limit, true)
        };
        if let Some(distance) = distance {
            if !distance.is_finite() || !(0.0..=self.limit).contains(&distance) {
                return Err(PhysicsError::InvalidValue);
            }
            if self.closest == Some(distance) {
                return Ok(Some(Ordering::Equal));
            }
            if self.closest.is_none_or(|previous| distance < previous) {
                self.closest = Some(distance);
                return Ok(Some(Ordering::Less));
            }
        }
        Ok(None)
    }

    /// Which piece of the closest collider the ray met.
    fn part(&self, pose: &Pose, collider: &Collider) -> usize {
        let Some(compound) = collider.shape().as_compound() else {
            return 0;
        };
        // The same cast the compound made of this part, so the distance matches.
        let ray = self.ray.inverse_transform_by(pose);
        let mut parts = compound.shapes().iter();
        parts
            .position(|(local, shape)| {
                shape.cast_ray(local, &ray, self.limit, true) == self.closest
            })
            .unwrap_or(0)
    }
}

// Collider world poses can lag a body edit until the next pipeline run.
// Compose the current body and collider frames for read-only sensor queries.
fn collider_pose(backend: &RapierBackend, collider: &Collider) -> Pose {
    if let Some(parent) = collider.parent() {
        let body = &backend.world.bodies[parent];
        Pose::from_parts(backend.current_translation(parent, body), *body.rotation())
            * collider.position_wrt_parent().expect("parented collider")
    } else {
        *collider.position()
    }
}

// Intersect the axial slab and the radial disk in the native Y-axis frame.
// Expressing the chord in terms of perpendicular distance avoids subtracting
// two almost equal squared distances for long or nearly tangent sensor rays.
fn finite_cylinder_hit(
    ray: &Ray,
    radius: f64,
    half_height: f64,
    limit: f64,
) -> Result<Option<f64>, PhysicsError> {
    let (o, d) = (ray.origin, ray.dir);
    if !o.is_finite() || !d.is_finite() {
        return Err(PhysicsError::InvalidValue);
    }
    let (mut enter, mut leave) = (0_f64, limit);
    if d.y == 0. {
        if o.y.abs() > half_height {
            return Ok(None);
        }
    } else {
        let low = (-half_height - o.y) / d.y;
        let high = (half_height - o.y) / d.y;
        enter = enter.max(low.min(high));
        leave = leave.min(low.max(high));
    }
    let speed = d.x.hypot(d.z);
    if speed == 0. {
        if o.x.hypot(o.z) > radius {
            return Ok(None);
        }
    } else {
        let (ux, uz) = (d.x / speed, d.z / speed);
        let foot = -o.x.mul_add(ux, o.z * uz);
        let perpendicular = o.x.mul_add(uz, -o.z * ux).abs();
        if perpendicular > radius {
            return Ok(None);
        }
        let ratio = perpendicular / radius;
        let half_chord = radius * ((1. - ratio) * (1. + ratio)).sqrt();
        enter = enter.max((foot - half_chord) / speed);
        leave = leave.min((foot + half_chord) / speed);
    }
    Ok((enter <= leave).then_some(enter))
}

/// A pure translation interval has no native broad phase to query. Build a
/// read-only index on its first bounded cast, while each native body still
/// holds its start pose. Body edits, new entities, removals and reset invalidate it.
pub(super) struct TranslationIndex {
    tree: Bvh,
    entries: Vec<(BodyId, RigidBodyHandle)>,
    velocity: Vector,
}

impl TranslationIndex {
    fn build(backend: &RapierBackend) -> Option<Self> {
        let world = &backend.world;
        if world.colliders.len() != backend.bodies.len() || !backend.translation_epochs.is_empty() {
            return None;
        }
        let mut velocity = None;
        let mut entries = Vec::with_capacity(backend.bodies.len());
        let mut leaves = Vec::with_capacity(backend.bodies.len());
        for (&id, &(handle, ..)) in &backend.bodies {
            let body = &world.bodies[handle];
            let [collider] = body.colliders() else {
                return None;
            };
            let collider = &world.colliders[*collider];
            let cuboid = collider.shape().as_cuboid()?;
            let bound = fleet_isolation::MAX_COORDINATE;
            if collider.position_wrt_parent() != Some(&Pose::IDENTITY)
                || body.translation().abs().max_element() > bound
                || cuboid.half_extents.max_element() > bound
                || *velocity.get_or_insert(body.linvel()) != body.linvel()
            {
                return None;
            }
            leaves.push((
                entries.len(),
                collider.shape().compute_aabb(body.position()),
            ));
            entries.push((id, handle));
        }
        Some(Self {
            tree: Bvh::from_iter(BvhBuildStrategy::Binned, leaves),
            entries,
            velocity: velocity?,
        })
    }
}

impl RapierBackend {
    fn translating_index(&self) -> Option<(&TranslationIndex, Vector)> {
        let FleetClock::Translating(time) = self.fleet_clock else {
            return None;
        };
        if self.curves.authored()
            || !(fleet_isolation::MIN_DECKS..u32::MAX as usize).contains(&self.bodies.len())
        {
            return None;
        }
        let index = self
            .translation_rays
            .get_or_init(|| TranslationIndex::build(self))
            .as_ref()?;
        Some((index, index.velocity * time.as_secs_f64()))
    }
}

pub(super) fn overlaps(
    backend: &RapierBackend,
    min: [f64; 3],
    max: [f64; 3],
) -> Result<Vec<BodyId>, PhysicsError> {
    let min = Vector::from(min);
    let max = Vector::from(max);
    if !min.is_finite() || !max.is_finite() || !min.cmple(max).all() {
        return Err(PhysicsError::InvalidValue);
    }
    let query = Aabb::new(min, max);
    query_bounds(backend, min, max, |bounds| bounds.intersects(&query))
}

pub(super) fn sweep(
    backend: &RapierBackend,
    min: [f64; 3],
    max: [f64; 3],
    delta: [f64; 3],
) -> Result<Vec<BodyId>, PhysicsError> {
    let (min, max, delta) = (Vector::from(min), Vector::from(max), Vector::from(delta));
    let (end_min, end_max) = (min + delta, max + delta);
    if !min.is_finite()
        || !max.is_finite()
        || !min.cmple(max).all()
        || !end_min.is_finite()
        || !end_max.is_finite()
    {
        return Err(PhysicsError::InvalidValue);
    }
    query_bounds(backend, min.min(end_min), max.max(end_max), |bounds| {
        let (mut entry, mut exit) = (0.0_f64, 1.0_f64);
        for axis in 0..3 {
            if delta[axis] == 0.0 {
                if max[axis] < bounds.mins[axis] || min[axis] > bounds.maxs[axis] {
                    return false;
                }
            } else {
                let a = (bounds.mins[axis] - max[axis]) / delta[axis];
                let b = (bounds.maxs[axis] - min[axis]) / delta[axis];
                entry = entry.max(a.min(b));
                exit = exit.min(a.max(b));
            }
        }
        entry <= exit
    })
}

fn query_bounds(
    backend: &RapierBackend,
    min: Vector,
    max: Vector,
    intersects: impl Fn(&Aabb) -> bool,
) -> Result<Vec<BodyId>, PhysicsError> {
    let mut hits = Vec::new();
    let limit = fleet_isolation::MAX_COORDINATE;
    if min.abs().max_element() <= limit
        && max.abs().max_element() <= limit
        && let Some((index, offset)) = backend.translating_index()
        && offset.abs().max_element() <= limit
    {
        // The world bounds are authoritative. This outward-padded box only
        // supplies candidates in the common initial translation frame.
        let pad = Vector::splat(128. * f64::EPSILON * limit);
        let local = Aabb::new(min - offset - pad, max - offset + pad);
        for leaf in index.tree.intersect_aabb(&local) {
            let (id, handle) = index.entries[leaf as usize];
            if body_overlaps(backend, handle, &intersects)? {
                hits.push(id);
            }
        }
        hits.sort_unstable();
        return Ok(hits);
    }
    for (&id, &(handle, ..)) in &backend.bodies {
        if body_overlaps(backend, handle, &intersects)? {
            hits.push(id);
        }
    }
    Ok(hits)
}

fn body_overlaps(
    backend: &RapierBackend,
    handle: RigidBodyHandle,
    intersects: &impl Fn(&Aabb) -> bool,
) -> Result<bool, PhysicsError> {
    let body = &backend.world.bodies[handle];
    let parent = Pose::from_parts(backend.current_translation(handle, body), *body.rotation());
    if !parent.translation.is_finite() || !parent.rotation.is_finite() {
        return Err(PhysicsError::InvalidValue);
    }
    Ok(body.colliders().iter().any(|h| {
        let collider = &backend.world.colliders[*h];
        let local = collider
            .position_wrt_parent()
            .expect("owned collider has a body");
        intersects(&collider.shape().compute_aabb(&(parent * local)))
    }))
}

impl RapierBackend {
    /// Cast down from world position `(x, y, top_z)` over a positive range in metres.
    /// Returns the world Z of the closest fixed solid, including unattached colliders.
    /// Both endpoints count. Starting inside a solid returns `top_z`.
    /// The ray uses the current poses and hits enabled, non-sensor colliders
    /// that interact with the all-groups collision filter.
    pub fn terrain_height_at(
        &self,
        x: f64,
        y: f64,
        top_z: f64,
        range_m: f64,
    ) -> Result<Option<f64>, PhysicsError> {
        let mut ray = SolidRay::new([x, y, top_z], [0., 0., -1.], range_m)?;
        for (_, collider) in self.world.colliders.iter() {
            if collider.is_enabled()
                && !collider.is_sensor()
                && collider.collision_groups().test(InteractionGroups::all())
                && collider.parent().is_none_or(|handle| {
                    let body = &self.world.bodies[handle];
                    body.is_fixed() && body.is_enabled()
                })
            {
                ray.include_collider(self, collider)?;
            }
        }
        Ok(ray.distance().map(|distance| top_z - distance))
    }
}

type Posed<'a> = (&'a Collider, Pose);

/// Every collider's current pose, indexed by its world bounds. The borrow keeps
/// the backend unchanged, so the index cannot go stale.
pub(super) struct RayIndex<'a> {
    backend: &'a RapierBackend,
    tree: Bvh,
    /// The smallest ball's radius, or infinity.
    ball: f64,
    bounded: Vec<Posed<'a>>,
    /// Planes, and poses whose refusal every ray must still report.
    unbounded: Vec<Posed<'a>>,
}

/// Exhaustive casts that cost about as much as indexing the same colliders.
const EXHAUSTIVE_RAYS: usize = 64;

impl<'a> RayIndex<'a> {
    /// Whether indexing the scene costs less than casting `rays` without it.
    pub(super) fn worthwhile(backend: &RapierBackend, rays: usize) -> bool {
        // A fleet that keeps its own index between steps answers a ray at a cost
        // that does not grow with its size, while indexing it again does.
        let indexed = matches!(backend.fleet_dispatch, fleet_isolation::Dispatch::Active(_))
            || backend.translating_index().is_some();
        rays >= EXHAUSTIVE_RAYS && (!indexed || rays >= backend.world.colliders.len())
    }

    pub(super) fn new(backend: &'a RapierBackend) -> Self {
        let count = backend.world.colliders.len();
        let mut leaves = Vec::with_capacity(count);
        let mut bounded = Vec::with_capacity(count);
        let mut unbounded = Vec::new();
        let mut ball = f64::INFINITY;
        for (_, collider) in backend.world.colliders.iter() {
            let pose = collider_pose(backend, collider);
            let bounds = collider.shape().compute_aabb(&pose);
            if let Some(shape) = collider.shape().as_ball() {
                ball = ball.min(shape.radius);
            }
            let reach = bounds
                .mins
                .abs()
                .max_element()
                .max(bounds.maxs.abs().max_element());
            let finite =
                pose.rotation.is_finite() && bounds.mins.is_finite() && bounds.maxs.is_finite();
            if finite && reach <= fleet_isolation::MAX_COORDINATE {
                // The bounds and the shape cast round differently. A beam that grazes
                // a face, or ends on one, must still reach the exact shape test.
                leaves.push((bounded.len(), bounds.loosened(1e-9 * (1. + reach))));
                bounded.push((collider, pose));
            } else {
                unbounded.push((collider, pose));
            }
        }
        Self {
            backend,
            tree: Bvh::from_iter(BvhBuildStrategy::Binned, leaves),
            ball,
            bounded,
            unbounded,
        }
    }

    /// How far outside a shape's bounds rounding can still place a hit.
    fn rounding(&self, beam: &Ray, limit: f64) -> f64 {
        const UNITS: f64 = 32. * f64::EPSILON;
        let linear = UNITS * (beam.origin.abs().max_element() + limit);
        // A ball's hit test subtracts squared distances, so a long beam that
        // passes just outside a small ball can still report a hit.
        let squared = UNITS * limit * limit;
        linear + squared / (self.ball + (self.ball * self.ball + squared).sqrt())
    }
}

impl<'a> RayIndex<'a> {
    fn closest(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        max_distance: f64,
        exclude: Option<BodyId>,
        named: bool,
    ) -> Result<(SolidRay, Option<&Posed<'a>>), PhysicsError> {
        let owner = |entry: &Posed<'a>| entry.0;
        let mut ray = SolidRay::new(origin, direction, max_distance)?;
        let excluded = excluded_body(self.backend, exclude)?;
        let mut met = None;
        for entry in &self.unbounded {
            let (collider, pose) = entry;
            if excluded.is_none() || collider.parent() != excluded {
                let order = ray.include(pose, collider.shape())?;
                if named && self.backend.takes_hit(order, collider, met.map(owner)) {
                    met = Some(entry);
                }
            }
        }
        let beam = ray.ray;
        let pad = self.rounding(&beam, max_distance);
        // The search skips anything that costs as much as the best so far, but a
        // tie still has to be seen to be named.
        let cost = |distance: f64| if named { distance.next_up() } else { distance };
        let nearest = ray.closest.map_or(max_distance, cost);
        let state = std::cell::RefCell::new((ray, met, Ok(())));
        let enter = |node: &BvhNode, nearest| {
            node.aabb()
                .loosened(pad)
                .cast_local_ray(&beam, nearest, true)
                .unwrap_or(f64::MAX)
        };
        self.tree.find_best(nearest, enter, |leaf, _| {
            let entry = &self.bounded[leaf as usize];
            let (collider, pose) = entry;
            if excluded.is_some() && collider.parent() == excluded {
                return None;
            }
            let (ray, met, result) = &mut *state.borrow_mut();
            if result.is_ok() {
                match ray.include(pose, collider.shape()) {
                    Ok(order) => {
                        if named && self.backend.takes_hit(order, collider, met.map(owner)) {
                            *met = Some(entry);
                        }
                    }
                    Err(error) => *result = Err(error),
                }
            }
            ray.closest.map(cost)
        });
        let (ray, met, result) = state.into_inner();
        result.map(|()| (ray, met))
    }
}

impl RapierBackend {
    pub(super) fn owner_of(&self, collider: &Collider) -> Option<BodyId> {
        let parent = collider.parent()?;
        let ids = self.ray_owners.get_or_init(|| {
            let bodies = self.bodies.iter();
            bodies.map(|(&id, entry)| (entry.0, id)).collect()
        });
        let id = ids.get(&parent).copied();
        debug_assert_eq!(
            id.map(|id| self.bodies[&id].0),
            Some(parent),
            "stale ray owners"
        );
        id
    }

    /// Whether a hit replaces the one met so far. Ties go to the lowest owner,
    /// so the order in which a path visits colliders cannot change the answer.
    fn takes_hit(
        &self,
        order: Option<Ordering>,
        collider: &Collider,
        met: Option<&Collider>,
    ) -> bool {
        match order {
            Some(Ordering::Less) => true,
            Some(_) => met.is_some_and(|met| self.owner_of(collider) < self.owner_of(met)),
            None => false,
        }
    }
}

impl gz_physics::RayCaster for RayIndex<'_> {
    fn cast_ray(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        max_distance: f64,
        exclude: Option<BodyId>,
    ) -> Result<Option<f64>, PhysicsError> {
        let (ray, _) = self.closest(origin, direction, max_distance, exclude, false)?;
        Ok(ray.distance())
    }

    fn cast_ray_hit(
        &self,
        origin: [f64; 3],
        direction: [f64; 3],
        max_distance: f64,
        exclude: Option<BodyId>,
    ) -> Result<Option<RayHit>, PhysicsError> {
        let (ray, met) = self.closest(origin, direction, max_distance, exclude, true)?;
        Ok(met.map(|(collider, pose)| RayHit {
            distance: ray.closest.expect("a met collider has a distance"),
            body: self.backend.owner_of(collider),
            part: ray.part(pose, collider),
        }))
    }
}

fn excluded_body(
    backend: &RapierBackend,
    exclude: Option<BodyId>,
) -> Result<Option<RigidBodyHandle>, PhysicsError> {
    exclude
        .map(|id| {
            backend
                .bodies
                .get(&id)
                .map(|entry| entry.0)
                .ok_or(PhysicsError::MissingBody)
        })
        .transpose()
}

pub(super) fn cast(
    backend: &RapierBackend,
    origin: [f64; 3],
    direction: [f64; 3],
    max_distance: f64,
    exclude: Option<BodyId>,
) -> Result<Option<f64>, PhysicsError> {
    let (ray, _) = closest(backend, origin, direction, max_distance, exclude, false)?;
    Ok(ray.distance())
}

pub(super) fn cast_hit(
    backend: &RapierBackend,
    origin: [f64; 3],
    direction: [f64; 3],
    max_distance: f64,
    exclude: Option<BodyId>,
) -> Result<Option<RayHit>, PhysicsError> {
    let (ray, collider) = closest(backend, origin, direction, max_distance, exclude, true)?;
    Ok(collider.map(|collider| RayHit {
        distance: ray.closest.expect("a met collider has a distance"),
        body: backend.owner_of(collider),
        part: ray.part(&collider_pose(backend, collider), collider),
    }))
}

fn closest(
    backend: &RapierBackend,
    origin: [f64; 3],
    direction: [f64; 3],
    max_distance: f64,
    exclude: Option<BodyId>,
    named: bool,
) -> Result<(SolidRay, Option<&Collider>), PhysicsError> {
    let mut ray = SolidRay::new(origin, direction, max_distance)?;
    let excluded = excluded_body(backend, exclude)?;
    // Candidate selection reads immutable ray geometry; the hit accumulator is independent.
    let beam = ray;
    let mut met = None;
    let mut include = |collider| {
        if excluded.is_none_or(|body| Collider::parent(collider) != Some(body)) {
            let order = ray.include_collider(backend, collider)?;
            if named && backend.takes_hit(order, collider, met) {
                met = Some(collider);
            }
        }
        Ok(())
    };
    let mut visit = |handle| {
        let body: &RigidBody = &backend.world.bodies[handle];
        include(&backend.world.colliders[body.colliders()[0]])
    };
    if let fleet_isolation::Dispatch::Active(fleet) = &backend.fleet_dispatch
        && let Some(result) = fleet.visit_ray_bodies(&beam, &backend.world, &mut visit)
    {
        result?;
    } else if let Some((index, offset)) = backend.translating_index()
        && let Some(bounds) = beam.moving_bounds(offset)
    {
        for i in index.tree.intersect_aabb(&bounds) {
            visit(index.entries[i as usize].1)?;
        }
    } else {
        for (_, collider) in backend.world.colliders.iter() {
            include(collider)?;
        }
    }
    Ok((ray, met))
}

#[cfg(test)]
#[path = "../tests/private/ray.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/fleet_rays.rs"]
mod fleet_tests;
