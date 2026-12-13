// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded read-only geometry from the existing native narrow phase.
use super::*;

/// A penetrating/touching native manifold point; no force estimate is invented.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactGeometry {
    /// Requested body, followed by its contacting public body.
    pub bodies: [BodyId; 2],
    /// Collision parts in the same order: primitive zero or native compound child.
    pub parts: [u32; 2],
    /// Midpoint of the native surface anchors, expressed in world metres.
    pub position: [f64; 3],
    /// World-space unit normal in the direction of the reaction on bodies[0].
    pub normal: [f64; 3],
    /// Native narrow-phase penetration depth in metres.
    pub depth: f64,
}

impl RapierBackend {
    /// Observe the last native manifold without stepping, waking bodies, changing
    /// warm starts or retaining observation state. Positive-distance speculative
    /// points are omitted. Only finite primitive/public-body pairs are admitted.
    /// The caller bounds allocation; overflow returns an error, never truncates.
    pub fn contact_geometry(
        &self,
        body: BodyId,
        max_points: usize,
    ) -> Result<Vec<ContactGeometry>, PhysicsError> {
        if !self.bodies.contains_key(&body) {
            return Err(PhysicsError::MissingBody);
        }
        if max_points == 0 || max_points > 4096 {
            return Err(PhysicsError::InvalidValue);
        }
        let lookup = self.contact_body_lookup();
        let mut result = Vec::new();
        for pair in self.world.narrow_phase.contact_pairs() {
            // Removal retires ColliderSet records before the next narrow-phase
            // update discards its pair. This is stale history, not an unsupported
            // live counterpart; never index a retired collider handle.
            let (Some(one), Some(two)) = (
                self.world.colliders.get(pair.collider1),
                self.world.colliders.get(pair.collider2),
            ) else {
                continue;
            };
            let first = lookup(pair.collider1);
            let second = lookup(pair.collider2);
            if first != Some(body) && second != Some(body) {
                continue;
            }
            let (Some(a), Some(b)) = (first, second) else {
                return Err(PhysicsError::Unsupported {
                    engine: "rapier",
                    capability: "contact geometry requires two finite public bodies",
                });
            };
            if a == b || !pair.has_any_active_contact() {
                continue;
            }
            for collider in [one, two] {
                let shape = collider.shape();
                if !(shape.as_ball().is_some()
                    || shape.as_cuboid().is_some()
                    || shape.as_capsule().is_some()
                    || shape.as_cylinder().is_some())
                {
                    return Err(PhysicsError::Unsupported {
                        engine: "rapier",
                        capability: "finite primitive contact geometry",
                    });
                }
            }
            for manifold in pair.solver_manifolds() {
                let normal = if a == body {
                    -manifold.data.normal
                } else {
                    manifold.data.normal
                };
                for index in partition::solved_point_indices(manifold) {
                    let point = &manifold.points[index];
                    if !point.dist.is_finite() {
                        return Err(PhysicsError::InvalidValue);
                    }
                    if point.dist > 0.0 {
                        continue;
                    }
                    let p1 = one.position() * point.local_p1;
                    let p2 = two.position() * point.local_p2;
                    let position = (p1 + p2) * 0.5;
                    let row = ContactGeometry {
                        bodies: [body, if a == body { b } else { a }],
                        parts: [0, 0],
                        position: position.to_array(),
                        normal: normal.to_array(),
                        depth: -point.dist,
                    };
                    if !row
                        .position
                        .iter()
                        .chain(row.normal.iter())
                        .all(|v| v.is_finite())
                        || (normal.length_squared() - 1.0).abs() > 1e-12
                    {
                        return Err(PhysicsError::InvalidValue);
                    }
                    if result.len() == max_points {
                        return Err(PhysicsError::InvalidValue);
                    }
                    result.push(row);
                }
            }
        }
        result.sort_by(|a, b| {
            a.bodies
                .cmp(&b.bodies)
                .then_with(|| a.position[0].total_cmp(&b.position[0]))
                .then_with(|| a.position[1].total_cmp(&b.position[1]))
                .then_with(|| a.position[2].total_cmp(&b.position[2]))
                .then_with(|| a.depth.total_cmp(&b.depth))
        });
        Ok(result)
    }

    /// Observe one collision part without changing the native world. Primitive
    /// pairs retain `contact_geometry`'s solver-selected points. Compound pairs
    /// use the native per-child geometric manifolds, which survive solver
    /// clustering but do not identify solved forces or impulses. Only active
    /// pairs and finite touching/penetrating points are included.
    ///
    /// Each public body must own one finite primitive collider or one compound
    /// with at most two finite primitive children. Part zero denotes a primitive;
    /// compound indices are native child order. Other selected parts cannot
    /// consume the caller's point bound. Overflow is an error, never truncation.
    pub fn contact_geometry_for_part(
        &self,
        body: BodyId,
        part: u32,
        max_points: usize,
    ) -> Result<Vec<ContactGeometry>, PhysicsError> {
        let (selected_handle, selected) = self.contact_geometry_collider(body)?;
        if max_points == 0 || max_points > 4096 {
            return Err(PhysicsError::InvalidValue);
        }
        let (selected_count, _) = contact_part_domain(selected)?;
        if part as usize >= selected_count {
            return Err(PhysicsError::InvalidValue);
        }
        let mut result = Vec::new();
        for pair in self.world.narrow_phase.contact_pairs() {
            if pair.collider1 != selected_handle && pair.collider2 != selected_handle {
                continue;
            }
            // Old narrow-phase history can outlive a removed ColliderSet entry.
            let (Some(one), Some(two)) = (
                self.world.colliders.get(pair.collider1),
                self.world.colliders.get(pair.collider2),
            ) else {
                continue;
            };
            let public = |collider: &Collider| {
                let handle = collider.parent()?;
                self.bodies
                    .iter()
                    .find_map(|(&id, entry)| (entry.0 == handle).then_some(id))
            };
            let (Some(a), Some(b)) = (public(one), public(two)) else {
                return Err(PhysicsError::Unsupported {
                    engine: "rapier",
                    capability: "contact geometry requires two finite public bodies",
                });
            };
            if a == b || !pair.has_any_active_contact() {
                continue;
            }
            // No reverse-index allocation or retained observation cache is needed
            // for the selected body's pairs; native handle generations stay exact.
            self.contact_geometry_collider(a)?;
            self.contact_geometry_collider(b)?;
            let domains = [contact_part_domain(one)?, contact_part_domain(two)?];
            let compound = domains[0].1 || domains[1].1;
            let manifolds = if compound {
                pair.manifolds()
            } else {
                pair.solver_manifolds()
            };
            for manifold in manifolds {
                let indices = [manifold.subshape1, manifold.subshape2];
                for (index, domain) in indices.into_iter().zip(domains) {
                    if index as usize >= domain.0 {
                        return Err(PhysicsError::InvalidValue);
                    }
                }
                let forward = a == body;
                let parts = if forward {
                    indices
                } else {
                    [indices[1], indices[0]]
                };
                let (world_one, world_two) = if compound {
                    (
                        contact_part_world_pose(one, indices[0], manifold.subshape_pos1())?,
                        contact_part_world_pose(two, indices[1], manifold.subshape_pos2())?,
                    )
                } else {
                    (*one.position(), *two.position())
                };
                if parts[0] != part {
                    continue;
                }
                if !contact_pose_finite(&world_one) || !contact_pose_finite(&world_two) {
                    return Err(PhysicsError::InvalidValue);
                }
                let normal = if forward {
                    -manifold.data.normal
                } else {
                    manifold.data.normal
                };
                for index in 0..manifold.points.len() {
                    if !compound && !partition::solved_point_indices(manifold).any(|i| i == index) {
                        continue;
                    }
                    let point = &manifold.points[index];
                    if !point.dist.is_finite() {
                        return Err(PhysicsError::InvalidValue);
                    }
                    if point.dist > 0.0 {
                        continue;
                    }
                    let position = (world_one * point.local_p1 + world_two * point.local_p2) * 0.5;
                    let row = ContactGeometry {
                        bodies: [body, if forward { b } else { a }],
                        parts,
                        position: position.to_array(),
                        normal: normal.to_array(),
                        depth: -point.dist,
                    };
                    if !row
                        .position
                        .iter()
                        .chain(row.normal.iter())
                        .all(|v| v.is_finite())
                        || (normal.length_squared() - 1.0).abs() > 1e-12
                        || result.len() == max_points
                    {
                        return Err(PhysicsError::InvalidValue);
                    }
                    result.push(row);
                }
            }
        }
        result.sort_by(|a, b| {
            a.bodies
                .cmp(&b.bodies)
                .then_with(|| a.parts.cmp(&b.parts))
                .then_with(|| a.position[0].total_cmp(&b.position[0]))
                .then_with(|| a.position[1].total_cmp(&b.position[1]))
                .then_with(|| a.position[2].total_cmp(&b.position[2]))
                .then_with(|| a.depth.total_cmp(&b.depth))
        });
        Ok(result)
    }

    fn contact_geometry_collider(
        &self,
        body: BodyId,
    ) -> Result<(ColliderHandle, &Collider), PhysicsError> {
        let handle = self.bodies.get(&body).ok_or(PhysicsError::MissingBody)?.0;
        let native = self
            .world
            .bodies
            .get(handle)
            .ok_or(PhysicsError::InvalidValue)?;
        let [collider] = native.colliders() else {
            return Err(PhysicsError::Unsupported {
                engine: "rapier",
                capability: "one collider per contact geometry body",
            });
        };
        let native_collider = self
            .world
            .colliders
            .get(*collider)
            .ok_or(PhysicsError::InvalidValue)?;
        if native_collider.parent() != Some(handle) {
            return Err(PhysicsError::InvalidValue);
        }
        Ok((*collider, native_collider))
    }
}

fn contact_part_world_pose(
    collider: &Collider,
    index: u32,
    subshape: Option<&Pose>,
) -> Result<Pose, PhysicsError> {
    if let Some(compound) = collider.shape().as_compound() {
        let (expected, _) = compound
            .shapes()
            .get(index as usize)
            .ok_or(PhysicsError::InvalidValue)?;
        // Parry's Compound::map_part_at supplies Some even for identity children.
        // An absent/stale frame cannot silently move a witness to the link origin.
        let actual = subshape
            .filter(|actual| *actual == expected)
            .ok_or(PhysicsError::InvalidValue)?;
        Ok(*collider.position() * *actual)
    } else if index == 0 && subshape.is_none() {
        Ok(*collider.position())
    } else {
        Err(PhysicsError::InvalidValue)
    }
}

fn contact_pose_finite(pose: &Pose) -> bool {
    let rotation = pose.rotation.to_array();
    pose.translation.is_finite()
        && rotation.iter().all(|v| v.is_finite())
        && (rotation.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() <= 1e-12
}

fn contact_part_domain(collider: &Collider) -> Result<(usize, bool), PhysicsError> {
    if !contact_pose_finite(collider.position()) {
        return Err(PhysicsError::InvalidValue);
    }
    let shape = collider.shape();
    if let Some(compound) = shape.as_compound() {
        let children = compound.shapes();
        if !children.is_empty()
            && children.len() <= 2
            && children.iter().all(|(pose, child)| {
                contact_pose_finite(pose) && contact_primitive_finite(child.as_ref())
            })
        {
            return Ok((children.len(), true));
        }
    } else if contact_primitive_finite(shape) {
        return Ok((1, false));
    }
    Err(PhysicsError::Unsupported {
        engine: "rapier",
        capability: "contact geometry requires at most two finite primitive parts",
    })
}

fn contact_primitive_finite(shape: &dyn rapier3d_f64::parry::shape::Shape) -> bool {
    let supported = if let Some(ball) = shape.as_ball() {
        ball.radius.is_finite() && ball.radius > 0.0
    } else if let Some(cuboid) = shape.as_cuboid() {
        cuboid.half_extents.is_finite()
            && cuboid.half_extents.to_array().into_iter().all(|v| v > 0.0)
    } else if let Some(capsule) = shape.as_capsule() {
        capsule.radius.is_finite()
            && capsule.radius > 0.0
            && capsule.segment.a.is_finite()
            && capsule.segment.b.is_finite()
    } else if let Some(cylinder) = shape.as_cylinder() {
        cylinder.radius.is_finite()
            && cylinder.radius > 0.0
            && cylinder.half_height.is_finite()
            && cylinder.half_height > 0.0
    } else {
        false
    };
    if !supported {
        return false;
    }
    let sphere = shape.compute_local_bounding_sphere();
    sphere.center.is_finite()
        && sphere.radius.is_finite()
        && (sphere.radius * sphere.radius).is_finite()
}

#[cfg(test)]
#[path = "../tests/private/contact_geometry.rs"]
mod tests;
