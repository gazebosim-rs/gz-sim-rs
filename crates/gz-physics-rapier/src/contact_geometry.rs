// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded read-only geometry from the existing native narrow phase.
use super::*;

/// A penetrating/touching native manifold point; no force estimate is invented.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactGeometry {
    /// Requested body, followed by its contacting public body.
    pub bodies: [BodyId; 2],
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
}

#[cfg(test)]
#[path = "../tests/private/contact_geometry.rs"]
mod tests;
