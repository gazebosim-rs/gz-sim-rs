// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Read the published motion components of a live world in aligned, borrowed slices.
use crate::{LocalPose, Velocity, WorldPose};
use bevy_ecs::prelude::*;
use gz_sim_core::EntityId;
use std::slice;

type Poses = (
    Entity,
    &'static EntityId,
    &'static WorldPose,
    &'static LocalPose,
);

/// A reader bound to the world used to construct it. Read at the boundary at
/// which the corresponding Bevy queries would be observed. It caches query
/// metadata only, so edits, removals, and newly created archetypes are visible
/// on the next visit. As with ordinary Bevy query states, configure default
/// entity filters before construction. Component values retain their original
/// f64 precision.
pub struct MotionColumns {
    poses: QueryState<Poses>,
    velocities: QueryState<(Entity, &'static Velocity)>,
}

impl MotionColumns {
    pub fn new(world: &mut World) -> Self {
        Self {
            poses: world.query(),
            velocities: world.query(),
        }
    }

    /// Visit entities with a public ID and both poses. All four slices in a
    /// call have the same row order and length. Use identities to join rows
    /// across visits. A sparse default query filter can yield single-row slices.
    pub fn visit_poses(
        &mut self,
        world: &World,
        mut visit: impl FnMut(&[Entity], &[EntityId], &[WorldPose], &[LocalPose]),
    ) {
        if let Ok(chunks) = self.poses.contiguous_iter(world) {
            for (entities, ids, absolute, local) in chunks {
                visit(entities, ids, absolute, local);
            }
        } else {
            for (entity, id, absolute, local) in self.poses.iter(world) {
                visit(
                    slice::from_ref(&entity),
                    slice::from_ref(id),
                    slice::from_ref(absolute),
                    slice::from_ref(local),
                );
            }
        }
    }

    /// Visit every visible velocity, including velocities on entities without
    /// poses or public IDs. Use the Bevy entity to join it to a pose row.
    pub fn visit_velocities(
        &mut self,
        world: &World,
        mut visit: impl FnMut(&[Entity], &[Velocity]),
    ) {
        if let Ok(chunks) = self.velocities.contiguous_iter(world) {
            for (entities, velocities) in chunks {
                visit(entities, velocities);
            }
        } else {
            for (entity, velocity) in self.velocities.iter(world) {
                visit(slice::from_ref(&entity), slice::from_ref(velocity));
            }
        }
    }
}
