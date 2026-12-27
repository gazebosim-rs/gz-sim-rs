// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Joints made while the world runs, as a gripper makes one with what it holds.
use super::robot::RobotJoint;
use super::*;

impl RapierBackend {
    /// Fix `child` to `parent` where they are now. Forces pass between them and they no
    /// longer collide with each other, until [`DynamicBackend::remove_joint`] or a reset
    /// releases them. Unlike other joints, it may be made after the first step.
    ///
    /// Refused for fixed and kinematic bodies, parked articulations and links of a
    /// reduced-coordinate tree.
    pub fn weld(&mut self, parent: BodyId, child: BodyId) -> Result<JointId, PhysicsError> {
        let position = self
            .bodies
            .get(&child)
            .map(|entry| self.world.bodies[entry.0].position().translation)
            .ok_or(PhysicsError::MissingBody)?;
        if !self.is_dynamic(parent).ok_or(PhysicsError::MissingBody)? {
            return Err(PhysicsError::InvalidJoint);
        }
        let open = std::mem::replace(&mut self.joints.open, true);
        let id = self.add_robot_joint(Some(parent), child, position.to_array(), RobotJoint::Fixed);
        self.joints.open = open;
        let id = id?;
        let joint = self.joints.records.get_mut(&id).expect("inserted weld");
        joint.initial.temporary = true;
        self.refresh_contacts(child);
        self.release_welded_projection();
        self.rejoin_fleet();
        self.materialize_fleet();
        Ok(id)
    }

    /// Contacts of bodies at rest are kept as they are. Look at those of `id` anew, as a
    /// weld decides which there are.
    pub(super) fn refresh_contacts(&mut self, id: BodyId) {
        let world = &mut self.world;
        for &handle in world.bodies[self.bodies[&id].0].colliders() {
            let collider = &mut world.colliders[handle];
            let groups = collider.collision_groups();
            collider.set_collision_groups(InteractionGroups::none());
            collider.set_collision_groups(groups);
        }
    }

    /// Bodies in contact with `id` at the last step, in order of their ids.
    pub fn touching_bodies(&self, id: BodyId) -> Option<Vec<BodyId>> {
        let world = &self.world;
        let colliders = world.bodies[self.bodies.get(&id)?.0].colliders();
        let touching: Vec<_> = colliders
            .iter()
            .flat_map(|&own| world.narrow_phase.contact_pairs_with(own))
            .filter(|pair| pair.has_any_active_contact())
            .flat_map(|pair| [pair.collider1, pair.collider2])
            .filter(|collider| !colliders.contains(collider))
            .filter_map(|collider| world.colliders[collider].parent())
            .collect();
        if touching.is_empty() {
            return Some(Vec::new());
        }
        let bodies = self.bodies.iter();
        Some(
            bodies
                .filter(|(_, entry)| touching.contains(&entry.0))
                .map(|(&id, _)| id)
                .collect(),
        )
    }
}
