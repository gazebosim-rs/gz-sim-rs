// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Joints made while the world runs, as a gripper makes one with what it holds.
use super::robot::RobotJoint;
use super::*;
use rapier3d_f64::parry::query::distance;

/// Bodies at most this far apart (m) touch. Contacts settle with a gap or an overlap.
const TOUCH: f64 = 1e-4;

impl RapierBackend {
    /// Fix `child` to `parent` where they are now. Forces pass between them and they no
    /// longer collide with each other, until [`DynamicBackend::remove_joint`] or a reset
    /// releases them. Unlike other joints, it may be made after the first step.
    ///
    /// It gives under a heavy load on a long lever, as [`RobotJoint::Fixed`] does.
    /// Refused for fixed and kinematic bodies and links of a reduced-coordinate tree.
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
        // Rapier keeps the contacts of bodies that hardly move, also between bodies that
        // a new joint forbids to collide, unless their colliders change.
        let world = &mut self.world;
        for &handle in world.bodies[self.bodies[&child].0].colliders() {
            crate::articulation_support::refresh_contact_rows(&mut world.colliders[handle]);
        }
        self.release_welded_projection();
        self.rejoin_fleet();
        self.materialize_fleet();
        Ok(id)
    }

    /// The joint that [`Self::weld`] made between two bodies, in either order.
    pub fn weld_between(&self, a: BodyId, b: BodyId) -> Option<JointId> {
        self.joints.records.iter().find_map(|(&id, joint)| {
            let joint = joint.initial;
            let bodies = [joint.parent, Some(joint.child)];
            (joint.temporary && (bodies == [Some(a), Some(b)] || bodies == [Some(b), Some(a)]))
                .then_some(id)
        })
    }

    /// Bodies that touch `id` where the last step left them, in order of their ids.
    pub fn touching_bodies(&self, id: BodyId) -> Option<Vec<BodyId>> {
        let world = &self.world;
        let colliders = world.bodies[self.bodies.get(&id)?.0].colliders();
        let mut touching: Vec<_> = colliders
            .iter()
            .flat_map(|&own| world.narrow_phase.contact_pairs_with(own))
            .filter(|pair| pair.has_any_active_contact())
            .filter(|pair| {
                // An active contact may still be apart: the solver foresees them.
                let [a, b] = [pair.collider1, pair.collider2].map(|c| &world.colliders[c]);
                distance(a.position(), a.shape(), b.position(), b.shape())
                    .is_ok_and(|gap| gap.distance <= TOUCH)
            })
            .flat_map(|pair| [pair.collider1, pair.collider2])
            .filter(|collider| !colliders.contains(collider))
            .filter_map(|collider| self.owner_of(&world.colliders[collider]))
            .collect();
        touching.sort_unstable();
        touching.dedup();
        Some(touching)
    }
}
