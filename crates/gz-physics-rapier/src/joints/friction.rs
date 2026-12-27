// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

impl Construction {
    /// A brake to zero velocity whose force the friction bounds holds the joint
    /// until a load exceeds the friction, and then opposes its motion.
    pub(super) fn insert_friction(
        self,
        world: &mut PhysicsWorld,
        parent: RigidBodyHandle,
        child: RigidBodyHandle,
    ) -> Option<ImpulseJointHandle> {
        if self.friction == 0. {
            return None;
        }
        let axis = self.motor_axis();
        let row = GenericJointBuilder::new(JointAxesMask::empty())
            .local_frame1(self.frame1)
            .local_frame2(self.frame2)
            .contacts_enabled(false)
            .motor_model(axis, MotorModel::AccelerationBased)
            // As for a servo, a zero gain makes the row rigid within its force.
            .motor_velocity(axis, 0., 0.)
            .motor_max_force(axis, self.friction);
        Some(world.insert_impulse_joint(parent, child, row))
    }
}

impl RapierBackend {
    /// Set the Coulomb friction of a revolute (N·m) or prismatic (N) robot joint,
    /// before the first step. It acts beside efforts, motors, springs and stops.
    pub fn set_robot_joint_friction(
        &mut self,
        id: JointId,
        friction: f64,
    ) -> Result<(), PhysicsError> {
        if !self.joints.construction_open() {
            return Err(PhysicsError::JointConstructionClosed);
        }
        if !friction.is_finite() || friction < 0. {
            return Err(PhysicsError::InvalidValue);
        }
        let joint = self
            .joints
            .records
            .get_mut(&id)
            .ok_or(PhysicsError::MissingJoint)?;
        if !joint.initial.robot
            || !matches!(joint.handle, Handle::Impulse(_))
            || joint.initial.exact_lock
            || !matches!(
                joint.initial.motion,
                JointMotion::Angular | JointMotion::Prismatic
            )
        {
            return Err(PhysicsError::InvalidJoint);
        }
        if let Some(row) = joint.friction.take() {
            self.world.remove_impulse_joint(row);
        }
        joint.initial.friction = friction;
        let parent = joint.initial.parent.map_or_else(
            || self.joints.anchor.expect("world joint anchor"),
            |parent| self.bodies[&parent].0,
        );
        let child = self.bodies[&joint.initial.child].0;
        joint.friction = joint
            .initial
            .insert_friction(&mut self.world, parent, child);
        Ok(())
    }
}
