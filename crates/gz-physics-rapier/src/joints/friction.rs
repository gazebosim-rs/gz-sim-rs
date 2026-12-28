// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

impl Construction {
    /// Friction and a drive or spring on the same joint need a few passes to agree.
    /// After one alone, a joint that friction holds drifts towards what pushes it.
    pub(super) fn extra_iterations(self) -> usize {
        let friction = if self.friction == 0. { 0 } else { 4 };
        friction.max(self.additional_pgs_iterations.into())
    }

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
        let row = self
            .free_row()
            .motor_model(axis, MotorModel::AccelerationBased)
            // As for a servo, a zero gain makes the row rigid within its force.
            .motor_velocity(axis, 0., 0.)
            .motor_max_force(axis, self.friction);
        Some(world.insert_impulse_joint(parent, child, row))
    }
}

impl RapierBackend {
    /// Set the Coulomb friction of a revolute (N·m) or prismatic (N) robot joint,
    /// before the first step. It acts beside efforts, motors, springs and stops. Set
    /// it before adding another joint: reset adds rows in that order, and the solver's
    /// residual depends on it.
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
        let joint = self.joints.records.get(&id);
        let mut initial = joint.ok_or(PhysicsError::MissingJoint)?.initial;
        if !initial.robot
            || !matches!(initial.solver, Solver::Impulse)
            || initial.exact_lock
            || !matches!(
                initial.motion,
                JointMotion::Angular | JointMotion::Prismatic
            )
        {
            return Err(PhysicsError::InvalidJoint);
        }
        initial.friction = friction;
        let (parent, child) = self.joint_bodies(initial);
        let row = initial.insert_friction(&mut self.world, parent, child);
        let joint = self.joints.records.get_mut(&id).expect("checked joint");
        joint.initial = initial;
        self.world.bodies[child].set_additional_pgs_iterations(initial.extra_iterations());
        if let Some(old) = std::mem::replace(&mut joint.friction, row) {
            self.world.remove_impulse_joint(old);
        }
        Ok(())
    }
}
