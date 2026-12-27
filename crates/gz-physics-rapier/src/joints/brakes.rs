// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

impl Construction {
    /// A brake and a drive or spring on the same joint need a few passes to agree.
    /// After one alone, a joint that friction holds drifts towards what pushes it,
    /// and one at its speed limit lags the limit.
    pub(super) fn extra_iterations(self) -> usize {
        let brakes = if self.speed_limit.is_some() {
            8
        } else if self.friction != 0. {
            4
        } else {
            0
        };
        brakes.max(self.additional_pgs_iterations.into())
    }

    /// Rows that only slow the joint: friction, and a limit on its speed. A limit of
    /// zero holds it where it is.
    pub(super) fn insert_brakes(
        self,
        world: &mut PhysicsWorld,
        parent: RigidBodyHandle,
        child: RigidBodyHandle,
    ) -> [Option<ImpulseJointHandle>; 2] {
        let axis = self.motor_axis();
        // Without a bias to correct it, the solver's residual would creep under a load.
        if self.speed_limit == Some(0.) {
            let lock = self.free_row().locked_axes(axis.into());
            return [Some(world.insert_impulse_joint(parent, child, lock)), None];
        }
        let mut insert = |max_force, dead_band| {
            let mut row = self
                .free_row()
                .motor_model(axis, MotorModel::AccelerationBased)
                // As for a servo, a zero gain makes the row rigid within its force.
                .motor_velocity(axis, 0., 0.)
                .motor_max_force(axis, max_force)
                .build();
            row.motors[axis as usize].dead_band = dead_band;
            world.insert_impulse_joint(parent, child, row)
        };
        [
            // Within its force, friction holds the joint until a load exceeds it.
            (self.friction != 0.).then(|| insert(self.friction, 0.)),
            self.speed_limit.map(|limit| insert(f64::MAX, limit)),
        ]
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
        if !friction.is_finite() || friction < 0. {
            return Err(PhysicsError::InvalidValue);
        }
        self.replace_brakes(id, |joint| joint.friction = friction)
    }

    /// Limit the speed of a revolute (rad/s) or prismatic (m/s) robot joint, whatever
    /// drives it. A limit of zero locks the joint. The solver's residual lets heavily
    /// loaded chains exceed a limit, more so with a longer step. Set it as
    /// [`Self::set_robot_joint_friction`].
    pub fn set_robot_joint_speed_limit(
        &mut self,
        id: JointId,
        limit: Option<f64>,
    ) -> Result<(), PhysicsError> {
        if limit.is_some_and(|limit| !limit.is_finite() || limit < 0.) {
            return Err(PhysicsError::InvalidValue);
        }
        self.replace_brakes(id, |joint| joint.speed_limit = limit)
    }

    /// Limit what the efforts of a step apply together to a revolute (N·m) or prismatic
    /// (N) robot joint. Set it before the first step. Motors have limits of their own,
    /// and springs, friction, stops and the speed limit are not efforts.
    pub fn set_robot_joint_effort_limit(
        &mut self,
        id: JointId,
        limit: f64,
    ) -> Result<(), PhysicsError> {
        if limit.is_nan() || limit < 0. {
            return Err(PhysicsError::InvalidValue);
        }
        self.robot_axis(id)?;
        let joint = self.joints.records.get_mut(&id).expect("checked joint");
        joint.initial.effort_limit = limit;
        Ok(())
    }

    fn replace_brakes(
        &mut self,
        id: JointId,
        edit: impl FnOnce(&mut Construction),
    ) -> Result<(), PhysicsError> {
        let mut initial = self.robot_axis(id)?;
        edit(&mut initial);
        let (parent, child) = self.joint_bodies(initial);
        let joint = self.joints.records.get_mut(&id).expect("checked joint");
        // Removing a row moves the last one into its place. Remove the old ones first,
        // or the order differs from the one that reset gives them.
        for old in std::mem::take(&mut joint.brakes).into_iter().flatten() {
            self.world.remove_impulse_joint(old);
        }
        joint.brakes = initial.insert_brakes(&mut self.world, parent, child);
        joint.initial = initial;
        self.world.bodies[child].set_additional_pgs_iterations(initial.extra_iterations());
        Ok(())
    }

    /// A robot joint with one free coordinate, while its construction is open.
    fn robot_axis(&self, id: JointId) -> Result<Construction, PhysicsError> {
        if !self.joints.construction_open() {
            return Err(PhysicsError::JointConstructionClosed);
        }
        let joint = self.joints.records.get(&id);
        let initial = joint.ok_or(PhysicsError::MissingJoint)?.initial;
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
        Ok(initial)
    }
}
