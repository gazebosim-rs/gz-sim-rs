// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::collections::BTreeSet;

/// A passive spring and viscous damper on a physical joint coordinate.
/// Translational gains use N/m and N·s/m. Angular gains use N·m/rad and N·m·s/rad.
#[derive(Clone, Copy, Debug)]
pub struct RobotSpring {
    pub stiffness: f64,
    pub damping: f64,
    pub reference: f64,
}

impl RobotSpring {
    pub fn effort(self, state: JointState) -> f64 {
        self.stiffness * (self.reference - state.position) - self.damping * state.velocity
    }

    fn valid_gains(self) -> bool {
        self.reference.is_finite()
            && self.stiffness.is_finite()
            && self.damping.is_finite()
            && self.stiffness >= 0.
            && self.damping >= 0.
            && (self.stiffness > 0. || self.damping > 0.)
    }

    pub(super) fn admissible_continuous(self) -> bool {
        self.valid_gains() && (self.stiffness * self.reference).is_finite()
    }

    /// Implicit spring torque k*(reference-q) - (d+h*k)*omega_next.
    /// A velocity row retains whole turns and applies torque on the physical axis.
    pub(super) fn angular_response(self, position: f64, dt: f64) -> (f64, f64) {
        let rate = if self.stiffness == 0. {
            0.
        } else {
            (self.reference - position) / (dt + self.damping / self.stiffness)
        };
        (rate, self.damping + self.stiffness * dt)
    }

    fn admissible(self, joint: RobotJoint) -> bool {
        let angular = match joint {
            RobotJoint::Screw { .. } => return self.admissible_continuous(),
            RobotJoint::Prismatic { .. } => false,
            // Native angular spring position is a wrapped angle. A nonzero
            // spring needs its full physical range on a single angular chart.
            RobotJoint::Revolute { limits, .. } => {
                if self.stiffness != 0.
                    && !limits.is_some_and(|[lo, hi]| {
                        [lo, hi].into_iter().all(|q| {
                            q.abs() < std::f64::consts::PI
                                && (q - self.reference).abs() < std::f64::consts::PI
                        })
                    })
                {
                    return false;
                }
                true
            }
            _ => return false,
        };
        self.valid_gains()
            && (!angular || self.stiffness == 0. || self.reference.abs() < std::f64::consts::PI)
    }
}

impl Construction {
    /// A row that constrains nothing yet, on the joint's frames.
    pub(super) fn free_row(self) -> GenericJointBuilder {
        GenericJointBuilder::new(JointAxesMask::empty())
            .local_frame1(self.frame1)
            .local_frame2(self.frame2)
            .contacts_enabled(false)
    }

    pub(super) fn insert_spring(
        self,
        world: &mut PhysicsWorld,
        parent: RigidBodyHandle,
        child: RigidBodyHandle,
    ) -> Option<ImpulseJointHandle> {
        let spring = self.spring?;
        let axis = self.motor_axis();
        let row = self
            .free_row()
            .motor_model(axis, MotorModel::ForceBased)
            .motor_position(axis, spring.reference, spring.stiffness, spring.damping);
        Some(world.insert_impulse_joint(parent, child, row))
    }
}

impl RapierBackend {
    /// The solver passes that chains of damped or driven joints need to agree within a
    /// step.
    pub(crate) fn pace_joints(&mut self, dt: f64) {
        if self.joints.paced.replace(dt) == Some(dt) {
            return;
        }
        self.pace_damped_joints(dt);
        self.pace_driven_joints(dt);
    }

    fn set_passes(&mut self, joint: JointId, passes: f64) {
        let child = self.joints.records[&joint].initial.child;
        let child = &mut self.world.bodies[self.bodies[&child].0];
        let passes = passes.min(128.) as usize;
        if passes > child.additional_pgs_iterations() {
            child.set_additional_pgs_iterations(passes);
        }
    }

    /// More passes for a longer chain of links and for a longer step. Fitted to horizontal
    /// arms of 3, 6 and 12 equal links at 1, 4 and 10 ms, all or two of whose joints are
    /// driven: with too few, an arm sinks away from its targets, whatever its motors'
    /// strength.
    fn pace_driven_joints(&mut self, dt: f64) {
        if self.joints.driven.is_empty() {
            return;
        }
        let mut parents = BTreeMap::new();
        let mut children = BTreeMap::<BodyId, Vec<BodyId>>::new();
        for joint in self.joints.records.values() {
            if let Some(parent) = joint.initial.parent {
                parents.insert(joint.initial.child, parent);
                children
                    .entry(parent)
                    .or_default()
                    .push(joint.initial.child);
            }
        }
        for id in self.joints.driven.clone() {
            let joint = self.joints.records[&id].initial;
            // A loop of joints has no end.
            let above = std::iter::successors(joint.parent, |body| parents.get(body).copied())
                .take(parents.len() + 1)
                .count();
            let mut below = 0;
            let mut level = BTreeSet::from([joint.child]);
            let mut seen = level.clone();
            while !level.is_empty() {
                below += 1;
                level = level
                    .iter()
                    .flat_map(|body| children.get(body).into_iter().flatten().copied())
                    .filter(|body| seen.insert(*body))
                    .collect();
            }
            let links = (above + below) as f64;
            self.set_passes(id, 9. * links * links * dt.sqrt());
        }
    }

    /// More passes for a longer step and for lighter links. Fitted to arms of three and
    /// six hinges at steps up to 4 ms, whose angles stay within a few milliradians.
    fn pace_damped_joints(&mut self, dt: f64) {
        for (id, joint) in self.joints.records.clone() {
            let initial = joint.initial;
            let Some(spring) = initial.spring else {
                continue;
            };
            let inverse = |id: BodyId, frame: Pose| {
                let mass = &self.world.bodies[self.bodies[&id].0]
                    .mass_properties()
                    .local_mprops;
                if matches!(initial.motion, JointMotion::Prismatic) {
                    return mass.inv_mass;
                }
                let axis =
                    mass.principal_inertia_local_frame.inverse() * (frame.rotation * Vector::X);
                (axis * axis).dot(mass.inv_principal_inertia)
            };
            let inverse = inverse(initial.child, initial.frame2)
                + initial.parent.map_or(0., |id| inverse(id, initial.frame1));
            self.set_passes(id, 8. * (spring.damping * inverse * dt).sqrt());
        }
    }

    pub(super) fn joint_bodies(&self, joint: Construction) -> (RigidBodyHandle, RigidBodyHandle) {
        let parent = joint.parent.map_or_else(
            || self.joints.anchor.expect("world joint anchor"),
            |parent| self.bodies[&parent].0,
        );
        (parent, self.bodies[&joint.child].0)
    }

    /// Installs an independent passive constraint row. Active efforts and motors
    /// remain independently bounded and can be replaced without clearing it.
    pub fn add_robot_joint_with_spring(
        &mut self,
        parent: Option<BodyId>,
        child: BodyId,
        anchor: [f64; 3],
        joint: RobotJoint,
        spring: RobotSpring,
    ) -> Result<JointId, PhysicsError> {
        if !spring.admissible(joint) {
            return Err(PhysicsError::InvalidValue);
        }
        let id = self.add_robot_joint(parent, child, anchor, joint)?;
        let record = self.joints.records.get_mut(&id).expect("new robot joint");
        record.initial.spring = Some(spring);
        let initial = record.initial;
        let (parent, child) = self.joint_bodies(initial);
        let row = initial.insert_spring(&mut self.world, parent, child);
        self.joints
            .records
            .get_mut(&id)
            .expect("new robot joint")
            .spring = row;
        Ok(id)
    }
}
