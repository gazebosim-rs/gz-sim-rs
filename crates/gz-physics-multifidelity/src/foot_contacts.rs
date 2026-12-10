// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Optional foot contact policies on the ordinary local simulation clock.
use super::*;

pub(super) enum FootContacts {
    Robot {
        feet: Vec<BodyId>,
        plane: BodyId,
        calls: u32,
        last: u32,
    },
    Isolated {
        joint: JointId,
        plane: BodyId,
        last: Box<Option<RockingAnkleSequence>>,
    },
}

impl FootContacts {
    pub(super) fn reset(&mut self) {
        match self {
            Self::Robot { last, .. } => *last = 0,
            Self::Isolated { last, .. } => **last = None,
        }
    }

    pub(super) fn includes(&self, body: BodyId) -> bool {
        match self {
            Self::Robot { feet, plane, .. } => *plane == body || feet.contains(&body),
            Self::Isolated { .. } => true,
        }
    }

    pub(super) fn advance(
        &mut self,
        solver: &mut RapierBackend,
        dt: Duration,
    ) -> Result<(), PhysicsError> {
        match self {
            Self::Isolated { joint, plane, last } => {
                **last = Some(solver.step_rocking_sequence(*joint, *plane, dt)?);
            }
            Self::Robot {
                feet,
                plane,
                calls,
                last,
            } => {
                let mut approaching = false;
                for &foot in feet.iter() {
                    approaching |= solver.approaching_plane(foot, *plane, dt)?;
                }
                if approaching {
                    solver.step_landing_interval(dt, *calls)?;
                    *last = *calls;
                } else {
                    solver.step(dt)?;
                    *last = 1;
                }
            }
        }
        Ok(())
    }
}

impl MultiFidelityBackend {
    /// Register dynamic box feet and a fixed horizontal plane. During
    /// ordinary steps, subdivide the coupled world when an unloaded foot
    /// approaches the contact margin. Applied forces and motor commands
    /// span the same public tick. Reset keeps the policy and clears receipts.
    /// Select 2 to 64 calls. A refined tick needs at least one nanosecond
    /// per call. Approach is a grid selection estimate, so rapid motor-driven
    /// reversals can still land on the ordinary grid.
    /// The policy is local to this backend and is not a worker checkpoint.
    pub fn refine_foot_landings(
        &mut self,
        feet: &[BodyId],
        plane: BodyId,
        calls: u32,
    ) -> Result<(), PhysicsError> {
        if feet.is_empty() || !(2..=64).contains(&calls) {
            return Err(PhysicsError::InvalidValue);
        }
        // Reject incompatible clock owners before installing the policy.
        self.validate_contact_interval(
            Duration::from_nanos(calls.into()),
            calls,
            self.ordinary_contact_iterations(),
        )?;
        for (i, &foot) in feet.iter().enumerate() {
            if feet[..i].contains(&foot) {
                return Err(PhysicsError::InvalidValue);
            }
            self.solver
                .approaching_plane(foot, plane, Duration::ZERO)
                .map_err(engine_error)?;
        }
        self.feet = Some(Box::new(FootContacts::Robot {
            feet: feet.to_vec(),
            plane,
            calls,
            last: 0,
        }));
        Ok(())
    }

    /// Native calls in the last advancing ordinary robot tick, zero before
    /// the first such tick or when landing refinement is disabled.
    pub fn last_landing_substeps(&self) -> u32 {
        match self.feet.as_deref() {
            Some(FootContacts::Robot { last, .. }) => *last,
            _ => 0,
        }
    }

    /// Route ordinary steps through the isolated rocking solver. Each
    /// advancing step checks the two-link assumptions and fails atomically
    /// if any would be violated. Replaces any previous landing policy.
    pub fn track_rocking_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
    ) -> Result<(), PhysicsError> {
        self.solver
            .validate_rocking_ankle(joint, plane)
            .map_err(engine_error)?;
        self.feet = Some(Box::new(FootContacts::Isolated {
            joint,
            plane,
            last: Box::default(),
        }));
        Ok(())
    }

    /// Consume the most recent advancing rocking report, at most once.
    pub fn take_rocking_sequence(&mut self) -> Option<RockingAnkleSequence> {
        match self.feet.as_deref_mut() {
            Some(FootContacts::Isolated { last, .. }) => last.take(),
            _ => None,
        }
    }

    /// Stop monitoring local foot contacts and discard any unread report.
    pub fn clear_foot_contacts(&mut self) {
        self.feet = None;
    }
}
