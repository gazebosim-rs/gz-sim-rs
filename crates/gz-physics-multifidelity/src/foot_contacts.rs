// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Optional foot contact policies on the ordinary local simulation clock.
use super::*;

pub(super) enum Ground {
    Plane(BodyId),
    Terrain(Vec<BodyId>),
}
impl Ground {
    fn includes(&self, id: BodyId) -> bool {
        match self {
            Self::Plane(plane) => *plane == id,
            Self::Terrain(decks) => decks.contains(&id),
        }
    }

    fn approaching(
        &self,
        solver: &RapierBackend,
        foot: BodyId,
        dt: Duration,
    ) -> Result<bool, PhysicsError> {
        match self {
            Self::Plane(plane) => solver.approaching_plane(foot, *plane, dt),
            Self::Terrain(decks) => {
                let mut approaching = false;
                for &deck in decks {
                    approaching |= solver.approaching_terrain(foot, deck, dt)?;
                }
                Ok(approaching)
            }
        }
    }
}

pub(super) enum FootContacts {
    Robot {
        feet: Vec<BodyId>,
        ground: Ground,
        calls: u32,
        last: u32,
        reactions: Option<Vec<FootGroundImpulse>>,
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
            Self::Robot {
                last, reactions, ..
            } => {
                *last = 0;
                if let Some(rows) = reactions {
                    for row in rows {
                        row.normal_ns = [0.; 3];
                        row.friction_ns = [0.; 3];
                    }
                }
            }
            Self::Isolated { last, .. } => **last = None,
        }
    }

    pub(super) fn includes(&self, body: BodyId) -> bool {
        match self {
            Self::Robot { feet, ground, .. } => ground.includes(body) || feet.contains(&body),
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
                ground,
                calls,
                last,
                reactions,
            } => {
                let mut approaching = false;
                for &foot in feet.iter() {
                    approaching |= ground.approaching(solver, foot, dt)?;
                }
                let grid = if approaching { *calls } else { 1 };
                if let Some(rows) = reactions {
                    solver.step_recording_foot_reactions(dt, grid, rows)?;
                } else if approaching {
                    solver.step_landing_interval(dt, grid)?;
                } else {
                    solver.step(dt)?;
                }
                *last = grid;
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
        self.register_feet(feet, Ground::Plane(plane), calls)
    }

    /// Refine foot contact with fixed, oriented boxes on the ordinary local
    /// clock. Each foot and each support must have a single centered box.
    /// Registration replaces the previous policy only after validating all
    /// pairs. Removing a registered body disables the policy.
    pub fn refine_terrain_landings(
        &mut self,
        feet: &[BodyId],
        supports: &[BodyId],
        calls: u32,
    ) -> Result<(), PhysicsError> {
        if supports.is_empty()
            || supports
                .iter()
                .enumerate()
                .any(|(i, id)| supports[..i].contains(id))
        {
            return Err(PhysicsError::InvalidValue);
        }
        self.register_feet(feet, Ground::Terrain(supports.to_vec()), calls)
    }

    fn register_feet(
        &mut self,
        feet: &[BodyId],
        ground: Ground,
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
            ground
                .approaching(&self.solver, foot, Duration::ZERO)
                .map_err(engine_error)?;
        }
        self.feet = Some(Box::new(FootContacts::Robot {
            feet: feet.to_vec(),
            ground,
            calls,
            last: 0,
            reactions: None,
        }));
        Ok(())
    }

    /// Enable per-support impulse measurements for the registered robot landing
    /// policy. Recording starts with the next solve. Reset clears the readings;
    /// replacing or removing the policy drops the recorder.
    pub fn set_record_foot_reactions(&mut self, enabled: bool) -> Result<(), PhysicsError> {
        let Some(FootContacts::Robot {
            feet,
            ground,
            reactions,
            ..
        }) = self.feet.as_deref_mut()
        else {
            return Err(PhysicsError::InvalidValue);
        };
        if !enabled {
            *reactions = None;
        } else if reactions.is_none() {
            let supports = match ground {
                Ground::Plane(id) => std::slice::from_ref(id),
                Ground::Terrain(decks) => decks.as_slice(),
            };
            *reactions = Some(
                feet.iter()
                    .flat_map(|&foot| {
                        supports.iter().map(move |&support| FootGroundImpulse {
                            foot,
                            support,
                            normal_ns: [0.; 3],
                            friction_ns: [0.; 3],
                        })
                    })
                    .collect(),
            );
        }
        Ok(())
    }

    /// World-space linear impulses on the feet for the latest public tick.
    /// Rows follow the registered foot and support order, including zero-load pairs.
    pub fn foot_reactions(&self) -> Option<&[FootGroundImpulse]> {
        match self.feet.as_deref()? {
            FootContacts::Robot { reactions, .. } => reactions.as_deref(),
            FootContacts::Isolated { .. } => None,
        }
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

impl MultiFidelityBackend {
    /// Set the natural frequency of fixed contacts. The default is 60 Hz.
    pub fn set_static_contact_frequency_hz(&mut self, hz: f64) -> Result<(), PhysicsError> {
        self.solver
            .set_static_contact_frequency_hz(hz)
            .map_err(engine_error)
    }

    /// Return the signed gap and relative velocity of finite box witnesses.
    pub fn terrain_contact(
        &self,
        foot: BodyId,
        support: BodyId,
        distance_m: f64,
    ) -> Result<Option<TerrainContact>, PhysicsError> {
        self.solver
            .terrain_contact(foot, support, distance_m)
            .map_err(engine_error)
    }
}
