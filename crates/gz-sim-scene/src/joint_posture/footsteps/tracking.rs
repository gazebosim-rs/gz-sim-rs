// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Close the sagittal position loop on the committed pose of the descending foot.
use super::{FootstepController, PostureController, SensedStep, recovery, trajectory};
use glam::{DQuat, DVec3};
use gz_physics::{BodyState, PhysicsBackend, PhysicsError};
use serde::Serialize;

/// Measurements used to set the swing-leg motor references on the latest actuator tick.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct TouchdownTracking {
    pub step_index: u16,
    pub swing_foot: usize,
    pub chosen_x_m: f64,
    pub foot_x_m: f64,
    pub foot_velocity_x_m_s: f64,
    /// Signed horizontal adjustment in the sagittal plane, in metres.
    pub correction_m: f64,
}

impl TouchdownTracking {
    /// Maximum additional horizontal swing-leg reach in metres.
    pub const MAX_CORRECTION_M: f64 = 0.050;
}

/// Change to the swing leg's vertical motor reference on the latest actuator tick.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct SoftTouchdown {
    pub step_index: u16,
    pub swing_foot: usize,
    /// Signed change from the original sensed trajectory in metres. Positive raises the foot.
    pub height_adjustment_m: f64,
}

#[derive(Clone, Default)]
pub(super) struct StepTracking {
    pub(super) components: Option<[bool; 2]>,
    enabled: bool,
    soft_enabled: Option<bool>,
    soft: Option<SoftTouchdown>,
    last: Option<TouchdownTracking>,
    landed: bool,
    finished: bool,
}

impl StepTracking {
    pub(super) fn configured(track: bool) -> Self {
        Self {
            enabled: track,
            ..Default::default()
        }
    }
}

impl PostureController {
    /// Signed vertical adjustment while the tracked swing uses the softer descent.
    pub fn soft_touchdown(&self) -> Option<&SoftTouchdown> {
        self.foothold.as_ref()?.tracking.soft.as_ref()
    }

    pub fn touchdown_tracking(&self) -> Option<&TouchdownTracking> {
        self.foothold.as_ref()?.tracking.last.as_ref()
    }

    fn current_step(&mut self, step_index: u16) -> Result<&mut SensedStep, PhysicsError> {
        self.foothold
            .as_mut()
            .filter(|s| s.decision.step_index == step_index && !s.tracking.finished)
            .ok_or(PhysicsError::InvalidValue)
    }

    /// Select which sensed commands reach the actuators for one matched-state experiment.
    /// The observed terrain decision remains available unchanged from `foothold_decision`.
    pub fn set_foothold_probe_components(
        &mut self,
        step_index: u16,
        horizontal: bool,
        vertical: bool,
    ) -> Result<(), PhysicsError> {
        self.current_step(step_index)?.tracking.components = Some([horizontal, vertical]);
        Ok(())
    }

    /// Override the softer descent for one sensed step of the tracked walking controller.
    pub fn set_soft_touchdown_for_step(
        &mut self,
        step_index: u16,
        enabled: bool,
    ) -> Result<(), PhysicsError> {
        let step = self.current_step(step_index)?;
        if enabled && !step.tracking.enabled {
            return Err(PhysicsError::InvalidValue);
        }
        step.tracking.soft_enabled = Some(enabled);
        Ok(())
    }

    /// Enable or disable touchdown feedback for the current sensed placement only.
    pub fn set_touchdown_tracking_for_step(
        &mut self,
        step_index: u16,
        enabled: bool,
    ) -> Result<(), PhysicsError> {
        self.current_step(step_index)?.tracking.enabled = enabled;
        Ok(())
    }
}

fn origin_velocity(state: &BodyState, local_com: DVec3) -> DVec3 {
    let r = DQuat::from_array(state.orientation) * local_com;
    DVec3::from(state.velocity) - DVec3::from(state.angular_velocity).cross(r)
}

impl FootstepController {
    pub(super) fn track_landing(
        &self,
        target: &mut trajectory::Target,
        step: &mut SensedStep,
        be: &PhysicsBackend,
        recovering: bool,
    ) -> Result<(), PhysicsError> {
        step.tracking.last = None;
        step.tracking.finished = target.phase >= super::DEFAULT_STEP_MS as f64;
        step.tracking.soft = None;
        let tracking = step.tracking.enabled;
        let soft = tracking && step.tracking.soft_enabled.unwrap_or(self.soft_touchdown);
        if soft && !recovering && (3400.0..4880.0).contains(&target.phase) {
            let d = step.swing_command(target.phase);
            // Transfer more of the descent to the unloaded part of the swing.
            // Both cosine profiles have zero slope at the apex and at their endpoint.
            // Keep following the same vertical reference across the first ground load.
            // abruptly restoring the longer trajectory would pull the leg back up.
            let height = d.takeoff_z_m + d.lift_height_m - d.support_z_m;
            let original = 1. - trajectory::ramp(target.phase, 4030, 4880);
            let eased = 1. - trajectory::ramp(target.phase, 3400, 4730);
            let dz = height * (eased - original);
            if dz != 0. {
                target.adjust_swing_reach(0., dz);
                step.tracking.soft = Some(SoftTouchdown {
                    step_index: step.decision.step_index,
                    swing_foot: target.swing_foot,
                    height_adjustment_m: dz,
                });
            }
        }
        if !tracking || !(3800.0..5500.0).contains(&target.phase) || step.tracking.landed {
            return Ok(());
        }
        let side = target.swing_foot;
        let id = self.foot_ids[side];
        if recovery::foot_loaded(be, id, self.floor)? {
            step.tracking.landed = true;
            return Ok(());
        }
        // An early recovery landing owns the complete swing-leg target.
        if recovering {
            return Ok(());
        }
        let state = be.state(id).ok_or(PhysicsError::MissingBody)?;
        let x = state.position[0];
        let vx = origin_velocity(&state, self.support.foot_local_com(side)).x;
        let chosen = step.command().chosen_x_m;
        // Project world X onto the foot's forward heading. Current translation and
        // velocity are measured at the link origin (the centered collision box).
        let forward = DQuat::from_array(state.orientation) * DVec3::X;
        let projection = forward.truncate().normalize_or_zero().x;
        let weight = trajectory::ramp(target.phase, 3800, 4200);
        // The earlier descent shortens the time available to acquire the foothold.
        // Keep the same reach cap while closing the horizontal error more promptly.
        let (kp, kd) = if soft { (28., 0.25) } else { (8., 0.30) };
        let correction = (kp * (chosen - x) - kd * vx).clamp(
            -TouchdownTracking::MAX_CORRECTION_M,
            TouchdownTracking::MAX_CORRECTION_M,
        ) * weight
            * projection;
        target.adjust_swing_reach(correction, 0.);
        step.tracking.last = Some(TouchdownTracking {
            step_index: step.decision.step_index,
            swing_foot: side,
            chosen_x_m: chosen,
            foot_x_m: x,
            foot_velocity_x_m_s: vx,
            correction_m: correction,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn velocity_tracks_the_collision_center_with_a_rotated_offset_inertia() {
        let state = BodyState {
            orientation: DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2).to_array(),
            position: [4., 3., 2.],
            velocity: [0.3, -0.1, 0.],
            angular_velocity: [0., 0., 2.],
        };
        let v = origin_velocity(&state, DVec3::X * 0.04);
        assert!((v - DVec3::new(0.38, -0.1, 0.)).length() < 1e-12);
    }
}
