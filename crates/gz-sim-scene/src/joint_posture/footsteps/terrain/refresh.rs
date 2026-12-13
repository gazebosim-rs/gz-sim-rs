// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Resample the chosen footprint once near the top of the swing.
use super::*;
use crate::joint_posture::footsteps::recovery;

/// Live height of the chosen landing patch at the top of the swing, in world axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct TouchdownSurface {
    pub step_index: u16,
    /// Zero-based control interval. The reading precedes its physics solve.
    pub actuator_tick: u64,
    pub queried_x_m: f64,
    pub planned_z_m: f64,
    pub measured_z_m: f64,
}

#[derive(Clone)]
pub(super) struct LandingFootprint {
    pub(super) lane_y: f64,
    pub(super) sole: Sole,
    pub(super) reading: Option<TouchdownSurface>,
}

impl PostureController {
    /// Latest in-flight range measurement for the current placement, when enabled.
    pub fn touchdown_surface(&self) -> Option<&TouchdownSurface> {
        self.foothold.as_ref()?.footprint.as_ref()?.reading.as_ref()
    }
}

impl FootstepController {
    pub(in crate::joint_posture::footsteps) fn refresh_surface(
        &self,
        step: &mut SensedStep,
        backend: &PhysicsBackend,
        tick: u64,
    ) -> QueryResult<()> {
        // Sample on the first actuator tick at or beyond phase 3400 on any admitted clock.
        let apex = (3400 * self.step_ms).div_ceil(crate::joint_posture::footsteps::DEFAULT_STEP_MS);
        if tick != u64::from(step.decision.step_index) * self.step_ms + apex {
            return Ok(());
        }
        let x = step.command().chosen_x_m;
        let Some(footprint) = &mut step.footprint else {
            return Ok(());
        };
        let foot = self.foot_ids[step.decision.swing_foot];
        if recovery::foot_loaded(backend, foot, self.floor)? {
            return Ok(());
        }
        let native = backend
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or(PhysicsError::InvalidValue)?;
        let top = backend
            .state(foot)
            .ok_or(PhysicsError::MissingBody)?
            .position[2]
            + 0.15;
        let heights = footprint
            .sole
            .sample(DVec2::new(x, footprint.lane_y), &|p| {
                native.terrain_height_at(p.x, p.y, top, 0.4)
            })?;
        if heights.count != 27 {
            return Err(PhysicsError::InvalidValue);
        }
        footprint.reading = Some(TouchdownSurface {
            step_index: step.decision.step_index,
            actuator_tick: tick,
            queried_x_m: x,
            planned_z_m: step.decision.support_z_m,
            measured_z_m: heights.high,
        });
        Ok(())
    }
}
