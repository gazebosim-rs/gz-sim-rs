// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Support-leg motor feedback during the step that follows a partial rebound.
use super::{FootstepController, PostureController, RISE_MS, SensedStep, trajectory};
use glam::{DQuat, DVec3};
use gz_physics::{PhysicsBackend, PhysicsError};
use gz_physics_multifidelity::MultiFidelityBackend;
use serde::Serialize;

/// Bracing-leg motor changes measured on the last 1 ms control interval.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct WalkingSupportAdjustment {
    pub step_index: u16,
    pub bracing_foot: usize,
    /// Positive shortens the bracing leg, in metres.
    pub leg_shortening_m: f64,
    /// Requested signed offset before the joint stop is applied.
    pub ankle_roll_reference_rad: f64,
    /// Signed difference between the clamped motor reference and its base.
    pub ankle_roll_adjustment_rad: f64,
    pub base_ankle_roll_rad: f64,
    pub ankle_roll_bounds_rad: [f64; 2],
    /// World up expressed in the bracing sole's local coordinates.
    pub bracing_up_local: [f64; 3],
    pub bracing_roll_rate_rad_s: f64,
}

impl PostureController {
    pub fn walking_support_adjustment(&self) -> Option<WalkingSupportAdjustment> {
        self.foothold.as_ref()?.tracking.walking_support
    }
}

fn shortening(age: u64, landing_ns: f64, brace_ns: f64, weight_ns: f64) -> f64 {
    // Require both contacts. The falling leg begins taking load while the
    // bracing leg is still compressed, so let the bracing knee yield briefly.
    let landing = (landing_ns / weight_ns).clamp(0., 1.);
    let brace = (brace_ns / weight_ns).clamp(0., 1.);
    let sharing = landing.sqrt() * brace;
    0.00025 * sharing * (1. - trajectory::ramp(age as f64, RISE_MS / 2, RISE_MS))
}

fn roll_offset(up: DVec3, rate: f64, phase: f64) -> f64 {
    // The gait calls for a level sole. Predict roll one motor rise ahead, then
    // correct a tenth of the error as the other foot descends and takes weight.
    let envelope = trajectory::ramp(phase, 4100, 4400) * (1. - trajectory::ramp(phase, 6000, 7000));
    level_sole_offset(up, rate) * envelope
}

pub(super) fn level_sole_offset(up: DVec3, rate: f64) -> f64 {
    let roll = up.y.atan2(up.z);
    (-(0.1 * roll + 0.1 * 0.022 * rate)).clamp(-0.020, 0.020)
}

impl FootstepController {
    pub(in crate::joint_posture::footsteps) fn brace_walking_transfer(
        &self,
        target: &mut trajectory::Target,
        step: &mut SensedStep,
        be: &PhysicsBackend,
        tick: u64,
        recovering: bool,
        weight_ns: f64,
    ) -> Result<(), PhysicsError> {
        step.tracking.walking_support = None;
        if recovering
            || !step.tracking.enabled
            || !step
                .tracking
                .following_transfer()
                .is_some_and(|g| g.walking_partial)
        {
            return Ok(());
        }
        let brace = 1 - target.swing_foot;
        let mut lift = 0.;
        if let Some(plant) = step.tracking.plant {
            let age = tick - plant.touchdown_tick + 1;
            if age < RISE_MS {
                let native = be
                    .downcast_ref::<MultiFidelityBackend>()
                    .ok_or(PhysicsError::InvalidValue)?;
                let impulse_ns = native.upward_fixed_impulse(self.foot_ids[brace])?;
                lift = shortening(age, plant.previous_impulse_ns, impulse_ns, weight_ns);
                if lift != 0. {
                    target.shorten_bracing_leg(lift);
                }
            }
        }
        if lift == 0. && !(4100.0..7000.0).contains(&target.phase) {
            return Ok(());
        }
        let state = be
            .state(self.foot_ids[brace])
            .ok_or(PhysicsError::MissingBody)?;
        let inverse = DQuat::from_array(state.orientation).inverse();
        let up = inverse * DVec3::Z;
        let rate = (inverse * DVec3::from_array(state.angular_velocity)).x;
        let requested = roll_offset(up, rate, target.phase);
        let [hip_lower, hip_upper] = self.level_sole_roll_limits[brace];
        let bounds = [-hip_upper, -hip_lower];
        let (base, applied) = target.bend_bracing_ankle(requested, bounds);
        if lift != 0. || applied != 0. {
            step.tracking.walking_support = Some(WalkingSupportAdjustment {
                step_index: step.decision.step_index,
                bracing_foot: brace,
                leg_shortening_m: lift,
                ankle_roll_reference_rad: requested,
                ankle_roll_adjustment_rad: applied,
                base_ankle_roll_rad: base,
                ankle_roll_bounds_rad: bounds,
                bracing_up_local: up.to_array(),
                bracing_roll_rate_rad_s: rate,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bracing_stroke_requires_bilateral_force_and_releases_after_one_motor_rise() {
        assert_eq!(shortening(1, 0., 1., 1.), 0.);
        assert_eq!(shortening(1, 1., 0., 1.), 0.);
        assert_eq!(shortening(1, 4., 1., 1.), 0.00025);
        assert_eq!(shortening(11, 0.25, 0.5, 1.), 0.0000625);
        assert!(shortening(16, 0.25, 0.5, 1.) < 0.0000625);
        assert_eq!(shortening(22, 1., 1., 1.), 0.);
    }
    #[test]
    fn ankle_opposes_predicted_roll_only_during_the_transfer() {
        let up = DVec3::new(0., 0.1_f64.sin(), 0.1_f64.cos());
        assert_eq!(roll_offset(up, 0.5, 4100.), 0.);
        assert!((roll_offset(up, 0.5, 5000.) + 0.0111).abs() < 1e-14);
        assert_eq!(roll_offset(up, -100., 5000.), 0.020);
        assert_eq!(roll_offset(up, 0., 7000.), 0.);
        let mut target = trajectory::walk(0, 0.1, 0.095, 4, 3000);
        let (base, applied) = target.bend_bracing_ankle(0.02, [-0.01, 0.01]);
        assert_eq!(applied, 0.01 - base);
        assert_eq!(target.joint("left_ankle_roll").unwrap(), 0.01);
        assert_eq!(target.joint("right_ankle_roll").unwrap(), 0.);
    }
}
