// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Return a moving support to its measured footprint after the opposite leg takes weight.
use super::{
    FootstepController, LOADED_IMPULSE_NS, PLANTED_EXTENSION_M, PartialHandoff, PostureController,
    RISE_MS, SensedStep, StepTracking, origin_velocity, trajectory,
};
use glam::{DQuat, DVec2, DVec3};
use gz_physics::{PhysicsBackend, PhysicsError};
use gz_physics_multifidelity::MultiFidelityBackend;
use serde::Serialize;

/// Measured handoff and motor corrections for the previously bracing foot.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct FootprintSupportAdjustment {
    pub step_index: u16,
    pub swing_foot: usize,
    pub handoff_peak_speed_m_s: f64,
    /// World xy at the first loaded sample of the returning foot.
    pub anchor_xy_m: Option<[f64; 2]>,
    /// Signed forward and lateral reach adjustments in the sole's horizontal axes.
    pub anchor_offset_m: [f64; 2],
    pub lateral_damping_m: f64,
    pub bracing_leg_shortening_m: f64,
    pub bracing_ankle_roll_reference_rad: f64,
    pub bracing_ankle_roll_adjustment_rad: f64,
    /// Left/right references before footprint feedback, each in hip roll, ankle roll,
    /// hip pitch, knee pitch and ankle pitch order.
    pub base_leg_targets_rad: [[f64; 5]; 2],
    pub swing_shorten_m: f64,
}

#[derive(Clone, Default)]
pub(super) struct FootprintTracking {
    outgoing_speed_m_s: f64,
    handoff_speed_m_s: Option<f64>,
    anchor: Option<DVec2>,
    last: Option<FootprintSupportAdjustment>,
}

impl FootprintTracking {
    pub(super) fn next(previous: Option<&StepTracking>) -> Self {
        // A loaded sole moving one planted-leg stroke in two motor rise times
        // still carries appreciable horizontal motion into its next swing.
        let threshold = PLANTED_EXTENSION_M / (2. * RISE_MS as f64 * 0.001);
        Self {
            handoff_speed_m_s: previous
                .filter(|prior| prior.enabled && prior.cushion_enabled)
                .map(|prior| prior.footprint.outgoing_speed_m_s)
                .filter(|&speed| speed > threshold),
            ..Self::default()
        }
    }
}

impl PostureController {
    pub fn footprint_support_adjustment(&self) -> Option<FootprintSupportAdjustment> {
        self.foothold.as_ref()?.tracking.footprint.last
    }
}

impl FootstepController {
    pub(in crate::joint_posture::footsteps) fn track_returning_footprint(
        &self,
        target: &mut trajectory::Target,
        step: &mut SensedStep,
        be: &PhysicsBackend,
        tick: u64,
        recovering: bool,
        weight_ns: f64,
    ) -> Result<(), PhysicsError> {
        step.tracking.footprint.last = None;
        if recovering || !step.tracking.enabled || !step.tracking.cushion_enabled {
            step.tracking.footprint = FootprintTracking::default();
            return Ok(());
        }
        let swing = target.swing_foot;
        let brace = 1 - swing;
        // Observe the outgoing support at the end of the penultimate transfer.
        // Its peak belongs only to that foot's immediately following placement.
        if step.tracking.partial_handoff == PartialHandoff::StepThenStand
            && step
                .tracking
                .following_transfer()
                .is_some_and(|g| g.walking_partial)
            && (6950.0..7000.0).contains(&target.phase)
        {
            let id = self.foot_ids[brace];
            let native = be
                .downcast_ref::<MultiFidelityBackend>()
                .ok_or(PhysicsError::InvalidValue)?;
            if native.upward_fixed_impulse(id)? > LOADED_IMPULSE_NS {
                let state = be.state(id).ok_or(PhysicsError::MissingBody)?;
                let speed = origin_velocity(&state, self.support.foot_local_com(brace))
                    .truncate()
                    .length();
                let peak = &mut step.tracking.footprint.outgoing_speed_m_s;
                *peak = peak.max(speed);
            }
        }
        let Some(handoff_peak_speed_m_s) = step.tracking.footprint.handoff_speed_m_s else {
            return Ok(());
        };
        let age = step.tracking.first_load.map(|t| tick - t + 1);
        let envelope = trajectory::ramp(target.phase, 3800, 4200)
            * (1. - age.map_or(0., |ms| trajectory::ramp(ms as f64, RISE_MS, 150)));
        if envelope == 0. && age.is_none_or(|ms| ms >= 750) {
            return Ok(());
        }

        let native = be
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or(PhysicsError::InvalidValue)?;
        let landing_ns = native.upward_fixed_impulse(self.foot_ids[swing])?;
        let load = (landing_ns / weight_ns).clamp(0., 1.).sqrt();
        let state = be
            .state(self.foot_ids[swing])
            .ok_or(PhysicsError::MissingBody)?;
        let forward = (DQuat::from_array(state.orientation) * DVec3::X)
            .truncate()
            .normalize_or_zero();
        let base_leg_targets_rad = target.leg_references();
        let swing_shorten_m = target.swing_shorten_m();
        let mut anchor_offset_m = [0.; 2];
        if let Some(ms) = age.filter(|_| landing_ns > LOADED_IMPULSE_NS) {
            let here = DVec3::from_array(state.position).truncate();
            let anchor = *step.tracking.footprint.anchor.get_or_insert(here);
            let error = anchor - here;
            let blend = trajectory::ramp(ms as f64, RISE_MS / 2, RISE_MS)
                * (1. - trajectory::ramp(ms as f64, 500, 750));
            anchor_offset_m = [forward, forward.perp()]
                .map(|axis| error.dot(axis).clamp(-0.004, 0.004) * blend * load);
            if anchor_offset_m[1] != 0. {
                target.adjust_swing_lateral(anchor_offset_m[1]);
            }
            if anchor_offset_m[0] != 0. {
                target.adjust_swing_reach(anchor_offset_m[0], 0.);
            }
        }

        let mut lateral_damping_m = 0.;
        let mut bracing_leg_shortening_m = 0.;
        let mut bracing_ankle_roll_reference_rad = 0.;
        let mut bracing_ankle_roll_adjustment_rad = 0.;
        if envelope > 0. {
            let velocity = origin_velocity(&state, self.support.foot_local_com(swing));
            lateral_damping_m =
                (-0.001 * velocity.truncate().dot(forward.perp())).clamp(-0.004, 0.004) * envelope;
            if lateral_damping_m != 0. {
                target.adjust_swing_lateral(lateral_damping_m);
            }
            let brace_ns = native.upward_fixed_impulse(self.foot_ids[brace])?;
            bracing_leg_shortening_m =
                0.000125 * load * (brace_ns / weight_ns).clamp(0., 1.) * envelope;
            if bracing_leg_shortening_m != 0. {
                target.shorten_bracing_leg(bracing_leg_shortening_m);
            }
            let state = be
                .state(self.foot_ids[brace])
                .ok_or(PhysicsError::MissingBody)?;
            let inverse = DQuat::from_array(state.orientation).inverse();
            let up = inverse * DVec3::Z;
            let rate = (inverse * DVec3::from_array(state.angular_velocity)).x;
            bracing_ankle_roll_reference_rad =
                super::walking::level_sole_offset(up, rate) * envelope;
            let [lo, hi] = self.level_sole_roll_limits[brace];
            (_, bracing_ankle_roll_adjustment_rad) =
                target.bend_bracing_ankle(bracing_ankle_roll_reference_rad, [-hi, -lo]);
        }
        if anchor_offset_m != [0.; 2]
            || lateral_damping_m != 0.
            || bracing_leg_shortening_m != 0.
            || bracing_ankle_roll_adjustment_rad != 0.
        {
            step.tracking.footprint.last = Some(FootprintSupportAdjustment {
                step_index: step.decision.step_index,
                swing_foot: swing,
                handoff_peak_speed_m_s,
                anchor_xy_m: step.tracking.footprint.anchor.map(|p| p.to_array()),
                anchor_offset_m,
                lateral_damping_m,
                bracing_leg_shortening_m,
                bracing_ankle_roll_reference_rad,
                bracing_ankle_roll_adjustment_rad,
                base_leg_targets_rad,
                swing_shorten_m,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn moving_support_is_carried_once_without_reusing_its_old_anchor() {
        let threshold = PLANTED_EXTENSION_M / (2. * RISE_MS as f64 * 0.001);
        let mut prior = StepTracking {
            enabled: true,
            cushion_enabled: true,
            footprint: FootprintTracking {
                outgoing_speed_m_s: threshold,
                anchor: Some(DVec2::new(0.4, -0.1)),
                ..Default::default()
            },
            ..Default::default()
        };
        assert_eq!(FootprintTracking::next(None).handoff_speed_m_s, None);
        assert_eq!(
            FootprintTracking::next(Some(&prior)).handoff_speed_m_s,
            None
        );
        prior.footprint.outgoing_speed_m_s = threshold.next_up();
        let handoff = FootprintTracking::next(Some(&prior));
        assert_eq!(handoff.handoff_speed_m_s, Some(threshold.next_up()));
        assert_eq!(handoff.anchor, None);
        prior.cushion_enabled = false;
        assert_eq!(
            FootprintTracking::next(Some(&prior)).handoff_speed_m_s,
            None
        );
        prior.cushion_enabled = true;
        prior.footprint = handoff;
        assert_eq!(
            FootprintTracking::next(Some(&prior)).handoff_speed_m_s,
            None
        );
    }

    #[test]
    fn pre_feedback_references_match_both_legs_including_a_bent_supporting_ankle() {
        let mut target = trajectory::walk(3_900, 0.1, 0.095, 10, 3_000);
        target.adjust_swing_reach(0.0007, 0.0003);
        target.adjust_swing_lateral(0.001);
        target.shorten_bracing_leg(0.000125);
        target.bend_bracing_ankle(0.01, [-0.1, 0.1]);
        let axes = [
            "hip_roll",
            "ankle_roll",
            "hip_pitch",
            "knee_pitch",
            "ankle_pitch",
        ];
        for (side, recorded) in ["left", "right"].into_iter().zip(target.leg_references()) {
            let expected = axes.map(|axis| target.joint(&format!("{side}_{axis}")).unwrap());
            assert_eq!(recorded, expected);
        }
    }

    #[test]
    fn partial_rebound_horizon_counts_remaining_placements() {
        use PartialHandoff::*;
        assert_eq!(PartialHandoff::for_step(7, 8), Stand);
        assert_eq!(PartialHandoff::for_step(7, 9), StepThenStand);
        assert_eq!(PartialHandoff::for_step(7, 10), TwoStepsThenStand);
        assert_eq!(PartialHandoff::for_step(7, 11), Continuing);
        assert_eq!(PartialHandoff::for_step(7, 7), Continuing);
        assert_eq!(PartialHandoff::for_step(7, 6), Continuing);
    }
}
