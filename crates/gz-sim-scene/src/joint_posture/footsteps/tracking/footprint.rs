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
    /// A measured handoff from a leg that previously received footprint feedback.
    pub follow_through: bool,
    /// The returning foot follows a full footprint capture and a damped handoff.
    pub settling_return: bool,
    /// Limited ankle motor offset while the loaded incoming sole rolls toward flat.
    pub swing_ankle_roll_adjustment_rad: f64,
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

#[derive(Clone, Copy, Debug, PartialEq)]
enum ReturnMode {
    Capture,
    DampRoll,
    Settle,
}

#[derive(Clone, Copy)]
struct Handoff {
    speed_m_s: f64,
    mode: ReturnMode,
}

#[derive(Clone, Default)]
pub(super) struct FootprintTracking {
    outgoing_speed_m_s: f64,
    incoming: Option<Handoff>,
    anchor: Option<DVec2>,
    last: Option<FootprintSupportAdjustment>,
}

impl FootprintTracking {
    pub(super) fn next(previous: Option<&StepTracking>) -> Self {
        // A loaded sole moving one planted-leg stroke in two motor rise times
        // still carries appreciable horizontal motion into its next swing.
        let threshold = PLANTED_EXTENSION_M / (2. * RISE_MS as f64 * 0.001);
        let Some(prior) = previous.filter(|p| p.enabled && p.cushion_enabled) else {
            return Self::default();
        };
        let speed = prior.footprint.outgoing_speed_m_s;
        let previous_mode = prior.footprint.incoming.map(|h| h.mode);
        let mode = match (prior.partial_handoff, previous_mode) {
            (
                PartialHandoff::TwoStepsThenStand | PartialHandoff::StepThenStand,
                Some(ReturnMode::Capture),
            ) if speed > 0. => Some(ReturnMode::DampRoll),
            (PartialHandoff::StepThenStand, Some(ReturnMode::DampRoll)) if speed > 0. => {
                Some(ReturnMode::Settle)
            }
            _ if speed > threshold => Some(ReturnMode::Capture),
            _ => None,
        };
        Self {
            incoming: mode.map(|mode| Handoff {
                speed_m_s: speed,
                mode,
            }),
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
        // The measured bracing foot becomes the next swing foot. Only retain
        // its speed across this transition, and only while it carries load.
        let walking_partial = step
            .tracking
            .following_transfer()
            .is_some_and(|g| g.walking_partial);
        let observe_handoff = match step.tracking.partial_handoff {
            PartialHandoff::ThreeStepsThenStand => walking_partial,
            PartialHandoff::TwoStepsThenStand | PartialHandoff::StepThenStand => {
                walking_partial || step.tracking.footprint.incoming.is_some()
            }
            _ => false,
        };
        if observe_handoff && (6950.0..7000.0).contains(&target.phase) {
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
        let Some(handoff) = step.tracking.footprint.incoming else {
            return Ok(());
        };
        let follow_through = handoff.mode != ReturnMode::Capture;
        let settling_return = handoff.mode == ReturnMode::Settle;
        let end_ms = if follow_through { 1200 } else { 750 };
        let age = step.tracking.first_load.map(|t| tick - t + 1);
        let envelope = trajectory::ramp(target.phase, 3800, 4200)
            * (1. - age.map_or(0., |ms| trajectory::ramp(ms as f64, RISE_MS, 150)));
        if envelope == 0. && age.is_none_or(|ms| ms >= end_ms) {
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
        let mut swing_ankle_roll_adjustment_rad = 0.;
        if follow_through && let Some(ms) = age.filter(|_| landing_ns > LOADED_IMPULSE_NS) {
            let inverse = DQuat::from_array(state.orientation).inverse();
            let up = inverse * DVec3::Z;
            let rate = (inverse * DVec3::from_array(state.angular_velocity)).x;
            let offset = closing_roll_offset(up.y.atan2(up.z), rate, ms, load);
            if offset != 0. {
                let [lo, hi] = self.level_sole_roll_limits[swing];
                swing_ankle_roll_adjustment_rad = target.damp_swing_ankle(offset, [-hi, -lo]);
            }
        }
        let mut anchor_offset_m = [0.; 2];
        if handoff.mode != ReturnMode::DampRoll
            && let Some(ms) = age.filter(|_| landing_ns > LOADED_IMPULSE_NS)
        {
            let here = DVec3::from_array(state.position).truncate();
            let anchor = *step.tracking.footprint.anchor.get_or_insert(here);
            let error = anchor - here;
            let blend = trajectory::ramp(ms as f64, RISE_MS / 2, RISE_MS)
                * (1. - trajectory::ramp(ms as f64, 500, 750));
            anchor_offset_m = [forward, forward.perp()]
                .map(|axis| error.dot(axis).clamp(-0.004, 0.004) * blend * load);
            // In the last transfer the other leg still supports the lateral
            // shift. Hold the landing footprint only along the sole's forward axis.
            if settling_return {
                anchor_offset_m[1] = 0.;
            }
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
        }
        if envelope > 0. && handoff.mode != ReturnMode::DampRoll {
            let brace_ns = native.upward_fixed_impulse(self.foot_ids[brace])?;
            bracing_leg_shortening_m =
                0.000125 * load * (brace_ns / weight_ns).clamp(0., 1.) * envelope;
            // On the final handoff the bracing knee can yield up to 0.25 mm
            // while both legs carry load. Its ankle keeps the gait reference.
            if settling_return {
                bracing_leg_shortening_m *= 2.;
            }
            if bracing_leg_shortening_m != 0. {
                target.shorten_bracing_leg(bracing_leg_shortening_m);
            }
        }
        if envelope > 0. && handoff.mode == ReturnMode::Capture {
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
            || swing_ankle_roll_adjustment_rad != 0.
            || lateral_damping_m != 0.
            || bracing_leg_shortening_m != 0.
            || bracing_ankle_roll_adjustment_rad != 0.
        {
            step.tracking.footprint.last = Some(FootprintSupportAdjustment {
                step_index: step.decision.step_index,
                swing_foot: swing,
                handoff_peak_speed_m_s: handoff.speed_m_s,
                follow_through,
                settling_return,
                swing_ankle_roll_adjustment_rad,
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

/// Oppose the angular velocity about the sole's long axis when that component
/// tends to flatten the sole. Predict over a quarter of the motor rise time.
fn closing_roll_offset(roll: f64, rate: f64, age_ms: u64, load: f64) -> f64 {
    if roll * rate >= 0. {
        return 0.;
    }
    let age = age_ms as f64;
    let blend =
        trajectory::ramp(age, RISE_MS, 150) * (1. - trajectory::ramp(age, 1000, 1200)) * load;
    (-0.25 * (RISE_MS as f64 * 0.001) * rate).clamp(-0.025, 0.025) * blend
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn closing_sole_damping_is_signed_loaded_and_time_limited() {
        assert_eq!(closing_roll_offset(0.1, 1., 200, 1.), 0.);
        assert_eq!(closing_roll_offset(-0.1, 1., 22, 1.), 0.);
        assert_eq!(closing_roll_offset(-0.1, 1., 200, 0.), 0.);
        assert_eq!(closing_roll_offset(-0.1, 1., 1200, 1.), 0.);
        assert_eq!(closing_roll_offset(0.1, -10., 200, 0.5), 0.0125);
        assert_eq!(closing_roll_offset(-0.1, 10., 200, 1.), -0.025);
    }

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
        assert_eq!(
            FootprintTracking::next(None).incoming.map(|h| h.speed_m_s),
            None
        );
        assert_eq!(
            FootprintTracking::next(Some(&prior))
                .incoming
                .map(|h| h.speed_m_s),
            None
        );
        prior.footprint.outgoing_speed_m_s = threshold.next_up();
        let handoff = FootprintTracking::next(Some(&prior));
        assert_eq!(
            handoff.incoming.map(|h| h.speed_m_s),
            Some(threshold.next_up())
        );
        assert_eq!(handoff.anchor, None);
        prior.cushion_enabled = false;
        assert_eq!(
            FootprintTracking::next(Some(&prior))
                .incoming
                .map(|h| h.speed_m_s),
            None
        );
        prior.cushion_enabled = true;
        prior.footprint = handoff;
        prior.partial_handoff = PartialHandoff::StepThenStand;
        prior.footprint.outgoing_speed_m_s = 0.001;
        let next = FootprintTracking::next(Some(&prior));
        assert_eq!(next.incoming.unwrap().mode, ReturnMode::DampRoll);
        assert_eq!(next.incoming.map(|h| h.speed_m_s), Some(0.001));
        let mut returning = prior.clone();
        returning.footprint = next;
        returning.footprint.outgoing_speed_m_s = 0.002;
        let final_foot = FootprintTracking::next(Some(&returning));
        assert_eq!(final_foot.incoming.unwrap().mode, ReturnMode::Settle);
        assert!(final_foot.anchor.is_none());
        prior.footprint.outgoing_speed_m_s = 0.;
        assert_eq!(
            FootprintTracking::next(Some(&prior))
                .incoming
                .map(|h| h.speed_m_s),
            None
        );
    }

    #[test]
    fn swing_ankle_damping_moves_inward_from_the_reachable_reference() {
        let mut target = trajectory::walk(3_900, 0.1, 0.095, 10, 3_000);
        let swing = target.swing_foot;
        let base = target.leg_references()[swing][1];
        // The unconstrained gait asks for an angle beyond this asymmetric stop.
        let lo = base + 0.10;
        let bounds = [lo, lo + 0.20];
        assert_eq!(target.damp_swing_ankle(-0.01, bounds), 0.);
        assert_eq!(target.leg_references()[swing][1], lo);
        let applied = target.damp_swing_ankle(0.01, bounds);
        assert!((applied - 0.01).abs() < 1e-12);
        assert_eq!(target.leg_references()[swing][1], lo + 0.01);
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
        assert_eq!(PartialHandoff::for_step(7, 11), ThreeStepsThenStand);
        assert_eq!(PartialHandoff::for_step(7, 12), FourStepsThenStand);
        assert_eq!(PartialHandoff::for_step(7, 13), Continuing);
        assert_eq!(PartialHandoff::for_step(7, 7), Continuing);
        assert_eq!(PartialHandoff::for_step(7, 6), Continuing);
    }
}
