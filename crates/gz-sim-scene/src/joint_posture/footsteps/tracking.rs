// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Close the sagittal position loop on the committed pose of the descending foot.
use super::{FootstepController, PostureController, SensedStep, recovery, trajectory};
use glam::{DQuat, DVec3};
use gz_physics::{BodyState, PhysicsBackend, PhysicsError};
use serde::Serialize;

mod footprint;
mod settling;
mod walking;
pub use footprint::FootprintSupportAdjustment;
use footprint::FootprintTracking;
pub use settling::SettlingSupportAdjustment;
use settling::{FirstReturn, PartialHandoff, ReboundGains};
pub use walking::WalkingSupportAdjustment;

// Normal extension of the leg while the landing foot takes weight.
const PLANTED_EXTENSION_M: f64 = 0.00125;
const PLANTED_MINIMUM_SHARE: f64 = 0.22;
const RISE_MS: u64 = 22;
// One newton of average normal force over the 1 ms actuator interval.
const LOADED_IMPULSE_NS: f64 = 0.001;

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

/// Contact-based weight acceptance on the latest actuator tick.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct PlantedTransfer {
    pub step_index: u16,
    pub swing_foot: usize,
    /// Public clock at the first upward load. The first command acts on the next solve.
    pub touchdown_tick: u64,
    /// Upward normal impulse on the landing foot over the preceding public interval.
    pub previous_impulse_ns: f64,
    /// Additional sagittal reach while accepting weight, in metres.
    pub horizontal_adjustment_m: f64,
    /// Additional swing-leg extension in metres. Positive points down.
    pub extension_m: f64,
    /// Smallest fraction of the inverse dynamics support wrench assigned to this foot.
    pub minimum_share: f64,
}

/// Extra motor-reference changes after a weight-bearing landing foot loses contact.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct RecontactCushion {
    pub step_index: u16,
    pub swing_foot: usize,
    pub touchdown_tick: u64,
    /// Committed public clock of the first unloaded interval after touchdown.
    pub unloaded_tick: u64,
    pub previous_impulse_ns: f64,
    pub horizontal_adjustment_m: f64,
    /// Positive raises the swing-foot vertical reference.
    pub height_adjustment_m: f64,
    /// Upward motor-reference contribution from braking the descending foot (m),
    /// before limiting the combined height adjustment to `MAX_HEIGHT_M`.
    pub descent_braking_m: f64,
    /// Downward search stroke withheld after the observed approach accelerates (m).
    /// Positive raises the requested motor reference before the combined height limit.
    pub withheld_seek_m: f64,
    /// Signed change to the minimum inverse dynamics weight fraction.
    pub minimum_share_adjustment: f64,
}

impl RecontactCushion {
    /// Bound on the absolute additional vertical leg reference in metres.
    pub const MAX_HEIGHT_M: f64 = 0.013;
}

#[derive(Clone, Copy)]
struct CushionResponse {
    command: RecontactCushion,
    reaction_filter_adjustment_m: f64,
    repeated_reaction_filter_adjustment_m: f64,
}

#[derive(Clone, Default)]
pub(super) struct StepTracking {
    pub(super) components: Option<[bool; 2]>,
    enabled: bool,
    soft_enabled: bool,
    plant_enabled: bool,
    cushion_enabled: bool,
    partial_handoff: PartialHandoff,
    cushion: Option<CushionResponse>,
    // First contact interruption and downward COM speed at that instant (m/s).
    first_unloaded: Option<(u64, f64)>,
    filtered_excess_ns: f64,
    search_stopped: bool,
    first_return: FirstReturn,
    last_return_observation: Option<u64>,
    filtered_foot_ns: f64,
    rebound_filtered_ns: f64,
    previous_rebound: Option<ReboundGains>,
    settling_support: Option<SettlingSupportAdjustment>,
    walking_support: Option<WalkingSupportAdjustment>,
    footprint: FootprintTracking,
    plant: Option<PlantedTransfer>,
    first_load: Option<u64>,
    approach_reach_m: Option<f64>,
    soft: Option<SoftTouchdown>,
    last: Option<TouchdownTracking>,
    landed: bool,
    finished: bool,
}

impl StepTracking {
    fn following_transfer(&self) -> Option<ReboundGains> {
        self.previous_rebound
            .filter(|gains| self.cushion_enabled && gains.lateral > 0.)
    }

    fn return_command(
        &mut self,
        plant: PlantedTransfer,
        tick: u64,
        vertical_speed_m_s: f64,
        release: f64,
        weight_impulse_ns: f64,
        excess_impulse: impl FnOnce() -> Result<f64, PhysicsError>,
    ) -> Result<Option<CushionResponse>, PhysicsError> {
        if !self.cushion_enabled {
            return Ok(None);
        }
        const ONSET_M_S: f64 = 0.100;
        const FULL_RESPONSE_M_S: f64 = 0.115;
        const RESPONSE_MS: u64 = 150;
        const SEEK_MM: f64 = 8.;
        const FOOT_YIELD_MM_PER_NS: f64 = 6.;
        let closing_speed = (-vertical_speed_m_s).max(0.);
        if self.first_unloaded.is_none() && plant.previous_impulse_ns <= LOADED_IMPULSE_NS {
            self.first_unloaded = Some((tick, closing_speed));
        }
        let Some((unloaded_tick, loss_speed)) = self.first_unloaded else {
            return Ok(None);
        };
        // A closing foot travelling 2–2.3 mm in twenty milliseconds
        // engages the compliance progressively. Sample its speed once at loss.
        let scale = ((loss_speed - ONSET_M_S) / (FULL_RESPONSE_M_S - ONSET_M_S)).clamp(0., 1.);
        let age = tick - unloaded_tick + 1;
        if scale == 0. || age >= RESPONSE_MS {
            return Ok(None);
        }
        // Extend during the gap. As the foot takes weight, allow the knee
        // to yield to both its own reaction and excess total support.
        // Integrating that second signal over several ticks limits chatter
        // when the two feet share an impulse between neighboring solver ticks.
        self.filtered_excess_ns =
            (0.88 * self.filtered_excess_ns + 0.12 * excess_impulse()?).clamp(-0.5, 1.);
        // Above full engagement, ask the leg to absorb the excess fraction of
        // closing kinetic energy (mass cancels in the ratio). Project current
        // downward speed over the response horizon, limited to the seeking stroke.
        let excess_fraction = (1. - (FULL_RESPONSE_M_S / loss_speed).powi(2)).max(0.);
        let excess_travel_mm = RESPONSE_MS as f64 * loss_speed * excess_fraction;
        let stroke_mm = 1000. * PLANTED_EXTENSION_M;
        // Ignore incident travel smaller than the ordinary weight-transfer
        // stroke. Blend to full braking over the following stroke to avoid
        // advancing or delaying a grazing corner contact for a tiny correction.
        let engagement = ((excess_travel_mm - stroke_mm) / stroke_mm).clamp(0., 1.);
        let braking_mm =
            (RESPONSE_MS as f64 * closing_speed * excess_fraction).min(SEEK_MM) * engagement;
        // A foot that accelerates toward the tread can close the gap under its
        // own motion. Stop driving it down if that extra approach over this
        // response would consume a planting stroke at the active gain. Latch
        // through rebound so a rise in foot velocity cannot restart the search.
        let extra_approach_mm = RESPONSE_MS as f64 * (closing_speed - loss_speed) * engagement;
        self.search_stopped |= extra_approach_mm > stroke_mm;
        let withheld_mm = if self.search_stopped {
            SEEK_MM * engagement
        } else {
            0.
        };
        let foot_impulse_ns = plant.previous_impulse_ns.min(1.);
        self.filtered_foot_ns += 0.5 * (foot_impulse_ns - self.filtered_foot_ns);
        let settling = if self.search_stopped {
            // A scoped override can skip solves. A missing reaction cannot prove
            // the first return stayed closed through its unloading and reloading.
            if self
                .last_return_observation
                .replace(tick)
                .is_some_and(|last| last.checked_add(1) != Some(tick))
                && !matches!(
                    self.first_return,
                    FirstReturn::Settling(_) | FirstReturn::SettlingAfterReload { .. }
                )
            {
                self.first_return = FirstReturn::Ineligible;
            }
            let elapsed = self.first_return.observe(
                tick,
                plant.previous_impulse_ns,
                weight_impulse_ns,
                self.partial_handoff,
            );
            self.first_return.observe_recoil(tick, vertical_speed_m_s);
            elapsed
        } else {
            None
        };
        // Leave the start of the impact intact. Then blend from instantaneous
        // to low-pass load feedback over one motor rise time. A steady normal
        // reaction gives the same knee displacement in either case.
        let filter_mm = settling.map_or(0., |elapsed| {
            let blend = trajectory::ramp(elapsed.saturating_sub(RISE_MS / 2) as f64, 0, RISE_MS);
            FOOT_YIELD_MM_PER_NS * (self.filtered_foot_ns - foot_impulse_ns) * blend * engagement
        });
        // The second compression has a shorter load transient. Blend its reaction
        // over one motor rise time, yielding less on withdrawal than on compression.
        const REBOUND_TIME_CONSTANT_MS: f64 = 0.9;
        const REBOUND_COMPLIANCE_MM_PER_NS: f64 = 4.5;
        let alpha = 1. - (-1. / REBOUND_TIME_CONSTANT_MS).exp();
        self.rebound_filtered_ns += alpha * (foot_impulse_ns - self.rebound_filtered_ns);
        let repeated_mm = if let FirstReturn::SettlingAfterReload {
            start,
            delay_ms,
            gains,
        } = self.first_return
        {
            let elapsed = tick - start + 1;
            let blend = trajectory::ramp(elapsed as f64 - delay_ms, 0, RISE_MS);
            let difference = self.rebound_filtered_ns - foot_impulse_ns;
            let signal = difference
                * if foot_impulse_ns > self.rebound_filtered_ns {
                    1.
                } else {
                    0.5
                };
            blend * engagement * REBOUND_COMPLIANCE_MM_PER_NS * signal * gains.reaction
        } else {
            0.
        };
        let combined_filter_mm = filter_mm + repeated_mm;
        let yield_mm = (withheld_mm + braking_mm) - SEEK_MM
            + 10. * self.filtered_excess_ns
            + FOOT_YIELD_MM_PER_NS * foot_impulse_ns
            + combined_filter_mm;
        let bound_m = RecontactCushion::MAX_HEIGHT_M;
        let age = age as f64;
        let envelope = scale
            * trajectory::ramp(age, 0, RISE_MS)
            * (1. - trajectory::ramp(age, 75, RESPONSE_MS))
            * release;
        Ok(Some(CushionResponse {
            command: RecontactCushion {
                step_index: plant.step_index,
                swing_foot: plant.swing_foot,
                touchdown_tick: plant.touchdown_tick,
                unloaded_tick,
                previous_impulse_ns: plant.previous_impulse_ns,
                horizontal_adjustment_m: 0.,
                height_adjustment_m: (0.001 * yield_mm).clamp(-bound_m, bound_m) * envelope,
                descent_braking_m: 0.001 * braking_mm * envelope,
                withheld_seek_m: 0.001 * withheld_mm * envelope,
                minimum_share_adjustment: 0.,
            },
            reaction_filter_adjustment_m: 0.001 * filter_mm * envelope,
            repeated_reaction_filter_adjustment_m: 0.001 * repeated_mm * envelope,
        }))
    }

    pub(super) fn configured(
        controller: &FootstepController,
        step_index: u16,
        previous: Option<&Self>,
    ) -> Self {
        Self {
            partial_handoff: PartialHandoff::for_step(step_index, controller.plan.count),
            footprint: FootprintTracking::next(previous),
            previous_rebound: previous.and_then(|prior| match prior.first_return {
                FirstReturn::SettlingAfterReload { gains, .. } => Some(gains),
                _ => None,
            }),
            enabled: controller.track_touchdown,
            soft_enabled: controller.soft_touchdown,
            plant_enabled: controller.planted_transfer,
            cushion_enabled: controller.cushion_recontact,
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

    /// Landing-foot motor references and supporting load for the latest actuator tick.
    pub fn planted_transfer(&self) -> Option<&PlantedTransfer> {
        self.foothold.as_ref()?.tracking.plant.as_ref()
    }

    /// Extra weight-acceptance command issued after a break in contact.
    pub fn recontact_cushion(&self) -> Option<&RecontactCushion> {
        self.recontact_cushion_with_filter()
            .map(|(command, _)| command)
    }

    /// The latest recontact command together with its signed vertical reaction-filter
    /// contribution in metres, after applying the response envelope and before limiting
    /// the combined leg travel. Both values describe the same actuator tick.
    pub fn recontact_cushion_with_filter(&self) -> Option<(&RecontactCushion, f64)> {
        let response = self.foothold.as_ref()?.tracking.cushion.as_ref()?;
        Some((&response.command, response.reaction_filter_adjustment_m))
    }

    /// Signed contribution in metres from filtering a repeated compression, after
    /// the same envelope and before the travel limit used by the recontact command.
    pub fn repeated_reaction_filter_adjustment_m(&self) -> Option<f64> {
        Some(
            self.foothold
                .as_ref()?
                .tracking
                .cushion
                .as_ref()?
                .repeated_reaction_filter_adjustment_m,
        )
    }

    /// Additional references during the following foot's planted transfer on this tick.
    pub fn settling_support_adjustment(&self) -> Option<SettlingSupportAdjustment> {
        self.foothold.as_ref()?.tracking.settling_support
    }

    /// Override return-impact control during the current planted response.
    pub fn set_recontact_cushion_for_step(
        &mut self,
        step_index: u16,
        enabled: bool,
    ) -> Result<(), PhysicsError> {
        let t = &mut self.current_step(step_index)?.tracking;
        if !t.plant_enabled || t.plant.is_none() {
            return Err(PhysicsError::InvalidValue);
        }
        t.cushion_enabled = enabled;
        Ok(())
    }

    /// Override weight acceptance for this tracked, soft touchdown only. Can be
    /// enabled immediately after the first loaded solve, before the next command.
    pub fn set_planted_transfer_for_step(
        &mut self,
        step_index: u16,
        enabled: bool,
    ) -> Result<(), PhysicsError> {
        let step = self.current_step(step_index)?;
        if enabled
            && (!step.tracking.enabled
                || !step.tracking.soft_enabled
                || (step.tracking.landed && step.tracking.first_load.is_none()))
        {
            return Err(PhysicsError::InvalidValue);
        }
        step.tracking.plant_enabled = enabled;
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
        step.tracking.soft_enabled = enabled;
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

fn forward_projection(state: &BodyState) -> f64 {
    let forward = DQuat::from_array(state.orientation) * DVec3::X;
    forward.truncate().normalize_or_zero().x
}

impl FootstepController {
    fn accept_load(
        &self,
        target: &mut trajectory::Target,
        step: &mut SensedStep,
        be: &PhysicsBackend,
        tick: u64,
        weight_impulse_ns: f64,
    ) -> Result<(), PhysicsError> {
        const RELEASE_MS: u64 = 750;
        let side = target.swing_foot;
        let id = self.foot_ids[side];
        let Some(approach) = step.tracking.approach_reach_m else {
            return Ok(());
        };
        if step.tracking.finished
            || step
                .tracking
                .first_load
                .is_some_and(|t| tick < t || tick - t >= RELEASE_MS - 1)
        {
            return Ok(());
        }
        // Integrate reactions over the full 1 ms interval. A short-lived contact
        // can qualify even if it is already open at the last refined substep.
        let native = be
            .downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>()
            .ok_or(PhysicsError::InvalidValue)?;
        let previous_impulse_ns = native.upward_fixed_impulse(id)?;
        if previous_impulse_ns > LOADED_IMPULSE_NS {
            step.tracking.first_load.get_or_insert(tick);
            step.tracking.landed = true;
        }
        let Some(touchdown_tick) = step.tracking.first_load else {
            return Ok(());
        };
        // Continue through brief losses of load, without restarting the ramp.
        // Retain part of the last airborne correction while switching to a
        // smaller longitudinal gain. This resists sliding as the knee extends.
        let age = (tick - touchdown_tick + 1) as f64;
        let rise = trajectory::ramp(age, 0, 75);
        // Hold reach while the pelvis recenters. Releasing earlier can pull
        // the landing foot off a partially supported raised tread.
        let release = 1. - trajectory::ramp(age, 500, RELEASE_MS);
        let state = be.state(id).ok_or(PhysicsError::MissingBody)?;
        let error = step.command().chosen_x_m - state.position[0];
        let carry = 0.25 * approach * (1. - trajectory::ramp(age, 0, 20));
        let correction = 5. * error * forward_projection(&state) * rise;
        let horizontal_adjustment_m = (correction + carry).clamp(-0.016, 0.016) * release;
        let extension_m = PLANTED_EXTENSION_M * rise * release;
        let plant = PlantedTransfer {
            step_index: step.decision.step_index,
            swing_foot: side,
            touchdown_tick,
            previous_impulse_ns,
            horizontal_adjustment_m,
            extension_m,
            minimum_share: PLANTED_MINIMUM_SHARE * rise * release,
        };
        step.tracking.cushion = step.tracking.return_command(
            plant,
            tick,
            state.velocity[2],
            release,
            weight_impulse_ns,
            || {
                Ok(
                    previous_impulse_ns + native.upward_fixed_impulse(self.foot_ids[1 - side])?
                        - weight_impulse_ns,
                )
            },
        )?;
        let dz = step
            .tracking
            .cushion
            .map_or(0., |c| c.command.height_adjustment_m);
        target.adjust_swing_reach(horizontal_adjustment_m, dz - extension_m);
        if let Some(gains) = step.tracking.following_transfer() {
            let mut settling = SettlingSupportAdjustment::measured(
                age,
                release,
                state.velocity[2],
                origin_velocity(&state, self.support.foot_local_com(side)),
                previous_impulse_ns,
                weight_impulse_ns,
            );
            settling.height_adjustment_m *= gains.vertical;
            settling.lateral_adjustment_m *= gains.lateral;
            if settling.height_adjustment_m != 0. {
                target.adjust_swing_reach(0., settling.height_adjustment_m);
            }
            if settling.lateral_adjustment_m != 0. {
                target.adjust_swing_lateral(settling.lateral_adjustment_m);
            }
            step.tracking.settling_support = Some(settling);
        }
        step.tracking.plant = Some(plant);
        Ok(())
    }

    pub(super) fn track_landing(
        &self,
        target: &mut trajectory::Target,
        step: &mut SensedStep,
        be: &PhysicsBackend,
        tick: u64,
        recovering: bool,
        weight_impulse_ns: f64,
    ) -> Result<(), PhysicsError> {
        step.tracking.last = None;
        step.tracking.finished = target.phase >= super::DEFAULT_STEP_MS as f64;
        step.tracking.soft = None;
        let tracking = step.tracking.enabled;
        let soft = tracking && step.tracking.soft_enabled;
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
        step.tracking.settling_support = None;
        step.tracking.plant = None;
        step.tracking.cushion = None;
        if recovering {
            // A capture owns the landing. A later load must not reactivate an
            // interrupted approach without a new tracked swing.
            step.tracking.approach_reach_m = None;
        } else if soft && step.tracking.plant_enabled {
            self.accept_load(target, step, be, tick, weight_impulse_ns)?;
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
        let projection = forward_projection(&state);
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
        step.tracking.approach_reach_m = Some(correction);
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
mod rebound_tests;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rapid_contact_loss_engages_a_bounded_compliant_leg_and_expires() {
        let mut plant = PlantedTransfer {
            step_index: 1,
            swing_foot: 0,
            touchdown_tick: 2000,
            previous_impulse_ns: 0.012,
            horizontal_adjustment_m: 0.004,
            extension_m: 0.0003,
            minimum_share: 0.08,
        };
        let gap = 2001;
        for &(vz, scale) in &[(0.12, 0.), (-0.100, 0.), (-0.1075, 0.5), (-0.15, 1.)] {
            let mut step = StepTracking {
                cushion_enabled: true,
                ..Default::default()
            };
            plant.previous_impulse_ns = 0.012;
            assert!(
                step.return_command(plant, 2000, vz, 1., 1., || panic!("no gap"))
                    .unwrap()
                    .is_none()
            );
            plant.previous_impulse_ns = 0.001;
            let first = step
                .return_command(plant, gap, vz, 1., 1., || Ok(-0.1))
                .unwrap();
            if scale == 0. {
                assert!(first.is_none());
                assert!(
                    step.return_command(plant, gap + 40, -0.25, 1., 1., || panic!("slow gap"))
                        .unwrap()
                        .is_none()
                );
                continue;
            }
            let first = first.unwrap().command;
            assert!(first.height_adjustment_m < 0. && first.height_adjustment_m > -0.0001);
            plant.previous_impulse_ns = 0.;
            let low = step
                .return_command(plant, gap + 25, 0., 1., 1., || Ok(-80.))
                .unwrap()
                .unwrap()
                .command;
            assert!(
                (low.height_adjustment_m + RecontactCushion::MAX_HEIGHT_M * scale).abs() < 1e-15
            );
            plant.previous_impulse_ns = 22.;
            let high = step
                .return_command(plant, gap + 45, 0., 1., 1., || Ok(80.))
                .unwrap()
                .unwrap()
                .command;
            assert!((high.height_adjustment_m - 0.008 * scale).abs() < 1e-15);
            assert_eq!((high.touchdown_tick, high.unloaded_tick), (2000, gap));
            assert_eq!((high.step_index, high.swing_foot), (1, 0));
            assert_eq!(high.previous_impulse_ns, 22.);
            assert_eq!(
                (high.horizontal_adjustment_m, high.minimum_share_adjustment),
                (0., 0.)
            );
            assert!(
                step.return_command(plant, gap + 54, 0., 1., 1., || Err(
                    PhysicsError::MissingBody
                ))
                .is_err()
            );
            let finished = step
                .return_command(plant, gap + 148, 0., 0.5, 1., || Ok(0.))
                .unwrap()
                .unwrap()
                .command;
            assert!(finished.height_adjustment_m.abs() < 0.00001);
            assert!(
                step.return_command(plant, gap + 149, -0.3, 1., 1., || panic!(
                    "cushion released"
                ))
                .unwrap()
                .is_none()
            );
        }
    }

    #[test]
    fn braking_uses_incident_energy_and_current_downward_speed() {
        let plant = PlantedTransfer {
            step_index: 0,
            swing_foot: 1,
            touchdown_tick: 999,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            extension_m: 0.,
            minimum_share: 0.,
        };
        // Twice the nominal closing speed leaves three quarters of the
        // incident vertical energy above nominal. At 0.04 m/s, this calls
        // for 4.5 mm of retreat over the 150 ms reference horizon.
        let evaluate = |loss_speed: f64, speed_now: f64, load: f64| {
            let mut step = StepTracking {
                cushion_enabled: true,
                ..Default::default()
            };
            step.return_command(plant, 1000, -loss_speed, 1., 1., || Ok(0.))
                .unwrap();
            step.return_command(
                PlantedTransfer {
                    previous_impulse_ns: load,
                    ..plant
                },
                1025,
                -speed_now,
                1.,
                1.,
                || Ok(load),
            )
            .unwrap()
            .unwrap()
            .command
        };
        let moving = evaluate(0.230, 0.040, 0.);
        assert!((moving.descent_braking_m - 0.0045).abs() < 1e-15);
        assert!((moving.height_adjustment_m + 0.0035).abs() < 1e-15);
        for (loss, now) in [(0.115, 0.2), (0.116, 1.), (0.230, 0.), (0.230, -0.2)] {
            let command = evaluate(loss, now, 0.);
            assert_eq!(command.descent_braking_m, 0.);
            assert_eq!(command.height_adjustment_m, -0.008);
        }
        // Solve u - v_nominal²/u = excess travel / horizon for an
        // incident speed at precisely one and a half weight-transfer strokes.
        let half_gain_distance = 1.5 * PLANTED_EXTENSION_M;
        let excess_speed = half_gain_distance / 0.150;
        let u = (excess_speed + (excess_speed.powi(2) + 4. * 0.115_f64.powi(2)).sqrt()) / 2.;
        let half_gain = evaluate(u, u, 0.);
        assert!((half_gain.descent_braking_m - 0.5 * half_gain_distance).abs() < 1e-15);
        let loaded = evaluate(0.230, 1., 10.);
        assert_eq!(loaded.descent_braking_m, 0.008);
        assert_eq!(loaded.height_adjustment_m, RecontactCushion::MAX_HEIGHT_M);
    }

    #[test]
    fn accelerating_descent_cancels_search_until_the_end_of_that_response() {
        let plant = PlantedTransfer {
            step_index: 1,
            swing_foot: 0,
            touchdown_tick: 999,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            extension_m: 0.,
            minimum_share: 0.,
        };
        let loss_speed = 0.145;
        let mut step = StepTracking {
            cushion_enabled: true,
            ..Default::default()
        };
        let mut command = |tick, speed: f64, release| {
            step.return_command(plant, tick, -speed, release, 1., || Ok(0.))
                .unwrap()
                .unwrap()
                .command
        };
        assert_eq!(command(1000, loss_speed, 1.).withheld_seek_m, 0.);
        // Over the 150 ms horizon these increments represent 1.20 and 1.35 mm.
        assert_eq!(command(1025, loss_speed + 0.008, 1.).withheld_seek_m, 0.);
        let faster = command(1026, loss_speed + 0.009, 1.);
        assert_eq!(faster.withheld_seek_m, 0.008);
        assert_eq!(faster.height_adjustment_m, faster.descent_braking_m);
        let rebound = command(1027, -0.04, 0.5);
        assert_eq!(rebound.descent_braking_m, 0.);
        assert_eq!(rebound.withheld_seek_m, 0.004);
        assert_eq!(rebound.height_adjustment_m, 0.);
    }

    #[test]
    fn lightly_compressed_first_return_can_filter_load_but_an_open_patch_cannot_start_it() {
        let mut patch = FirstReturn::default();
        assert_eq!(patch.observe(4, 0.0005, 1., PartialHandoff::Stand), None);
        assert_eq!(patch.observe(5, 0.2, 1., PartialHandoff::Stand), None);
        assert_eq!(patch.observe(6, 0.1, 1., PartialHandoff::Stand), None);
        let mut separated = patch;
        assert_eq!(separated.observe(7, 0., 1., PartialHandoff::Stand), None);
        assert_eq!(
            separated.observe(8, 0.0005, 1., PartialHandoff::Stand),
            None
        );
        assert_eq!(separated.observe(9, 0.2, 1., PartialHandoff::Stand), None);
        assert_eq!(patch.observe(7, 0.001, 1., PartialHandoff::Stand), Some(3));
        assert_eq!(patch.observe(8, 0.2, 1., PartialHandoff::Stand), Some(4));
    }

    #[test]
    fn a_second_compression_does_not_activate_the_single_pulse_filter() {
        let mut patch = FirstReturn::default();
        for (tick, impulse_ns) in [0.35, 0.037, 0.151, 0.128, 1.97, 0.25, 0.0009, 0., 0.2]
            .into_iter()
            .enumerate()
        {
            assert_eq!(
                patch.observe(tick as u64, impulse_ns, 1., PartialHandoff::Stand),
                None
            );
        }
    }

    #[test]
    fn unloading_compares_against_the_lowest_reaction_and_ignores_one_newton_of_ripple() {
        let mut patch = FirstReturn::default();
        for (tick, impulse_ns) in [0.12, 2., 0.18, 0.16, 0.16 + LOADED_IMPULSE_NS]
            .into_iter()
            .enumerate()
        {
            assert_eq!(
                patch.observe(tick as u64, impulse_ns, 1., PartialHandoff::Stand),
                None
            );
        }
        let mut rising = patch;
        assert_eq!(
            patch.observe(5, LOADED_IMPULSE_NS, 1., PartialHandoff::Stand),
            Some(6)
        );
        assert_eq!(rising.observe(5, 0.1611, 1., PartialHandoff::Stand), None);
        assert_eq!(
            rising.observe(6, LOADED_IMPULSE_NS, 1., PartialHandoff::Stand),
            None
        );
    }

    #[test]
    fn filtered_reaction_preserves_the_initial_impact_and_relaxes_at_constant_load() {
        let mut plant = PlantedTransfer {
            step_index: 0,
            swing_foot: 1,
            touchdown_tick: 999,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            extension_m: 0.,
            minimum_share: 0.,
        };
        let mut step = StepTracking {
            cushion_enabled: true,
            ..Default::default()
        };
        let mut command = |tick, speed: f64, impulse| {
            plant.previous_impulse_ns = impulse;
            step.return_command(plant, tick, -speed, 1., 1., || Ok(0.))
                .unwrap()
                .unwrap()
                .reaction_filter_adjustment_m
        };
        assert_eq!(command(1000, 0.145, 0.), 0.);
        assert_eq!(command(1001, 0.18, 0.), 0.);
        assert_eq!(command(1002, 0., 1.4), 0.);
        assert_eq!(command(1003, 0., 0.0005), 0.);
        for tick in 1004..1013 {
            assert_eq!(command(tick, 0., 0.1), 0.);
        }
        assert!(command(1013, 0., 0.8) < 0.);
        for tick in 1014..1036 {
            command(tick, 0., 0.8);
        }
        let softened_drop = command(1036, 0., 0.2);
        assert!((softened_drop - 0.0018).abs() < 1e-9);
        let mut residual = softened_drop;
        for tick in 1037..1068 {
            residual = command(tick, 0., 0.2);
        }
        assert!(residual.abs() < 1e-11);
    }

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
