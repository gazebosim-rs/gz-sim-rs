// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sample the prospective sole and its swept path on the committed terrain.
use super::{FootstepController, PostureController};
use glam::{DQuat, DVec2, DVec3};
use gz_physics::{PhysicsBackend, PhysicsError};
use gz_physics_multifidelity::MultiFidelityBackend;
use serde::Serialize;
mod refresh;
use refresh::LandingFootprint;
pub use refresh::TouchdownSurface;

/// Measured heights and the resulting world-frame command, held throughout one placement.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct FootholdDecision {
    pub step_index: u16,
    /// 0 = left, 1 = right.
    pub swing_foot: usize,
    pub nominal_x_m: f64,
    pub chosen_x_m: f64,
    /// Highest surface under the swinging sole at the start of the transfer.
    pub takeoff_z_m: f64,
    /// Highest surface under the proposed level sole at touchdown.
    pub support_z_m: f64,
    /// Maximum minus minimum measured height over the swept sole.
    pub relief_m: f64,
    /// Peak planned sole height above the measured takeoff surface.
    pub lift_height_m: f64,
}

#[derive(Clone)]
pub(in crate::joint_posture) struct SensedStep {
    pub(in crate::joint_posture) decision: FootholdDecision,
    pub(super) previous_offset: [f64; 2],
    pub(super) stance_z: f64,
    pub(super) tracking: super::tracking::StepTracking,
    pub(super) previous_z: [f64; 2],
    footprint: Option<LandingFootprint>,
}

impl SensedStep {
    pub(super) fn command(&self) -> FootholdDecision {
        self.command_with_refresh(1.)
    }

    pub(super) fn swing_command(&self, phase: f64) -> FootholdDecision {
        let blend = if self.footprint.as_ref().is_some_and(|f| f.reading.is_some()) {
            super::trajectory::ramp(phase, 3400, 4000)
        } else {
            0.
        };
        self.command_with_refresh(blend)
    }

    fn command_with_refresh(&self, blend: f64) -> FootholdDecision {
        let mut command = self.decision;
        let [horizontal, vertical] = self.tracking.components.unwrap_or([true, true]);
        if !horizontal {
            command.chosen_x_m = command.nominal_x_m;
        }
        if !vertical {
            command.lift_height_m = SWING_CLEARANCE;
            command.support_z_m = command.takeoff_z_m;
            return command;
        }
        if let Some(reading) = self
            .footprint
            .as_ref()
            .and_then(|footprint| footprint.reading)
            // Rays start at a different height on the moving leg. Sub-picometre
            // differences on an unchanged plane must leave the motor command exact.
            .filter(|r| {
                r.queried_x_m == command.chosen_x_m
                    && (r.measured_z_m - r.planned_z_m).abs() > 1e-12
            })
        {
            command.support_z_m += blend * (reading.measured_z_m - command.support_z_m);
            command.lift_height_m = command
                .lift_height_m
                .max(SWING_CLEARANCE + command.support_z_m - command.takeoff_z_m);
        }
        command
    }
}

const SWING_CLEARANCE: f64 = 0.052;
type QueryResult<T> = Result<T, PhysicsError>;

/// World-horizontal projection of a sole around its center.
#[derive(Clone)]
struct Sole {
    forward: DVec2,
    left: DVec2,
}

struct Heights {
    high: f64,
    low: f64,
    sum: f64,
    count: usize,
}

impl Sole {
    fn sample(
        &self,
        center: DVec2,
        ray: &impl Fn(DVec2) -> QueryResult<Option<f64>>,
    ) -> QueryResult<Heights> {
        let mut heights = Heights {
            high: f64::NEG_INFINITY,
            low: f64::INFINITY,
            sum: 0.,
            count: 0,
        };
        for x in -4..=4 {
            for y in -1..=1 {
                let p = center + self.forward * (f64::from(x) / 4.) + self.left * f64::from(y);
                if let Some(z) = ray(p)? {
                    heights.high = heights.high.max(z);
                    heights.low = heights.low.min(z);
                    heights.sum += z;
                    heights.count += 1;
                }
            }
        }
        Ok(heights)
    }
}

impl FootstepController {
    pub(super) fn sense_foothold(
        &self,
        ctl: &mut PostureController,
        backend: &PhysicsBackend,
        tick: u64,
        soles: [DVec3; 2],
    ) -> QueryResult<()> {
        let step = (tick / self.step_ms).min(u64::from(self.plan.count - 1)) as u16;
        if ctl
            .foothold_decision()
            .is_some_and(|d| d.step_index == step)
        {
            return Ok(());
        }
        let native = backend
            .downcast_ref::<MultiFidelityBackend>()
            .ok_or(PhysicsError::InvalidValue)?;
        let swing = 1 - usize::from(step % 2);
        let measure_foot = |i: usize| {
            let state = backend
                .state(self.foot_ids[i])
                .ok_or(PhysicsError::MissingBody)?;
            let rotation = DQuat::from_array(state.orientation);
            let center = DVec3::from_array(state.position);
            let half = soles[i];
            let bottom = center + rotation * (DVec3::NEG_Z * half.z);
            let sole = Sole {
                forward: (rotation * DVec3::X).truncate() * half.x,
                left: (rotation * DVec3::Y).truncate() * half.y,
            };
            Ok::<_, PhysicsError>((center, bottom.truncate(), sole))
        };
        let feet = [measure_foot(0)?, measure_foot(1)?];
        let top = feet[0].0.z.max(feet[1].0.z) + 0.15;
        let ray = |p: DVec2| native.terrain_height_at(p.x, p.y, top, 0.4);
        let heights = [
            feet[0].2.sample(feet[0].1, &ray)?,
            feet[1].2.sample(feet[1].1, &ray)?,
        ];
        if heights.iter().any(|h| h.count == 0) {
            return Err(PhysicsError::InvalidValue);
        }
        let mut previous_offset = [0.; 2];
        let mut previous_z = [0.; 2];
        if let Some(prior) = &ctl.foothold {
            let command = prior.command();
            previous_z[swing] = prior.stance_z;
            previous_z[1 - swing] = command.support_z_m;
            previous_offset = prior.previous_offset;
            previous_offset[1 - swing] = command.chosen_x_m - command.nominal_x_m;
        }
        let nominal = self.initial_feet[swing].x + f64::from(step + 1) * self.plan.length_m;
        // The trajectory commands a level sole. Retain measured yaw and use the
        // same lateral lane as support_relative(), including its correction limit.
        let heading = feet[swing]
            .2
            .forward
            .try_normalize()
            .ok_or(PhysicsError::InvalidValue)?;
        let landing = Sole {
            forward: heading * soles[swing].x,
            left: heading.perp() * soles[swing].y,
        };
        let stance_drift = feet[1 - swing].0.y - self.initial_feet[1 - swing].y;
        let lane_offset = self
            .plan
            .lateral_correction_limit_m
            .filter(|_| step > 0)
            .map_or(0., |limit| stance_drift - stance_drift.clamp(-limit, limit));
        let decision = landing.choose(
            step,
            feet[swing].1,
            DVec2::new(nominal, self.initial_feet[swing].y + lane_offset),
            &heights[swing],
            &ray,
        )?;
        ctl.foothold = Some(SensedStep {
            previous_z,
            footprint: self.refresh_touchdown_height.then_some(LandingFootprint {
                lane_y: self.initial_feet[swing].y + lane_offset,
                sole: landing,
                reading: None,
            }),
            decision,
            previous_offset,
            tracking: super::tracking::StepTracking::configured(
                self,
                step,
                ctl.foothold
                    .as_ref()
                    .filter(|prior| prior.decision.step_index.checked_add(1) == Some(step))
                    .map(|prior| &prior.tracking),
            ),
            stance_z: heights[1 - swing].high,
        });
        Ok(())
    }
}

impl Sole {
    fn choose(
        &self,
        step: u16,
        start: DVec2,
        nominal: DVec2,
        takeoff: &Heights,
        ray: &impl Fn(DVec2) -> QueryResult<Option<f64>>,
    ) -> QueryResult<FootholdDecision> {
        let mut selected = None;
        let mut cost = f64::INFINITY;
        for dx in [0., -0.012, 0.012, -0.024, 0.024] {
            let center = nominal + DVec2::X * dx;
            let h = self.sample(center, ray)?;
            if h.count != 27 {
                continue;
            }
            // The highest sample sets the level sole. Prefer a broad support patch
            // with little air under it, while charging a small reach correction.
            let new_cost = h.high - h.sum / 27. + 0.015 * dx.abs();
            if new_cost < cost {
                cost = new_cost;
                selected = Some((center, h));
            }
        }
        let (chosen, landing) = selected.ok_or(PhysicsError::InvalidValue)?;
        let mut high = takeoff.high.max(landing.high);
        let mut low = takeoff.low.min(landing.low);
        // Sample intermediate footprints separately: a crest can exceed both end heights.
        for i in 1..10 {
            let h = self.sample(start.lerp(chosen, f64::from(i) / 10.), ray)?;
            high = high.max(h.high);
            low = low.min(h.low);
        }
        Ok(FootholdDecision {
            step_index: step,
            swing_foot: 1 - usize::from(step % 2),
            nominal_x_m: nominal.x,
            chosen_x_m: chosen.x,
            takeoff_z_m: takeoff.high,
            support_z_m: landing.high,
            relief_m: high - low,
            lift_height_m: SWING_CLEARANCE + high - takeoff.high,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crest_between_supported_endpoints_sets_peak_clearance() {
        let sole = Sole {
            forward: DVec2::X * 0.01,
            left: DVec2::Y * 0.01,
        };
        let ray = |p: DVec2| {
            Ok(Some(if p.x < 0.03 {
                0.008
            } else if (0.09..0.12).contains(&p.x) {
                0.023
            } else {
                0.003
            }))
        };
        let start = sole.sample(DVec2::ZERO, &ray).unwrap();
        let d = sole
            .choose(1, DVec2::ZERO, DVec2::X * 0.20, &start, &ray)
            .unwrap();
        assert_eq!((d.chosen_x_m, d.swing_foot), (0.20, 0));
        assert_eq!((d.takeoff_z_m, d.support_z_m), (0.008, 0.003));
        assert!((d.relief_m - 0.020).abs() < 1e-12);
        assert!((d.lift_height_m - 0.067).abs() < 1e-12);
    }

    #[test]
    fn corner_overhang_and_missing_support_are_checked_across_sole_width() {
        let sole = Sole {
            forward: DVec2::X * 0.1,
            left: DVec2::Y * 0.04,
        };
        let ray = |p: DVec2| Ok((p.y < 0.039 || p.x <= 0.282).then_some(0.));
        let start = sole.sample(DVec2::ZERO, &ray).unwrap();
        let d = sole
            .choose(0, DVec2::ZERO, DVec2::X * 0.20, &start, &ray)
            .unwrap();
        assert!((d.chosen_x_m - 0.176).abs() < 1e-12);
        assert!(
            sole.choose(0, DVec2::ZERO, DVec2::X * 0.40, &start, &ray)
                .is_err()
        );
    }

    #[test]
    fn smooth_height_and_reach_are_continuous_on_alternating_steps() {
        let initial = SensedStep {
            footprint: None,
            previous_z: [0.; 2],
            previous_offset: [0.; 2],
            tracking: Default::default(),
            stance_z: 0.,
            decision: FootholdDecision {
                step_index: 0,
                swing_foot: 1,
                nominal_x_m: 0.12,
                chosen_x_m: 0.144,
                support_z_m: 0.006,
                takeoff_z_m: 0.,
                relief_m: 0.009,
                lift_height_m: 0.061,
            },
        };
        let next = SensedStep {
            footprint: None,
            previous_z: [0., 0.006],
            previous_offset: [0., 0.024],
            tracking: Default::default(),
            stance_z: 0.005,
            decision: FootholdDecision {
                step_index: 1,
                swing_foot: 0,
                nominal_x_m: 0.215,
                chosen_x_m: 0.203,
                takeoff_z_m: -0.001,
                ..initial.decision
            },
        };
        let goal = |tick, measure| {
            let mut goal = super::super::trajectory::walk(tick, 0.1, 0.095, 2, 3000);
            goal.adapt_to_terrain(measure);
            goal
        };
        let a = goal(2999, &initial);
        let b = goal(3000, &next);
        for name in ["right_hip_pitch", "left_knee_pitch", "right_ankle_pitch"] {
            assert!((a.joint(name).unwrap() - b.joint(name).unwrap()).abs() < 1e-12);
        }
        let a = goal(1500, &initial);
        let flat = super::super::trajectory::walk(1500, 0.1, 0.095, 2, 3000);
        assert!(a.joint("right_knee_pitch").unwrap() > flat.joint("right_knee_pitch").unwrap());
    }
}

#[cfg(test)]
mod command_tests {
    use super::*;

    #[test]
    fn component_probes_replace_only_the_selected_part_of_a_sensed_placement() {
        let decision = FootholdDecision {
            step_index: 1,
            swing_foot: 0,
            nominal_x_m: 0.20,
            chosen_x_m: 0.212,
            support_z_m: 0.008,
            takeoff_z_m: 0.003,
            relief_m: 0.012,
            lift_height_m: 0.064,
        };
        let mut step = SensedStep {
            footprint: None,
            previous_z: [0.003, 0.005],
            previous_offset: [-0.012, 0.024],
            stance_z: 0.005,
            tracking: Default::default(),
            decision,
        };
        for horizontal in [false, true] {
            for vertical in [false, true] {
                step.tracking.components = Some([horizontal, vertical]);
                let cmd = step.command();
                assert_eq!(cmd.chosen_x_m, if horizontal { 0.212 } else { 0.20 });
                assert_eq!(cmd.lift_height_m, if vertical { 0.064 } else { 0.052 });
                assert_eq!(cmd.support_z_m, if vertical { 0.008 } else { 0.003 });
                assert_eq!(cmd.relief_m, 0.012);
                assert_eq!(step.decision, decision);
                assert_eq!(step.previous_offset, [-0.012, 0.024]);
            }
        }
    }
}
