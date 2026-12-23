// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Verify the moving support handoff from solved sensor intervals and applied motor references.
use super::{
    Result,
    loads::{ControlInterval, Load},
    walking::rise,
};
use serde::Deserialize;

#[derive(Clone, Copy, Deserialize, PartialEq)]
pub(super) struct FootprintCommand {
    step_index: usize,
    swing_foot: usize,
    handoff_peak_speed_m_s: f64,
    follow_through: Option<bool>,
    settling_return: Option<bool>,
    swing_ankle_roll_adjustment_rad: Option<f64>,
    anchor_xy_m: Option<[f64; 2]>,
    anchor_offset_m: [f64; 2],
    lateral_damping_m: f64,
    bracing_leg_shortening_m: f64,
    bracing_ankle_roll_reference_rad: f64,
    bracing_ankle_roll_adjustment_rad: f64,
    base_leg_targets_rad: [[f64; 5]; 2],
    swing_shorten_m: f64,
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12
}

fn check_sensors(row: &Load, initial: bool) -> Result<()> {
    let heading = row.sole_forward_xy.ok_or("missing sole heading")?;
    let y = row.foot_y_m.ok_or("missing lateral foot positions")?;
    let up = row.sole_up_local.ok_or("missing sole orientation")?;
    if !heading
        .into_iter()
        .zip(up)
        .all(|([x, y], up)| near(x.hypot(y), 1.) || (x == 0. && y == 0. && near(up[0].abs(), 1.)))
        || !y.into_iter().all(f64::is_finite)
        || match row.leg_motor_targets_rad {
            None => !initial,
            Some(targets) => {
                initial
                    || !targets.into_iter().flatten().all(f64::is_finite)
                    || !targets
                        .iter()
                        .zip(row.roll_targets_rad.ok_or("missing leg roll references")?)
                        .all(|(all, rolls)| all[..2] == rolls)
            }
        }
    {
        return Err("invalid footprint pose or applied leg motor readback".into());
    }
    Ok(())
}

/// Forward kinematics is independent of the controller's inverse kinematics.
fn sagittal(angles: &[f64; 5]) -> [f64; 2] {
    let hip = angles[2];
    let shank = hip + angles[3];
    [
        -0.377 * hip.sin() - 0.371 * shank.sin(),
        0.377 * hip.cos() + 0.371 * shank.cos(),
    ]
}

/// If a requested endpoint reaches full flexion or extension, the joint solver
/// retains its direction and uses the nearest reachable two-link distance.
fn translate([x, z]: [f64; 2], dx: f64, dz: f64) -> [f64; 2] {
    let (x, z) = (x + dx, z - dz);
    let len = x.hypot(z);
    if len == 0. {
        return [0., 0.006];
    }
    let ratio = len.clamp(0.006, 0.748) / len;
    [x * ratio, z * ratio]
}

#[derive(Clone, Copy)]
struct Handoff {
    speed_m_s: f64,
    follow_through: bool,
    settling_return: bool,
}

#[derive(Default)]
pub(super) struct FootprintAudit {
    horizon: usize,
    step: Option<usize>,
    outgoing_peak_m_s: f64,
    incoming: Option<Handoff>,
    anchor: Option<[f64; 2]>,
}

impl FootprintAudit {
    pub fn new(horizon: usize) -> Self {
        Self {
            horizon,
            ..Self::default()
        }
    }

    fn observe_handoff(
        &mut self,
        interval: ControlInterval,
        preceding: Option<&Load>,
    ) -> Result<()> {
        let remaining = interval.steps - interval.step - 1;
        if self.step != Some(interval.step) {
            let speed = std::mem::take(&mut self.outgoing_peak_m_s);
            let follow = remaining + 3 <= self.horizon && self.incoming.is_some();
            let settling_return = follow && self.incoming.is_some_and(|h| h.follow_through);
            self.incoming =
                (speed > 0.00125 / 0.044 || (follow && speed > 0.)).then_some(Handoff {
                    speed_m_s: speed,
                    follow_through: follow,
                    settling_return,
                });
            self.anchor = None;
            self.step = Some(interval.step);
        }
        let observe = remaining > 0
            && ((remaining < self.horizon && interval.follows_partial)
                || (remaining + 1 < self.horizon && self.incoming.is_some()));
        if observe && (6950.0..7000.0).contains(&interval.phase()) {
            let prev = preceding.ok_or("handoff cannot start at reset")?;
            let brace = interval.step % 2;
            if prev.upward_impulse_ns[brace] > 0.001 {
                let [vx, vy, _] = prev
                    .foot_origin_velocity_m_s
                    .ok_or("missing handoff velocity")?[brace];
                self.outgoing_peak_m_s = self.outgoing_peak_m_s.max(vx.hypot(vy));
            }
        }
        Ok(())
    }

    /// Return the bracing ankle reference before any later walking adjustment.
    pub fn check(
        &mut self,
        row: &Load,
        preceding: Option<&Load>,
        interval: ControlInterval,
        ankle_limits: [[f64; 2]; 2],
    ) -> Result<Option<f64>> {
        check_sensors(row, preceding.is_none())?;
        let brace = interval.step % 2;
        let swing = 1 - brace;
        let phase = interval.phase();
        self.observe_handoff(interval, preceding)?;
        let Some(handoff) = self.incoming else {
            if row.footprint_support_adjustment.is_some() {
                return Err("footprint command without a measured moving handoff".into());
            }
            return Ok(None);
        };
        let prev = preceding.ok_or("footprint command cannot start at reset")?;
        let age = interval.age();
        let envelope =
            rise(phase, 3800., 4200.) * (1. - age.map_or(0., |n| rise(n as f64, 22., 150.)));
        let [fx, fy] = prev
            .sole_forward_xy
            .ok_or("missing incoming sole heading")?[swing];
        let [vx, vy, _] = prev
            .foot_origin_velocity_m_s
            .ok_or("missing incoming foot velocity")?[swing];
        let [x, y] = [
            prev.foot_x_m[swing],
            prev.foot_y_m.ok_or("missing incoming foot position")?[swing],
        ];
        let load = (prev.upward_impulse_ns[swing] / interval.weight_impulse())
            .clamp(0., 1.)
            .sqrt();
        let mut offset = [0.; 2];
        if let Some(ms) = age.filter(|&ms| {
            ((!handoff.follow_through && ms < 750) || (handoff.settling_return && ms < 1200))
                && prev.upward_impulse_ns[swing] > 0.001
        }) {
            let anchor = *self.anchor.get_or_insert([x, y]);
            let (dx, dy) = (anchor[0] - x, anchor[1] - y);
            let blend = rise(ms as f64, 11., 22.) * (1. - rise(ms as f64, 500., 750.)) * load;
            offset =
                [dx * fx + dy * fy, -dx * fy + dy * fx].map(|d| d.clamp(-0.004, 0.004) * blend);
        }
        if handoff.settling_return {
            offset[1] = 0.;
        }
        let damping = (-0.001 * (-vx * fy + vy * fx)).clamp(-0.004, 0.004) * envelope;
        let brace_load = (prev.upward_impulse_ns[brace] / interval.weight_impulse()).clamp(0., 1.);
        let brace_envelope = if handoff.follow_through { 0. } else { envelope };
        let stroke = if handoff.settling_return {
            0.000250 * envelope
        } else {
            0.000125 * brace_envelope
        };
        let shortening = stroke * load * brace_load;
        let up = prev
            .sole_up_local
            .ok_or("missing incoming sole orientation")?;
        let rates = prev.foot_roll_rate_rad_s.ok_or("missing foot roll rate")?;
        let [_, uy, uz] = up[brace];
        let roll =
            (-0.1 * (uy.atan2(uz) + 0.022 * rates[brace])).clamp(-0.020, 0.020) * brace_envelope;
        let [swing_lo, swing_hi] = ankle_limits[swing];
        let swing_roll = if handoff.follow_through && prev.upward_impulse_ns[swing] > 0.001 {
            let [_, y, z] = up[swing];
            let rate = rates[swing];
            age.filter(|_| y.atan2(z) * rate < 0.).map_or(0., |ms| {
                (-0.25 * 0.022 * rate).clamp(-0.025, 0.025)
                    * rise(ms as f64, 22., 150.)
                    * (1. - rise(ms as f64, 1000., 1200.))
                    * load
            })
        } else {
            0.
        };
        let actual = row
            .leg_motor_targets_rad
            .ok_or("missing applied leg references")?;
        let [lo, hi] = ankle_limits[brace];
        let base_ankle = -actual[brace][0];
        let applied_ankle = (base_ankle + roll).clamp(lo, hi);
        let adjustment = applied_ankle - base_ankle;
        // With no other corrections the unadjusted ankle opposes the hip. This
        // also lets us detect a missing report when only the landing ankle moves.
        let swing_base = row
            .footprint_support_adjustment
            .map_or(-actual[swing][0], |c| c.base_leg_targets_rad[swing][1])
            .clamp(swing_lo, swing_hi);
        let swing_applied = (swing_base + swing_roll).clamp(swing_lo, swing_hi);
        let swing_delta = if swing_roll != 0. {
            swing_applied - swing_base
        } else {
            0.
        };
        if offset == [0.; 2]
            && damping == 0.
            && shortening == 0.
            && adjustment == 0.
            && swing_delta == 0.
        {
            if row.footprint_support_adjustment.is_some() {
                return Err("unexpected inactive footprint command".into());
            }
            if handoff.follow_through && !near(actual[swing][1], -actual[swing][0]) {
                return Err("landing ankle retained a correction after roll damping ended".into());
            }
            return Ok(None);
        }
        let c = row
            .footprint_support_adjustment
            .ok_or("missing earned footprint command")?;
        if c.step_index != interval.step
            || c.swing_foot != swing
            || c.follow_through
                .map_or(self.horizon >= 3, |follow| follow != handoff.follow_through)
            || c.settling_return
                .map_or(self.horizon == 4, |value| value != handoff.settling_return)
            || c.swing_ankle_roll_adjustment_rad
                .map_or(self.horizon >= 3, |change| !near(change, swing_delta))
            || !near(c.handoff_peak_speed_m_s, handoff.speed_m_s)
            || c.anchor_xy_m != self.anchor
            || !offset
                .into_iter()
                .zip(c.anchor_offset_m)
                .all(|(a, b)| near(a, b))
            || !near(c.lateral_damping_m, damping)
            || !near(c.bracing_leg_shortening_m, shortening)
            || !near(c.bracing_ankle_roll_reference_rad, roll)
            || !near(c.bracing_ankle_roll_adjustment_rad, adjustment)
            || !c.base_leg_targets_rad.iter().all(|leg| {
                leg.iter().copied().all(f64::is_finite)
                    && leg[3] >= 0.
                    && near(leg[0] + leg[1], 0.)
                    && near(leg[2..].iter().sum(), 0.)
            })
            || !c.swing_shorten_m.is_finite()
            || c.swing_shorten_m >= 0.748
        {
            return Err(
                "footprint correction disagrees with preceding native motion and load".into(),
            );
        }
        let reach = 0.748 - c.swing_shorten_m;
        let desired_hip = c.base_leg_targets_rad[swing][0]
            + (offset[1] / reach).atan()
            + (damping / reach).atan();
        let hip = desired_hip.clamp(-swing_hi, -swing_lo);
        if !near(actual[swing][0], hip)
            || !near(
                actual[swing][1],
                if swing_roll != 0. {
                    swing_applied
                } else {
                    -hip
                },
            )
            || !near(
                actual[brace][0],
                c.base_leg_targets_rad[brace][0].clamp(-hi, -lo),
            )
        {
            return Err("actual hip or swing ankle roll differs from footprint feedback".into());
        }
        // A consecutive partial return can add another bracing stroke after
        // footprint control. Its size and final ankle readback are checked by walking.
        let later_stroke = row
            .walking_support_adjustment
            .map_or(0., |w| w.leg_shortening_m);
        let endpoints = [
            translate(sagittal(&c.base_leg_targets_rad[swing]), offset[0], 0.),
            translate(
                translate(sagittal(&c.base_leg_targets_rad[brace]), 0., shortening),
                0.,
                later_stroke,
            ),
        ];
        for (desired, side) in endpoints.into_iter().zip([swing, brace]) {
            let measured = sagittal(&actual[side]);
            if !near(desired[0], measured[0])
                || !near(desired[1], measured[1])
                || actual[side][3] < 0.
                || !near(actual[side][2..].iter().sum(), 0.)
            {
                return Err("actual leg endpoint differs from footprint feedback".into());
            }
        }
        if !interval.follows_partial && !near(actual[brace][1], applied_ankle) {
            return Err("actual bracing ankle differs from footprint feedback".into());
        }
        Ok(Some(applied_ankle))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn load() -> Load {
        let mut r = Load::default();
        r.sole_forward_xy = Some([[1., 0.]; 2]);
        r.foot_y_m = Some([0.; 2]);
        r.foot_origin_velocity_m_s = Some([[0., 0.1, 0.], [0.; 3]]);
        r.sole_up_local = Some([[0., 0., 1.]; 2]);
        r.foot_roll_rate_rad_s = Some([0.; 2]);
        r.leg_motor_targets_rad = Some([[0.; 5]; 2]);
        r.roll_targets_rad = Some([[0.; 2]; 2]);
        r
    }

    #[test]
    fn recent_loaded_bracing_speed_is_required_before_any_footprint_feedback() {
        let mut audit = FootprintAudit::new(2);
        let mut prior = load();
        let mut row = load();
        let limits = [[-0.3, 0.3]; 2];
        let handoff = ControlInterval {
            tick: 8 * 3000 + 2990,
            step: 8,
            steps: 10,
            touchdown: 25996,
            mass_kg: 75.,
            follows_partial: true,
        };
        let final_step = ControlInterval {
            tick: 9 * 3000 + 1800,
            step: 9,
            steps: 10,
            touchdown: 29076,
            mass_kg: 75.,
            follows_partial: false,
        };
        let damping: f64 = -0.0001;
        let hip: f64 = (damping / 0.748).atan();
        let mut command = FootprintCommand {
            step_index: 9,
            swing_foot: 0,
            handoff_peak_speed_m_s: 0.1,
            follow_through: None,
            settling_return: None,
            swing_ankle_roll_adjustment_rad: None,
            anchor_xy_m: None,
            anchor_offset_m: [0.; 2],
            lateral_damping_m: damping,
            bracing_leg_shortening_m: 0.,
            bracing_ankle_roll_reference_rad: 0.,
            bracing_ankle_roll_adjustment_rad: 0.,
            base_leg_targets_rad: [[0.; 5]; 2],
            swing_shorten_m: 0.,
        };
        // Neither moving without load, nor loading before the transfer window, earns a command.
        audit.check(&row, Some(&prior), handoff, limits).unwrap();
        prior.upward_impulse_ns[0] = 1.;
        audit
            .check(
                &row,
                Some(&prior),
                ControlInterval {
                    tick: 8 * 3000 + 2900,
                    ..handoff
                },
                limits,
            )
            .unwrap();
        row.footprint_support_adjustment = Some(command);
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.footprint_support_adjustment = None;
        audit.check(&row, Some(&prior), handoff, limits).unwrap();
        prior.upward_impulse_ns[0] = 0.;
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.footprint_support_adjustment = Some(command);
        row.leg_motor_targets_rad.as_mut().unwrap()[0][0..2].copy_from_slice(&[hip, -hip]);
        row.roll_targets_rad.as_mut().unwrap()[0] = [hip, -hip];
        assert_eq!(
            audit.check(&row, Some(&prior), final_step, limits).unwrap(),
            Some(0.)
        );
        // Correct command report with the wrong actual knee, then wrong reported feedback.
        row.leg_motor_targets_rad.as_mut().unwrap()[1][3] = 0.2;
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.leg_motor_targets_rad.as_mut().unwrap()[1][3] = 0.;
        // A plausible actual endpoint still cannot validate a forged incoming base pose.
        for axis in [1, 4] {
            let mut altered = command;
            altered.base_leg_targets_rad[0][axis] += 0.01;
            row.footprint_support_adjustment = Some(altered);
            assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        }
        command.handoff_peak_speed_m_s = 0.8;
        row.footprint_support_adjustment = Some(command);
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
    }

    #[test]
    fn last_handoff_requires_fresh_loaded_motion_and_damps_only_closing_roll() {
        let mut audit = FootprintAudit::new(3);
        let mut prior = load();
        let mut row = load();
        // Four placements, with a partial return on the first one. The second
        // foot moves quickly enough to earn a full footprint on the third.
        let interval = |step: usize, local_tick, follows_partial| ControlInterval {
            tick: step * 3000 + local_tick,
            step,
            steps: 4,
            touchdown: step * 3000 + 1900,
            mass_kg: 75.,
            follows_partial,
        };
        prior.foot_origin_velocity_m_s = Some([[0., 0.002, 0.], [0., 0.1, 0.]]);
        prior.upward_impulse_ns = [0., 1.];
        audit
            .observe_handoff(interval(1, 2990, true), Some(&prior))
            .unwrap();
        audit
            .observe_handoff(interval(2, 2988, false), Some(&prior))
            .unwrap();
        assert!(!audit.incoming.unwrap().follow_through);
        assert_eq!(audit.outgoing_peak_m_s, 0.);
        prior.upward_impulse_ns[0] = 1.;
        audit
            .observe_handoff(interval(2, 2990, false), Some(&prior))
            .unwrap();
        audit.anchor = Some([0.7, 0.1]);
        let final_step = interval(3, 2100, false);
        let limits = [[-0.004, 0.002]; 2];
        prior.sole_up_local.as_mut().unwrap()[0] = [0., -0.1_f64.sin(), 0.1_f64.cos()];
        // All uncorrected ankle references are zero. A closing rate of 1 rad/s
        // requests -0.0055 rad, which the ankle physically limits to -0.004.
        prior.foot_roll_rate_rad_s = Some([1., 0.]);
        row.leg_motor_targets_rad.as_mut().unwrap()[0][1] = -0.004;
        row.roll_targets_rad.as_mut().unwrap()[0][1] = -0.004;
        let command = FootprintCommand {
            step_index: 3,
            swing_foot: 0,
            handoff_peak_speed_m_s: 0.002,
            follow_through: Some(true),
            settling_return: None,
            swing_ankle_roll_adjustment_rad: Some(-0.004),
            anchor_xy_m: None,
            anchor_offset_m: [0.; 2],
            lateral_damping_m: 0.,
            bracing_leg_shortening_m: 0.,
            bracing_ankle_roll_reference_rad: 0.,
            bracing_ankle_roll_adjustment_rad: 0.,
            base_leg_targets_rad: [[0.; 5]; 2],
            swing_shorten_m: 0.,
        };
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.footprint_support_adjustment = Some(command);
        assert_eq!(
            audit.check(&row, Some(&prior), final_step, limits).unwrap(),
            Some(0.)
        );
        // A nominal ankle beyond the upper stop starts at the stop. The
        // negative motor stroke moves it inward, even if the nominal target
        // would still be unreachable after adding the requested correction.
        let mut outside = command;
        outside.base_leg_targets_rad[0][..2].copy_from_slice(&[-0.2, 0.2]);
        outside.swing_ankle_roll_adjustment_rad = Some(-0.0055);
        row.footprint_support_adjustment = Some(outside);
        row.leg_motor_targets_rad.as_mut().unwrap()[0][..2].copy_from_slice(&[-0.002, -0.0035]);
        row.roll_targets_rad.as_mut().unwrap()[0] = [-0.002, -0.0035];
        assert_eq!(
            audit.check(&row, Some(&prior), final_step, limits).unwrap(),
            Some(0.)
        );
        row.leg_motor_targets_rad.as_mut().unwrap()[0][..2].copy_from_slice(&[0., -0.004]);
        row.roll_targets_rad.as_mut().unwrap()[0] = [0., -0.004];
        for forged in [
            FootprintCommand {
                settling_return: Some(true),
                ..command
            },
            FootprintCommand {
                follow_through: None,
                settling_return: None,
                ..command
            },
            FootprintCommand {
                swing_ankle_roll_adjustment_rad: None,
                ..command
            },
            FootprintCommand {
                follow_through: Some(false),
                ..command
            },
            FootprintCommand {
                anchor_xy_m: Some([0.; 2]),
                ..command
            },
            FootprintCommand {
                swing_ankle_roll_adjustment_rad: Some(-0.0055),
                ..command
            },
        ] {
            row.footprint_support_adjustment = Some(forged);
            assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        }
        row.footprint_support_adjustment = Some(command);
        row.leg_motor_targets_rad.as_mut().unwrap()[0][1] = 0.;
        row.roll_targets_rad.as_mut().unwrap()[0][1] = 0.;
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        // The same roll rate is no longer a closing motion.
        prior.foot_roll_rate_rad_s = Some([-1., 0.]);
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.footprint_support_adjustment = None;
        assert_eq!(
            audit.check(&row, Some(&prior), final_step, limits).unwrap(),
            None
        );
        row.leg_motor_targets_rad.as_mut().unwrap()[0][1] = -0.004;
        row.roll_targets_rad.as_mut().unwrap()[0][1] = -0.004;
        assert!(audit.check(&row, Some(&prior), final_step, limits).is_err());
        row.leg_motor_targets_rad.as_mut().unwrap()[0][1] = 0.;
        row.roll_targets_rad.as_mut().unwrap()[0][1] = 0.;
        prior.foot_roll_rate_rad_s = Some([1., 0.]);
        prior.upward_impulse_ns[0] = 0.001;
        assert_eq!(
            audit.check(&row, Some(&prior), final_step, limits).unwrap(),
            None
        );
    }

    #[test]
    fn final_settling_return_requires_three_observed_loaded_handoffs() {
        let mut row = load();
        row.foot_origin_velocity_m_s = Some([[0.100, 0., 0.]; 2]);
        for (horizon, last_load, expected) in [(4, 0.1, true), (4, 0.001, false), (3, 0.1, false)] {
            let mut audit = FootprintAudit::new(horizon);
            for step in 1..=4 {
                let interval = ControlInterval {
                    step,
                    steps: 5,
                    tick: step * 3000 + 2990,
                    touchdown: step * 3000 + 1900,
                    follows_partial: step == 1,
                    mass_kg: 7.5,
                };
                row.upward_impulse_ns = [if step == 3 { last_load } else { 0.1 }; 2];
                audit.observe_handoff(interval, Some(&row)).unwrap();
            }
            assert_eq!(audit.incoming.is_some_and(|h| h.settling_return), expected);
        }
    }

    #[test]
    fn missing_heading_is_only_possible_with_a_vertical_forward_axis() {
        let mut row = load();
        row.sole_forward_xy.as_mut().unwrap()[0] = [0., 0.];
        assert!(check_sensors(&row, false).is_err());
        row.sole_up_local.as_mut().unwrap()[0] = [1., 0., 0.];
        assert!(check_sensors(&row, false).is_ok());
    }

    #[test]
    fn endpoint_verification_includes_the_physical_joint_length_limits() {
        assert_eq!(translate([0., 0.748], 0., -0.001), [0., 0.748]);
        assert_eq!(translate([0., 0.006], 0., 0.006), [0., 0.006]);
        let actual = translate([0.1, 0.7], 0.0002, 0.0001);
        assert!(near(actual[0], 0.1002) && near(actual[1], 0.6999));
    }
}
