// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Rebuild the supporting leg's gait command from the preceding solved sensor interval.
use super::{
    Result,
    loads::{ControlInterval, Load},
};
use serde::Deserialize;

#[derive(Clone, Copy, Deserialize, PartialEq)]
pub(super) struct WalkingSupport {
    step_index: usize,
    bracing_foot: usize,
    pub(super) leg_shortening_m: f64,
    ankle_roll_reference_rad: f64,
    ankle_roll_adjustment_rad: f64,
    base_ankle_roll_rad: f64,
    ankle_roll_bounds_rad: [f64; 2],
    bracing_up_local: [f64; 3],
    bracing_roll_rate_rad_s: f64,
}

pub(super) fn check_sensors(row: &Load) -> Result<()> {
    let up = row.sole_up_local.ok_or("missing sole orientation")?;
    let rates = row
        .foot_roll_rate_rad_s
        .ok_or("missing sole angular rate")?;
    let targets = row
        .roll_targets_rad
        .ok_or("missing hip and ankle motor targets")?;
    // Rotating unit Z by the native quaternion scales its length by |q|².
    // Apply the native pose tolerance to that length before squaring again.
    if !up
        .iter()
        .all(|v| (v.iter().map(|x| x * x).sum::<f64>().sqrt() - 1.).abs() <= 1e-12)
        || !rates.iter().all(|r| r.is_finite())
        || !targets.into_iter().flatten().all(f64::is_finite)
    {
        return Err("invalid measured roll state".into());
    }
    Ok(())
}

pub(super) fn rise(t: f64, start: f64, end: f64) -> f64 {
    let u = ((t - start) / (end - start)).clamp(0., 1.);
    (u * std::f64::consts::FRAC_PI_2).sin().powi(2)
}

fn expected(
    age: Option<usize>,
    phase: f64,
    support: [f64; 2],
    up: [f64; 3],
    roll_rate: f64,
) -> (f64, f64) {
    let stroke = age.map_or(0., |age| {
        0.00025
            * support[0].clamp(0., 1.).sqrt()
            * support[1].clamp(0., 1.)
            * (1. - rise(age as f64, 11., 22.))
    });
    let predicted_roll = up[1].atan2(up[2]) + 0.022 * roll_rate;
    let roll = (-0.1 * predicted_roll).clamp(-0.020, 0.020)
        * rise(phase, 4100., 4400.)
        * (1. - rise(phase, 6000., 7000.));
    (stroke, roll)
}

pub(super) fn check_command(
    row: &Load,
    bounds: Option<[f64; 2]>,
    interval: ControlInterval,
    preceding: Option<&Load>,
    footprint_ankle: Option<f64>,
) -> Result<()> {
    let tick = interval.tick;
    let step_index = interval.step;
    let Some([lower, upper]) = bounds else {
        if row.walking_support_adjustment.is_some() {
            return Err(format!("unearned walking-support command at {} ms", tick + 1).into());
        }
        return Ok(());
    };
    let prev = preceding.ok_or("walking-support command on reset")?;
    let brace = step_index % 2;
    let foot = 1 - brace;
    let phase = interval.phase();
    let up = prev
        .sole_up_local
        .ok_or("missing incoming sole orientation")?[brace];
    let rate = prev
        .foot_roll_rate_rad_s
        .ok_or("missing incoming sole angular rate")?[brace];
    let weight = interval.weight_impulse();
    let forces = [foot, brace].map(|i| prev.upward_impulse_ns[i] / weight);
    let age = interval.age();
    let (stroke, roll) = expected(age, phase, forces, up, rate);
    // For this level-sole gait the unadjusted ankle target opposes the hip target.
    let [hip, actual_ankle] = row
        .roll_targets_rad
        .ok_or("missing bracing motor targets")?[brace];
    let base = -hip;
    let applied_target = (base + roll).clamp(lower, upper);
    let applied = applied_target - base;
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-14;
    let expected_ankle = if stroke == 0. && !(4100.0..7000.0).contains(&phase) {
        footprint_ankle.unwrap_or(applied_target)
    } else {
        applied_target
    };
    if !near(actual_ankle, expected_ankle) {
        return Err(format!(
            "actual bracing ankle reference disagrees at {} ms",
            tick + 1
        )
        .into());
    }
    if stroke == 0. && applied == 0. {
        if row.walking_support_adjustment.is_some() {
            return Err(format!(
                "unexpected inactive walking-support command at {} ms",
                tick + 1
            )
            .into());
        }
        return Ok(());
    }
    let c = row
        .walking_support_adjustment
        .ok_or_else(|| format!("missing walking-support command at {} ms", tick + 1))?;
    if c.step_index != step_index
        || c.bracing_foot != brace
        || c.ankle_roll_bounds_rad != [lower, upper]
        || !near(c.base_ankle_roll_rad, base)
        || !near(c.ankle_roll_reference_rad, roll)
        || !near(c.ankle_roll_adjustment_rad, applied)
        || !near(c.leg_shortening_m, stroke)
        || !c
            .bracing_up_local
            .into_iter()
            .zip(up)
            .all(|(a, b)| near(a, b))
        || !near(c.bracing_roll_rate_rad_s, rate)
    {
        return Err(format!("walking-support command contradicts native force, sole motion or motor target at {} ms",tick+1).into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn measured_up_preserves_the_native_quaternion_norm_tolerance() {
        let mut row = Load::default();
        row.foot_roll_rate_rad_s = Some([0.; 2]);
        row.roll_targets_rad = Some([[0.; 2]; 2]);
        for (length, accepted) in [
            (1. + 8e-13, true),
            (1. - 8e-13, true),
            (1. + 4e-12, false),
            (0., false),
            (f64::NAN, false),
        ] {
            row.sole_up_local = Some([[0., 0., length], [0., 0., 1.]]);
            assert_eq!(check_sensors(&row).is_ok(), accepted);
        }
    }
    #[test]
    fn stance_yield_requires_both_feet_and_roll_uses_the_preceding_sole_motion() {
        let up = [0., 0.1_f64.sin(), 0.1_f64.cos()];
        let (stroke, roll) = expected(Some(1), 5000., [0.25, 0.5], up, 0.5);
        assert_eq!(stroke, 0.0000625);
        assert!((roll + 0.0111).abs() < 1e-14);
        assert_eq!(expected(None, 4100., [1.; 2], up, 0.5), (0., 0.));
        assert_eq!(expected(Some(22), 7000., [1.; 2], up, 0.5), (0., 0.));
        assert_eq!(expected(Some(10), 5000., [0., 1.], up, 100.), (0., -0.020));
        assert_eq!(expected(Some(10), 5000., [1., 0.], up, -100.), (0., 0.020));
    }

    #[test]
    fn applied_ankle_and_bracing_commands_require_independent_motion_and_force() {
        let tick = 25_999;
        let landing = 25_996;
        let up = [0., 0.1_f64.sin(), 0.1_f64.cos()];
        let weight = 75. * 9.81 * 0.001;
        let mut previous = Load::default();
        previous.sole_up_local = Some([up, [0., 0., 1.]]);
        previous.foot_roll_rate_rad_s = Some([0.5, 0.]);
        previous.upward_impulse_ns = [0.5 * weight, 0.25 * weight];
        let roll = -0.0111;
        let height = 0.0000625;
        let mut row = Load::default();
        row.roll_targets_rad = Some([[0.395, -0.4], [0., 0.]]);
        let command = WalkingSupport {
            step_index: 8,
            bracing_foot: 0,
            leg_shortening_m: height,
            ankle_roll_reference_rad: roll,
            ankle_roll_adjustment_rad: -0.005,
            base_ankle_roll_rad: -0.395,
            ankle_roll_bounds_rad: [-0.4, 0.4],
            bracing_up_local: up,
            bracing_roll_rate_rad_s: 0.5,
        };
        row.walking_support_adjustment = Some(command);
        let check = |row: &Load, previous: &Load, eligible: bool| {
            check_command(
                row,
                eligible.then_some([-0.4, 0.4]),
                ControlInterval {
                    tick,
                    step: 8,
                    steps: 9,
                    touchdown: landing,
                    mass_kg: 75.,
                    follows_partial: eligible,
                },
                Some(previous),
                None,
            )
        };
        assert!(check(&row, &previous, true).is_ok());
        assert!(check(&row, &previous, false).is_err());
        row.walking_support_adjustment = None;
        assert!(check(&row, &previous, true).is_err());
        for corrupted in [
            WalkingSupport {
                bracing_foot: 1,
                ..command
            },
            WalkingSupport {
                ankle_roll_adjustment_rad: roll,
                ..command
            },
            WalkingSupport {
                leg_shortening_m: 0.,
                ..command
            },
            WalkingSupport {
                bracing_roll_rate_rad_s: 0.,
                ..command
            },
        ] {
            row.walking_support_adjustment = Some(corrupted);
            assert!(check(&row, &previous, true).is_err());
        }
        row.walking_support_adjustment = Some(command);
        row.roll_targets_rad = Some([[0.395, -0.395], [0., 0.]]);
        assert!(check(&row, &previous, true).is_err());
    }
}
