// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Lane, Result, Run, Value, continuity::Continuity, json, loads::Landing, summarize};
use serde::{Deserialize, Serialize};

const RESPONSE_TICKS: usize = 749;

/// The last command belongs to the tick that integrates up to the cycle boundary.
pub(super) fn expected_response_ticks(step: usize, touchdown: usize) -> usize {
    RESPONSE_TICKS.min(((step + 1) * 3000).saturating_sub(touchdown))
}

#[cfg(test)]
#[test]
fn response_ends_at_the_earlier_of_release_and_gait_handoff() {
    assert_eq!(expected_response_ticks(2, 8331), 669);
    assert_eq!(expected_response_ticks(2, 8251), 749);
    assert_eq!(expected_response_ticks(2, 8250), 749);
    assert_eq!(expected_response_ticks(6, 20018), 749);
}

/// Evaluate the rise and release as a squared half-sine, independently of
/// the controller's cosine interpolation. Age one is the first command.
fn envelope(age: usize, error_m: f64) -> (f64, f64) {
    let half_sine = |phase: f64| {
        (std::f64::consts::FRAC_PI_2 * phase.clamp(0., 1.))
            .sin()
            .powi(2)
    };
    let rise = half_sine(age as f64 / 75.);
    let release = half_sine((750. - age as f64) / 250.);
    // The projection onto the foot's forward axis is bounded by one.
    // A quarter of the last airborne command (capped at 50 mm) fades in 20 ms.
    let carry_bound = 0.0125 * half_sine((20. - age as f64) / 20.);
    let reach_bound = (5. * error_m.abs() * rise + carry_bound).min(0.016);
    (rise * release, reach_bound * release)
}

#[derive(Clone, Copy, PartialEq, Deserialize)]
pub(super) struct Response {
    pub step_index: usize,
    swing_foot: usize,
    pub touchdown_tick: usize,
    previous_impulse_ns: f64,
    pub extension_m: f64,
    pub horizontal_adjustment_m: f64,
    pub minimum_share: f64,
}

#[derive(Clone, Copy, Debug, Deserialize, PartialEq)]
pub(super) struct SettlingAdjustment {
    pub height_adjustment_m: f64,
    pub lateral_adjustment_m: f64,
}

impl SettlingAdjustment {
    pub(super) fn check(
        recorded: Option<Self>,
        previous_overload: Option<f64>,
        age: usize,
        impulse: f64,
        foot_com_vz: f64,
        origin_velocity: Option<[f64; 3]>,
    ) -> Result<()> {
        let Some(command) = recorded else {
            return if previous_overload.is_some() {
                Err("missing successor-ankle correction".into())
            } else {
                Ok(())
            };
        };
        let excess = previous_overload.ok_or("unexpected successor-ankle correction")?;
        let v = origin_velocity.ok_or("missing foot-origin velocity for ankle correction")?;
        let ramp = |first: f64, last: f64| {
            let ratio = ((age as f64 - first) / (last - first)).clamp(0., 1.);
            (ratio * std::f64::consts::FRAC_PI_2).sin().powi(2)
        };
        let blend = ramp(22., 75.);
        let unloading = ramp(500., 750.);
        let late = blend * (1. - unloading);
        let weight_ns = 75. * 9.81 * 0.001;
        let early_height = (0.00005 * (-foot_com_vz).max(0.) + 0.000032 * impulse.min(weight_ns))
            .clamp(-0.00125, 0.00125);
        let height = early_height * (1. - blend)
            + (-0.002 * v[2]).clamp(-0.00125, 0.00125) * late * unloading.powi(2);
        let lateral =
            (-0.033 * v[1] * (impulse / weight_ns).clamp(0., 1.)).clamp(-0.004, 0.004) * late;
        let height_gain = (2. * (excess - 1.)).clamp(0., 1.);
        let lateral_gain = (2. * excess).clamp(0., 1.);
        if (command.height_adjustment_m - height * height_gain).abs() > 1e-14
            || (command.lateral_adjustment_m - lateral * lateral_gain).abs() > 1e-14
        {
            return Err(
                "successor-ankle correction contradicts preceding foot motion or impulse".into(),
            );
        }
        Ok(())
    }
}

impl Response {
    pub(super) fn validate(
        &self,
        run: &Run,
        tick: usize,
        previous: Option<([f64; 2], [f64; 2])>,
    ) -> Result<()> {
        let step = run
            .report
            .steps
            .get(self.step_index)
            .ok_or("unknown planted step")?;
        let foot = 1 - self.step_index % 2;
        let (reactions, x) = previous.ok_or("planted response at reset")?;
        let reaction = reactions[foot];
        let (w, reach_bound) = envelope(
            tick.saturating_sub(self.touchdown_tick),
            step.landing.decision.chosen_x_m - x[foot],
        );
        if !matches!(run.lane, Lane::Planted | Lane::Cushioned)
            || self.swing_foot != foot
            || self.touchdown_tick != step.first_impact_ms
            || tick <= self.touchdown_tick
            || (tick - 1) / 3000 != self.step_index
            || (self.previous_impulse_ns - reaction).abs() > 1e-12 * (1. + reaction.abs())
            || (self.extension_m - 0.00125 * w).abs() > 1e-12
            || (self.minimum_share - 0.22 * w).abs() > 1e-12
            || self.horizontal_adjustment_m.abs() > reach_bound + 1e-12
        {
            return Err(format!("inconsistent planted response at {tick} ms").into());
        }
        Ok(())
    }
}

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct FootPlant {
    #[serde(flatten)]
    pub continuity: Continuity,
    pub landing_impulse_ns: f64,
    pub other_impulse_ns: f64,
    pub both_impulse_ns: f64,
    pub vertical_momentum_residual_ns: f64,
    pub other_unloaded_ms: usize,
    pub both_unloaded_ms: usize,
    pub refined_ticks: usize,
    pub cycle_refined_ticks: usize,
    pub plant_ticks: usize,
    pub peak_extension_m: f64,
    pub peak_horizontal_adjustment_m: f64,
    pub peak_minimum_share: f64,
    pub late: Late,
}

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct Late {
    pub unloaded_ms: usize,
    pub max_absolute_drift_m: f64,
    pub peak_20ms_ns: f64,
    pub final_share: Option<f64>,
}

#[derive(Default, Serialize)]
struct Counts {
    gaps: usize,
    reloads: usize,
    unloaded_ms: usize,
    other_unloaded_ms: usize,
    both_unloaded_ms: usize,
    refined_ticks: usize,
    cycle_refined_ticks: usize,
}

struct Summary {
    counts: Counts,
    prior_reloads: usize,
    unresolved: usize,
    impulse_20ms: f64,
    mean_error_m: f64,
    report: Value,
}
fn window(l: &Landing) -> &FootPlant {
    l.full_400ms
        .as_ref()
        .expect("both planted comparison lanes require 400 ms histories")
}
fn score(landings: &[Landing]) -> Summary {
    let mut counts = Counts::default();
    let mut report = summarize(landings);
    for l in landings {
        let w = window(l);
        counts.gaps += w.continuity.gaps;
        counts.reloads += w.continuity.reloads;
        counts.unloaded_ms += w.continuity.unloaded_ms;
        counts.other_unloaded_ms += w.other_unloaded_ms;
        counts.both_unloaded_ms += w.both_unloaded_ms;
        counts.refined_ticks += w.refined_ticks;
        counts.cycle_refined_ticks += w.cycle_refined_ticks;
    }
    let mean = |f: fn(&FootPlant) -> f64| {
        landings.iter().map(window).map(f).sum::<f64>() / landings.len() as f64
    };
    let biggest = |f: fn(&FootPlant) -> f64| landings.iter().map(window).map(f).fold(0.0, f64::max);
    report["full_400ms"] = json!({
        "counts":counts,
        "longest_gap_ms":landings.iter().map(|l|window(l).continuity.longest_gap_ms).max(),
        "max_absolute_drift_m":biggest(|w|w.continuity.max_absolute_drift_m),
        "max_absolute_loaded_drift_m":biggest(|w|w.continuity.max_absolute_loaded_drift_m),
        "mean_max_absolute_drift_m":mean(|w|w.continuity.max_absolute_drift_m),
        "worst_reload_1ms_ns":landings.iter().filter_map(|l|window(l).continuity.worst_reload_1ms_ns).max_by(f64::total_cmp),
        "worst_reload_20ms_ns":landings.iter().filter_map(|l|window(l).continuity.worst_reload_20ms_ns).max_by(f64::total_cmp),
        "worst_100ms_ns":biggest(|w|w.continuity.peak_100ms_within_400ms_ns),
        "mean_landing_impulse_ns":mean(|w|w.landing_impulse_ns),
        "mean_other_impulse_ns":mean(|w|w.other_impulse_ns),
        "mean_both_impulse_ns":mean(|w|w.both_impulse_ns),
        "max_absolute_vertical_momentum_residual_ns":biggest(|w|w.vertical_momentum_residual_ns.abs())
    });
    let shares = landings
        .iter()
        .map(|l| window(l).late.final_share)
        .sum::<Option<f64>>();
    report["late_400_to_999ms"] = json!({
        "unloaded_ms":landings.iter().map(|l|window(l).late.unloaded_ms).sum::<usize>(),
        "max_absolute_drift_m":biggest(|w|w.late.max_absolute_drift_m),
        "mean_max_absolute_drift_m":mean(|w|w.late.max_absolute_drift_m),
        "worst_20ms_ns":biggest(|w|w.late.peak_20ms_ns),
        "mean_final_share":shares.map(|total|total/landings.len() as f64),
    });
    Summary {
        counts,
        prior_reloads: landings.iter().map(|l| l.transfer.reload_count).sum(),
        unresolved: landings
            .iter()
            .filter(|l| l.transfer.sustained_start_offset_ms.is_none())
            .count(),
        impulse_20ms: landings
            .iter()
            .map(|l| l.landing_1_20_100ms_ns[1])
            .sum::<f64>()
            / landings.len() as f64,
        mean_error_m: landings.iter().map(|l| l.signed_error_m.abs()).sum::<f64>()
            / landings.len() as f64,
        report,
    }
}
fn regressions(base: &[Landing], planted: &[Landing]) -> Value {
    let count = |f: &dyn Fn(&Landing, &Landing) -> bool| {
        base.iter().zip(planted).filter(|(a, b)| f(a, b)).count()
    };
    let higher = |f: fn(&FootPlant) -> usize| count(&|a, b| f(window(b)) > f(window(a)));
    json!({
        "initial_impulse_1_20_100ms":([0,1,2]).map(|i|count(&|a,b|b.landing_1_20_100ms_ns[i]>a.landing_1_20_100ms_ns[i])),
        "rolling_impulse_1_20_100ms":[
            count(&|a,b|b.transfer.peak_1ms_within_400ms_ns>a.transfer.peak_1ms_within_400ms_ns),
            count(&|a,b|b.transfer.peak_20ms_within_400ms_ns>a.transfer.peak_20ms_within_400ms_ns),
            count(&|a,b|window(b).continuity.peak_100ms_within_400ms_ns>window(a).continuity.peak_100ms_within_400ms_ns)],
        "placement":count(&|a,b|b.signed_error_m.abs()>a.signed_error_m.abs()),
        "drift":count(&|a,b| window(b).continuity.max_absolute_drift_m>window(a).continuity.max_absolute_drift_m),
        "reloads_before_sustained_load":count(&|a,b|b.transfer.reload_count>a.transfer.reload_count),
        "later_sustained_load":count(&|a,b|a.transfer.sustained_start_offset_ms
            .zip(b.transfer.sustained_start_offset_ms).is_some_and(|(x,y)| y > x)),
        "newly_unresolved":count(&|a,b|a.transfer.sustained_start_offset_ms.is_some() && b.transfer.sustained_start_offset_ms.is_none()),
        "gaps_400ms":higher(|w|w.continuity.gaps),"reloads_400ms":higher(|w|w.continuity.reloads),
        "longest_gap_ms":higher(|w|w.continuity.longest_gap_ms),
        "worst_reload_20ms":count(&|a,b|window(b).continuity.worst_reload_20ms_ns>window(a).continuity.worst_reload_20ms_ns),
        "unloaded_ms_400ms":higher(|w|w.continuity.unloaded_ms),
        "both_unloaded_ms_400ms":higher(|w|w.both_unloaded_ms),
        "late_unloaded_ms":higher(|w|w.late.unloaded_ms),
        "late_drift":count(&|a,b|window(b).late.max_absolute_drift_m>window(a).late.max_absolute_drift_m),
        "late_peak_20ms":count(&|a,b|window(b).late.peak_20ms_ns>window(a).late.peak_20ms_ns),
        "refined_ticks_400ms":higher(|w|w.refined_ticks),
        "cycle_refined_ticks":higher(|w|w.cycle_refined_ticks)
    })
}
pub(super) fn compare(base: &[Landing], planted: &[Landing]) -> (bool, Value) {
    let a = score(base);
    let b = score(planted);
    let fewer_reloads = b.prior_reloads < a.prior_reloads;
    let better_contact =
        b.counts.gaps < a.counts.gaps || b.counts.unloaded_ms < a.counts.unloaded_ms;
    let recovery = b.unresolved <= a.unresolved;
    let impulse = b.impulse_20ms <= 1.10 * a.impulse_20ms;
    let placement = b.mean_error_m < 0.001;
    (
        fewer_reloads && better_contact && recovery && impulse && placement,
        json!({"softened":a.report,"planted":b.report,"individual_regressions":regressions(base,planted),
        "criteria":{
            "fewer_reloads_before_sustained_load":fewer_reloads,
            "fewer_gaps_or_less_time_unloaded_over_400ms":better_contact,
            "no_more_unresolved_transfers":recovery,
            "within_first_20ms_impulse_limit":impulse,
            "sub_millimetre_mean_placement_error":placement
        }}),
    )
}

#[cfg(test)]
#[test]
fn ankle_readback_uses_prior_foot_motion_load_and_release_timing() {
    let half_weight = 0.5 * 75. * 9.81 * 0.001;
    let zero = SettlingAdjustment {
        height_adjustment_m: 0.,
        lateral_adjustment_m: 0.,
    };
    let early = SettlingAdjustment {
        height_adjustment_m: 0.00005 * 0.5 + 0.000032 * half_weight,
        ..zero
    };
    let vx = Some([5., 1., -1.]);
    SettlingAdjustment::check(Some(early), Some(2.), 1, half_weight, -0.5, vx).unwrap();
    let late = SettlingAdjustment {
        height_adjustment_m: 0.00125 * 0.5 * 0.25,
        lateral_adjustment_m: -0.004 * 0.5,
    };
    SettlingAdjustment::check(Some(late), Some(2.), 625, half_weight, -0.5, vx).unwrap();
    // A modest overload produces lateral damping only. Height begins at a
    // full additional body weight; the two directional gains saturate separately.
    for (excess, vertical, lateral) in [(0.25, 0., 0.5), (1.25, 0.5, 1.)] {
        let scaled = SettlingAdjustment {
            height_adjustment_m: late.height_adjustment_m * vertical,
            lateral_adjustment_m: late.lateral_adjustment_m * lateral,
        };
        SettlingAdjustment::check(Some(scaled), Some(excess), 625, half_weight, -0.5, vx).unwrap();
        assert!(
            SettlingAdjustment::check(Some(late), Some(excess), 625, half_weight, -0.5, vx)
                .is_err()
        );
        assert!(SettlingAdjustment::check(None, Some(excess), 625, half_weight, -0.5, vx).is_err());
    }
    assert!(SettlingAdjustment::check(Some(late), None, 625, half_weight, -0.5, vx).is_err());
    assert!(SettlingAdjustment::check(None, Some(2.), 625, half_weight, -0.5, vx).is_err());
    assert!(SettlingAdjustment::check(Some(late), Some(2.), 625, half_weight, -0.5, None).is_err());
    assert!(SettlingAdjustment::check(Some(zero), Some(2.), 625, half_weight, -0.5, vx).is_err());
}
