// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare both selectors against the same reference, including adverse outcomes.
use super::*;

pub(super) fn last_matched_tick(a: &Lane, b: &Lane) -> Result<usize> {
    if a.world != b.world {
        return Err("world or command inputs differ".into());
    }
    let shared = a
        .cuts
        .iter()
        .zip(&b.cuts)
        .take_while(|(x, y)| x == y)
        .count();
    if a.samples[..shared] != b.samples[..shared] {
        return Err("observed states differ before contact schedules diverge".into());
    }
    Ok(shared - 1)
}

// Public rows hold N·s per 1 ms interval. Summing absolute differences before
// dividing by elapsed time preserves short-lived load errors of opposing signs.
fn load_errors(a: &[Observation], b: &[Observation], side: usize) -> Value {
    let mut signed = 0.;
    let mut absolute = 0.;
    let mut squared = 0.;
    for (ra, rb) in a.iter().zip(b) {
        let diff = ra.feet[side].load[1] - rb.feet[side].load[1];
        signed += diff;
        absolute += diff.abs();
        squared += diff * diff;
    }
    if a.is_empty() {
        return Value::Null;
    }
    let n = a.len() as f64;
    json!({
        "platform_impulse_bias_Ns": signed,
        "platform_impulse_absolute_error_Ns": absolute,
        "platform_load_mean_absolute_error_N": 1000. * absolute / n,
        "platform_load_rms_error_N": 1000. * (squared / n).sqrt(),
    })
}

fn error_at_tick(row: &Observation, fine: &Observation, side: usize) -> Value {
    let a = row.feet[side];
    let b = fine.feet[side];
    let both_loaded = a.load.iter().sum::<f64>() > LOADED && b.load.iter().sum::<f64>() > LOADED;
    json!({
        "platform_load_error_N": 1000. * (a.load[1] - b.load[1]),
        "cop_world_x_error_mm": both_loaded.then(|| 1000. * (a.world.unwrap().x - b.world.unwrap().x)),
        "cop_sole_xy_distance_mm": both_loaded.then(|| 1000. * a.local_xy.unwrap().distance(b.local_xy.unwrap())),
    })
}

fn events(lane: &Lane) -> [Option<usize>; 4] {
    // Never classify sliding or tumbling after a fall as forward recovery.
    report::events(
        &lane.samples,
        lane.outcome
            .fall
            .unwrap_or(END)
            .saturating_sub(1)
            .min(STRIDE_END),
    )
}

fn describe(lane: &Lane, end: usize) -> Value {
    let mut v = report::describe(lane, events(lane), end);
    v["first_fall_tick"] = json!(lane.outcome.fall);
    v["crossed"] = json!(lane.outcome.crossed);
    v["fallen_by_5500_ms"] = json!(lane.outcome.fall.is_some_and(|t| t <= 5500));
    v["at_5500_ms"] = report::snapshot(&lane.samples[5500]);
    v
}

fn against(lane: &Lane, fine: &Lane, end: usize) -> Result<Value> {
    let shared = last_matched_tick(lane, fine)?;
    let range = PUSH + 1..=end;
    let rows = lane.samples.get(range.clone()).unwrap_or_default();
    let reference = fine.samples.get(range).unwrap_or_default();
    let errors = [0, 1].map(|side| {
        let mut v = report::differences(rows, reference, side);
        v["platform_load"] = load_errors(rows, reference, side);
        v
    });
    let delay = events(lane)[3]
        .zip(events(fine)[3])
        .map(|(a, b)| a as i64 - b as i64);
    let fall_delay = lane
        .outcome
        .fall
        .zip(fine.outcome.fall)
        .map(|(a, b)| a as i64 - b as i64);
    let initial_com = DVec3::from(lane.samples[PUSH].sample.com_m);
    let reference_com = DVec3::from(fine.samples[PUSH].sample.com_m);
    Ok(json!({
        "last_matched_schedule_tick": shared,
        "first_stride_feet": errors,
        "standing_right_at_5500_ms": (end >= 5500).then(|| error_at_tick(&lane.samples[5500], &fine.samples[5500], 1)),
        "first_fall_delay_ms": fall_delay,
        "forward_recovery_delay_ms": delay,
        "com_difference_at_push_onset_mm": 1000. * initial_com.distance(reference_com),
    }))
}

pub(super) fn three(baseline: &Lane, pressure: &Lane, fine: &Lane) -> Result<Value> {
    let end = [baseline, pressure, fine]
        .into_iter()
        .filter_map(|lane| lane.outcome.fall)
        .min()
        .unwrap_or(END)
        .saturating_sub(1)
        .min(STRIDE_END);
    Ok(json!({
        "height_mm": height_json(fine.height_mm),
        "public_step_ms": 1,
        "public_solves_per_lane": END,
        "foot_order": ["left","right"],
        "comparison_load_threshold_N": 1.,
        "stride_comparison_ticks": (end > PUSH).then_some([PUSH + 1, end]),
        "baseline_pressure_last_matched_schedule_tick": last_matched_tick(baseline, pressure)?,
        "baseline": describe(baseline, end),
        "pressure": describe(pressure, end),
        "continuous_fine": describe(fine, end),
        "baseline_minus_fine": against(baseline, fine, end)?,
        "pressure_minus_fine": against(pressure, fine, end)?,
    }))
}
