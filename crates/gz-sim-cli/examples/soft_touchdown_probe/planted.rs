// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A single post-contact intervention on each of two previously intermittent landings.
use super::*;
use continuity::Continuity;
use serde_json::{Value, json};
use transfer::{HORIZON, Transfer};

// The largest fresh-course reload and the longest repeat-course gap, respectively.
pub(super) const CASES: [Case; 2] = [
    Case {
        course: Course::Softened { seed: 5927 },
        step: 5,
        first_load_ms: 14048,
        impulse_1ms_ns: 0.9132100349147996,
        impulse_20ms_ns: 3.571043570102424,
    },
    Case {
        course: Course::Softened { seed: 4093 },
        step: 3,
        first_load_ms: 8027,
        impulse_1ms_ns: 0.4807990822109831,
        impulse_20ms_ns: 1.0023263391878252,
    },
];

fn describe(trial: &Trial, side: usize) -> Result<Value> {
    let start = trial.landing - trial.first();
    // Retain 19 trailing ticks so even a reload on the last millisecond has a full pulse.
    let rows = trial
        .rows
        .get(start..start + HORIZON + 19)
        .ok_or("missing complete transfer or trailing reload samples")?;
    let window = Window::measure(&trial.rows, start, HORIZON, side)?;
    for (i, row) in rows.iter().enumerate() {
        if row.tick_ms != trial.landing + i
            || !row
                .vertical_ground_impulses_ns
                .iter()
                .all(|j| j.is_finite() && *j >= 0.)
            || !row.foot_positions_m.iter().flatten().all(|v| v.is_finite())
        {
            return Err("invalid transfer sample".into());
        }
    }
    let mut report = trial.landing_report(trial.landing, side)?;
    report["first_400_ms"] = json!(window);
    // A transfer can release after the main window. Count any later loss and
    // measure the motion until the next gait cycle without changing the horizon.
    let later = start + HORIZON;
    report["remainder_of_step"] = json!(Window::measure(
        &trial.rows,
        later,
        trial.rows.len() - later,
        side
    )?);
    let feet = [0, 1].map(|foot| {
        let load = std::array::from_fn(|i| rows[i].vertical_ground_impulses_ns[foot]);
        let x = std::array::from_fn(|i| rows[i].foot_positions_m[foot][0]);
        let reload_offsets: Vec<_> = (1..HORIZON)
            .filter(|&i| load[i] > LOADED_NS && load[i - 1] <= LOADED_NS)
            .collect();
        let origin = DVec3::from(rows[0].foot_positions_m[foot]);
        let max_drift = rows[..HORIZON]
            .iter()
            .map(|row| DVec3::from(row.foot_positions_m[foot]).distance(origin))
            .fold(0., f64::max);
        let displacement = DVec3::from(rows[HORIZON - 1].foot_positions_m[foot]) - origin;
        json!({
            "transfer": Transfer::measure(&load),
            "continuity": Continuity::measure(&load, &x),
            "reload_offsets_ms": reload_offsets,
            "max_displacement_from_touchdown_m": max_drift,
            "displacement_from_touchdown_m": displacement.to_array(),
        })
    });
    report["feet"] = json!(feet);
    Ok(report)
}

pub(super) fn comparison(
    case: &Case,
    side: usize,
    baseline: &Trial,
    candidate: &Trial,
) -> Result<Value> {
    let landing = baseline.landing;
    if landing != candidate.landing {
        return Err("first contact shifted before the transfer intervention".into());
    }
    let changed = first_change(baseline, candidate, landing)?;
    let first_command = candidate
        .rows
        .iter()
        .find(|r| r.planted_transfer.is_some())
        .ok_or("missing planted-transfer telemetry")?
        .tick_ms;
    if first_command != landing + 1 || baseline.rows.iter().any(|r| r.planted_transfer.is_some()) {
        return Err("transfer command does not follow the matched contact".into());
    }
    let mut next_tick = first_command;
    for pair in candidate.rows.windows(2) {
        let Some(command) = &pair[1].planted_transfer else {
            continue;
        };
        if pair[1].tick_ms != next_tick
            || command.touchdown_tick != landing as u64
            || command.swing_foot != side
            || usize::from(command.step_index) + 1 != case.step
            || !command.extension_m.is_finite()
            || !command.horizontal_adjustment_m.is_finite()
            || !(0.0..=1.0).contains(&command.minimum_share)
            || command.previous_impulse_ns != pair[0].vertical_ground_impulses_ns[side]
        {
            return Err("transfer telemetry does not match the preceding interval".into());
        }
        next_tick += 1;
    }
    Ok(json!({
        "seed": match case.course {Course::Softened {seed} => seed, _ => return Err("expected softened baseline".into())},
        "step": case.step,
        "swing_foot": side,
        "liftoff_ms": baseline.liftoff,
        "common_window_start_ms": landing,
        "last_identical_native_ms": changed - 1,
        "first_changed_native_ms": changed,
        "first_planted_command_ms": first_command,
        "planted_command_ticks": next_tick - first_command,
        "softened": describe(baseline, side)?,
        "planted": describe(candidate, side)?,
    }))
}

#[cfg(test)]
#[path = "planted_tests.rs"]
mod tests;
