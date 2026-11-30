// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Locate persistent support and motion differences on the walking course’s first stride.
use glam::DVec3;
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, ops::Range, path::Path};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

// The trace integrates contact impulse per 1 ms controller interval. This is 1 N.
const LOADED: f64 = 0.001;
const STRIDE_TICKS: usize = 7000;
#[derive(Deserialize)]
struct Trial {
    push_at: usize,
    push_ticks: usize,
    push_n: f64,
    height_mm: u16,
    steps: u16,
    dynamic_solves: usize,
    first_fall: Option<usize>,
    recovered: bool,
}
#[derive(Deserialize, Default, Clone)]
struct Row {
    tick: usize,
    com_m: [f64; 3],
    velocity_m_s: [f64; 3],
    tilt_rad: f64,
    floor_impulse_ns: [f64; 2],
    sill_impulse_ns: [f64; 2],
    rear_sole_x_m: [f64; 2],
    pelvis_height_m: f64,
    other_support_impulse_ns: f64,
}
impl Row {
    fn rear_margin(&self) -> f64 {
        self.com_m[0] - self.rear_sole_x_m[0].min(self.rear_sole_x_m[1])
    }
    fn fell(&self) -> bool {
        self.pelvis_height_m < 0.62 || self.tilt_rad > 0.6 || self.other_support_impulse_ns > LOADED
    }
}
struct Lane {
    world: Vec<u8>,
    result: Trial,
    raw: String,
    rows: Vec<Row>,
}
impl Lane {
    fn open(dir: &Path) -> Result<Self> {
        let world = fs::read(dir.join("world.sdf"))?;
        let raw = fs::read_to_string(dir.join("trace.jsonl"))?;
        let result: Trial = serde_json::from_slice(&fs::read(dir.join("result.json"))?)?;
        let rows = raw
            .lines()
            .map(serde_json::from_str::<Row>)
            .collect::<std::result::Result<Vec<_>, _>>()?;
        if result.dynamic_solves.checked_add(1) != Some(rows.len())
            || rows.iter().enumerate().any(|(t, r)| r.tick != t)
            || rows.iter().position(Row::fell) != result.first_fall
        {
            return Err(
                "truncated trace, out-of-order public clock or incorrect fall receipt".into(),
            );
        }
        Ok(Self {
            world,
            result,
            raw,
            rows,
        })
    }
}

/// Return the first tick of the first complete run, never its confirmation tick.
fn first_run(
    window: Range<usize>,
    count: usize,
    mut condition: impl FnMut(usize) -> bool,
) -> Option<usize> {
    let mut length = 0;
    for i in window {
        if condition(i) {
            length += 1;
            if length == count {
                return Some(i + 1 - length);
            }
        } else {
            length = 0;
        }
    }
    None
}
fn right_touchdown(rows: &[Row], window: Range<usize>) -> Option<usize> {
    window
        .into_iter()
        .find(|&i| rows[i].sill_impulse_ns[1] > LOADED)
}
fn stride_events(rows: &[Row], window: Range<usize>) -> Value {
    let landing = right_touchdown(rows, window.clone());
    let bridge = landing.and_then(|t| {
        first_run(t..window.end, 10, |i| {
            rows[i].sill_impulse_ns[1] > LOADED && rows[i].floor_impulse_ns[1] > LOADED
        })
    });
    let floor_only = bridge.and_then(|t| {
        first_run(t..window.end, 50, |i| {
            rows[i].sill_impulse_ns[1] <= LOADED && rows[i].floor_impulse_ns[1] > LOADED
        })
    });
    let backward =
        bridge.and_then(|t| first_run(t..window.end, 100, |i| rows[i].velocity_m_s[0] < -0.010));
    let reversal = backward
        .and_then(|t| first_run(t + 100..window.end, 50, |i| rows[i].velocity_m_s[0] > 0.010));
    let over_heel =
        landing.and_then(|t| first_run(t..window.end, 10, |i| rows[i].rear_margin() < 0.));
    json!({"right_sill_touchdown":landing,"right_floor_and_sill_10ms":bridge,
        "right_floor_only_50ms_after_bridge":floor_only,"backward_100ms_after_bridge":backward,
        "forward_50ms_after_backward":reversal,"com_behind_both_rear_soles_10ms":over_heel})
}
fn thresholds(a: &[Row], b: &[Row], window: Range<usize>) -> Value {
    let first = |threshold| {
        first_run(window.clone(), 10, |i| {
            DVec3::from(a[i].com_m).distance(DVec3::from(b[i].com_m)) > threshold
        })
    };
    let support =
        |i: usize| (a[i].sill_impulse_ns[1] > LOADED) != (b[i].sill_impulse_ns[1] > LOADED);
    json!({"right_platform_load_disagrees_1ms":first_run(window.clone(),1,support),
        "right_platform_load_disagrees_5ms":first_run(window.clone(),5,support),
        "com_difference_over_1mm_10ms":first(0.001),"com_difference_over_10mm_10ms":first(0.010),
        "tilt_difference_over_0p01rad_10ms":first_run(window,10,|i|(a[i].tilt_rad-b[i].tilt_rad).abs()>0.010)})
}
fn prefix(a: &str, b: &str, end: usize, required: Option<usize>) -> Result<Option<usize>> {
    let first = a
        .split_inclusive('\n')
        .zip(b.split_inclusive('\n'))
        .take(end + 1)
        .position(|(x, y)| x != y);
    if required.is_some_and(|t| t > end || first.is_some_and(|f| f <= t)) {
        return Err("public physics histories fail the requested matched-prefix check".into());
    }
    Ok(first)
}
fn snapshot(r: &Row) -> Value {
    json!({"com_m":r.com_m,"velocity_m_s":r.velocity_m_s,"tilt_rad":r.tilt_rad,
        "right_floor_impulse_ns":r.floor_impulse_ns[1],"right_platform_impulse_ns":r.sill_impulse_ns[1],
        "com_to_rearmost_heel_x_m":r.rear_margin()})
}
fn compare(a: &Lane, b: &Lane, required: Option<usize>) -> Result<Value> {
    let ra = &a.result;
    let rb = &b.result;
    let last = ra.dynamic_solves.min(rb.dynamic_solves);
    let push = ra.push_at;
    let pulse_end = push
        .checked_add(ra.push_ticks)
        .ok_or("invalid push duration")?;
    let end = (STRIDE_TICKS).min(last);
    if a.world != b.world
        || ra.height_mm != rb.height_mm
        || ra.steps != rb.steps
        || ra.push_n != rb.push_n
        || ra.push_at != rb.push_at
        || ra.push_ticks != rb.push_ticks
        || ra.push_ticks == 0
        || pulse_end >= end
    {
        return Err(
            "expected the same course, first-stride push and complete pulse in both traces".into(),
        );
    }
    let divergent = prefix(&a.raw, &b.raw, last, required)?;
    let first_stride = push + 1..end + 1;
    let outcomes = |lane: &Lane| {
        json!({"first_stride":stride_events(&lane.rows,first_stride.clone()),
        "trace_end_tick":lane.result.dynamic_solves,"first_fall":lane.result.first_fall,
        "recovered_by_trace_end":lane.result.recovered})
    };
    let impacts = [a, b]
        .into_iter()
        .filter_map(|lane| right_touchdown(&lane.rows, first_stride.clone()))
        .flat_map(|t| [t, t + 1]);
    let samples = [push, pulse_end, 4000, 4500, 5000, 5500, 6000, end]
        .into_iter()
        .chain(impacts)
        .filter(|&t| t <= last)
        .collect::<std::collections::BTreeSet<_>>()
        .into_iter()
        .map(|t| json!({"tick":t,"a":snapshot(&a.rows[t]),"b":snapshot(&b.rows[t])}))
        .collect::<Vec<_>>();
    Ok(
        json!({"common_trace_end_tick":last,"first_different_public_row":divergent,
        "requested_identical_through_tick":required,"first_stride_analysis_ticks":[push+1,end],
        "push_onset_com_difference_mm":1000.*DVec3::from(a.rows[push].com_m).distance(DVec3::from(b.rows[push].com_m)),
        "from_world_load":thresholds(&a.rows,&b.rows,0..end+1),
        "after_push_starts":thresholds(&a.rows,&b.rows,first_stride.clone()),
        "a":outcomes(a),"b":outcomes(b),"samples":samples}),
    )
}

fn main() -> Result<()> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    let (a, b, required) = match args.as_slice() {
        [a, b] => (a, b, None),
        [a, b, opt, t] if opt == "--match-through" => (a, b, Some(t.parse()?)),
        _ => {
            return Err(
                "usage: humanoid_recovery_trace TRIAL_A TRIAL_B [--match-through TICK]".into(),
            );
        }
    };
    let report = compare(
        &Lane::open(Path::new(a))?,
        &Lane::open(Path::new(b))?,
        required,
    )?;
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn brief_load_flicker_and_unloaded_air_do_not_create_a_floor_transfer() {
        let mut rows = vec![Row::default(); 140];
        for r in &mut rows[10..] {
            r.sill_impulse_ns[1] = 0.5;
        }
        for r in &mut rows[20..] {
            r.floor_impulse_ns[1] = 0.3;
        }
        for r in &mut rows[31..80] {
            r.sill_impulse_ns[1] = 0.;
        }
        for r in &mut rows[90..] {
            r.sill_impulse_ns[1] = LOADED;
        }
        let e = stride_events(&rows, 0..140);
        assert_eq!(e["right_sill_touchdown"], 10);
        assert_eq!(e["right_floor_and_sill_10ms"], 20);
        assert_eq!(e["right_floor_only_50ms_after_bridge"], 90);
        rows[95].floor_impulse_ns[1] = 0.;
        assert!(stride_events(&rows, 0..140)["right_floor_only_50ms_after_bridge"].is_null());
    }
    #[test]
    fn backward_excursion_requires_passing_the_rear_of_both_soles() {
        let mut rows = vec![
            Row {
                rear_sole_x_m: [-0.2, -0.1],
                sill_impulse_ns: [0., 0.002],
                ..Default::default()
            };
            25
        ];
        for r in &mut rows {
            r.com_m[0] = -0.15;
        }
        for r in &mut rows[15..] {
            r.com_m[0] = -0.22;
        }
        assert_eq!(
            stride_events(&rows, 0..25)["com_behind_both_rear_soles_10ms"],
            15
        );
        assert!(stride_events(&rows, 0..24)["com_behind_both_rear_soles_10ms"].is_null());
    }
    #[test]
    fn forward_recovery_requires_a_sustained_reversal_after_moving_backward() {
        let mut rows = vec![
            Row {
                sill_impulse_ns: [0., 0.5],
                floor_impulse_ns: [0., 0.2],
                velocity_m_s: [0.1, 0., 0.],
                ..Default::default()
            };
            275
        ];
        for row in &mut rows[25..125] {
            row.velocity_m_s[0] = -0.011;
        }
        rows[173].velocity_m_s[0] = 0.010;
        assert_eq!(
            stride_events(&rows, 0..275)["forward_50ms_after_backward"],
            174
        );
        assert!(stride_events(&rows, 0..223)["forward_50ms_after_backward"].is_null());
    }
    #[test]
    fn matching_includes_the_split_row_and_detects_unobserved_fields() {
        let a = "same\nsame\n+0\n";
        let b = "same\nsame\n-0\n";
        assert_eq!(prefix(a, b, 2, Some(1)).unwrap(), Some(2));
        assert!(prefix(a, b, 2, Some(2)).is_err());
        assert!(prefix(a, a, 2, Some(3)).is_err());
        assert!(prefix(a, a, 2, Some(2)).unwrap().is_none());
    }
    #[test]
    fn thresholds_timestamp_onset_and_respect_analysis_window() {
        let a = vec![Row::default(); 26];
        let mut b = a.clone();
        for r in &mut b[4..11] {
            r.com_m[1] = 0.002;
        }
        for r in &mut b[13..] {
            r.com_m[0] = 0.011;
            r.tilt_rad = 0.04;
        }
        let t = thresholds(&a, &b, 0..26);
        assert_eq!(t["com_difference_over_1mm_10ms"], 13);
        assert_eq!(t["tilt_difference_over_0p01rad_10ms"], 13);
        assert!(thresholds(&a, &b, 20..26)["com_difference_over_1mm_10ms"].is_null());
    }
}
