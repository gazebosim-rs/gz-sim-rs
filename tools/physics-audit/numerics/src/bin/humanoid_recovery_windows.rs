// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare complete pushed walks while checking the unchanged approach to each intervention.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    collections::BTreeSet,
    error::Error,
    fs,
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const END: usize = 30_000;
const PUSH: usize = 3_380;
const LOAD: f64 = 0.001;

#[derive(Deserialize)]
struct Sample {
    tick: usize,
    com_m: [f64; 3],
    velocity_m_s: [f64; 3],
    pelvis_height_m: f64,
    tilt_rad: f64,
    floor_impulse_ns: [f64; 2],
    sill_impulse_ns: [f64; 2],
    other_support_impulse_ns: f64,
    rear_sole_x_m: [f64; 2],
}
#[derive(Deserialize, PartialEq)]
struct Interval {
    start: usize,
    end: usize,
}
#[derive(Deserialize)]
struct Schedule {
    refined_intervals: Vec<Interval>,
    refined_ticks: usize,
    native_solves: usize,
}

fn window(dir: &Path, cuts: usize) -> Result<(usize, usize)> {
    let s: Schedule = serde_json::from_slice(&fs::read(dir.join("landing.json"))?)?;
    let [w] = s.refined_intervals.as_slice() else {
        return Err("expected exactly one fixed intervention".into());
    };
    if !(w.start < w.end
        && w.end <= END
        && s.refined_ticks == w.end - w.start
        && s.native_solves == END + s.refined_ticks * (cuts - 1))
    {
        return Err("invalid native solve schedule".into());
    }
    Ok((w.start, w.end))
}

#[derive(Default)]
struct Platform {
    loaded: usize,
    unloaded: usize,
    carried: bool,
    loss: Option<usize>,
    return_tick: Option<usize>,
}

impl Platform {
    fn observe(&mut self, tick: usize, load: f64) {
        if load > LOAD {
            self.loaded += 1;
            self.unloaded = 0;
            if self.loaded == 20 {
                self.carried = true;
                if self.loss.is_some() {
                    self.return_tick.get_or_insert(tick - 19);
                }
            }
        } else {
            self.loaded = 0;
            self.unloaded += 1;
            if self.carried && self.unloaded == 20 {
                self.loss.get_or_insert(tick - 19);
            }
        }
    }
}

struct Oracle<'a> {
    world: &'a [u8],
    ordinary: Vec<&'a str>,
}

impl Oracle<'_> {
    fn inspect(&self, dir: &Path, control_cuts: Option<usize>) -> Result<Value> {
        if fs::read(dir.join("world.sdf"))? != self.world {
            return Err("authored world or force script differs".into());
        }
        let report: Value = serde_json::from_slice(&fs::read(dir.join("result.json"))?)?;
        if report["push_n"] != -60.
            || report["push_at"] != PUSH
            || report["push_ticks"] != 80
            || report["height_mm"] != 5
            || report["continuous"] != true
            || report["steps"] != 4
            || report["dynamic_solves"] != END
        {
            return Err("incompatible 60 N walking trial".into());
        }
        let cuts = report["reference_substeps"]
            .as_u64()
            .ok_or("missing substeps")? as usize;
        if ![1, 2, 4, 8, 16].contains(&cuts) {
            return Err("unsupported substep count".into());
        }
        let interval = if let Some(n) = control_cuts {
            if cuts != n || dir.join("landing.json").exists() {
                return Err("expected continuous reference".into());
            }
            None
        } else {
            if cuts <= 1 {
                return Err("intervention did not refine".into());
            }
            Some(window(dir, cuts)?)
        };
        let through = interval.map_or(if cuts == 1 { END } else { 0 }, |w| w.0);
        let trace = fs::read_to_string(dir.join("trace.jsonl"))?;
        let mut first_diff = None;
        let mut first_fall = None;
        let mut touchdown = None;
        let mut first_impulse = 0.;
        let mut landing_10ms = 0.;
        let mut last_sill = None;
        let mut platform = Platform::default();
        let mut supported = 0;
        let mut readings = Vec::new();
        let mut rear_escape = None;
        let mut outside = 0;
        let mut crossed = false;
        let mut count = 0;
        for (tick, line) in trace.lines().enumerate() {
            let s: Sample = serde_json::from_str(line)?;
            if s.tick != tick || tick > END {
                return Err("trace tick missing or reordered".into());
            }
            if self.ordinary[tick] != line {
                if tick <= through {
                    return Err(format!("different incoming state at tick {tick}").into());
                }
                first_diff.get_or_insert(tick);
            }
            if s.pelvis_height_m < 0.62 || s.tilt_rad > 0.6 || s.other_support_impulse_ns > LOAD {
                first_fall.get_or_insert(tick);
            }
            let right = s.floor_impulse_ns[1] + s.sill_impulse_ns[1];
            if tick == PUSH && right > LOAD {
                return Err("right foot already loaded when the push began".into());
            }
            if tick > PUSH && right > LOAD && touchdown.is_none() {
                touchdown = Some(tick);
                first_impulse = right;
            }
            if touchdown.is_some_and(|t| tick < t + 10) {
                landing_10ms += right;
            }
            if (PUSH..=7000).contains(&tick) {
                if s.sill_impulse_ns[1] > LOAD {
                    last_sill = Some(tick);
                }
                let rear = (0..2)
                    .filter(|&i| s.floor_impulse_ns[i] + s.sill_impulse_ns[i] > LOAD)
                    .map(|i| s.rear_sole_x_m[i])
                    .reduce(f64::min);
                if rear.is_some_and(|heel| s.com_m[0] < heel) {
                    outside += 1;
                    if outside == 20 {
                        rear_escape.get_or_insert(tick - 19);
                    }
                } else {
                    outside = 0;
                }
                if [3380, 3460, 3572, 3850, 5000, 6000, 7000].contains(&tick) {
                    readings.push(json!({
                        "tick": tick,
                        "com_x_m": s.com_m[0],
                        "right_sill_ns": s.sill_impulse_ns[1],
                        "rear_of_loaded_soles_x_m": rear
                    }));
                }
            }
            if (4000..=7000).contains(&tick) {
                platform.observe(tick, s.sill_impulse_ns[1]);
            }
            if (0..2).all(|i| s.floor_impulse_ns[i] + s.sill_impulse_ns[i] > 0.010)
                && s.tilt_rad < 0.15
                && glam::DVec3::from(s.velocity_m_s).length() < 0.05
            {
                supported += 1;
            } else {
                supported = 0;
            }
            crossed = (0..2).all(|i| s.rear_sole_x_m[i] > 0.160 && s.sill_impulse_ns[i] > LOAD);
            count += 1;
        }
        let landed = touchdown.ok_or("missing swing-foot landing")?;
        let placements = report["placements"]
            .as_array()
            .ok_or("missing placements")?;
        let recovered = first_fall.is_none()
            && crossed
            && placements.len() == 4
            && placements.iter().all(|s| s["landing_tick"].is_u64())
            && supported >= 500;
        if count != END + 1
            || report["terminal_double_support_ticks"] != supported
            || report["first_fall"] != json!(first_fall)
            || report["recovered"] != recovered
            || report["crossed"] != crossed
            || placements.first().and_then(|p| p["landing_tick"].as_u64()) != Some(landed as u64)
            || landed + 9 > END
        {
            return Err("trace does not support reported outcome".into());
        }
        Ok(json!({
            "name": dir.file_name().ok_or("missing trial name")?.to_str().ok_or("non-UTF-8 folder")?,
            "cuts": cuts,
            "window": interval,
            "exact_ordinary_prefix_through": through,
            "first_changed_tick": first_diff,
            "right_landing_tick": landed,
            "first_right_impulse_ns": first_impulse,
            "first_ten_right_impulse_ns": landing_10ms,
            "last_right_platform_load_through_7s": last_sill,
            "first_20ms_com_behind_rearmost_loaded_sole_through_7s": rear_escape,
            "first_20ms_platform_loss_after_4s": platform.loss,
            "first_20ms_platform_return_through_7s": platform.return_tick,
            "first_fall": first_fall,
            "crossed": crossed,
            "recovered": recovered,
            "terminal_double_support_ticks": supported,
            "placements": placements.iter().map(|s| &s["landing_tick"]).collect::<Vec<_>>(),
            "clock_readings": readings
        }))
    }
}

fn verify_prefix(a: &Path, b: &Path, through: usize) -> Result<()> {
    let trace = |p: &Path| fs::File::open(p.join("trace.jsonl")).map(|f| BufReader::new(f).lines());
    let mut first = trace(a)?;
    let mut second = trace(b)?;
    for i in 0..=through {
        let x = first.next().ok_or("truncated short branch")??;
        let y = second.next().ok_or("truncated long branch")??;
        if x != y {
            return Err(format!("nested intervals differ before branch at tick {i}").into());
        }
    }
    Ok(())
}

fn compare(dirs: &[PathBuf]) -> Result<Value> {
    if dirs.len() < 4 {
        return Err("supply ordinary, 2-cut continuous, 4-cut continuous and one or more fixed-window directories".into());
    }
    let world = fs::read(dirs[0].join("world.sdf"))?;
    let trace = fs::read_to_string(dirs[0].join("trace.jsonl"))?;
    let oracle = Oracle {
        world: &world,
        ordinary: trace.lines().collect(),
    };
    if oracle.ordinary.len() != END + 1 {
        return Err("truncated ordinary run".into());
    }
    let mut rows = Vec::new();
    let mut names = BTreeSet::new();
    for (i, dir) in dirs.iter().enumerate() {
        if !names.insert(dir.file_name().ok_or("unnamed trial")?) {
            return Err("duplicate trial label".into());
        }
        rows.push(oracle.inspect(dir, [1, 2, 4].get(i).copied())?);
    }
    let mut nested = Vec::new();
    for (i, a) in rows.iter().enumerate().skip(3) {
        for (j, b) in rows.iter().enumerate().skip(i + 1) {
            if a["cuts"] == b["cuts"] && a["window"][0] == b["window"][0] {
                let through = a["window"][1]
                    .as_u64()
                    .ok_or("missing first end")?
                    .min(b["window"][1].as_u64().ok_or("missing second end")?)
                    as usize;
                verify_prefix(&dirs[i], &dirs[j], through)?;
                nested.push(json!({
                    "a": a["name"],
                    "b": b["name"],
                    "matched_through": through
                }));
            }
        }
    }
    Ok(json!({
        "nested_window_prefixes": nested,
        "public_step_seconds": 0.001,
        "public_solves_per_walk": END,
        "right_load_threshold_ns": LOAD,
        "rows": rows
    }))
}

fn main() -> Result<()> {
    let dirs = std::env::args_os()
        .skip(1)
        .map(PathBuf::from)
        .collect::<Vec<_>>();
    println!("{}", serde_json::to_string_pretty(&compare(&dirs)?)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn requires_sustained_load_then_sustained_loss_and_return() {
        let mut p = Platform::default();
        for t in 4000..4030 {
            p.observe(t, 0.);
        }
        for t in 4030..4050 {
            p.observe(t, 0.2);
        }
        for t in 4050..4069 {
            p.observe(t, 0.);
        }
        p.observe(4069, 0.5);
        for t in 4070..4090 {
            p.observe(t, LOAD);
        }
        assert_eq!(p.loss, Some(4070));
        for t in 4090..4109 {
            p.observe(t, 0.5);
        }
        assert_eq!(p.return_tick, None);
        p.observe(4109, 0.5);
        assert_eq!(p.return_tick, Some(4090));
    }
}
