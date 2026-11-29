// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare the same pushed humanoid over seven contact clocks.
use glam::DVec3;
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path, path::PathBuf};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Deserialize)]
struct Tick {
    tick: usize,
    com_m: [f64; 3],
    floor_impulse_ns: [f64; 2],
    sill_impulse_ns: [f64; 2],
}
impl Tick {
    fn right_impulse(&self) -> f64 {
        self.floor_impulse_ns[1] + self.sill_impulse_ns[1]
    }
}
struct Lane {
    trace: String,
    ticks: Vec<Tick>,
    result: Value,
}
fn read(dir: &Path, name: &str) -> Result<Value> {
    Ok(serde_json::from_slice(&fs::read(dir.join(name))?)?)
}
impl Lane {
    fn load(dir: &Path) -> Result<Self> {
        let trace = fs::read_to_string(dir.join("trace.jsonl"))?;
        let ticks = trace
            .lines()
            .map(serde_json::from_str::<Tick>)
            .collect::<std::result::Result<Vec<_>, _>>()?;
        let result = read(dir, "result.json")?;
        if ticks.iter().enumerate().any(|(i, t)| t.tick != i)
            || result["dynamic_solves"]
                .as_u64()
                .and_then(|n| n.checked_add(1))
                != Some(ticks.len() as u64)
        {
            return Err("missing or out-of-order public solve".into());
        }
        Ok(Self {
            trace,
            ticks,
            result,
        })
    }
    fn landing(&self, push: usize) -> Result<(usize, f64, f64)> {
        if self
            .ticks
            .get(push)
            .ok_or("missing incoming state")?
            .right_impulse()
            > 0.001
        {
            return Err("right foot already loaded at push".into());
        }
        let at = self
            .ticks
            .iter()
            .skip(push + 1)
            .find(|t| t.right_impulse() > 0.001)
            .ok_or("missing right-foot landing")?
            .tick;
        let ten = self.ticks.get(at..at + 10).ok_or("truncated landing")?;
        Ok((
            at,
            ten[0].right_impulse(),
            ten.iter().map(Tick::right_impulse).sum(),
        ))
    }
    fn require_match(&self, other: &Self, through: usize) -> Result<()> {
        if through >= self.ticks.len()
            || !self
                .trace
                .lines()
                .take(through + 1)
                .eq(other.trace.lines().take(through + 1))
        {
            return Err("incoming public physics history differs".into());
        }
        Ok(())
    }
}
fn bounds(dir: &Path, cuts: u64, len: usize) -> Result<(usize, usize)> {
    let schedule = read(dir, "landing.json")?;
    let intervals = schedule["refined_intervals"]
        .as_array()
        .ok_or("missing schedule")?;
    let mut first = None;
    let mut until = 0;
    let mut total = 0;
    for span in intervals {
        let start = span["start"].as_u64().ok_or("missing start")? as usize;
        let end = span["end"].as_u64().ok_or("missing end")? as usize;
        if start >= end || end >= len || first.is_some() && start <= until {
            return Err("invalid or unmerged window".into());
        }
        first.get_or_insert((start, end));
        until = end;
        total += end - start;
    }
    if schedule["refined_ticks"] != total
        || schedule["native_solves"] != ((len - 1) as u64 + (cuts - 1) * total as u64)
    {
        return Err("inconsistent native budget".into());
    }
    first.ok_or_else(|| "landing never refined".into())
}
fn compare(dirs: &[PathBuf]) -> Result<Value> {
    if dirs.len() != 7 {
        return Err(
            "usage: humanoid_landing_check COARSE WINDOW2 WINDOW4 WINDOW8 WINDOW16 AUTO4 WHOLE4"
                .into(),
        );
    }
    let lanes = dirs
        .iter()
        .map(|p| Lane::load(p))
        .collect::<Result<Vec<_>>>()?;
    let coarse = &lanes[0];
    let reference = &lanes[4];
    let push = coarse.result["push_at"]
        .as_u64()
        .ok_or("missing scheduled push")? as usize;
    let (anchor, first, ten) = reference.landing(push)?;
    let len = coarse.ticks.len();
    let fixed = bounds(&dirs[4], 16, len)?;
    if !(fixed.0 < anchor && anchor + 9 <= fixed.1) {
        return Err("matched window misses impact".into());
    }
    let world = fs::read(dirs[0].join("world.sdf"))?;
    let mut rows = Vec::new();
    for ((lane, dir), (i, (name, cuts))) in lanes.iter().zip(dirs).zip(
        [
            ("ordinary", 1),
            ("window2", 2),
            ("window4", 4),
            ("window8", 8),
            ("window16", 16),
            ("automatic", 4),
            ("continuous4", 4),
        ]
        .into_iter()
        .enumerate(),
    ) {
        if fs::read(dir.join("world.sdf"))? != world
            || lane.ticks.len() != len
            || lane.result["reference_substeps"] != cuts
            || lane.result["continuous"] != true
        {
            return Err("incompatible course, public clock or solver settings".into());
        }
        let (land, impulse, sum) = lane.landing(push)?;
        let matched = if (1..=5).contains(&i) {
            let window = bounds(dir, cuts, len)?;
            if (i < 5 && window != fixed) || !(window.0 < land && land + 9 <= window.1) {
                return Err("selected interval does not cover the landing".into());
            }
            coarse.require_match(lane, window.0)?;
            Some(window.0)
        } else {
            None
        };
        let offset =
            |t: &Tick, u: &Tick| DVec3::from(t.com_m).distance(DVec3::from(u.com_m)) * 1000.;
        let trajectory = lane.ticks[anchor..anchor + 10]
            .iter()
            .zip(&reference.ticks[anchor..anchor + 10])
            .map(|(t, u)| offset(t, u))
            .fold(0., f64::max);
        let fixed_sum: f64 = lane.ticks[anchor..anchor + 10]
            .iter()
            .map(Tick::right_impulse)
            .sum();
        rows.push(json!({"lane":name,"prefix_matches_ordinary_through_tick":matched,"first_loaded_tick":land,"first_impulse_ns":impulse,"landing_10ms_ns":sum,"first_error_ns":impulse-first,"landing_10ms_error_ns":sum-ten,"common_10ms_error_ns":fixed_sum-ten,"common_10ms_peak_com_error_mm":trajectory,"end_com_error_mm":offset(lane.ticks.last().ok_or("missing end")?,reference.ticks.last().ok_or("missing reference end")?)}));
    }
    Ok(
        json!({"push_n":coarse.result["push_n"],"matched_window":[fixed.0,fixed.1],"common_10ms_start_tick":anchor,"public_ticks":len-1,"lanes":rows}),
    )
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

    fn lane(impulses: &[f64]) -> Lane {
        let ticks = impulses
            .iter()
            .enumerate()
            .map(|(tick, up)| Tick {
                tick,
                com_m: [0.; 3],
                floor_impulse_ns: [0., up * 0.25],
                sill_impulse_ns: [0., up * 0.75],
            })
            .collect();
        Lane {
            ticks,
            trace: impulses.iter().map(|up| format!("{up}\n")).collect(),
            result: Value::Null,
        }
    }
    #[test]
    fn landing_includes_both_surfaces_and_exactly_ten_samples() {
        let mut impulses = vec![0.; 18];
        impulses[2..12].fill(1.);
        impulses[2] = 2.;
        impulses[12] = 50.;
        let a = lane(&impulses);
        assert_eq!(a.landing(0).unwrap(), (2, 2., 11.));
        assert!(a.landing(2).is_err());
        assert!(a.landing(20).is_err());
        assert!(lane(&[0.; 12]).landing(0).is_err());
        assert!(lane(&[0., 1.]).landing(0).is_err());
        impulses[3] = 0.;
        let b = lane(&impulses);
        assert!(a.require_match(&b, 2).is_ok());
        assert!(a.require_match(&b, 3).is_err());
        assert!(a.require_match(&a, 18).is_err());
        assert!(compare(&[]).is_err());
    }
}
