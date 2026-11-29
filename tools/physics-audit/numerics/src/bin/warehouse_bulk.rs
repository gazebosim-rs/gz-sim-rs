// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Verify four interleaved warehouse reader trials and pool their measured public ticks.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
#[derive(Deserialize, PartialEq, Eq)]
struct Motion {
    pose_rows: usize,
    twist_rows: usize,
    pose_entities: u64,
    public_ids: u64,
    absolute: u64,
    local: u64,
    twist_entities: u64,
    twists: u64,
}

#[derive(Deserialize)]
struct Trial {
    decks: usize,
    swept: bool,
    step_ns: u64,
    warmup: usize,
    poses: usize,
    twists: usize,
    calls: usize,
    transitions: Vec<(usize, usize, bool)>,
    samples: Vec<[u64; 2]>,
    #[serde(default)]
    motion_samples: Vec<(Motion, u64)>,
}

fn load(path: &Path, decks: usize, read: bool) -> Result<Trial> {
    let t: Trial = serde_json::from_slice(&fs::read(path)?)?;
    if t.decks != decks
        || !t.swept
        || t.step_ns != 10_000_000
        || t.warmup != 20
        || t.samples.len() != 240
        || t.calls != 260
        || t.poses != 4 * decks + 2
        || t.twists != decks
        || t.transitions != [(1, 1, true), (61, 0, true), (141, 1, false), (181, 2, true)]
    {
        return Err(format!("inconsistent workload at {}", path.display()).into());
    }
    if t.samples.iter().any(|s| s[0] == 0 || s[0] < s[1])
        || t.motion_samples.len() != if read { 240 } else { 0 }
    {
        return Err(format!("invalid sample counts or timing at {}", path.display()).into());
    }
    for ((physical, cost), s) in t.motion_samples.iter().zip(&t.samples) {
        if *cost == 0
            || *cost > s[0]
            || physical.pose_rows != t.poses
            || physical.twist_rows != t.twists
            || physical.twists != 0.25f64.to_bits().wrapping_mul(decks as u64)
        {
            return Err(format!("incomplete observation at {}", path.display()).into());
        }
    }
    Ok(t)
}

fn summary(mut times: Vec<u64>, dt: u64) -> Value {
    times.sort_unstable();
    let n = times.len();
    let quantile = |p: usize| times[(p * n).div_ceil(100) - 1];
    json!({"samples":n,"p50_ns":quantile(50),"p95_ns":quantile(95),"p99_ns":quantile(99),
           "rtf":dt as f64*n as f64/times.iter().sum::<u64>() as f64})
}
fn compare(dir: &Path, decks: usize) -> Result<Value> {
    let mut rows = Vec::new();
    let mut reference: Option<Vec<Motion>> = None;
    for mode in ["scalar", "bulk", "full", "sparse"] {
        let mut all = Vec::new();
        let mut read = Vec::new();
        let mut trials = Vec::new();
        for round in 1..=4 {
            let t = load(
                &dir.join(format!("{decks}-{round}-{mode}.json")),
                decks,
                matches!(mode, "scalar" | "bulk"),
            )?;
            let total: Vec<_> = t.samples.iter().map(|s| s[0]).collect();
            all.extend_from_slice(&total);
            trials.push(summary(total, t.step_ns));
            if !t.motion_samples.is_empty() {
                let (values, times): (Vec<_>, Vec<_>) = t.motion_samples.into_iter().unzip();
                if reference.as_ref().is_some_and(|r| r != &values) {
                    return Err("per-tick public motion reductions diverged".into());
                }
                reference.get_or_insert(values);
                read.extend(times);
            }
        }
        let read_cost = (!read.is_empty()).then(|| summary(read, 10_000_000));
        rows.push(json!({"mode":mode,"whole_tick":summary(all,10_000_000),"read":read_cost,"individual_runs":trials}));
    }
    Ok(json!({"decks":decks,"modes":rows}))
}
fn main() -> Result<()> {
    let dir = std::env::args()
        .nth(1)
        .ok_or("usage: warehouse_bulk TRIAL_DIRECTORY")?;
    let dir = Path::new(&dir);
    println!(
        "{}",
        serde_json::to_string_pretty(&[compare(dir, 1000)?, compare(dir, 100000)?])?
    );
    Ok(())
}
