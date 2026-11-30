// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare two installed warehouse executables using identical swept sensor demand.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path, process::Command};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Deserialize, PartialEq)]
struct Workload {
    decks: usize,
    swept: bool,
    step_ns: u64,
    warmup: usize,
    calls: usize,
    poses: usize,
    twists: usize,
    transitions: Vec<(usize, usize, bool)>,
    sample_columns: Vec<String>,
}
#[derive(Deserialize)]
struct Trial {
    #[serde(flatten)]
    workload: Workload,
    samples: Vec<[u64; 2]>,
}

fn summary(steps: &mut [u64], dt: u64) -> Value {
    steps.sort_unstable();
    let total = steps.iter().map(|&ns| u128::from(ns)).sum::<u128>();
    let quantile = |p: usize| steps[(steps.len() * p).div_ceil(100) - 1];
    json!({"ticks":steps.len(),"p50_ns":quantile(50),"p95_ns":quantile(95),
        "p99_ns":quantile(99),"mean_real_time_factor":dt as f64 * steps.len() as f64 / total as f64})
}

fn compare(
    binaries: [&Path; 2],
    out: &Path,
    decks: usize,
    ticks: usize,
    pairs: usize,
    cache_local: bool,
) -> Result<()> {
    if !(3..=100000).contains(&decks) || ticks == 0 || pairs == 0 || !pairs.is_multiple_of(2) {
        return Err(
            "use 3–100000 decks, a positive tick count and a positive even pair count".into(),
        );
    }
    fs::create_dir(out)?;
    let mut result = Vec::new();
    let mut workload = None;
    for (i, reader) in ["sparse", "full"].into_iter().enumerate() {
        let mut population = [Vec::new(), Vec::new()];
        let mut repeats = [Vec::new(), Vec::new()];
        for pair in 0..pairs {
            let first = (pair + i) % 2;
            for index in [first, 1 - first] {
                let version = ["before", "after"][index];
                let path = out.join(format!("{reader}-{version}-{pair}.json"));
                let mut command = Command::new(binaries[index]);
                if cache_local && index == 1 {
                    command.arg("--prefer-shared-cache");
                }
                let status = command
                    .args([
                        "--swept",
                        "--reader",
                        reader,
                        "--decks",
                        &decks.to_string(),
                        "--ticks",
                        &ticks.to_string(),
                    ])
                    .stdout(fs::File::create(&path)?)
                    .stderr(fs::File::create(path.with_extension("stderr"))?)
                    .status()?;
                if !status.success() {
                    return Err(format!(
                        "warehouse {version} exited with {status}. See {}",
                        path.with_extension("stderr").display()
                    )
                    .into());
                }
                let trial: Trial = serde_json::from_reader(fs::File::open(path)?)?;
                if trial.workload.decks != decks
                    || !trial.workload.swept
                    || trial.workload.step_ns != 10_000_000
                    || trial.workload.poses != decks * 4 + 2
                    || trial.workload.twists != decks
                    || trial.workload.warmup != 20
                    || ticks.checked_add(trial.workload.warmup) != Some(trial.workload.calls)
                    || trial.workload.sample_columns != ["total_ns", "four_gates_ns"]
                    || trial.samples.len() != ticks
                    || trial.samples.iter().any(|s| s[0] == 0 || s[1] > s[0])
                    || workload.as_ref().is_some_and(|w| w != &trial.workload)
                {
                    return Err(
                        "timed workload, public observations or sensor transitions disagree".into(),
                    );
                }
                let mut costs: Vec<_> = trial.samples.into_iter().map(|s| s[0]).collect();
                population[index].extend_from_slice(&costs);
                repeats[index].push(summary(&mut costs, trial.workload.step_ns));
                workload.get_or_insert(trial.workload);
            }
        }
        let dt = workload.as_ref().ok_or("empty trial set")?.step_ns;
        result.push(json!({"reader":reader, "before":summary(&mut population[0],dt),
            "after":summary(&mut population[1],dt),"individual_before":repeats[0],"individual_after":repeats[1]}));
    }
    let report = json!({"decks":decks,"ticks_per_trial":ticks,"pairs_per_reader":pairs,"prefer_shared_cache_on_after":cache_local,"readers":result});
    fs::write(
        out.join("comparison.json"),
        serde_json::to_string_pretty(&report)? + "\n",
    )?;
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1).collect::<Vec<_>>();
    let cache_local = args.last().is_some_and(|s| s == "--prefer-shared-cache");
    if cache_local {
        args.pop();
    }
    let [before, after, dest, decks, ticks, pairs] = args.as_slice() else {
        return Err("usage: warehouse_pair BEFORE AFTER NEW_DIRECTORY DECKS TICKS EVEN_PAIRS [--prefer-shared-cache]".into());
    };
    compare(
        [Path::new(before), Path::new(after)],
        Path::new(dest),
        decks.parse()?,
        ticks.parse()?,
        pairs.parse()?,
        cache_local,
    )
}
