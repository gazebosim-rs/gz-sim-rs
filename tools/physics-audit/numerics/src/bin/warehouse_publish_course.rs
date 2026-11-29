// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare complete warehouse ticks at identical counts, clocks and observations.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Deserialize)]
struct Trial {
    decks: usize,
    poses: usize,
    twists: usize,
    calls: usize,
    step_ns: u64,
    warmup: usize,
    swept: bool,
    transitions: Vec<(usize, usize, bool)>,
    samples: Vec<Vec<u64>>,
    #[serde(default)]
    motion_samples: Vec<(Value, u64)>,
}

fn stats(mut ns: Vec<u64>) -> Value {
    ns.sort_unstable();
    let n = ns.len();
    let q = |p: usize| ns[(n * p).div_ceil(100) - 1];
    json!({"ticks":n,"p50_ns":q(50),"p95_ns":q(95),"p99_ns":q(99),
        "sim_seconds_per_wall_second": (n as f64 * 10_000_000.) / ns.iter().sum::<u64>() as f64})
}

fn read(path: &Path, decks: usize, mode: &str, fused: bool, profile: bool) -> Result<Trial> {
    let run: Trial = serde_json::from_slice(&fs::read(path)?)?;
    validate(&run, decks, mode, fused, profile)
        .map_err(|error| format!("{}: {error}", path.display()))?;
    Ok(run)
}

fn validate(run: &Trial, decks: usize, mode: &str, fused: bool, profile: bool) -> Result<()> {
    let n = run.samples.len();
    if run.decks != decks
        || !run.swept
        || run.warmup != 20
        || run.step_ns != 10_000_000
        || run.poses != 4 * decks + 2
        || run.twists != decks
        || n != 240
        || run.calls != n + run.warmup
        || run.transitions != [(1, 1, true), (61, 0, true), (141, 1, false), (181, 2, true)]
    {
        return Err("clock, event or inventory mismatch".into());
    }
    let width = if profile { 7 } else { 2 };
    for row in &run.samples {
        if row.len() != width || row[1] == 0 || row[0] < row[1..].iter().sum::<u64>() {
            return Err("invalid timers".into());
        }
        if profile
            && (row[4] == 0
                || (fused && (row[6] == 0 || row[2] + row[3] + row[5] != 0))
                || (!fused && (row[2] == 0 || row[6] != 0 || row[3] + row[5] == 0)))
        {
            return Err("unexpected publication route".into());
        }
    }
    if run.motion_samples.len() != if mode == "bulk" { n } else { 0 } {
        return Err("wrong count of full public reductions".into());
    }
    for ((value, ns), row) in run.motion_samples.iter().zip(&run.samples) {
        if *ns == 0
            || *ns > row[0]
            || value["twist_rows"] != decks
            || value["pose_rows"] != run.poses
            || value["twists"] != 0.25f64.to_bits().wrapping_mul(decks as u64)
        {
            return Err("invalid full motion read".into());
        }
    }
    Ok(())
}

fn compare(folder: &Path, decks: usize, mode: &str, profile: bool) -> Result<Value> {
    let mut reference = None;
    let mut results = Vec::new();
    for policy in ["ordinary", "fused"] {
        let mut all = Vec::new();
        let mut publication = Vec::new();
        let mut hierarchy_and_link = Vec::new();
        let mut attachments = Vec::new();
        let mut reader = Vec::new();
        let mut rounds = Vec::new();
        for i in 1..=if profile { 3 } else { 4 } {
            let run = read(
                &folder.join(format!("{decks}-{i}-{mode}-{policy}.json")),
                decks,
                mode,
                policy == "fused",
                profile,
            )?;
            let times: Vec<_> = run.samples.iter().map(|r| r[0]).collect();
            all.extend_from_slice(&times);
            rounds.push(stats(times));
            let (values, durations): (Vec<_>, Vec<_>) = run.motion_samples.into_iter().unzip();
            if reference.get_or_insert_with(|| values.clone()) != &values {
                return Err("per-tick public motion differs across trials".into());
            }
            reader.extend(durations);
            if profile {
                for row in run.samples {
                    publication.push(row[2..].iter().sum());
                    attachments.push(row[4]);
                    hierarchy_and_link.push(row[2] + row[3] + row[5] + row[6]);
                }
            }
        }
        let mut result = json!({"policy":policy,"whole_tick":stats(all),"runs":rounds});
        if !reader.is_empty() {
            result["read"] = stats(reader);
        }
        if profile {
            result["publication"] = stats(publication);
            result["body_model_local"] = stats(hierarchy_and_link);
            result["attachments"] = stats(attachments);
        }
        results.push(result);
    }
    Ok(json!({"decks":decks,"mode":mode,"policies":results}))
}

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1);
    let folder = args
        .next()
        .ok_or("usage: warehouse_publish_course DIR [--profile]")?;
    let profile = match args.next() {
        None => false,
        Some(s) if s == "--profile" => true,
        _ => return Err("expected --profile".into()),
    };
    let modes: &[_] = if profile {
        &["bulk"]
    } else {
        &["bulk", "full", "sparse"]
    };
    let mut table = Vec::new();
    for decks in [1000, 100000] {
        for mode in modes {
            table.push(compare(Path::new(&folder), decks, mode, profile)?);
        }
    }
    println!("{}", serde_json::to_string_pretty(&table)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_rows_wrong_route_and_invalid_clock_are_rejected() {
        let mut routed = Trial {
            decks: 1000,
            poses: 4002,
            twists: 1000,
            calls: 260,
            step_ns: 10_000_000,
            warmup: 20,
            swept: true,
            transitions: vec![(1, 1, true), (61, 0, true), (141, 1, false), (181, 2, true)],
            samples: vec![vec![100, 2, 0, 0, 11, 0, 17]; 240],
            motion_samples: Vec::new(),
        };
        assert!(validate(&routed, 1000, "sparse", true, true).is_ok());
        assert!(validate(&routed, 1000, "bulk", true, true).is_err());
        assert!(validate(&routed, 1000, "sparse", false, true).is_err());
        assert!(validate(&routed, 100000, "sparse", true, true).is_err());
        routed.samples[1][0] = 3;
        assert!(validate(&routed, 1000, "sparse", true, true).is_err());
        routed.samples[1][0] = 100;
        let sums = json!({"twist_rows":1000,"pose_rows":4002,"twists":0.25f64.to_bits().wrapping_mul(1000)});
        routed.motion_samples = vec![(sums, 20); 240];
        assert!(validate(&routed, 1000, "bulk", true, true).is_ok());
        routed.motion_samples[47].0["pose_rows"] = json!(4001);
        assert!(validate(&routed, 1000, "bulk", true, true).is_err());
    }

    #[test]
    fn nearest_rank_and_rates_include_tail_ticks() {
        let report = stats((1..=100).collect());
        assert_eq!(report["p50_ns"], 50);
        assert_eq!(report["p95_ns"], 95);
        assert_eq!(report["p99_ns"], 99);
        assert_eq!(report["sim_seconds_per_wall_second"], 1e9 / 5050.);
    }
}
