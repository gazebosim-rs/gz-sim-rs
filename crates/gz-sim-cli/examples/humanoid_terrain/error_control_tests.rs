// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use serde_json::Value;

#[test]
fn disallow_conflicting_modes_and_invalid_numerics() {
    for opt in [
        "--auto-transfer",
        "--pressure-transfer",
        "--auto-landing",
        "--landing-window=2..4",
    ] {
        assert!(
            Args::try_parse_from(["walk", "out", "--continuous", "--error-control=1", opt])
                .is_err()
        );
    }
    assert!(Args::try_parse_from(["walk", "out", "--error-control=1"]).is_err());
    assert!(Args::try_parse_from(["walk", "out", "--error-limit=8"]).is_err());
    let mut a = Args::parse_from(["walk", "out", "--continuous", "--error-control=1"]);
    for scale in [-1., 0., f64::NAN, f64::INFINITY, f64::from_bits(1)] {
        a.error_control = Some(scale);
        assert!(Control::new(&a).is_err());
    }
    a.error_control = Some(1.);
    for n in [0, 1, 3, 128] {
        a.error_limit = Some(n);
        assert!(Control::new(&a).is_err());
    }
    a.error_limit = None;
    a.error_window = Some("5..30001".parse().unwrap());
    assert!(Control::new(&a).is_err());
}

fn trial(extra: &[&str]) -> Result<(Value, Vec<String>, Vec<String>)> {
    let dir = tempfile::tempdir()?;
    let a = Args::try_parse_from(
        [
            "walk",
            "out",
            "--ticks=40",
            "--continuous",
            "--foot-pressure",
        ]
        .into_iter()
        .chain(extra.iter().copied()),
    )?;
    let r = run(&a, dir.path())?;
    let lines = |file: &str| -> Result<Vec<String>> {
        Ok(std::fs::read_to_string(dir.path().join(file))?
            .lines()
            .map(str::to_owned)
            .collect())
    };
    let journal = lines("pressure.jsonl")?;
    let errors = if a.error_control.is_some() {
        lines("step-errors.jsonl")?
    } else {
        vec![]
    };
    Ok((serde_json::to_value(r)?, journal, errors))
}

#[test]
fn cap_is_observable_and_only_the_selected_world_reaches_the_sensor() -> Result<()> {
    let (controlled, points, errors) = trial(&[
        "--error-control=0.000001",
        "--error-limit=4",
        "--error-window=24..28",
    ])?;
    let (fixed, expected, _) = trial(&["--window-substeps=4", "--landing-window=24..28"])?;
    assert_eq!(points, expected);
    let loaded: Value = serde_json::from_str(&points[26])?;
    assert!(
        loaded["points"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v["normal_impulse_ns"].as_f64().unwrap() > 0.)
    );
    assert_eq!(controlled["last"], fixed["last"]);
    assert_eq!(fixed["window_substeps"], 4);
    let summary = &controlled["error_control"];
    assert_eq!(summary["controlled_ticks"], 4);
    assert_eq!(summary["over_budget_ticks"], 4);
    assert_eq!(summary["committed_solves"], 52);
    assert_eq!(summary["trial_solves"], 28);
    assert_eq!(summary["selected_grids"]["4"], 4);
    assert_eq!(errors.len(), 4);
    for (i, row) in errors.iter().enumerate() {
        let v: Value = serde_json::from_str(row)?;
        assert_eq!(v["start_tick"], i + 24);
        assert_eq!(v["over_budget"], true);
    }
    Ok(())
}

#[test]
fn warm_prefix_and_efforts_match_committed_fixed_grids() -> Result<()> {
    let (adaptive, points, _) = trial(&["--reference-substeps=2", "--error-control=1000000"])?;
    let (fixed, expected, _) = trial(&["--reference-substeps=2"])?;
    assert_eq!(points, expected);
    let loaded: Value = serde_json::from_str(&points[26])?;
    assert!(
        loaded["points"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v["normal_impulse_ns"].as_f64().unwrap() > 0.)
    );
    assert_eq!(adaptive["last"], fixed["last"]);
    assert_eq!(adaptive["error_control"]["over_budget_ticks"], 0);
    assert!(fixed.get("error_control").is_none());
    assert!(
        trial(&[
            "--reference-substeps=4",
            "--window-substeps=4",
            "--landing-window=1..3"
        ])
        .is_err()
    );
    assert!(
        trial(&[
            "--reference-substeps=3",
            "--window-substeps=8",
            "--landing-window=1..3"
        ])
        .is_err()
    );
    assert!(trial(&["--window-substeps=3", "--landing-window=1..3"]).is_err());
    Ok(())
}
