// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The shipped executable must produce inspectable replay and sensor evidence.
use serde_json::Value;
use std::{
    fs,
    path::Path,
    process::{Command, Output},
};
fn run(path: &Path, extra: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_gz-sim-wheel-course"))
        .arg(path)
        .args(extra)
        .output()
        .unwrap()
}
fn json(path: impl AsRef<Path>) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}
#[test]
fn installed_entry_point_stops_at_unseen_wall_resets_and_exports_both_epochs() {
    let dir = tempfile::tempdir().unwrap();
    let mut stops = Vec::new();
    for (name, extra) in [("default", vec![]), ("unseen", vec!["--obstacle-x", "2.2"])] {
        let output = dir.path().join(name);
        let result = run(&output, &extra);
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        let result = json(output.join("result.json"));
        assert_eq!(result["passed"], true);
        assert_eq!(result["epochs"], 2);
        assert_eq!(result["reset_observations_equal"], true);
        stops.push(result["stop_milliseconds"][0].as_u64().unwrap());
        assert_eq!(
            result["stop_milliseconds"][0],
            result["stop_milliseconds"][1]
        );
        let original = fs::read(output.join("observations-0.jsonl")).unwrap();
        assert_eq!(
            original,
            fs::read(output.join("observations-1.jsonl")).unwrap()
        );
        let lines = std::str::from_utf8(&original)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str::<Value>(line).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(lines.len(), 8000);
        assert_eq!(lines[0]["milliseconds"], 1);
        assert_eq!(lines[7999]["milliseconds"], 8000);
        assert!(
            lines
                .iter()
                .any(|s| s["ranges_m"].as_array().is_some_and(|v| v.len() == 9))
        );
        assert!(lines.iter().any(|s| s["stop_reason"] == "Obstacle"
            && s["commanded_velocity"] == serde_json::json!([0.0, 0.0])));
        for epoch in 0..2 {
            let archive = output.join(format!("epoch-{epoch}"));
            assert!(archive.join("manifest.json").is_file());
            let frames = gz_sim_cli::archive_scenes(&archive)
                .unwrap()
                .map(|row| serde_json::from_str::<Value>(&row.unwrap()).unwrap())
                .collect::<Vec<_>>();
            assert_eq!(frames.len(), 401);
            for (index, frame) in frames.iter().enumerate() {
                assert_eq!(frame["epoch"], epoch);
                let milliseconds = frame["seconds"].as_u64().unwrap() * 1000
                    + frame["nanoseconds"].as_u64().unwrap() / 1_000_000;
                assert_eq!(milliseconds, index as u64 * 20);
                if milliseconds > 0 {
                    let robot = frame["visuals"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .find(|v| {
                            v["name"]
                                .as_str()
                                .is_some_and(|n| n.ends_with("::base_link::chassis"))
                        })
                        .unwrap();
                    let observation = &lines[milliseconds as usize - 1];
                    assert_eq!(robot["translation"], observation["position_m"]);
                    assert_eq!(robot["rotation"], observation["orientation_xyzw"]);
                }
            }
        }
        assert!(!run(&output, &extra).status.success());
        assert_eq!(
            original,
            fs::read(output.join("observations-0.jsonl")).unwrap()
        );
    }
    assert!(
        stops[1] + 500 < stops[0],
        "wall movement must alter the sensor-driven stop: {stops:?}"
    );
    for x in ["NaN", "inf", "1.9", "2.9", "nonsense"] {
        let output = dir.path().join("invalid");
        assert!(!run(&output, &["--obstacle-x", x]).status.success());
        assert!(!output.exists());
    }
}
