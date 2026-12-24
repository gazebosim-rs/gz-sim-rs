// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Installed entry point admission and complete physical return/reset recording.
use gz_sim_cli::warehouse_shift::{DURATION_MS, Frame};
use serde_json::Value;
use std::{
    ffi::OsStr,
    fs,
    process::{Command, Output},
};

fn command(args: &[&OsStr]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_gz-sim-warehouse"))
        .args(args)
        .output()
        .unwrap()
}

#[test]
fn shift_cli_records_physical_return_jobs_and_exact_reset() {
    let root = tempfile::tempdir().unwrap();
    let output = root.path().join("shift");
    let jobs = root.path().join("custom-jobs.json");
    let config = gz_sim_cli::warehouse_shift::Config::default_for(
        gz_sim_cli::warehouse_shift::Scenario::Clear,
    );
    fs::write(&jobs, serde_json::to_vec(&config).unwrap()).unwrap();
    let args = [
        OsStr::new("shift"),
        output.as_os_str(),
        OsStr::new("--jobs"),
        jobs.as_os_str(),
    ];
    let result = command(&args);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let receipt: Value =
        serde_json::from_slice(&fs::read(output.join("result.json")).unwrap()).unwrap();
    assert_eq!(receipt["qualification_passed"], true);
    assert_eq!(receipt["shift_completed"], true);
    assert_eq!(receipt["epochs"], 2);
    assert_eq!(receipt["steps_per_epoch"], DURATION_MS);
    let a = output.join("observations-0.jsonl");
    let b = output.join("observations-1.jsonl");
    let bytes = fs::read(&a).unwrap();
    assert_eq!(bytes, fs::read(&b).unwrap());
    let mut count = 0;
    let mut extrema = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    let mut last = None;
    for line in std::str::from_utf8(&bytes).unwrap().lines() {
        let frame: Frame = serde_json::from_str(line).unwrap();
        count += 1;
        assert_eq!(frame.step, count);
        let positions = [
            frame.robots[0].motion.position_m,
            frame.robots[1].motion.position_m,
        ];
        let distance = (positions[0][0] - positions[1][0]).hypot(positions[0][1] - positions[1][1]);
        assert!(distance >= 1.0, "step {count}: {distance}");
        assert_eq!(frame.separation_m, distance);
        for i in 0..2 {
            extrema[i][0] = extrema[i][0].min(positions[i][i]);
            extrema[i][1] = extrema[i][1].max(positions[i][i]);
            let occupied = (positions[i][0] - 1.5).abs() <= 1.05 && positions[i][1].abs() <= 1.05;
            assert_eq!(frame.occupancy[i], occupied);
            if occupied {
                assert_eq!(frame.reservation, Some(i));
            }
        }
        last = Some(frame);
    }
    assert_eq!(count, DURATION_MS);
    let last = last.unwrap();
    assert!(last.all_jobs_completed());
    assert_eq!(last.jobs.len(), 4);
    assert!(extrema[0][0] < -1.3 && extrema[0][1] > 3.0);
    assert!(extrema[1][0] < -1.8 && extrema[1][1] > 1.8);
    assert!((last.robots[0].motion.position_m[0] + 1.5).abs() < 0.15);
    assert!((last.robots[1].motion.position_m[1] + 2.0).abs() < 0.15);
    for epoch in 0..2 {
        let rows = gz_sim_cli::archive_scenes(&output.join(format!("epoch-{epoch}"))).unwrap();
        let frames: Vec<Value> = rows
            .map(|r| serde_json::from_str(&r.unwrap()).unwrap())
            .collect();
        assert_eq!(frames.len(), DURATION_MS as usize / 100 + 1);
        assert_eq!(frames.last().unwrap()["epoch"], epoch);
        assert_eq!(frames.last().unwrap()["seconds"], DURATION_MS / 1000);
    }
    assert!(
        command(&[
            "compare".as_ref(),
            a.as_os_str(),
            b.as_os_str(),
            "--shift".as_ref()
        ])
        .status
        .success()
    );
    let saved = fs::read(output.join("result.json")).unwrap();
    assert!(!command(&args).status.success());
    assert_eq!(saved, fs::read(output.join("result.json")).unwrap());
    let changed = root.path().join("changed");
    let mut first: Value =
        serde_json::from_str(std::str::from_utf8(&bytes).unwrap().lines().next().unwrap()).unwrap();
    first["reservation"] = 99.into();
    fs::write(&changed, format!("{first}\n")).unwrap();
    let result = command(&[
        "compare".as_ref(),
        a.as_os_str(),
        changed.as_os_str(),
        "--shift".as_ref(),
    ]);
    assert!(!result.status.success());
    let diagnostic: Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(diagnostic["path"], "/reservation");
}

#[test]
fn shift_cli_rejects_invalid_input_before_creating_output() {
    let root = tempfile::tempdir().unwrap();
    let output = root.path().join("absent");
    let jobs = root.path().join("jobs.json");
    fs::write(&jobs, b"{}").unwrap();
    for args in [
        vec![
            "shift".as_ref(),
            output.as_os_str(),
            "--scenario".as_ref(),
            "unknown".as_ref(),
        ],
        vec![
            "shift".as_ref(),
            output.as_os_str(),
            "--jobs".as_ref(),
            jobs.as_os_str(),
        ],
        vec![
            "compare".as_ref(),
            jobs.as_os_str(),
            jobs.as_os_str(),
            "--shift".as_ref(),
            "--traffic".as_ref(),
        ],
        vec![
            "compare".as_ref(),
            jobs.as_os_str(),
            jobs.as_os_str(),
            "--shift".as_ref(),
            "--navigation".as_ref(),
        ],
    ] {
        assert!(!command(&args).status.success());
    }
    for scenario in ["temporary", "permanent", "inside"] {
        let result = command(&[
            "shift".as_ref(),
            output.as_os_str(),
            "--scenario".as_ref(),
            scenario.as_ref(),
            "--jobs".as_ref(),
            jobs.as_os_str(),
        ]);
        assert!(!result.status.success());
        assert!(!String::from_utf8_lossy(&result.stderr).contains("invalid value"));
    }
    assert!(!output.exists());
    assert!(
        command(&["shift".as_ref(), "--help".as_ref()])
            .status
            .success()
    );
}
