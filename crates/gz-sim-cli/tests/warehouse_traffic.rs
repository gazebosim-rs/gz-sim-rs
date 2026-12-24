// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Physical shared-aisle entry point: measured occupancy, yielding and reset replay.
use gz_sim_cli::warehouse_navigation::MissionPhase;
use gz_sim_cli::warehouse_traffic::{DURATION_MS, Frame, MIN_SEPARATION_M};
use serde_json::Value;
use std::{
    ffi::OsStr,
    fs,
    path::Path,
    process::{Command, Output},
};

fn command(args: &[&OsStr]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_gz-sim-warehouse"))
        .args(args)
        .output()
        .unwrap()
}
fn read_json(path: &Path) -> Value {
    serde_json::from_slice(&fs::read(path).unwrap()).unwrap()
}

#[test]
fn traffic_executable_coordinates_physical_crossing_and_exact_reset() {
    let root = tempfile::tempdir().unwrap();
    for scenario in ["clear", "temporary", "permanent"] {
        let output = root.path().join(scenario);
        let args = [
            OsStr::new("traffic"),
            output.as_os_str(),
            OsStr::new("--scenario"),
            OsStr::new(scenario),
        ];
        let result = command(&args);
        assert!(
            result.status.success(),
            "{scenario}: {}",
            String::from_utf8_lossy(&result.stderr)
        );
        let receipt = read_json(&output.join("result.json"));
        assert_eq!(receipt["passed"], true);
        assert_eq!(receipt["epochs"], 2);
        assert_eq!(receipt["steps_per_epoch"], DURATION_MS);
        assert_eq!(receipt["scenario"], scenario);
        assert_eq!(read_json(&output.join("scenario.json")), scenario);
        let a = output.join("observations-0.jsonl");
        let b = output.join("observations-1.jsonl");
        assert_eq!(fs::read(&a).unwrap(), fs::read(&b).unwrap());
        assert_eq!(
            fs::read(output.join("applied-0.jsonl")).unwrap(),
            fs::read(output.join("applied-1.jsonl")).unwrap()
        );
        let frames: Vec<Frame> = fs::read_to_string(&a)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert_eq!(frames.len(), DURATION_MS as usize);
        assert!(frames.iter().any(|f| f.yielded[1]));
        assert!(frames.iter().any(|f| f.reservation == Some(0)));
        assert!(frames.iter().any(|f| f.reservation == Some(1)));
        for frame in &frames {
            let p = frame.navigation.robots[0].position_m;
            let q = frame.navigation.robots[1].position_m;
            let distance = (p[0] - q[0]).hypot(p[1] - q[1]);
            assert!(
                distance >= MIN_SEPARATION_M,
                "{scenario} step {} separation {distance}",
                frame.step
            );
            assert_eq!(distance, frame.separation_m);
            let occupancy =
                [p, q].map(|point| (point[0] - 1.5).abs() <= 1.05 && point[1].abs() <= 1.05);
            assert_eq!(occupancy, frame.occupancy);
            assert!(!(occupancy[0] && occupancy[1]));
            for (robot, occupied) in occupancy.into_iter().enumerate() {
                if occupied {
                    assert_eq!(frame.reservation, Some(robot));
                }
                if frame.yielded[robot] {
                    assert_eq!(frame.navigation.robots[robot].effective_velocity, [0.0; 2]);
                }
            }
        }
        let final_frame = frames.last().unwrap();
        for (robot, target) in [[3.2, 0.0], [1.5, 2.0]].into_iter().enumerate() {
            let state = &final_frame.navigation.robots[robot];
            if scenario == "permanent" && robot == 0 {
                assert_eq!(state.phase, MissionPhase::Blocked);
                assert!(state.payload_carried);
                assert_eq!(state.effective_velocity, [0.0; 2]);
                assert!(state.position_m[0] < 0.0);
            } else {
                assert_eq!(state.phase, MissionPhase::Delivered);
                assert!(!state.payload_carried);
                assert!(
                    (state.position_m[0] - target[0]).hypot(state.position_m[1] - target[1])
                        <= 0.13
                );
                assert!(state.payload_position_m[2] < 0.13);
                assert!(frames.iter().any(|f| f.occupancy[robot]));
                assert!(
                    frames
                        .iter()
                        .any(|f| f.navigation.robots[robot].payload_carried)
                );
            }
        }
        if scenario == "temporary" {
            let stopped = frames
                .iter()
                .position(|f| f.navigation.robots[0].phase == MissionPhase::WaitingObstacle)
                .unwrap();
            assert_eq!(
                frames[stopped].navigation.robots[0].effective_velocity,
                [0.0; 2]
            );
            let resumed = frames[stopped..]
                .iter()
                .find(|f| f.step > 6000 && f.navigation.robots[0].effective_velocity[0] > 0.0)
                .unwrap();
            assert!(resumed.navigation.robots[0].scan_milliseconds.unwrap() >= 6000);
        }
        for epoch in 0..2 {
            let archive = gz_sim_cli::archive_scenes(&output.join(format!("epoch-{epoch}")))
                .unwrap()
                .map(|row| serde_json::from_str::<Value>(&row.unwrap()).unwrap())
                .collect::<Vec<_>>();
            assert_eq!(archive.len(), DURATION_MS as usize / 20 + 1);
            let last = archive.last().unwrap();
            assert_eq!(last["epoch"], epoch);
            assert_eq!(last["seconds"], DURATION_MS / 1000);
            let visuals = last["visuals"].as_array().unwrap();
            for robot in 0..2 {
                let name = format!("default::payload_{robot}::body::cargo");
                let visual = visuals.iter().find(|v| v["name"] == name).unwrap();
                assert_eq!(
                    visual["translation"],
                    serde_json::to_value(final_frame.navigation.robots[robot].payload_position_m)
                        .unwrap()
                );
            }
        }
        assert!(
            command(&[
                "compare".as_ref(),
                a.as_os_str(),
                b.as_os_str(),
                "--traffic".as_ref()
            ])
            .status
            .success()
        );
        let saved = fs::read(output.join("result.json")).unwrap();
        assert!(!command(&args).status.success());
        assert_eq!(fs::read(output.join("result.json")).unwrap(), saved);
        let changed = root.path().join("changed.jsonl");
        let mut first = serde_json::to_value(&frames[0]).unwrap();
        first["reservation"] = 99.into();
        fs::write(&changed, format!("{first}\n")).unwrap();
        let difference = command(&[
            "compare".as_ref(),
            a.as_os_str(),
            changed.as_os_str(),
            "--traffic".as_ref(),
        ]);
        assert!(!difference.status.success());
        let diagnostic: Value = serde_json::from_slice(&difference.stdout).unwrap();
        assert_eq!(diagnostic["step"], 1);
        assert_eq!(diagnostic["path"], "/reservation");
    }
}

#[test]
fn traffic_cli_rejects_invalid_scenarios_conflicting_modes_and_bad_traces() {
    let root = tempfile::tempdir().unwrap();
    let output = root.path().join("absent");
    assert!(
        !command(&[
            "traffic".as_ref(),
            output.as_os_str(),
            "--scenario".as_ref(),
            "invalid".as_ref()
        ])
        .status
        .success()
    );
    assert!(!output.exists());
    assert!(
        command(&["traffic".as_ref(), "--help".as_ref()])
            .status
            .success()
    );
    let a = root.path().join("a");
    let b = root.path().join("b");
    fs::write(&a, "not JSON\n").unwrap();
    fs::write(&b, "{\"step\":1}\n").unwrap();
    for (expected, actual) in [(&a, &b), (&b, &output), (&output, &b)] {
        let result = command(&[
            "compare".as_ref(),
            expected.as_os_str(),
            actual.as_os_str(),
            "--traffic".as_ref(),
        ]);
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
    }
    assert!(
        !command(&[
            "compare".as_ref(),
            b.as_os_str(),
            b.as_os_str(),
            "--traffic".as_ref(),
            "--navigation".as_ref()
        ])
        .status
        .success()
    );
}
