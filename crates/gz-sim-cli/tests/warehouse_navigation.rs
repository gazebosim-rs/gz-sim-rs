// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shipped navigation entry point: physical turns, wait/resume, carry and exact reset.
use gz_sim_cli::warehouse_navigation::{DURATION_MS, Frame, MissionPhase, Routes};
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

fn assert_delivered(trace: &[Frame], routes: &Routes, robot: usize) {
    let last = &trace.last().unwrap().robots[robot];
    assert_eq!(last.phase, MissionPhase::Delivered);
    assert!(!last.payload_carried);
    assert!(last.payload_position_m[2] < 0.13);
    let route = &routes.robots[robot];
    for target in std::iter::once(route.pickup)
        .chain(route.waypoints.iter().copied())
        .chain(std::iter::once(route.dropoff))
    {
        assert!(
            trace.iter().any(|frame| {
                let p = frame.robots[robot].position_m;
                (p[0] - target[0]).hypot(p[1] - target[1]) < routes.arrival_tolerance_m + 0.03
            }),
            "robot {robot} did not physically visit {target:?}"
        );
    }
    assert!(trace.iter().any(|f| f.robots[robot].payload_carried));
    assert!(
        trace
            .iter()
            .any(|f| f.robots[robot].effective_velocity[1].abs() > 0.2)
    );
    assert!(
        trace
            .iter()
            .any(|f| f.robots[robot].angular_velocity[2].abs() > 0.1)
    );
    assert!((last.position_m[1] - route.pickup[1]).abs() > 0.6);
    assert!(
        trace
            .iter()
            .any(|f| f.robots[robot].odometry_xy_yaw.is_some())
    );
}

fn assert_archives(path: &Path, final_frame: &Frame) {
    for epoch in 0..2 {
        let frames = gz_sim_cli::archive_scenes(&path.join(format!("epoch-{epoch}")))
            .unwrap()
            .map(|row| serde_json::from_str::<Value>(&row.unwrap()).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(frames.len(), DURATION_MS as usize / 20 + 1);
        let last = frames.last().unwrap();
        assert_eq!(last["epoch"], epoch);
        assert_eq!(last["seconds"], DURATION_MS / 1000);
        let visuals = last["visuals"].as_array().unwrap();
        for (name, expected) in [
            (
                "default::payload_0::body::cargo",
                final_frame.robots[0].payload_position_m,
            ),
            (
                "default::payload_1::body::cargo",
                final_frame.robots[1].payload_position_m,
            ),
            (
                "default::status_0::body::marker",
                final_frame.robots[0].status_position_m,
            ),
            (
                "default::navigation_obstacle::body::obstacle",
                final_frame.obstacle_position_m,
            ),
        ] {
            let visual = visuals.iter().find(|v| v["name"] == name).unwrap();
            assert_eq!(
                visual["translation"],
                serde_json::to_value(expected).unwrap()
            );
        }
    }
}

#[test]
fn navigation_executable_turns_waits_resumes_and_preserves_exact_reset() {
    let directory = tempfile::tempdir().unwrap();
    for scenario in ["clear", "temporary", "permanent"] {
        let path = directory.path().join(scenario);
        let mut routes = Routes::default();
        let routes_path = directory.path().join("routes.json");
        let mut args = vec![
            OsStr::new("navigate"),
            path.as_os_str(),
            OsStr::new("--scenario"),
            OsStr::new(scenario),
        ];
        if scenario == "clear" {
            // Exercise a real configured route, not merely parsing the defaults.
            for route in &mut routes.robots {
                route.waypoints[0][0] = 1.1;
                route.dropoff[0] = 1.1;
                route.dropoff[1] *= 0.96;
            }
            fs::write(&routes_path, serde_json::to_vec(&routes).unwrap()).unwrap();
            args.extend([OsStr::new("--routes"), routes_path.as_os_str()]);
        }
        let output = command(&args);
        assert!(
            output.status.success(),
            "{scenario}: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        let result = read_json(&path.join("result.json"));
        assert_eq!(result["passed"], true);
        assert_eq!(result["scenario"], scenario);
        assert_eq!(read_json(&path.join("scenario.json")), scenario);
        assert_eq!(
            read_json(&path.join("routes.json")),
            serde_json::to_value(&routes).unwrap()
        );
        assert_eq!(result["epochs"], 2);
        assert_eq!(result["steps_per_epoch"], DURATION_MS);
        let a = path.join("observations-0.jsonl");
        let b = path.join("observations-1.jsonl");
        assert_eq!(fs::read(&a).unwrap(), fs::read(&b).unwrap());
        assert_eq!(
            fs::read(path.join("applied-0.jsonl")).unwrap(),
            fs::read(path.join("applied-1.jsonl")).unwrap()
        );
        let trace: Vec<Frame> = fs::read_to_string(&a)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        assert_eq!(trace.len(), DURATION_MS as usize);
        assert_delivered(&trace, &routes, 1);
        if scenario == "permanent" {
            let robot = &trace.last().unwrap().robots[0];
            assert_eq!(robot.phase, MissionPhase::Blocked);
            assert!(robot.payload_carried);
            assert_eq!(robot.effective_velocity, [0.0; 2]);
            assert!(robot.position_m[0] < 0.8);
        } else {
            assert_delivered(&trace, &routes, 0);
        }
        if scenario == "temporary" {
            let waiting = trace
                .iter()
                .position(|f| f.robots[0].phase == MissionPhase::WaitingObstacle)
                .unwrap();
            assert!(trace[waiting].robots[0].stop_reason.as_deref() == Some("Obstacle"));
            assert!(trace[waiting..].iter().any(|f| f.step > 6000
                && f.robots[0].phase == MissionPhase::Carrying
                && f.robots[0].effective_velocity[0] > 0.0));
        }
        assert_archives(&path, trace.last().unwrap());
        assert!(
            command(&[
                "compare".as_ref(),
                a.as_os_str(),
                b.as_os_str(),
                "--navigation".as_ref()
            ])
            .status
            .success()
        );
        // Output ownership is exclusive: replaying a command cannot overwrite proof.
        let saved = fs::read(path.join("result.json")).unwrap();
        assert!(!command(&args).status.success());
        assert_eq!(fs::read(path.join("result.json")).unwrap(), saved);
        let changed = directory.path().join("changed.jsonl");
        let mut first = serde_json::to_value(&trace[0]).unwrap();
        first["robots"][0]["waypoint_index"] = 99.into();
        fs::write(&changed, format!("{first}\n")).unwrap();
        let mismatch = command(&[
            "compare".as_ref(),
            a.as_os_str(),
            changed.as_os_str(),
            "--navigation".as_ref(),
        ]);
        assert!(!mismatch.status.success());
        let diagnostic: Value = serde_json::from_slice(&mismatch.stdout).unwrap();
        assert_eq!(diagnostic["step"], 1);
        assert_eq!(diagnostic["path"], "/robots/0/waypoint_index");
    }
}

#[test]
fn navigation_rejects_bad_routes_and_scenarios_before_creating_output() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("absent");
    let routes = directory.path().join("routes.json");
    fs::write(&routes, "{}").unwrap();
    assert!(
        !command(&[
            "navigate".as_ref(),
            path.as_os_str(),
            "--routes".as_ref(),
            routes.as_os_str()
        ])
        .status
        .success()
    );
    assert!(!path.exists());
    assert!(
        !command(&[
            "navigate".as_ref(),
            path.as_os_str(),
            "--scenario".as_ref(),
            "unknown".as_ref()
        ])
        .status
        .success()
    );
    assert!(!path.exists());
    assert!(
        command(&["navigate".as_ref(), "--help".as_ref()])
            .status
            .success()
    );
}

#[test]
fn compare_entry_point_rejects_malformed_or_missing_traces_in_both_modes() {
    let root = tempfile::tempdir().unwrap();
    let malformed = root.path().join("malformed.jsonl");
    let valid = root.path().join("valid.jsonl");
    let missing = root.path().join("missing.jsonl");
    fs::write(&malformed, "not JSON\n").unwrap();
    fs::write(&valid, "{\"step\":1}\n").unwrap();
    for (expected, actual) in [
        (&malformed, valid.as_path()),
        (&missing, valid.as_path()),
        (&valid, missing.as_path()),
        (&valid, root.path()),
    ] {
        for navigation in [false, true] {
            let mut args = vec![
                OsStr::new("compare"),
                expected.as_os_str(),
                actual.as_os_str(),
            ];
            if navigation {
                args.push(OsStr::new("--navigation"));
            }
            let output = command(&args);
            assert!(!output.status.success());
            assert!(
                output.stdout.is_empty(),
                "input errors must not look like field differences"
            );
            assert!(!output.stderr.is_empty());
        }
    }
    assert_eq!(fs::read(&valid).unwrap(), b"{\"step\":1}\n");
    assert!(!missing.exists());
}
