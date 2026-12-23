// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the shipped entry point, actual physics, archives and comparison exit status.
use serde_json::Value;
use std::{
    fs,
    process::{Command, Output},
};
fn command(args: &[&std::ffi::OsStr]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_gz-sim-warehouse"))
        .args(args)
        .output()
        .unwrap()
}
#[test]
fn warehouse_executable_delivers_blocks_resets_and_compares() {
    let dir = tempfile::tempdir().unwrap();
    for blocked in [false, true] {
        let path = dir.path().join(if blocked { "blocked" } else { "clear" });
        let mut args = vec![std::ffi::OsStr::new("run"), path.as_os_str()];
        if blocked {
            args.push(std::ffi::OsStr::new("--blocked"));
        }
        let output = command(&args);
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let result: Value =
            serde_json::from_slice(&fs::read(path.join("result.json")).unwrap()).unwrap();
        assert_eq!(result["passed"], true);
        assert_eq!(result["epochs"], 2);
        let a = path.join("observations-0.jsonl");
        let b = path.join("observations-1.jsonl");
        assert_eq!(fs::read(&a).unwrap(), fs::read(&b).unwrap());
        assert_eq!(
            fs::read(path.join("applied-0.jsonl")).unwrap(),
            fs::read(path.join("applied-1.jsonl")).unwrap()
        );
        assert!(
            command(&["compare".as_ref(), a.as_os_str(), b.as_os_str()])
                .status
                .success()
        );
        for epoch in 0..2 {
            let frames = gz_sim_cli::archive_scenes(&path.join(format!("epoch-{epoch}")))
                .unwrap()
                .map(|row| serde_json::from_str::<Value>(&row.unwrap()).unwrap())
                .collect::<Vec<_>>();
            assert_eq!(frames.len(), 601);
            assert_eq!(frames[600]["epoch"], epoch);
            assert_eq!(frames[600]["seconds"], 12);
            let visuals = frames[600]["visuals"].as_array().unwrap();
            for robot in 0..2 {
                let payload_name = format!("default::payload_{robot}::body::cargo");
                let marker_name = format!("default::status_{robot}::body::marker");
                let payload = visuals
                    .iter()
                    .find(|v| v["name"].as_str() == Some(&payload_name))
                    .expect("payload visual");
                let marker = visuals
                    .iter()
                    .find(|v| v["name"].as_str() == Some(&marker_name))
                    .expect("status visual");
                assert_eq!(
                    payload["translation"],
                    result["final_observation"]["robots"][robot]["payload_position_m"]
                );
                assert_eq!(
                    marker["translation"],
                    result["final_observation"]["robots"][robot]["status_position_m"]
                );
            }
            assert!(visuals.iter().any(|v| {
                v["name"]
                    .as_str()
                    .is_some_and(|name| name.contains("payload_0"))
            }));
            assert!(visuals.iter().any(|v| {
                v["name"]
                    .as_str()
                    .is_some_and(|name| name.contains("status"))
            }));
        }
        assert!(!command(&args).status.success());
        let changed = dir.path().join("changed.jsonl");
        fs::write(&changed, "{\"step\":1,\"robots\":[]}\n").unwrap();
        let mismatch = command(&["compare".as_ref(), a.as_os_str(), changed.as_os_str()]);
        assert!(!mismatch.status.success());
        assert!(String::from_utf8_lossy(&mismatch.stdout).contains("robots"));
    }
    assert!(command(&["--help".as_ref()]).status.success());
    assert!(!command(&[]).status.success());
    let invalid = dir.path().join("invalid.json");
    fs::write(&invalid, "{}").unwrap();
    let absent = dir.path().join("must-not-exist");
    assert!(
        !command(&[
            "run".as_ref(),
            absent.as_os_str(),
            "--commands".as_ref(),
            invalid.as_os_str()
        ])
        .status
        .success()
    );
    assert!(!absent.exists());
}
