// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::Process;
use std::{
    path::Path,
    process::{Command, Output, Stdio},
    time::Duration,
};

const BODY: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r3_body.urdf");
const HINGE: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r3_continuous.urdf");

fn run(path: &Path, args: &[&str]) -> Output {
    let child = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(path)
        .args(args)
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH")
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    Process(Some(child)).wait(Duration::from_secs(15))
}

#[test]
fn urdf_cli_is_explicit_and_loads_an_articulated_robot_with_exact_step_override() {
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("hinge.urdf");
    std::fs::write(&path, HINGE).unwrap();
    let ordinary = run(&path, &["--iterations", "0"]);
    assert!(!ordinary.status.success());
    assert!(ordinary.stdout.is_empty());
    let explicit = run(
        &path,
        &[
            "--urdf",
            "--iterations",
            "3",
            "--step-ns",
            "2000000",
            "--world",
            "robot_lab",
        ],
    );
    assert!(explicit.status.success(), "{explicit:?}");
    assert!(explicit.stderr.is_empty(), "{explicit:?}");
    let output = String::from_utf8(explicit.stdout).unwrap();
    assert!(
        output.starts_with("simulation_ns=6000000 iterations=3\n"),
        "{output}"
    );
    for name in [
        "robot_lab::hinged_robot::parent",
        "robot_lab::hinged_robot::child",
    ] {
        let row = output.lines().find(|row| row.starts_with(name)).unwrap();
        let xyz: Vec<f64> = row
            .split_whitespace()
            .skip(1)
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(xyz.len(), 3);
        assert!(xyz.iter().all(|x| x.is_finite()));
        let initial_z = if name.ends_with("::parent") { 0. } else { 2. };
        assert!(xyz[2] < initial_z);
    }
}

#[test]
fn urdf_cli_preserves_file_bounds_backend_refusals_and_mode_conflicts() {
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("robot.any-extension");
    std::fs::write(&path, BODY).unwrap();
    let body = run(
        &path,
        &["--urdf", "--physics-engine", "tpe", "--iterations", "1"],
    );
    assert!(body.status.success(), "{body:?}");
    let output = String::from_utf8(body.stdout).unwrap();
    let row = output
        .lines()
        .find(|row| row.starts_with("default::body_robot::body "))
        .unwrap();
    let xyz: Vec<f64> = row
        .split_whitespace()
        .skip(1)
        .map(|s| s.parse().unwrap())
        .collect();
    assert_eq!(xyz, [0., 0., 0.]);
    let limit = run(
        &path,
        &["--urdf", "--max-xml-bytes", "16", "--iterations", "0"],
    );
    assert!(!limit.status.success());
    assert!(
        String::from_utf8(limit.stderr)
            .unwrap()
            .contains("configured XML byte limit")
    );
    let directory = run(temp.path(), &["--urdf", "--iterations", "0"]);
    assert!(!directory.status.success());
    assert!(
        String::from_utf8(directory.stderr)
            .unwrap()
            .contains("explicit local file")
    );
    for mode in ["--replay", "--web-lifecycle"] {
        let result = run(
            &path,
            &["--urdf", mode, "--server", "--web-viewer", "19014"],
        );
        assert_eq!(result.status.code(), Some(2));
        assert!(result.stdout.is_empty());
    }
    std::fs::write(&path, HINGE).unwrap();
    let rejected = run(
        &path,
        &["--urdf", "--physics-engine", "tpe", "--iterations", "0"],
    );
    assert!(!rejected.status.success());
    assert!(
        String::from_utf8(rejected.stderr)
            .unwrap()
            .contains("TPE joints")
    );
}

#[test]
fn root_last_multilink_urdf_uses_normal_cli_transforms_and_all_joints() {
    use glam::{DQuat, DVec3, EulerRot};
    const TREE: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r6_tree.urdf");
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("tree.urdf");
    std::fs::write(&path, TREE).unwrap();
    let positions = |output: Output| {
        assert!(output.status.success(), "{output:?}");
        assert!(output.stderr.is_empty(), "{output:?}");
        let output = String::from_utf8(output.stdout).unwrap();
        ["base", "mid", "tip", "side"].map(|name| {
            let scoped = format!("robot_lab::tree::{name} ");
            let row = output.lines().find(|r| r.starts_with(&scoped)).unwrap();
            let xyz: Vec<f64> = row
                .split_whitespace()
                .skip(1)
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(xyz.len(), 3);
            assert!(xyz.iter().all(|v| v.is_finite()));
            [xyz[0], xyz[1], xyz[2]]
        })
    };
    let initial = positions(run(
        &path,
        &["--urdf", "--world", "robot_lab", "--iterations", "0"],
    ));
    assert_eq!(initial[0], [0.; 3]);
    assert_eq!(initial[1], [1., 2., 3.]);
    assert_eq!(initial[3], [2., -1., 0.2]);
    let expected = DVec3::new(1., 2., 3.)
        + DQuat::from_euler(EulerRot::ZYX, 0.4, -0.2, 0.3) * DVec3::new(-0.4, 0.5, 0.7);
    assert!(DVec3::from_array(initial[2]).distance(expected) < 1e-12);
    let advanced = run(
        &path,
        &[
            "--urdf",
            "--world",
            "robot_lab",
            "--iterations",
            "3",
            "--step-ns",
            "2000000",
        ],
    );
    assert!(
        String::from_utf8_lossy(&advanced.stdout)
            .starts_with("simulation_ns=6000000 iterations=3\n")
    );
    let advanced = positions(advanced);
    for (before, after) in initial.into_iter().zip(advanced) {
        assert!(after[2] < before[2]);
    }
    let tpe = run(
        &path,
        &["--urdf", "--physics-engine", "tpe", "--iterations", "0"],
    );
    assert!(!tpe.status.success());
    assert!(String::from_utf8_lossy(&tpe.stderr).contains("TPE joints"));
    let ordinary = run(&path, &["--iterations", "0"]);
    assert!(!ordinary.status.success());
    assert!(ordinary.stdout.is_empty());
}
