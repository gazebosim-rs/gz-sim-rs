// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{fs, process::Command};

#[test]
fn finite_server_and_headless_runs_commit_the_same_mixed_world() {
    let directory = tempfile::tempdir().unwrap();
    let config = peer_config(directory.path());
    let launch = |server: bool| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command.args([
            concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../examples/multifidelity_platform.sdf"
            ),
            "--physics-engine",
            "multifidelity",
            "--iterations",
            "500",
        ]);
        if server {
            command
                .args(["--server", "--run"])
                .env("ZENOH_CONFIG", &config)
                .env(
                    "GZ_PARTITION",
                    format!("multifidelity-server-{}", std::process::id()),
                )
                .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
                .env_remove("GZ_RELAY");
        }
        let result = command.output().unwrap();
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        String::from_utf8(result.stdout).unwrap()
    };
    let headless = launch(false);
    assert_eq!(launch(true), headless);
    let mut lines = headless.lines();
    assert_eq!(lines.next(), Some("simulation_ns=500000000 iterations=500"));
    let cargo = lines
        .next()
        .unwrap()
        .strip_prefix("default::cargo::body ")
        .unwrap();
    let platform = lines
        .next()
        .unwrap()
        .strip_prefix("default::platform::body ")
        .unwrap();
    assert!(lines.next().is_none());
    let mut cargo_xyz = cargo.split_whitespace().map(|v| v.parse::<f64>().unwrap());
    let cargo_x = cargo_xyz.next().unwrap();
    let cargo_z = cargo_xyz.nth(1).unwrap();
    let platform_x: f64 = platform.split_whitespace().next().unwrap().parse().unwrap();
    assert!((0.15..0.5).contains(&cargo_x));
    assert!((0.29..0.31).contains(&cargo_z));
    assert!((platform_x - 0.5).abs() < 1e-12);
}

#[test]
fn supported_and_inward_ankle_agree_across_direct_and_live_steps() {
    const CASE: &str = "GZ_TEST_ANKLE_SIDEWALL";
    if let Some(case) = std::env::var_os(CASE) {
        check_ankle_step(case == "supported");
        return;
    }
    // Isolate the signal handlers and transport configuration of each live server.
    let directory = tempfile::tempdir().unwrap();
    let config = peer_config(directory.path());
    for case in ["inward", "supported"] {
        let result = Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "supported_and_inward_ankle_agree_across_direct_and_live_steps",
            ])
            .env(CASE, case)
            .env("ZENOH_CONFIG", &config)
            .env(
                "GZ_PARTITION",
                format!("ankle-{}-{case}", std::process::id()),
            )
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_RELAY")
            .output()
            .unwrap();
        assert!(result.status.success(), "{case}: {result:?}");
    }
}

fn check_ankle_step(supported: bool) {
    use gz_sim_cli::live::{self, ViewerOptions};
    use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
    use std::time::Duration;

    const ANKLE: &str = include_str!("../../../examples/worlds/local_compliant_ankle_edge.sdf");
    let sdf = if supported {
        ANKLE.to_owned()
    } else {
        ANKLE
            .replace("-0.415 0 -0.03", "-0.44 0 -0.03")
            .replace("0.75 0 0", "-0.75 0 0")
    };
    let load = || {
        load_world_with_sdf_step(
            &sdf,
            "foot.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )
        .unwrap()
    };
    let mut direct = load();
    let direct_step = direct.step_exact(1);
    let viewer = ViewerOptions {
        port: None,
        lifecycle_sdf: None,
        recording_path: None,
    };
    let live_step = live::run(load(), "default", true, 1, None, viewer);
    if supported {
        direct_step.unwrap();
        let (served, ticks) = live_step.unwrap();
        assert_eq!(ticks, 1);
        assert_eq!(served.elapsed(), direct.elapsed());
        assert_eq!(served.elapsed(), Duration::from_micros(500));
    } else {
        assert!(direct_step.is_err());
        assert_eq!(direct.elapsed(), Duration::ZERO);
        let direct_error = direct.fault().unwrap().to_string();
        let live_error = live_step.err().expect("inward sidewall was accepted");
        assert!(
            direct_error.contains("inward sole motion"),
            "{direct_error}"
        );
        assert_eq!(live_error.to_string(), direct_error);
    }
    let directory = tempfile::tempdir().unwrap();
    let world = directory.path().join("foot.sdf");
    fs::write(&world, sdf).unwrap();
    let cli = |live| {
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(&world)
            .args(["--physics-engine", "multifidelity", "--iterations", "1"]);
        if live {
            command.args(["--server", "--run"]);
        }
        command.output().unwrap()
    };
    let offline = cli(false);
    let served = cli(true);
    assert_eq!(offline.status.code(), Some(if supported { 0 } else { 1 }));
    assert_eq!(offline.status, served.status);
    assert_eq!(offline.stdout, served.stdout);
    if supported {
        let poses = String::from_utf8(offline.stdout).unwrap();
        assert!(poses.starts_with("simulation_ns=500000 iterations=1\n"));
        assert!(poses.contains("default::boot::sole "));
    } else {
        assert!(offline.stdout.is_empty());
        assert_eq!(offline.stderr, served.stderr);
        assert!(
            String::from_utf8(offline.stderr)
                .unwrap()
                .contains("inward sole motion")
        );
    }
}

fn peer_config(directory: &std::path::Path) -> std::path::PathBuf {
    let config = directory.join("zenoh.json");
    fs::write(
        &config,
        r#"{"mode":"peer","listen":{"endpoints":["tcp/127.0.0.1:0"]},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}}"#,
    )
    .unwrap();
    config
}
