// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use clap::{CommandFactory, Parser};

#[test]
fn triggered_rgb_is_explicit_default_off_and_preserves_lidar_selection() {
    let ordinary = crate::Args::try_parse_from(["gz-sim-rs", "fixture.sdf"]).unwrap();
    assert!(!ordinary.camera_triggered_rgb);
    assert!(!ordinary.camera_mixed_pair && !ordinary.camera_rgb_family);
    assert!(!ordinary.lidar_point_clouds);
    let periodic = crate::Args::try_parse_from([
        "gz-sim-rs",
        "fixture.sdf",
        "--server",
        "--camera-worker",
        "/unstarted/worker",
    ])
    .unwrap();
    assert!(!periodic.camera_triggered_rgb);
    let selected = crate::Args::try_parse_from([
        "gz-sim-rs",
        "fixture.sdf",
        "--server",
        "--camera-worker",
        "/unstarted/worker",
        "--camera-triggered-rgb",
        "--lidar-point-clouds",
    ])
    .unwrap();
    assert!(selected.server && selected.camera_triggered_rgb && selected.lidar_point_clouds);
    assert!(!selected.camera_mixed_pair && !selected.camera_rgb_family);
    assert!(!selected.replay && !selected.web_lifecycle && selected.record_scene.is_none());
    assert_eq!(
        selected.camera_worker,
        Some(std::path::PathBuf::from("/unstarted/worker"))
    );
    let help = crate::Args::command().render_long_help().to_string();
    assert!(help.contains("--camera-triggered-rgb"));
    assert!(help.contains("canonical Boolean events"));
}

#[test]
fn triggered_rgb_requires_worker_server_and_refuses_other_camera_modes_or_replay() {
    use clap::error::ErrorKind::{ArgumentConflict, MissingRequiredArgument};
    for (argv, expected) in [
        (
            vec!["gz-sim-rs", "fixture.sdf", "--camera-triggered-rgb"],
            MissingRequiredArgument,
        ),
        (
            vec![
                "gz-sim-rs",
                "fixture.sdf",
                "--server",
                "--camera-triggered-rgb",
            ],
            MissingRequiredArgument,
        ),
        (
            vec![
                "gz-sim-rs",
                "fixture.sdf",
                "--camera-worker",
                "/worker",
                "--camera-triggered-rgb",
            ],
            MissingRequiredArgument,
        ),
        (
            vec![
                "gz-sim-rs",
                "fixture.sdf",
                "--server",
                "--camera-worker",
                "/worker",
                "--camera-triggered-rgb",
                "--camera-mixed-pair",
            ],
            ArgumentConflict,
        ),
        (
            vec![
                "gz-sim-rs",
                "fixture.sdf",
                "--server",
                "--camera-worker",
                "/worker",
                "--camera-triggered-rgb",
                "--camera-rgb-family",
            ],
            ArgumentConflict,
        ),
        (
            vec![
                "gz-sim-rs",
                "recording",
                "--server",
                "--web-viewer",
                "9014",
                "--replay",
                "--camera-worker",
                "/worker",
                "--camera-triggered-rgb",
            ],
            ArgumentConflict,
        ),
        (
            vec![
                "gz-sim-rs",
                "fixture.sdf",
                "--server",
                "--web-viewer",
                "9014",
                "--web-lifecycle",
                "--camera-worker",
                "/worker",
                "--camera-triggered-rgb",
            ],
            ArgumentConflict,
        ),
    ] {
        assert_eq!(
            crate::Args::try_parse_from(argv)
                .err()
                .expect("closed camera CLI domain")
                .kind(),
            expected
        );
    }
}

#[cfg(not(feature = "rgb-camera"))]
#[test]
fn triggered_rgb_without_build_feature_refuses_before_loading_the_world() {
    let args = crate::Args::try_parse_from([
        "gz-sim-rs",
        "/world-that-must-not-be-opened.sdf",
        "--server",
        "--camera-worker",
        "/worker-that-must-not-start",
        "--camera-triggered-rgb",
    ])
    .unwrap();
    assert_eq!(
        crate::run(args).unwrap_err().to_string(),
        "--camera-worker requires a build with the rgb-camera feature"
    );
    // The same retained auxiliary invocation must check depth before world IO.
    let depth = crate::Args::try_parse_from([
        "gz-sim-rs",
        "/world-that-must-not-be-opened.sdf",
        "--server",
        "--camera-worker",
        "/worker-that-must-not-start",
        "--camera-triggered-depth",
    ])
    .unwrap();
    assert_eq!(
        crate::run(depth).unwrap_err().to_string(),
        "--camera-worker requires a build with the rgb-camera feature"
    );
}

#[cfg(feature = "rgb-camera")]
#[test]
fn triggered_runtime_selection_preserves_legacy_preflight_and_refuses_periodic_or_depth() {
    use super::Runtime;
    use gz_camera_output::{CameraOutputError, CameraServerError};
    use std::path::PathBuf;

    // Change only the exact child's environment, following the retained CLI
    // preflight pattern; these paths refuse before any Session or worker opens.
    const CHILD: &str = "GZ_M116_TRIGGERED_RUNTIME_PREFLIGHT_CHILD";
    const TEST: &str = "live::triggered_rgb_cli_tests::triggered_runtime_selection_preserves_legacy_preflight_and_refuses_periodic_or_depth";
    if let Some(selected) = std::env::var_os(CHILD) {
        assert_eq!(selected, TEST);
        assert!(std::env::var_os("ZENOH_CONFIG").is_none());
        assert_eq!(
            std::env::var("GZ_PARTITION").unwrap(),
            "m116-triggered-runtime-preflight"
        );
    } else {
        let output = std::process::Command::new("timeout")
            .args(["--signal=KILL", "20s"])
            .arg(std::env::current_exe().unwrap())
            .args(["--exact", TEST, "--nocapture"])
            .env(CHILD, TEST)
            .env("GZ_PARTITION", "m116-triggered-runtime-preflight")
            .env_remove("ZENOH_CONFIG")
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .stdin(std::process::Stdio::null())
            .output()
            .unwrap();
        let stdout = String::from_utf8(output.stdout).unwrap();
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(
            output.status.success(),
            "{}: {stdout} {stderr}",
            output.status
        );
        assert!(
            stdout.contains(&format!("test {TEST} ... ok"))
                && stdout.contains("test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured;")
        );
        return;
    }

    let source = |triggered: bool, depth: bool| {
        let fixture = include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf");
        let mut xml = fixture.replace("<world name=\"default\">",
            "<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>");
        if triggered {
            xml = xml.replace("<camera>", "<camera><triggered>true</triggered>");
        }
        if depth {
            xml = xml.replace("type=\"camera\"", "type=\"depth_camera\"");
        }
        xml
    };
    let construct = |selected: bool, triggered: bool, depth: bool, worker: &str| {
        let xml = source(triggered, depth);
        let sim = gz_sim_scene::load_world_with_sdf_step(
            &xml,
            "m116-runtime-preflight.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::Tpe,
        )
        .unwrap();
        let id = sim
            .world()
            .iter_entities()
            .find(|entity| entity.contains::<gz_sim_scene::CameraSensor>())
            .unwrap()
            .get::<gz_sim_core::EntityId>()
            .unwrap()
            .get();
        let error = Runtime::new(
            sim,
            "default",
            Some(PathBuf::from(worker)),
            false,
            false,
            selected,
            true,
        )
        .err()
        .expect("pure preflight refusal");
        (id, error)
    };
    let client_refusal = |error: &(dyn std::error::Error + 'static)| {
        assert!(matches!(
            error.downcast_ref::<CameraServerError>(),
            Some(CameraServerError::Camera(CameraOutputError::Client(_)))
        ));
        assert_eq!(error.to_string(), "renderer client: InvalidWorkerPath");
    };
    let calibration_refusal = |id, error: &(dyn std::error::Error + 'static)| {
        assert!(matches!(
            error.downcast_ref::<CameraServerError>(),
            Some(CameraServerError::Camera(CameraOutputError::Snapshot(_)))
        ));
        assert_eq!(
            error.to_string(),
            format!("camera snapshot: camera sensor {id} has unsupported or invalid calibration")
        );
    };
    // The legacy periodic route keeps its worker-first error precedence.
    client_refusal(construct(false, false, false, "relative-worker").1.as_ref());
    // Explicit triggered selection rejects a periodic camera before the worker.
    let (id, error) = construct(true, false, false, "relative-worker");
    calibration_refusal(id, error.as_ref());
    // The same triggered RGB input is admitted by the selected domain far
    // enough to reach the pure worker-path check; no worker is started.
    client_refusal(construct(true, true, false, "relative-worker").1.as_ref());
    // M117 admits the same depth metadata, while RGB/legacy execution refuse it.
    let loaded_depth = gz_sim_scene::load_world_with_sdf_step(
        &source(true, true),
        "m116-runtime-preflight.sdf",
        "default",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Tpe,
    )
    .unwrap();
    assert!(loaded_depth.world().iter_entities().any(|entity| {
        entity.contains::<gz_sim_scene::CameraSensor>()
            && entity
                .get::<gz_sim_scene::Name>()
                .is_some_and(|name| name.0 == "default::robot::body::camera")
    }));
    let (id, error) = construct(true, true, true, "relative-worker");
    calibration_refusal(id, error.as_ref());
    let (id, error) = construct(false, true, true, "/unstarted/m116-worker");
    calibration_refusal(id, error.as_ref());
    // Periodic depth is valid loader metadata, so explicit triggered-RGB
    // selection must reject it before the worker-path check.
    let (id, error) = construct(true, false, true, "relative-worker");
    calibration_refusal(id, error.as_ref());
    // An absolute path passes TrustedWorker's pure path check, so the unchanged
    // legacy trigger refusal is observed without ever starting that worker.
    let (id, error) = construct(false, true, false, "/unstarted/m116-worker");
    calibration_refusal(id, error.as_ref());
}
