// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use clap::{CommandFactory, Parser};

#[test]
fn triggered_depth_is_explicit_default_off_and_requires_its_worker_server() {
    use clap::error::ErrorKind::{ArgumentConflict, MissingRequiredArgument};
    let ordinary = crate::Args::try_parse_from(["gz-sim-rs", "fixture.sdf"]).unwrap();
    assert!(!ordinary.camera_triggered_depth && !ordinary.camera_triggered_rgb);
    let selected = crate::Args::try_parse_from([
        "gz-sim-rs",
        "fixture.sdf",
        "--server",
        "--camera-worker",
        "/unstarted/worker",
        "--camera-triggered-depth",
        "--lidar-point-clouds",
    ])
    .unwrap();
    assert!(selected.camera_triggered_depth && selected.lidar_point_clouds);
    assert!(
        !selected.camera_triggered_rgb
            && !selected.camera_mixed_pair
            && !selected.camera_rgb_family
    );
    for argv in [
        vec!["gz-sim-rs", "fixture.sdf", "--camera-triggered-depth"],
        vec![
            "gz-sim-rs",
            "fixture.sdf",
            "--server",
            "--camera-triggered-depth",
        ],
        vec![
            "gz-sim-rs",
            "fixture.sdf",
            "--camera-worker",
            "/worker",
            "--camera-triggered-depth",
        ],
    ] {
        assert_eq!(
            crate::Args::try_parse_from(argv)
                .err()
                .expect("closed depth CLI domain")
                .kind(),
            MissingRequiredArgument
        );
    }
    for conflict in [
        "--camera-triggered-rgb",
        "--camera-mixed-pair",
        "--camera-rgb-family",
    ] {
        for flags in [
            ["--camera-triggered-depth", conflict],
            [conflict, "--camera-triggered-depth"],
        ] {
            assert_eq!(
                crate::Args::try_parse_from([
                    "gz-sim-rs",
                    "fixture.sdf",
                    "--server",
                    "--camera-worker",
                    "/worker",
                    flags[0],
                    flags[1],
                ])
                .err()
                .expect("closed depth CLI domain")
                .kind(),
                ArgumentConflict
            );
        }
    }
    for incompatible in ["--web-lifecycle", "--replay"] {
        assert_eq!(
            crate::Args::try_parse_from([
                "gz-sim-rs",
                "fixture.sdf",
                "--server",
                "--web-viewer",
                "9014",
                "--camera-worker",
                "/worker",
                "--camera-triggered-depth",
                incompatible,
            ])
            .err()
            .expect("closed depth CLI domain")
            .kind(),
            ArgumentConflict
        );
    }
    let help = crate::Args::command().render_long_help().to_string();
    assert!(help.contains("--camera-triggered-depth") && help.contains("canonical Boolean events"));
}

#[cfg(feature = "rgb-camera")]
#[test]
fn selected_depth_runtime_keeps_pure_kind_and_worker_preflight() {
    use super::{CameraTrigger, Runtime};
    use gz_camera_output::{CameraOutputError, CameraServerError};
    use std::path::PathBuf;
    const CHILD: &str = "GZ_M117_DEPTH_RUNTIME_PREFLIGHT_CHILD";
    const TEST: &str = "live::triggered_depth_cli_tests::selected_depth_runtime_keeps_pure_kind_and_worker_preflight";
    if let Some(selected) = std::env::var_os(CHILD) {
        assert_eq!(selected, TEST);
        assert!(std::env::var_os("ZENOH_CONFIG").is_none());
        assert_eq!(
            std::env::var("GZ_PARTITION").unwrap(),
            "m117-depth-preflight"
        );
    } else {
        let output = std::process::Command::new("timeout")
            .args(["--signal=KILL", "20s"])
            .arg(std::env::current_exe().unwrap())
            .args(["--exact", TEST, "--nocapture"])
            .env(CHILD, TEST)
            .env("GZ_PARTITION", "m117-depth-preflight")
            .env_remove("ZENOH_CONFIG")
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .stdin(std::process::Stdio::null())
            .output()
            .unwrap();
        let stdout = String::from_utf8(output.stdout).unwrap();
        assert!(
            output.status.success(),
            "{}: {stdout} {}",
            output.status,
            String::from_utf8_lossy(&output.stderr)
        );
        assert!(
            stdout.contains(&format!("test {TEST} ... ok"))
                && stdout.contains("test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured;")
        );
        return;
    }
    for (kind, triggered, admitted) in [
        ("depth_camera", true, true),
        ("depth_camera", false, false),
        ("camera", true, false),
        ("camera", false, false),
    ] {
        let source = include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
            .replace(
                "<world name=\"default\">",
                "<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>",
            )
            .replace("type=\"camera\"", &format!("type=\"{kind}\""))
            .replace(
                "</camera>",
                &format!("<triggered>{triggered}</triggered></camera>"),
            );
        let sim = gz_sim_scene::load_world_with_sdf_step(
            &source,
            "m117-cli.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::Tpe,
        )
        .unwrap();
        assert_eq!(
            sim.world()
                .iter_entities()
                .filter(|entity| {
                    entity.get::<gz_sim_scene::EntityKind>()
                        == Some(&gz_sim_scene::EntityKind::World)
                        && entity.contains::<gz_sim_scene::RenderingSensorsConfiguration>()
                })
                .count(),
            1,
            "preflight requires the configured rendering owner"
        );
        let camera = sim
            .world()
            .iter_entities()
            .find(|entity| entity.contains::<gz_sim_scene::CameraSensor>())
            .unwrap();
        let sensor = camera.get::<gz_sim_scene::CameraSensor>().unwrap();
        assert_eq!(
            sensor.0.effective_type().map(|kind| kind.as_str()),
            Some(kind)
        );
        assert_eq!(sensor.0.camera().unwrap().triggered, triggered);
        let id = camera.get::<gz_sim_core::EntityId>().unwrap().get();
        let error = Runtime::new_selected(
            sim,
            "default",
            Some(PathBuf::from("relative-worker")),
            false,
            false,
            CameraTrigger::Depth,
            true,
        )
        .err()
        .expect("pure refusal before any IO");
        if admitted {
            assert!(matches!(
                error.downcast_ref::<CameraServerError>(),
                Some(CameraServerError::Camera(CameraOutputError::Client(_)))
            ));
            assert_eq!(error.to_string(), "renderer client: InvalidWorkerPath");
        } else {
            assert!(matches!(
                error.downcast_ref::<CameraServerError>(),
                Some(CameraServerError::Camera(CameraOutputError::Snapshot(_)))
            ));
            assert_eq!(
                error.to_string(),
                format!(
                    "camera snapshot: camera sensor {id} has unsupported or invalid calibration"
                )
            );
        }
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn selected_depth_cli_dispatch_runs_two_finite_tpe_steps_without_starting_worker() {
    use std::{
        path::PathBuf,
        process::{Command, Stdio},
    };
    const CHILD: &str = "GZ_M117_DEPTH_CLI_DISPATCH_CHILD";
    const DIRECTORY: &str = "GZ_M117_DEPTH_CLI_DISPATCH_DIRECTORY";
    const TEST: &str = "live::triggered_depth_cli_tests::selected_depth_cli_dispatch_runs_two_finite_tpe_steps_without_starting_worker";
    if let Some(selected) = std::env::var_os(CHILD) {
        assert_eq!(selected, TEST);
        let directory = PathBuf::from(std::env::var_os(DIRECTORY).unwrap());
        assert!(directory.is_absolute());
        assert_eq!(std::env::current_dir().unwrap(), directory);
        assert!(std::env::var_os("SDF_PATH").is_none());
        assert!(std::env::var_os("GZ_SIM_RESOURCE_PATH").is_none());
        let fuel_cache = directory.join("fuel-cache");
        assert_eq!(
            PathBuf::from(std::env::var_os("GZ_FUEL_CACHE_PATH").unwrap()),
            fuel_cache
        );
        assert!(fuel_cache.is_dir());
        assert_eq!(
            fuel_cache.canonicalize().unwrap().parent(),
            Some(directory.as_path())
        );
        assert!(std::fs::read_dir(&fuel_cache).unwrap().next().is_none());
        assert!(!fuel_cache.join("config.yaml").exists());
        assert!(!fuel_cache.join("config.yml").exists());
        let config = directory.join("zenoh.json");
        assert_eq!(
            PathBuf::from(std::env::var_os("ZENOH_CONFIG").unwrap()),
            config
        );
        assert!(std::env::var_os("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE").is_none());
        assert!(std::env::var_os("GZ_RELAY").is_none());
        assert_eq!(
            std::env::var("GZ_PARTITION").unwrap(),
            format!(
                "m117-depth-dispatch-{}",
                directory.file_name().unwrap().to_str().unwrap()
            )
        );
        let fixture = directory.join("triggered-depth.sdf");
        let worker = directory.join("worker-must-not-start");
        assert!(worker.is_absolute() && !worker.exists());
        let source = std::fs::read_to_string(&fixture).unwrap();
        let sim = gz_sim_scene::load_world_with_engine(
            &source,
            fixture.to_str().unwrap(),
            "default",
            std::time::Duration::from_nanos(1_000_000),
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::Tpe,
        )
        .unwrap();
        assert_eq!(
            sim.world()
                .iter_entities()
                .filter(|entity| {
                    entity.get::<gz_sim_scene::EntityKind>()
                        == Some(&gz_sim_scene::EntityKind::World)
                        && entity.contains::<gz_sim_scene::RenderingSensorsConfiguration>()
                })
                .count(),
            1
        );
        let cameras = sim
            .world()
            .iter_entities()
            .filter(|entity| entity.contains::<gz_sim_scene::CameraSensor>())
            .collect::<Vec<_>>();
        assert_eq!(cameras.len(), 1);
        let sensor = &cameras[0].get::<gz_sim_scene::CameraSensor>().unwrap().0;
        assert_eq!(
            sensor.effective_type(),
            Some(sdformat::SensorType::DepthCamera)
        );
        assert!(sensor.camera().unwrap().triggered);
        drop(cameras);
        drop(sim);
        let args = crate::Args::try_parse_from([
            "gz-sim-rs",
            fixture.to_str().unwrap(),
            "--physics-engine",
            "tpe",
            "--step-ns",
            "1000000",
            "--server",
            "--run",
            "--iterations",
            "2",
            "--camera-worker",
            worker.to_str().unwrap(),
            "--camera-triggered-depth",
            "--fuel-cache-path",
            fuel_cache.to_str().unwrap(),
        ])
        .unwrap();
        assert!(args.camera_triggered_depth && !args.camera_triggered_rgb);
        assert_eq!(args.iterations, Some(2));
        assert_eq!(args.fuel_cache_path, Some(fuel_cache));
        crate::run(args).expect(
            "finite selected-depth CLI dispatch must succeed without a trigger or image demand",
        );
        assert!(!worker.exists());
        return;
    }
    // Only this exact child receives the temporary fixture and peer config;
    // parallel tests and the retained preflight children keep their own environments.
    let directory = tempfile::tempdir().unwrap();
    let root = directory.path().canonicalize().unwrap();
    let fuel_cache = root.join("fuel-cache");
    std::fs::create_dir(&fuel_cache).unwrap();
    let fixture = root.join("triggered-depth.sdf");
    let source = include_str!("../../../gz-camera-output/tests/fixtures/m6-depth.sdf")
        .replace("<camera>", "<camera><triggered>true</triggered>");
    std::fs::write(&fixture, source).unwrap();
    let config = root.join("zenoh.json");
    std::fs::write(&config, br#"{"mode":"peer","listen":{"endpoints":["tcp/127.0.0.1:0"]},"connect":{"endpoints":[]},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},"transport":{"shared_memory":{"enabled":false}}}"#).unwrap();
    let partition = format!(
        "m117-depth-dispatch-{}",
        root.file_name().unwrap().to_str().unwrap()
    );
    let output = Command::new("timeout")
        .args(["--signal=KILL", "20s"])
        .arg(std::env::current_exe().unwrap())
        .args(["--exact", TEST, "--nocapture"])
        .env(CHILD, TEST)
        .env(DIRECTORY, &root)
        .env("GZ_PARTITION", partition)
        .env("ZENOH_CONFIG", config)
        .env("GZ_FUEL_CACHE_PATH", fuel_cache)
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH")
        .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
        .env_remove("GZ_RELAY")
        .current_dir(&root)
        .stdin(Stdio::null())
        .output()
        .unwrap();
    let stdout = String::from_utf8(output.stdout).unwrap();
    assert!(
        output.status.success(),
        "{}: {stdout} {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
    assert!(
        stdout.contains(&format!("test {TEST} ..."))
            && stdout.contains("test result: ok. 1 passed; 0 failed; 0 ignored; 0 measured;"),
        "exact CLI child did not complete: {stdout}"
    );
    // crate::run's real terminal format is plain text, including sorted link rows.
    assert_eq!(
        stdout
            .matches("simulation_ns=2000000 iterations=2\n")
            .count(),
        1,
        "{stdout}"
    );
    assert!(stdout.contains("\ndefault::rig::body 3 -2 1\n"), "{stdout}");
    assert!(
        stdout.contains("\ndefault::target::body 3 3 1\n"),
        "{stdout}"
    );
}
