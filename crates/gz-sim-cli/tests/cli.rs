// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{
    path::Path,
    process::{Command, Output},
};

fn command(args: &[&str]) -> Output {
    let directory = tempfile::tempdir().unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    if args.contains(&"--server") {
        let config = directory.path().join("zenoh.json");
        std::fs::write(
            &config,
            serde_json::to_vec(&serde_json::json!({
                "mode":"peer", "listen":{"endpoints":["tcp/127.0.0.1:0"]},
                "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}
            }))
            .unwrap(),
        )
        .unwrap();
        command
            .env("ZENOH_CONFIG", &config)
            .env(
                "GZ_PARTITION",
                format!(
                    "cli-command-{}-{}",
                    std::process::id(),
                    directory.path().file_name().unwrap().to_str().unwrap()
                ),
            )
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_RELAY");
    }
    command.args(args).output().unwrap()
}
fn fixture() -> &'static str {
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../gz-sim-scene/tests/fixtures/fall.sdf"
    )
}

#[test]
fn incompatible_friction_is_rejected_and_a_local_retry_succeeds() {
    let output = command(&[
        fixture(),
        "--physics-engine",
        "tpe",
        "--rapier-per-point-friction",
    ]);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    assert!(
        String::from_utf8_lossy(&output.stderr).contains("--rapier-per-point-friction requires")
    );
    assert!(output.stdout.is_empty());
    let retry = command(&[
        fixture(),
        "--physics-engine",
        "multifidelity",
        "--iterations",
        "1",
    ]);
    assert!(retry.status.success(), "{retry:?}");
    assert!(String::from_utf8_lossy(&retry.stdout).contains("iterations=1"));
}

#[test]
fn lifecycle_cli_is_explicit_rapier_only_and_refuses_camera_domain_expansion() {
    assert!(
        String::from_utf8(command(&["--help"]).stdout)
            .unwrap()
            .contains("--web-lifecycle")
    );
    for args in [
        vec![fixture(), "--web-lifecycle"],
        vec![fixture(), "--server", "--web-lifecycle"],
        vec![
            fixture(),
            "--server",
            "--web-viewer",
            "9010",
            "--web-lifecycle",
            "--camera-worker",
            "/not/a/worker",
        ],
    ] {
        assert_eq!(command(&args).status.code(), Some(2));
    }
    let unsupported = command(&[
        fixture(),
        "--server",
        "--web-viewer",
        "9010",
        "--web-lifecycle",
        "--physics-engine",
        "tpe",
    ]);
    assert_eq!(unsupported.status.code(), Some(1));
    assert!(String::from_utf8(unsupported.stderr).unwrap().contains(
        "--web-lifecycle requires the Rapier, multifidelity, or gpu-batch physics engine"
    ));
    assert!(unsupported.stdout.is_empty());
}

#[test]
fn finite_lifecycle_cli_reaches_the_real_runtime_and_reports_busy_listener_before_ticks() {
    let world = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/m10_world_lifecycle.sdf"
    );
    // Port zero remains an invalid CLI argument. Reserve an ephemeral candidate,
    // then retry only a proven pre-tick bind race, never a functional failure.
    let mut launched = false;
    for _ in 0..4 {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port().to_string();
        drop(listener);
        let result = command(&[
            world,
            "--server",
            "--run",
            "--iterations",
            "1",
            "--web-viewer",
            &port,
            "--web-lifecycle",
        ]);
        let error = String::from_utf8(result.stderr).unwrap();
        if !result.status.success() && error.contains("Address already in use") {
            assert!(
                result.stdout.is_empty(),
                "bind race must precede any committed tick"
            );
            continue;
        }
        assert!(result.status.success(), "{error}");
        let output = String::from_utf8(result.stdout).unwrap();
        assert!(output.starts_with("simulation_ns=5000000 iterations=1\n"));
        assert_eq!(output.lines().count(), 5);
        for name in ["box", "ground", "local_mesh", "sphere"] {
            assert!(output.contains(&format!("default::{name}::body ")));
        }
        assert!(error.contains("gzweb-rs WebSocket:"));
        assert!(error.contains("gzweb-rs local glTF resources:"));
        launched = true;
        break;
    }
    assert!(launched, "ephemeral listener candidates remained occupied");
    let occupied = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let port = occupied.local_addr().unwrap().port().to_string();
    let refused = command(&[
        world,
        "--server",
        "--run",
        "--iterations",
        "1",
        "--web-viewer",
        &port,
        "--web-lifecycle",
    ]);
    assert_eq!(refused.status.code(), Some(1));
    assert!(refused.stdout.is_empty());
    let error = String::from_utf8(refused.stderr).unwrap();
    assert!(error.contains("Address already in use"));
    assert!(!error.contains("gzweb-rs local glTF resources:"));
    assert!(occupied.local_addr().is_ok());
}

#[test]
fn help_version_and_argument_errors_are_actionable() {
    for args in [&["--help"][..], &["--version"]] {
        assert!(command(args).status.success());
    }
    assert!(
        String::from_utf8(command(&["--help"]).stdout)
            .unwrap()
            .contains("--step-ns")
    );
    for args in [
        &[][..],
        &[fixture(), "--step-ns", "0"],
        &[fixture(), "--max-xml-bytes", "0"],
        &[fixture(), "--iterations", "invalid"],
        &[fixture(), "--unknown"],
    ] {
        assert_eq!(command(args).status.code(), Some(2));
    }
}

#[test]
fn exact_headless_steps_produce_sorted_physical_state() {
    assert!(Path::new(fixture()).is_file());
    let result = command(&[fixture(), "--iterations", "100"]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    let text = String::from_utf8(result.stdout).unwrap();
    let lines = text.lines().collect::<Vec<_>>();
    assert_eq!(lines.len(), 3);
    assert_eq!(lines[0], "simulation_ns=100000000 iterations=100");
    assert!(lines[1].starts_with("default::ball::body "));
    let z = lines[1]
        .split_whitespace()
        .last()
        .unwrap()
        .parse::<f64>()
        .unwrap();
    assert!((z - 4.95095).abs() < 0.001);
    assert_eq!(lines[2], "default::ground::base 0 0 -0.5");
    let result = command(&[
        fixture(),
        "--iterations",
        "0",
        "--world",
        "default",
        "--step-ns",
        "1000000",
    ]);
    assert!(result.status.success());
    assert!(
        String::from_utf8(result.stdout)
            .unwrap()
            .contains("default::ball::body 0 0 5")
    );
}

#[test]
fn file_and_world_errors_are_not_reported_as_success() {
    for args in [
        &["/nonexistent/gz-sim-fixture.sdf"][..],
        &[fixture(), "--world", "missing"],
    ] {
        let result = command(args);
        assert_eq!(result.status.code(), Some(1));
        assert!(!result.stderr.is_empty());
        assert!(result.stdout.is_empty());
    }
}

#[test]
fn unrepresentable_step_request_fails_before_running() {
    let result = command(&[
        concat!(env!("CARGO_MANIFEST_DIR"), "/tests/empty.sdf"),
        "--step-ns",
        "18446744073709551615",
        "--iterations",
        "18446744073709551615",
    ]);
    assert_eq!(result.status.code(), Some(1));
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("overflow")
    );
    assert!(result.stdout.is_empty());
}

#[cfg(target_os = "linux")]
#[test]
fn output_failure_returns_an_error() {
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .args([fixture(), "--iterations", "0"])
        .stdout(
            std::fs::File::options()
                .write(true)
                .open("/dev/full")
                .unwrap(),
        )
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1));
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("No space left")
    );
}

#[test]
fn tpe_selection_preserves_headless_output_and_rejects_unknown_engines() {
    let result = command(&[fixture(), "--physics-engine", "tpe", "--iterations", "100"]);
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert_eq!(
        String::from_utf8(result.stdout).unwrap(),
        "simulation_ns=100000000 iterations=100\ndefault::ball::body 0 0 5\ndefault::ground::base 0 0 -0.5\n"
    );
    let result = command(&[fixture(), "--physics-engine", "bullet"]);
    assert_eq!(result.status.code(), Some(2));
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("expected rapier, tpe, multifidelity, or gpu-batch")
    );
    assert!(result.stdout.is_empty());
}

#[test]
fn an_explicit_gpu_worker_is_rejected_for_a_cpu_world() {
    let result = command(&[fixture(), "--physics-worker", "/missing/physics_worker"]);
    assert!(!result.status.success());
    assert!(result.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&result.stderr)
            .contains("explicit physics worker requires a resident GPU world")
    );
}

#[test]
fn local_model_directory_includes_and_budgets_work_through_the_cli() {
    let temp = tempfile::TempDir::new().unwrap();
    let world = temp.path().join("world");
    let models = temp.path().join("models");
    let robot = models.join("local_fixture_robot");
    std::fs::create_dir_all(&world).unwrap();
    std::fs::create_dir_all(&robot).unwrap();
    std::fs::write(world.join("model.config"),"<model><name>w</name><sdf version='1.12'>world.sdf</sdf><sdf version='9.0'>future.sdf</sdf></model>").unwrap();
    std::fs::write(world.join("world.sdf"),"<sdf version='1.12'><world name='default'><include><uri>model://local_fixture_robot</uri></include></world></sdf>").unwrap();
    std::fs::write(
        robot.join("model.config"),
        "<model><sdf version='1.12'>robot.sdf</sdf></model>",
    )
    .unwrap();
    std::fs::write(robot.join("robot.sdf"),"<sdf version='1.12'><model name='robot'><link name='body'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link></model></sdf>").unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .arg("--resource-path")
        .arg(&models)
        .args(["--physics-engine", "tpe", "--iterations", "3"])
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH")
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert_eq!(
        String::from_utf8(result.stdout).unwrap(),
        "simulation_ns=3000000 iterations=3\ndefault::robot::body 0 0 0\n"
    );
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("NewerVersion")
    );
    let env_models = temp.path().join("env-models");
    let env_robot = env_models.join("local_fixture_robot");
    std::fs::create_dir_all(&env_robot).unwrap();
    std::fs::copy(robot.join("model.config"), env_robot.join("model.config")).unwrap();
    let xml = std::fs::read_to_string(robot.join("robot.sdf"))
        .unwrap()
        .replace(
            "<model name='robot'>",
            "<model name='robot'><pose>1 0 0 0 0 0</pose>",
        );
    std::fs::write(env_robot.join("robot.sdf"), xml).unwrap();
    let from_env = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .arg("--resource-path")
        .arg(&env_models)
        .arg("--resource-path")
        .arg(&models)
        .args(["--physics-engine", "tpe", "--iterations", "3"])
        .env(
            "SDF_PATH",
            std::env::join_paths([&env_models, &env_models]).unwrap(),
        )
        .env(
            "GZ_SIM_RESOURCE_PATH",
            std::env::join_paths([&env_models, &models]).unwrap(),
        )
        .output()
        .unwrap();
    assert!(
        from_env.status.success(),
        "{}",
        String::from_utf8_lossy(&from_env.stderr)
    );
    assert!(
        String::from_utf8(from_env.stdout)
            .unwrap()
            .contains("default::robot::body 1 0 0")
    );
    let result = command(&[fixture(), "--max-xml-bytes", "1"]);
    assert_eq!(result.status.code(), Some(1));
    assert!(result.stdout.is_empty());
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("byte limit")
    );
    let limited = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .args(["--max-resource-warnings", "0"])
        .output()
        .unwrap();
    assert_eq!(limited.status.code(), Some(1));
    assert!(limited.stdout.is_empty());
    assert!(
        String::from_utf8(limited.stderr)
            .unwrap()
            .contains("diagnostic budget")
    );
    std::fs::remove_file(world.join("world.sdf")).unwrap();
    let failed = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .output()
        .unwrap();
    assert_eq!(failed.status.code(), Some(1));
    assert!(failed.stdout.is_empty());
    assert!(
        String::from_utf8(failed.stderr)
            .unwrap()
            .contains("NewerVersion")
    );
}

#[test]
fn offline_fuel_cache_override_and_environment_drive_both_headless_engines() {
    let temp = tempfile::TempDir::new().unwrap();
    let cache = temp.path().join("cache");
    let directory = cache.join("fuel.gazebosim.org/alice/models/robot/2");
    std::fs::create_dir_all(&directory).unwrap();
    std::fs::write(
        directory.join("model.config"),
        "<model><sdf version='1.12'>model.sdf</sdf></model>",
    )
    .unwrap();
    std::fs::write(directory.join("model.sdf"), "<sdf version='1.12'><model name='robot'><static>true</static><link name='body'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link></model></sdf>").unwrap();
    let world = temp.path().join("world.sdf");
    std::fs::write(&world, "<sdf version='1.12'><world name='default'><include><uri>https://fuel.gazebosim.org/1.0/alice/models/robot/2</uri><pose>1 2 3 0 0 0</pose></include></world></sdf>").unwrap();
    for engine in ["rapier", "tpe"] {
        for override_path in [true, false] {
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
            cmd.arg(&world)
                .args(["--physics-engine", engine, "--iterations", "3"])
                .env_remove("SDF_PATH")
                .env_remove("GZ_SIM_RESOURCE_PATH");
            if override_path {
                cmd.arg("--fuel-cache-path")
                    .arg(&cache)
                    .env("GZ_FUEL_CACHE_PATH", temp.path().join("unused"));
            } else {
                cmd.env("GZ_FUEL_CACHE_PATH", &cache);
            }
            let result = cmd.output().unwrap();
            assert!(
                result.status.success(),
                "{}",
                String::from_utf8_lossy(&result.stderr)
            );
            assert_eq!(
                String::from_utf8(result.stdout).unwrap(),
                "simulation_ns=3000000 iterations=3\ndefault::robot::body 1 2 3\n"
            );
        }
    }
    // Explicit download permission still uses an already cached model offline.
    let opted_in = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .args([
            "--fuel-download",
            "--physics-engine",
            "rapier",
            "--iterations",
            "3",
        ])
        .arg("--fuel-cache-path")
        .arg(&cache)
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH")
        .output()
        .unwrap();
    assert!(opted_in.status.success(), "{opted_in:?}");
    assert_eq!(
        String::from_utf8(opted_in.stdout).unwrap(),
        "simulation_ns=3000000 iterations=3\ndefault::robot::body 1 2 3\n"
    );
    std::fs::remove_dir_all(&cache).unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&world)
        .arg("--fuel-cache-path")
        .arg(&cache)
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1));
    assert!(result.stdout.is_empty());
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("no usable cached Fuel model")
    );
}

#[test]
fn a_cached_fuel_world_runs_from_its_url() {
    let cache = tempfile::tempdir().unwrap();
    let directory = cache.path().join("fuel.gazebosim.org/alice/worlds/yard/1");
    std::fs::create_dir_all(&directory).unwrap();
    std::fs::copy(fixture(), directory.join("yard.sdf")).unwrap();
    let cached = cache.path().to_str().unwrap();
    let run = |name: &str| {
        let url = format!("https://fuel.gazebosim.org/1.0/alice/worlds/{name}");
        command(&[&url, "--fuel-cache-path", cached, "--iterations", "0"])
    };
    let output = run("yard");
    assert!(output.status.success(), "{output:?}");
    assert!(String::from_utf8_lossy(&output.stdout).contains("default::ball::body 0 0 5"));
    let missing = run("other");
    assert_eq!(missing.status.code(), Some(1), "{missing:?}");
    let error = String::from_utf8_lossy(&missing.stderr);
    assert!(
        error.contains("no usable cached copy of Fuel world"),
        "{error}"
    );
}

#[test]
fn fuel_download_is_opt_in_and_a_failed_local_fetch_never_starts_simulation() {
    use std::{
        io::{Read, Write},
        net::TcpListener,
        process::Stdio,
        time::{Duration, Instant},
    };

    let temp = tempfile::tempdir().unwrap();
    let cache = temp.path().join("cache");
    let world = temp.path().join("world.sdf");
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    listener.set_nonblocking(true).unwrap();
    let address = listener.local_addr().unwrap();
    std::fs::write(
        &world,
        format!("<sdf version='1.12'><world name='default'><include><uri>http://{address}/1.0/alice/models/robot/2</uri></include></world></sdf>"),
    )
    .unwrap();
    let run = |download| -> Result<Output, String> {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        cmd.arg(&world)
            .args(["--physics-engine", "rapier", "--iterations", "1"])
            .arg("--fuel-cache-path")
            .arg(&cache)
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH")
            .env("NO_PROXY", "127.0.0.1")
            .env("no_proxy", "127.0.0.1")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if download {
            cmd.arg("--fuel-download");
        }
        let mut child = cmd.spawn().map_err(|error| error.to_string())?;
        let until = Instant::now() + Duration::from_secs(10);
        loop {
            match child.try_wait() {
                Ok(Some(_)) => break,
                Ok(None) if Instant::now() < until => {
                    std::thread::sleep(Duration::from_millis(5));
                }
                outcome => {
                    let _ = child.kill();
                    child.wait().map_err(|error| error.to_string())?;
                    return Err(format!(
                        "local Fuel CLI did not retire within its bound: {outcome:?}"
                    ));
                }
            }
        }
        child.wait_with_output().map_err(|error| error.to_string())
    };
    let offline = run(false).unwrap();
    assert_eq!(offline.status.code(), Some(1), "{offline:?}");
    assert!(offline.stdout.is_empty());
    assert!(String::from_utf8_lossy(&offline.stderr).contains("no usable cached Fuel model"));
    assert!(
        matches!(listener.accept(), Err(error) if error.kind() == std::io::ErrorKind::WouldBlock)
    );

    let server = std::thread::spawn(move || {
        let until = Instant::now() + Duration::from_secs(5);
        let mut stream = loop {
            match listener.accept() {
                Ok((stream, _)) => break stream,
                Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                    if Instant::now() >= until {
                        return (None, listener);
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(error) => panic!("local Fuel listener failed: {error}"),
            }
        };
        stream
            .set_read_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        stream
            .set_write_timeout(Some(Duration::from_secs(2)))
            .unwrap();
        let mut request = Vec::new();
        while !request.windows(4).any(|bytes| bytes == b"\r\n\r\n") {
            let mut block = [0; 1024];
            let count = stream.read(&mut block).unwrap();
            assert!(count > 0 && request.len() + count <= 8192);
            request.extend_from_slice(&block[..count]);
        }
        stream
            .write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
            .unwrap();
        (Some(String::from_utf8(request).unwrap()), listener)
    });
    let download = run(true);
    let (request, listener) = server.join().unwrap();
    let download = download.unwrap();
    assert!(
        request
            .expect("--fuel-download must attempt the missing local model")
            .starts_with("GET /1.0/alice/models/robot/2/robot.zip?link=true HTTP/1.1\r\n")
    );
    assert_eq!(download.status.code(), Some(1), "{download:?}");
    assert!(download.stdout.is_empty());
    assert!(String::from_utf8_lossy(&download.stderr).contains("Fuel download failed"));
    assert!(
        !cache
            .join(format!(
                "127.0.0.1%3A{}/alice/models/robot/2/model.sdf",
                address.port()
            ))
            .exists()
    );
    assert!(
        matches!(listener.accept(), Err(error) if error.kind() == std::io::ErrorKind::WouldBlock)
    );
}

#[test]
fn sdf_first_profile_step_and_explicit_cli_override_have_clear_precedence() {
    let temp = tempfile::TempDir::new().unwrap();
    let path = temp.path().join("physics.sdf");
    std::fs::write(&path, "<sdf version='1.12'><world name='default'><physics name='first' type='ode'><max_step_size>0.002</max_step_size><real_time_factor>0</real_time_factor></physics><physics name='marked' type='custom' default='true'><max_step_size>0.005</max_step_size></physics></world></sdf>").unwrap();
    for engine in ["rapier", "tpe"] {
        for (override_step, expected_ns) in [(None, 6_000_000), (Some("3000000"), 9_000_000)] {
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
            cmd.arg(&path)
                .args(["--physics-engine", engine, "--iterations", "3"]);
            if let Some(step) = override_step {
                cmd.args(["--step-ns", step]);
            }
            let result = cmd.output().unwrap();
            assert!(
                result.status.success(),
                "{}",
                String::from_utf8_lossy(&result.stderr)
            );
            assert_eq!(
                String::from_utf8(result.stdout).unwrap(),
                format!("simulation_ns={expected_ns} iterations=3\n")
            );
            assert!(result.stderr.is_empty());
        }
    }
    let invalid = "<sdf version='1.12'><world name='default'><physics name='zero' type='ode'><max_step_size>0</max_step_size></physics></world></sdf>";
    std::fs::write(&path, invalid).unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&path)
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1));
    assert!(result.stdout.is_empty());
    assert!(
        String::from_utf8(result.stderr)
            .unwrap()
            .contains("unrepresentable physics step")
    );
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .arg(&path)
        .args(["--step-ns", "3000000", "--iterations", "3"])
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
    assert_eq!(
        String::from_utf8(result.stdout).unwrap(),
        "simulation_ns=9000000 iterations=3\n"
    );
    assert_eq!(std::fs::read_to_string(&path).unwrap(), invalid);
    std::fs::write(&path, "<sdf version='1.12'><world name='default'><physics name='limited' type='ode'><max_contacts>1</max_contacts></physics></world></sdf>").unwrap();
    for engine in ["rapier", "tpe"] {
        for explicit_override in [false, true] {
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
            cmd.arg(&path).args(["--physics-engine", engine]);
            if explicit_override {
                cmd.args(["--step-ns", "3000000"]);
            }
            let result = cmd.output().unwrap();
            assert_eq!(result.status.code(), Some(1));
            assert!(result.stdout.is_empty());
            assert!(
                String::from_utf8(result.stderr)
                    .unwrap()
                    .contains("physics maximum contacts")
            );
        }
    }
}

#[test]
fn server_running_steps_keep_the_offline_state_contract() {
    for engine in ["rapier", "tpe"] {
        let result = command(&[
            fixture(),
            "--server",
            "--run",
            "--physics-engine",
            engine,
            "--iterations",
            "3",
        ]);
        assert!(result.status.success(), "{result:?}");
        assert!(
            String::from_utf8_lossy(&result.stdout)
                .starts_with("simulation_ns=3000000 iterations=3\n")
        );
        assert!(result.stderr.is_empty(), "{result:?}");
    }
    let invalid = command(&[fixture(), "--run"]);
    assert_eq!(invalid.status.code(), Some(2));
    assert!(invalid.stdout.is_empty());
}

#[test]
fn server_rejects_invalid_pacing_and_transport_configuration_before_running() {
    let temp = tempfile::TempDir::new().unwrap();
    let path = temp.path().join("pacing.sdf");
    // A 1 ms step at 1e-22 fits Duration but not Instant; 1e-30 fits neither.
    for (factor, message) in [
        ("-1", "real_time_factor must be finite and nonnegative"),
        ("1e-30", "unrepresentable real-time update period"),
        ("1e-22", "real-time update period exceeds wall-clock range"),
    ] {
        std::fs::write(&path, format!("<sdf version='1.12'><world name='default'><physics name='p' type='ode'><max_step_size>0.001</max_step_size><real_time_factor>{factor}</real_time_factor></physics></world></sdf>")).unwrap();
        let result = command(&[path.to_str().unwrap(), "--server", "--run"]);
        assert_eq!(result.status.code(), Some(1), "{factor}: {result:?}");
        assert!(result.stdout.is_empty(), "{factor}: {result:?}");
        assert!(
            String::from_utf8_lossy(&result.stderr).contains(message),
            "{factor}: {result:?}"
        );
    }
    let network = temp.path().join("invalid-network.json");
    std::fs::write(&network, r#"{"mode":"peer","listen":{"endpoints":["tcp/127.0.0.1:not-a-port"]},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}}"#).unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .args([fixture(), "--server", "--run", "--iterations", "1"])
        .env("ZENOH_CONFIG", &network)
        .output()
        .unwrap();
    assert_eq!(result.status.code(), Some(1), "{result:?}");
    assert!(result.stdout.is_empty(), "{result:?}");
}

#[test]
fn tpe_plugin_alias_and_unsupported_names_keep_explicit_selection() {
    let tpe = command(&[
        fixture(),
        "--physics-engine",
        "gz-physics-tpe-plugin",
        "--iterations",
        "1",
    ]);
    assert!(String::from_utf8_lossy(&tpe.stdout).contains("default::ball::body 0 0 5"));
    for unsupported in ["bullet", "gz-physics-bullet-featherstone-plugin"] {
        assert_eq!(
            command(&[fixture(), "--physics-engine", unsupported])
                .status
                .code(),
            Some(2)
        );
    }
}

#[test]
fn viewer_opt_in_rejects_invalid_modes_and_releases_its_listener_on_exit() {
    for args in [
        vec![fixture(), "--web-viewer", "9002"],
        vec![fixture(), "--server", "--web-viewer", "0"],
        vec![fixture(), "--server", "--web-viewer", "65536"],
    ] {
        let result = command(&args);
        assert_eq!(result.status.code(), Some(2), "{result:?}");
        assert!(result.stdout.is_empty());
    }
    let reserved = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = reserved.local_addr().unwrap();
    let port = address.port().to_string();
    let world = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/mvp_primitives.sdf"
    );
    let args = [
        world,
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "2",
        "--web-viewer",
        port.as_str(),
    ];
    let conflict = command(&args);
    assert_eq!(conflict.status.code(), Some(1), "{conflict:?}");
    assert!(conflict.stdout.is_empty());
    assert!(!String::from_utf8_lossy(&conflict.stderr).contains("gzweb-rs WebSocket:"));
    drop(reserved);
    let result = command(&args);
    assert!(result.status.success(), "{result:?}");
    assert!(
        String::from_utf8_lossy(&result.stdout)
            .starts_with("simulation_ns=10000000 iterations=2\n")
    );
    assert!(
        String::from_utf8_lossy(&result.stderr)
            .contains(&format!("gzweb-rs WebSocket: ws://127.0.0.1:{port}/"))
    );
    // Actual process exit must join its bridge and release the owned port.
    let _released = std::net::TcpListener::bind(address).unwrap();
}

#[test]
fn remote_worker_flags_are_rejected_before_loading_a_scene() {
    for option in [
        "--physics-workers",
        "--adaptive-contacts",
        "--hinge-session",
        "--returned-robot-session",
    ] {
        let output = command(&[fixture(), option, "4"]);
        assert_eq!(output.status.code(), Some(2));
        assert!(String::from_utf8_lossy(&output.stderr).contains(option));
        assert!(output.stdout.is_empty());
    }
}

#[test]
fn recording_and_playback_refuse_unrecorded_worlds_and_solver_selections_before_io() {
    let dir = tempfile::tempdir().unwrap();
    let capture = dir.path().join("unused");
    let name = capture.to_str().unwrap();
    let wrong_world = command(&[
        fixture(),
        "--server",
        "--web-viewer",
        "9011",
        "--web-lifecycle",
        "--world",
        "factory",
        "--record-scene",
        name,
    ]);
    assert_eq!(wrong_world.status.code(), Some(1));
    assert!(
        String::from_utf8(wrong_world.stderr)
            .unwrap()
            .contains("admitted default viewer world")
    );
    assert!(!capture.exists());

    let play = |option: &str, value: &str| {
        command(&[
            name,
            "--server",
            "--web-viewer",
            "9011",
            "--replay",
            option,
            value,
        ])
    };
    let wrong_world = play("--world", "factory");
    assert_eq!(wrong_world.status.code(), Some(1));
    assert!(
        String::from_utf8(wrong_world.stderr)
            .unwrap()
            .contains("recorded default world")
    );
    for engine in ["rapier", "multifidelity"] {
        let result = play("--physics-engine", engine);
        assert_eq!(result.status.code(), Some(2));
        let error = String::from_utf8(result.stderr).unwrap();
        assert!(
            error.contains("--physics-engine") && error.contains("--replay"),
            "{error}"
        );
        assert!(result.stdout.is_empty());
    }
    let wrong_input = command(&[fixture(), "--server", "--web-viewer", "9011", "--replay"]);
    assert_eq!(wrong_input.status.code(), Some(1));
    assert!(
        String::from_utf8(wrong_input.stderr)
            .unwrap()
            .contains("recording needs a local directory")
    );
}

#[cfg(unix)]
#[test]
fn a_server_with_an_unusable_partition_cannot_advertise_or_publish_a_capture() {
    use std::{ffi::OsString, os::unix::ffi::OsStringExt};
    let temp = tempfile::tempdir().unwrap();
    let capture = temp.path().join("never-started");
    let result = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
        .args([
            fixture(),
            "--server",
            "--web-viewer",
            "9011",
            "--web-lifecycle",
            "--record-scene",
        ])
        .arg(&capture)
        .env("GZ_PARTITION", OsString::from_vec(vec![0xff]))
        .output()
        .unwrap();
    assert!(!result.status.success());
    assert!(result.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&result.stderr).contains("GZ_PARTITION is not UTF-8"),
        "{result:?}"
    );
    assert!(!capture.exists());
}

#[test]
fn export_map_writes_what_stands_at_the_height_asked() {
    let directory = tempfile::tempdir().unwrap();
    let world = directory.path().join("world.sdf");
    std::fs::write(
        &world,
        "<sdf version='1.12'><world name='default'><model name='a'><static>true</static>\
         <pose>0 0 1 0 0 0</pose><link name='l'><collision name='c'><geometry><box>\
         <size>1 2 2</size></box></geometry></collision></link></model></world></sdf>",
    )
    .unwrap();
    let maps = directory.path().join("site/map");
    let export = |height: &str| {
        command(&[
            world.to_str().unwrap(),
            "--export-map",
            maps.to_str().unwrap(),
            "--map-height",
            height,
            "--map-half-thickness",
            "0",
            "--map-resolution",
            "1",
            "--map-padding",
            "1",
        ])
    };
    let refused = export("2.5");
    assert!(!refused.status.success());
    let error = String::from_utf8(refused.stderr).unwrap();
    assert!(error.contains("nothing that stands still"), "{error}");
    assert!(!maps.exists());

    // A height below the origin is a value, not an option.
    let error = String::from_utf8(export("-1").stderr).unwrap();
    assert!(error.contains("nothing that stands still"), "{error}");

    let ignored = command(&[
        world.to_str().unwrap(),
        "--export-map",
        maps.to_str().unwrap(),
        "--run",
    ]);
    let error = String::from_utf8(ignored.stderr).unwrap();
    assert!(error.contains("cannot be used with '--run'"), "{error}");
    assert!(!maps.exists());

    let written = export("1.5");
    assert!(written.status.success(), "{written:?}");
    let image = std::fs::read(maps.join("map.pgm")).unwrap();
    let mut expected = b"P5\n3 4\n255\n".to_vec();
    for row in [[254; 3], [254, 0, 254], [254, 0, 254], [254; 3]] {
        expected.extend(row);
    }
    assert_eq!(image, expected);
    let yaml = std::fs::read_to_string(maps.join("map.yaml")).unwrap();
    assert!(yaml.contains("\norigin: [-1.5, -2, 0]\n"), "{yaml}");
}

/// Same world, same log; one other step length, and the comparison says where.
#[test]
fn state_logs_compare_two_runs() {
    let directory = tempfile::tempdir().unwrap();
    let path = |name: &str| directory.path().join(name).to_str().unwrap().to_owned();
    let run = |log: &str, extra: &[&str]| {
        let mut args = vec![fixture(), "--state-log", log];
        args.extend(["--state-log-every", "4", "--iterations", "10"]);
        args.extend(extra);
        command(&args)
    };
    let logs = ["a", "b", "c"].map(path);
    for (log, extra) in logs.iter().zip([&[][..], &[], &["--step-ns", "2000000"]]) {
        let output = run(log, extra);
        assert!(output.status.success(), "{output:?}");
    }
    let steps: Vec<_> = std::fs::read_to_string(&logs[0])
        .unwrap()
        .lines()
        .filter_map(|line| Some(line.strip_prefix("step 0 ")?.split(' ').next()?.to_owned()))
        .collect();
    assert_eq!(steps, ["0", "4000000", "8000000", "10000000"]);

    let same = command(&[&logs[0], "--compare-state-log", &logs[1]]);
    assert!(same.status.success(), "{same:?}");
    assert_eq!(same.stdout, b"no difference\n");
    let other = command(&[&logs[0], "--compare-state-log", &logs[2]]);
    assert_eq!(other.status.code(), Some(1), "{other:?}");
    let message = String::from_utf8(other.stderr).unwrap();
    assert!(
        message.contains("differ at step 0 0 (epoch, ns)"),
        "{message}"
    );
    assert!(message.contains("step 0 8000000 "), "{message}");

    // A log is never written over.
    let again = run(&logs[0], &[]);
    assert_eq!(again.status.code(), Some(1), "{again:?}");
    let none = path("none");
    for [first, second] in [[&logs[0], &none], [&none, &logs[0]]] {
        let missing = command(&[first, "--compare-state-log", second]);
        assert_eq!(missing.status.code(), Some(1), "{missing:?}");
        let message = String::from_utf8(missing.stderr).unwrap();
        assert!(
            message.contains(&format!("state log {none}: ")),
            "{message}"
        );
    }

    // One that ends early, and one that is no log at all.
    let whole = std::fs::read_to_string(&logs[0]).unwrap();
    let cut = whole.rfind("step 0 10000000 ").unwrap();
    std::fs::write(path("short"), &whole[..cut]).unwrap();
    std::fs::write(path("other"), "not a log\n").unwrap();
    for (name, expected) in [
        ("short", "(the log ends)"),
        ("other", "the runs differ before any common step"),
    ] {
        let output = command(&[&logs[0], "--compare-state-log", &path(name)]);
        assert_eq!(output.status.code(), Some(1), "{output:?}");
        let message = String::from_utf8(output.stderr).unwrap();
        assert!(message.contains(expected), "{message}");
    }

    let serving = command(&[fixture(), "--server", "--state-log", &path("d")]);
    assert_eq!(serving.status.code(), Some(2), "{serving:?}");
}
