// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{
    fs,
    path::Path,
    process::{Child, Command, Output, Stdio},
    thread,
    time::{Duration, Instant},
};

#[cfg(feature = "rgb-camera")]
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

const EMPTY: &str = "<sdf version='1.12'><world name='default'/></sdf>";
#[cfg(feature = "rgb-camera")]
const CAMERA: &str = include_str!("../../gz-camera-output/tests/fixtures/m5-rgb.sdf");
#[cfg(feature = "rgb-camera")]
const SENSORS: &str =
    "<plugin name=\"gz::sim::systems::Sensors\" filename=\"gz-sim-sensors-system\"/>";

struct Process(Option<Child>);

impl Drop for Process {
    fn drop(&mut self) {
        if let Some(mut child) = self.0.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

fn command(xml: &str, worker: Option<&Path>, args: &[&str]) -> Output {
    command_with_listener(xml, worker, args, "tcp/127.0.0.1:0")
}

fn command_with_listener(
    xml: &str,
    worker: Option<&Path>,
    args: &[&str],
    listener: &str,
) -> Output {
    command_network(xml, worker, args, Some(listener))
}

fn command_network(
    xml: &str,
    worker: Option<&Path>,
    args: &[&str],
    listener: Option<&str>,
) -> Output {
    let directory = tempfile::tempdir().unwrap();
    let source = directory.path().join("world.sdf");
    let network = directory.path().join("zenoh.json");
    let stdout = directory.path().join("stdout");
    let stderr = directory.path().join("stderr");
    fs::write(&source, xml).unwrap();
    if let Some(listener) = listener {
        fs::write(
            &network,
            serde_json::to_vec(&serde_json::json!({
                "mode":"peer", "listen":{"endpoints":[listener]},
                "connect":{"endpoints":[]},
                "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}
            }))
            .unwrap(),
        )
        .unwrap();
    }
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    command
        .arg(source)
        .args(args)
        .env(
            "GZ_PARTITION",
            format!(
                "rgb-cli-{}",
                directory.path().file_name().unwrap().to_str().unwrap()
            ),
        )
        .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
        .env_remove("GZ_RELAY")
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH")
        .stdin(Stdio::null())
        .stdout(fs::File::create(&stdout).unwrap())
        .stderr(fs::File::create(&stderr).unwrap());
    if listener.is_some() {
        command.env("ZENOH_CONFIG", network);
    } else {
        command.env_remove("ZENOH_CONFIG");
    }
    if let Some(worker) = worker {
        command.arg("--camera-worker").arg(worker);
    }
    let mut process = Process(Some(command.spawn().unwrap()));
    let deadline = Instant::now() + Duration::from_secs(10);
    let status = loop {
        if let Some(status) = process.0.as_mut().unwrap().try_wait().unwrap() {
            break status;
        }
        assert!(
            Instant::now() < deadline,
            "CLI timed out; stdout={} stderr={}",
            fs::read_to_string(&stdout).unwrap(),
            fs::read_to_string(&stderr).unwrap()
        );
        thread::sleep(Duration::from_millis(10));
    };
    process.0.take().unwrap().wait().unwrap();
    Output {
        status,
        stdout: fs::read(stdout).unwrap(),
        stderr: fs::read(stderr).unwrap(),
    }
}

#[test]
fn camera_worker_flag_requires_server_mode() {
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("unselected-worker");
    let result = command(EMPTY, Some(&worker), &["--iterations", "0"]);
    assert_eq!(result.status.code(), Some(2), "{result:?}");
    assert!(result.stdout.is_empty());
    assert!(String::from_utf8_lossy(&result.stderr).contains("--server"));
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn no_configured_camera_never_starts_the_operator_worker() {
    if isolation::child("no_configured_camera_never_starts_the_operator_worker", 45) {
        return;
    }
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    assert!(!worker.exists());
    let sensors_only = format!("<sdf version='1.12'><world name='default'>{SENSORS}</world></sdf>");
    assert!(CAMERA.contains(SENSORS));
    let metadata_only = CAMERA.replacen(SENSORS, "", 1);
    for xml in [EMPTY, sensors_only.as_str(), metadata_only.as_str()] {
        let without = command(
            xml,
            None,
            &[
                "--physics-engine",
                "rapier",
                "--server",
                "--run",
                "--iterations",
                "3",
            ],
        );
        let with = command(
            xml,
            Some(&worker),
            &[
                "--physics-engine",
                "rapier",
                "--server",
                "--run",
                "--iterations",
                "3",
            ],
        );
        assert!(without.status.success(), "{without:?}");
        assert!(with.status.success(), "{with:?}");
        assert_eq!(with.stdout, without.stdout);
        assert!(
            String::from_utf8_lossy(&with.stdout)
                .starts_with("simulation_ns=3000000 iterations=3\n")
        );
        assert!(with.stderr.is_empty(), "{with:?}");
        assert!(!worker.exists());
    }
    // No loaded camera means the operator path is not validated or consumed.
    let relative = command(
        EMPTY,
        Some(Path::new("unselected-relative-worker")),
        &["--server", "--run", "--iterations", "3"],
    );
    assert!(relative.status.success(), "{relative:?}");
    assert_eq!(relative.stdout, b"simulation_ns=3000000 iterations=3\n");
    assert!(relative.stderr.is_empty(), "{relative:?}");
}

#[cfg(feature = "rgb-camera")]
#[test]
fn admitted_rgb_camera_without_image_interest_keeps_its_worker_lazy() {
    if isolation::child(
        "admitted_rgb_camera_without_image_interest_keeps_its_worker_lazy",
        20,
    ) {
        return;
    }
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    assert!(!worker.exists());
    let result = command(
        CAMERA,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "3",
        ],
    );
    assert!(result.status.success(), "{result:?}");
    assert_eq!(
        String::from_utf8_lossy(&result.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::rig::body 0 0 0\ndefault::target::body 5 0 0\n"
    );
    assert!(result.stderr.is_empty(), "{result:?}");
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_worker_and_calibration_errors_fail_before_a_successful_run() {
    if isolation::child(
        "camera_worker_and_calibration_errors_fail_before_a_successful_run",
        45,
    ) {
        return;
    }
    let no_owner = command(
        CAMERA,
        None,
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "1",
        ],
    );
    assert_eq!(no_owner.status.code(), Some(1), "{no_owner:?}");
    assert!(no_owner.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&no_owner.stderr).contains("camera application owner"),
        "{no_owner:?}"
    );
    let relative = command(
        CAMERA,
        Some(Path::new("relative-worker")),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "1",
        ],
    );
    assert_eq!(relative.status.code(), Some(1), "{relative:?}");
    assert!(relative.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&relative.stderr).contains("InvalidWorkerPath"),
        "{relative:?}"
    );
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    assert!(CAMERA.contains("<width>64</width>"));
    let invalid = CAMERA.replacen("<width>64</width>", "<width>4097</width>", 1);
    let rejected = command(
        &invalid,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "1",
        ],
    );
    assert_eq!(rejected.status.code(), Some(1), "{rejected:?}");
    assert!(rejected.stdout.is_empty());
    assert_eq!(
        rejected.stderr,
        b"default::rig::body::camera: unsupported non-IMU sensors\n"
    );
    // Dimensions are checked by Scene admission. Keep the same admitted
    // metadata for a separate render-calibration refusal: this near clip is
    // finite, normal and positive in f64, but narrows to zero in f32.
    assert!(CAMERA.contains("<near>0.1</near>"));
    let unrepresentable = CAMERA.replacen("<near>0.1</near>", "<near>1e-50</near>", 1);
    let calibration = command(
        &unrepresentable,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "1",
        ],
    );
    assert_eq!(calibration.status.code(), Some(1), "{calibration:?}");
    assert!(calibration.stdout.is_empty());
    let diagnostic = String::from_utf8_lossy(&calibration.stderr);
    let camera_id = diagnostic
        .strip_prefix("camera snapshot: camera sensor ")
        .and_then(|text| text.strip_suffix(" has unsupported or invalid calibration\n"))
        .unwrap_or_else(|| panic!("unexpected calibration refusal: {calibration:?}"));
    assert!(camera_id.parse::<u64>().is_ok(), "{diagnostic}");
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_and_server_use_distinct_listeners_and_release_the_fixed_server_address() {
    if isolation::child(
        "camera_and_server_use_distinct_listeners_and_release_the_fixed_server_address",
        20,
    ) {
        return;
    }
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    let reservation = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = reservation.local_addr().unwrap();
    let listener = format!("tcp/{address}");
    // The child must really bind this address; there is no retry or alternate port.
    // The isolated test namespace has no unrelated listener contenders.
    drop(reservation);
    let result = command_with_listener(
        CAMERA,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "3",
        ],
        &listener,
    );
    assert!(result.status.success(), "{result:?}");
    assert!(
        String::from_utf8_lossy(&result.stdout).starts_with("simulation_ns=3000000 iterations=3\n")
    );
    assert!(result.stderr.is_empty(), "{result:?}");
    assert!(!worker.exists());
    let _released = std::net::TcpListener::bind(address).unwrap();
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_owner_shuts_down_when_viewer_setup_fails_and_its_listener_can_be_reused() {
    if isolation::child(
        "camera_owner_shuts_down_when_viewer_setup_fails_and_its_listener_can_be_reused",
        30,
    ) {
        return;
    }
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    let reserved = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = reserved.local_addr().unwrap();
    let port = address.port().to_string();
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
        "--web-viewer",
        port.as_str(),
    ];
    let failed = command(CAMERA, Some(&worker), &args);
    assert_eq!(failed.status.code(), Some(1), "{failed:?}");
    assert!(failed.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&failed.stderr).contains("in use"),
        "{failed:?}"
    );
    assert!(!String::from_utf8_lossy(&failed.stderr).contains("gzweb-rs WebSocket:"));
    assert!(!worker.exists());
    drop(reserved);
    let succeeded = command(CAMERA, Some(&worker), &args);
    assert!(succeeded.status.success(), "{succeeded:?}");
    assert!(
        String::from_utf8_lossy(&succeeded.stdout)
            .starts_with("simulation_ns=3000000 iterations=3\n")
    );
    assert!(
        String::from_utf8_lossy(&succeeded.stderr)
            .contains(&format!("gzweb-rs WebSocket: ws://127.0.0.1:{port}/"))
    );
    let _released = std::net::TcpListener::bind(address).unwrap();
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn configured_camera_without_zenoh_config_uses_the_default_network_lazily() {
    if isolation::child(
        "configured_camera_without_zenoh_config_uses_the_default_network_lazily",
        20,
    ) {
        return;
    }
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-worker");
    let result = command_network(
        CAMERA,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "3",
        ],
        None,
    );
    assert!(result.status.success(), "{result:?}");
    assert_eq!(
        String::from_utf8_lossy(&result.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::rig::body 0 0 0\ndefault::target::body 5 0 0\n"
    );
    assert!(result.stderr.is_empty(), "{result:?}");
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
struct CameraProcess {
    child: Child,
    stdout: std::path::PathBuf,
    stderr: std::path::PathBuf,
    complete: bool,
}

#[cfg(feature = "rgb-camera")]
impl Drop for CameraProcess {
    fn drop(&mut self) {
        if !self.complete {
            // The CLI and its operator fixture belong to this test's group.
            // This also cleans an orphan fixture if an exit/cleanup assertion fails.
            let group =
                rustix::process::Pid::from_raw(i32::try_from(self.child.id()).unwrap()).unwrap();
            let _ = rustix::process::kill_process_group(group, rustix::process::Signal::KILL);
        }
        let _ = self.child.wait();
        if thread::panicking() {
            eprintln!(
                "CLI stdout: {}",
                fs::read_to_string(&self.stdout).unwrap_or_default()
            );
            eprintln!(
                "CLI stderr: {}",
                fs::read_to_string(&self.stderr).unwrap_or_default()
            );
        }
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn actual_image_interest_bounds_silent_worker_backpressure_and_propagates_spawn_failure() {
    use gz_sim_proto::{
        msgs::{Boolean, CameraInfo, Clock, WorldControl},
        prost::Message,
    };
    use std::{
        os::unix::{fs::PermissionsExt, process::CommandExt},
        sync::{
            Arc,
            atomic::{AtomicUsize, Ordering},
            mpsc,
        },
    };
    use zenoh::Wait;

    if isolation::child(
        "actual_image_interest_bounds_silent_worker_backpressure_and_propagates_spawn_failure",
        75,
    ) {
        return;
    }
    for (case, silent) in [true, false].into_iter().enumerate() {
        let directory = tempfile::tempdir().unwrap();
        // Bind the real observer first. Distinct fixed endpoints live only in
        // this test's private netns; no reservation is released or guessed.
        let endpoint = format!("tcp/127.0.0.2:{}", 39171 + case);
        let observer = zenoh::open(
            zenoh::Config::from_json5(
                &serde_json::json!({
                    "mode":"router", "listen":{"endpoints":[endpoint]}, "connect":{"endpoints":[]},
                    "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}
                })
                .to_string(),
            )
            .unwrap(),
        )
        .wait()
        .unwrap();
        let partition = format!(
            "rgb-failure-{}",
            directory.path().file_name().unwrap().to_str().unwrap()
        );
        let key = |topic: &str| format!("@/{partition}@{topic}");
        let images_seen = Arc::new(AtomicUsize::new(0));
        let seen = Arc::clone(&images_seen);
        let images = observer
            .declare_subscriber(key("/m5/rgb/image"))
            .callback(move |_| {
                seen.fetch_add(1, Ordering::Relaxed);
            })
            .wait()
            .unwrap();
        let infos = observer
            .declare_subscriber(key("/m5/rgb/camera_info"))
            .with(zenoh::handlers::FifoChannel::new(8))
            .wait()
            .unwrap();
        let (send_clock, receive_clock) = mpsc::sync_channel(1);
        // Only a startup-clock fence is needed. Later clocks never block the
        // observer's dispatch thread or claim a loss-free clock stream.
        let clocks = observer
            .declare_subscriber(key("/world/default/clock"))
            .callback(move |sample| {
                let _ = send_clock.try_send(sample);
            })
            .wait()
            .unwrap();
        let source = directory.path().join("world.sdf");
        let network = directory.path().join("zenoh.json");
        let worker = directory.path().join("worker");
        let pid_file = directory.path().join("worker.pid");
        fs::write(&source, CAMERA).unwrap();
        fs::write(
            &network,
            serde_json::to_vec(&serde_json::json!({
                "mode":"peer", "listen":{"endpoints":["tcp/127.0.0.1:0"]},
                "connect":{"endpoints":[endpoint]},
                "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}
            }))
            .unwrap(),
        )
        .unwrap();
        if silent {
            // This real operator executable emits no Ready, frame or protocol
            // result. exec keeps one CPU-light child for actual teardown checks.
            fs::write(
                &worker,
                "#!/bin/sh\nprintf '%s\\n' \"$$\" > \"$GZ_RGB_SILENT_PID\"\nexec /bin/sleep 60\n",
            )
            .unwrap();
            fs::set_permissions(&worker, fs::Permissions::from_mode(0o700)).unwrap();
        } else {
            assert!(!worker.exists());
        }
        let stdout = directory.path().join("stdout");
        let stderr = directory.path().join("stderr");
        // A live per-CLI watchdog still owns the subgroup if the outer namespace
        // watchdog kills this test before its Rust cleanup guard can run.
        let child = Command::new("timeout")
            .args(["--signal=KILL", "25s"])
            .arg(env!("CARGO_BIN_EXE_gz-sim-rs"))
            .arg(&source)
            .args([
                "--physics-engine",
                "rapier",
                "--server",
                "--iterations",
                "10000",
                "--camera-worker",
            ])
            .arg(&worker)
            .env("ZENOH_CONFIG", &network)
            .env("GZ_PARTITION", &partition)
            .env("GZ_RGB_SILENT_PID", &pid_file)
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_RELAY")
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH")
            .stdin(Stdio::null())
            .stdout(fs::File::create(&stdout).unwrap())
            .stderr(fs::File::create(&stderr).unwrap())
            .process_group(0)
            .spawn()
            .unwrap();
        let mut process = CameraProcess {
            child,
            stdout,
            stderr,
            complete: false,
        };
        let first_clock = receive_clock.recv_timeout(Duration::from_secs(5)).unwrap();
        assert_eq!(
            first_clock.attachment().unwrap().to_bytes().as_ref(),
            b"gz.msgs.Clock"
        );
        let clock = Clock::decode(first_clock.payload().to_bytes().as_ref())
            .unwrap()
            .sim
            .unwrap();
        assert_eq!((clock.sec, clock.nsec), (0, 0));
        // Observe actual camera publisher registrations before the single run
        // control. This is not a claim of camera data delivery/readiness.
        let registrations: Vec<_> = observer
            .liveliness()
            .get("@gz/**")
            .timeout(Duration::from_secs(1))
            .wait()
            .unwrap()
            .into_iter()
            .map(|reply| reply.into_result().unwrap().key_expr().to_string())
            .collect();
        for message in ["gz.msgs.Image", "gz.msgs.CameraInfo"] {
            assert!(registrations.iter().any(|name| name.contains("/MP/") && name.ends_with(&format!("/{message}/%/%"))), "{registrations:?}");
        }
        let replies = observer
            .get(key("/world/default/control"))
            .payload(
                WorldControl {
                    pause: false,
                    ..Default::default()
                }
                .encode_to_vec(),
            )
            .timeout(Duration::from_secs(5))
            .wait()
            .unwrap();
        let reply = replies
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap()
            .into_result()
            .unwrap();
        assert!(
            Boolean::decode(reply.payload().to_bytes().as_ref())
                .unwrap()
                .data
        );
        let mut observed_worker = None;
        if silent {
            let metadata = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
            assert_eq!(
                metadata.attachment().unwrap().to_bytes().as_ref(),
                b"gz.msgs.CameraInfo"
            );
            let info = CameraInfo::decode(metadata.payload().to_bytes().as_ref()).unwrap();
            assert_eq!((info.width, info.height), (64, 64));
            let header = info.header.unwrap();
            assert_eq!(header.data[0].key, "frame_id");
            assert_eq!(header.data[0].value, ["rig/body/camera"]);
            let stamp = header.stamp.unwrap();
            assert!((0..1_000_000_000).contains(&stamp.nsec));
            let acquired = Duration::new(
                u64::try_from(stamp.sec).unwrap(),
                u32::try_from(stamp.nsec).unwrap(),
            );
            assert!(
                acquired > Duration::ZERO
                    && acquired + Duration::from_millis(100) < Duration::from_secs(10)
            );
            // Acquisition admission is not a process-start claim. Fence the
            // fixture's actual exec path independently before asserting teardown.
            let deadline = Instant::now() + Duration::from_secs(5);
            let worker_pid = loop {
                if let Some(pid) = fs::read_to_string(&pid_file)
                    .ok()
                    .and_then(|text| text.trim().parse::<u32>().ok())
                {
                    break pid;
                }
                assert!(
                    process.child.try_wait().unwrap().is_none(),
                    "CLI exited before fixture startup"
                );
                assert!(Instant::now() < deadline, "silent fixture did not start");
                thread::sleep(Duration::from_millis(1));
            };
            assert!(worker_pid > 0 && Path::new(&format!("/proc/{worker_pid}")).exists());
            observed_worker = Some(worker_pid);
        }
        let deadline = Instant::now() + Duration::from_secs(20);
        let status = loop {
            if let Some(status) = process.child.try_wait().unwrap() {
                break status;
            }
            assert!(
                Instant::now() < deadline,
                "CLI did not finish: {}",
                fs::read_to_string(&process.stderr).unwrap()
            );
            thread::sleep(Duration::from_millis(5));
        };
        let stdout = fs::read_to_string(&process.stdout).unwrap();
        let stderr = fs::read_to_string(&process.stderr).unwrap();
        if silent {
            assert!(status.success(), "{status}: {stdout} {stderr}");
            assert_eq!(
                stdout,
                "simulation_ns=10000000000 iterations=10000\ndefault::rig::body 0 0 0\ndefault::target::body 5 0 0\n"
            );
            assert_eq!(
                stderr.lines().collect::<Vec<_>>(),
                ["camera output backpressure: bounded worker busy; simulation continues"]
            );
            assert!(
                infos.try_recv().unwrap().is_none(),
                "Busy must not publish another acquisition"
            );
            let worker_pid = observed_worker.unwrap();
            assert!(
                !Path::new(&format!("/proc/{worker_pid}")).exists(),
                "silent worker was not reaped"
            );
        } else {
            assert_eq!(status.code(), Some(1), "{status}: {stdout} {stderr}");
            assert!(stdout.is_empty());
            assert!(
                stderr
                    .lines()
                    .any(|line| line.contains("camera: renderer client: Io(")
                        && line.contains("NotFound")),
                "{stderr}"
            );
            assert!(!pid_file.exists());
        }
        assert_eq!(
            images_seen.load(Ordering::Relaxed),
            0,
            "neither fixture can produce an image"
        );
        process.complete = true;
        drop((images, infos, clocks));
        observer.close().wait().unwrap();
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn admitted_depth_camera_without_image_interest_keeps_its_worker_lazy() {
    if isolation::child(
        "admitted_depth_camera_without_image_interest_keeps_its_worker_lazy",
        20,
    ) {
        return;
    }
    let depth = include_str!("../../gz-camera-output/tests/fixtures/m6-depth.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-depth-worker");
    assert!(worker.is_absolute());
    assert!(!worker.exists());
    let result = command(
        depth,
        Some(&worker),
        &[
            "--physics-engine",
            "rapier",
            "--server",
            "--run",
            "--iterations",
            "3",
        ],
    );
    assert!(result.status.success(), "{result:?}");
    assert_eq!(
        String::from_utf8_lossy(&result.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::rig::body 3 -2 1\ndefault::target::body 3 3 1\n"
    );
    assert!(result.stderr.is_empty(), "{result:?}");
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn cli_two_camera_path_preserves_single_and_headless_refusal() {
    if isolation::child(
        "cli_two_camera_path_preserves_single_and_headless_refusal",
        45,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m63_two_rgb_cameras.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-pair-worker");
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert!(
        String::from_utf8_lossy(&output.stdout).starts_with("simulation_ns=3000000 iterations=3\n")
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(!worker.exists(), "no image demand starts no renderer");
    let missing_owner = command(source, None, &args);
    assert_eq!(missing_owner.status.code(), Some(1), "{missing_owner:?}");
    assert!(missing_owner.stdout.is_empty());
    assert!(String::from_utf8_lossy(&missing_owner.stderr).contains("camera application owner"));
    let metadata_only = source.replace(SENSORS, "");
    assert_ne!(
        source, metadata_only,
        "fixture keeps canonical world Sensors intent"
    );
    let without = command(&metadata_only, None, &args);
    let with = command(&metadata_only, Some(&worker), &args);
    assert!(
        without.status.success() && with.status.success(),
        "{without:?} {with:?}"
    );
    assert_eq!(with.stdout, without.stdout);
    assert!(with.stderr.is_empty());
    assert!(!worker.exists());
    let start = source.find("<model name=\"rig_b\">").unwrap();
    let end = start + source[start..].find("</model>").unwrap() + "</model>".len();
    let third = source.replace(
        "</world>",
        &(source[start..end]
            .replace("rig_b", "rig_c")
            .replace("/m63/b/", "/m63/c/")
            + "</world>"),
    );
    let depth = source.replacen("type=\"camera\"", "type=\"depth_camera\"", 1);
    for more in [&third, &depth] {
        let output = command(more, Some(&worker), &args);
        assert!(output.status.success(), "{output:?}");
        assert!(!worker.exists());
    }
    let shared = source.replace("/m63/b/", "/m63/a/");
    assert_ne!(shared, source);
    let refused = command(&shared, Some(&worker), &args);
    assert_eq!(refused.status.code(), Some(1), "{refused:?}");
    assert!(refused.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&refused.stderr).contains("/m63/a/"),
        "{refused:?}"
    );
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn cli_sphere_rgb_keeps_worker_lazy_and_depth_and_owner_refusals() {
    if isolation::child(
        "cli_sphere_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
        45,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m66_rgb_sphere.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-sphere-worker");
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 7 0 0\ndefault::occluder::body 2 0 0\ndefault::rig::body 0 0 0\ndefault::sphere::body 4 0 0\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        !worker.exists(),
        "no image interest must not spawn the renderer"
    );

    let missing_owner = command(source, None, &args);
    assert_eq!(missing_owner.status.code(), Some(1), "{missing_owner:?}");
    assert!(missing_owner.stdout.is_empty());
    assert!(String::from_utf8_lossy(&missing_owner.stderr).contains("camera application owner"));

    let metadata_only = source.replace(SENSORS, "");
    assert_ne!(metadata_only, source, "fixture must declare Sensors intent");
    let without = command(&metadata_only, None, &args);
    let with = command(&metadata_only, Some(&worker), &args);
    assert!(
        without.status.success() && with.status.success(),
        "{without:?} {with:?}"
    );
    assert_eq!(without.stdout, output.stdout);
    assert_eq!(with.stdout, output.stdout);
    assert!(without.stderr.is_empty() && with.stderr.is_empty());

    let depth = source.replacen("type=\"camera\"", "type=\"depth_camera\"", 1);
    assert_ne!(depth, source);
    let admitted = command(&depth, Some(&worker), &args);
    assert!(admitted.status.success(), "{admitted:?}");
    assert_eq!(admitted.stdout, output.stdout);
    assert!(admitted.stderr.is_empty(), "{admitted:?}");
    assert!(
        !worker.exists(),
        "valid depth without demand must keep the worker lazy"
    );
}

#[cfg(feature = "rgb-camera")]
#[test]
fn cli_ellipsoid_rgb_keeps_worker_lazy_and_depth_and_owner_refusals() {
    if isolation::child(
        "cli_ellipsoid_rgb_keeps_worker_lazy_and_depth_and_owner_refusals",
        45,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m67_rgb_ellipsoid.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-ellipsoid-worker");
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 7 0 0\ndefault::ellipsoid::body 4 0 0\ndefault::occluder::body 2 0 0\ndefault::rig::body 0 0 0\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        !worker.exists(),
        "no image interest must not spawn the renderer"
    );

    let missing_owner = command(source, None, &args);
    assert_eq!(missing_owner.status.code(), Some(1), "{missing_owner:?}");
    assert!(missing_owner.stdout.is_empty());
    assert!(String::from_utf8_lossy(&missing_owner.stderr).contains("camera application owner"));

    let metadata_only = source.replace(SENSORS, "");
    assert_ne!(metadata_only, source, "fixture must declare Sensors intent");
    let without = command(&metadata_only, None, &args);
    let with = command(&metadata_only, Some(&worker), &args);
    assert!(
        without.status.success() && with.status.success(),
        "{without:?} {with:?}"
    );
    assert_eq!(without.stdout, output.stdout);
    assert_eq!(with.stdout, output.stdout);
    assert!(without.stderr.is_empty() && with.stderr.is_empty());

    let depth = source.replacen("type=\"camera\"", "type=\"depth_camera\"", 1);
    assert_ne!(depth, source);
    let admitted = command(&depth, Some(&worker), &args);
    assert!(admitted.status.success(), "{admitted:?}");
    assert_eq!(admitted.stdout, output.stdout);
    assert!(admitted.stderr.is_empty(), "{admitted:?}");
    assert!(
        !worker.exists(),
        "valid depth without demand must keep the worker lazy"
    );
}

#[cfg(feature = "rgb-camera")]
#[test]
fn cli_primitive_depth_keeps_all_static_poses_and_worker_lazy_without_demand() {
    if isolation::child(
        "cli_primitive_depth_keeps_all_static_poses_and_worker_lazy_without_demand",
        45,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m68_depth_primitives.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-primitive-depth-worker");
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 7 0 0\ndefault::cylinder::body 4 -1.5 0\ndefault::ellipsoid::body 4 1.5 0\ndefault::occluder::body 2 0 0\ndefault::rig::body 0 0 0\ndefault::sphere::body 4 0 0\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        !worker.exists(),
        "no depth image interest must not spawn a worker"
    );
    let missing_owner = command(source, None, &args);
    assert_eq!(missing_owner.status.code(), Some(1), "{missing_owner:?}");
    assert!(missing_owner.stdout.is_empty());
    assert!(String::from_utf8_lossy(&missing_owner.stderr).contains("camera application owner"));
    let metadata = source.replace(SENSORS, "");
    assert_ne!(metadata, source);
    for configured in [None, Some(worker.as_path())] {
        let without = command(&metadata, configured, &args);
        assert!(without.status.success(), "{without:?}");
        assert_eq!(without.stdout, output.stdout);
        assert!(without.stderr.is_empty(), "{without:?}");
    }
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn cli_two_depth_cameras_keep_workers_lazy_and_refuse_unowned_or_too_many_cameras() {
    if isolation::child(
        "cli_two_depth_cameras_keep_workers_lazy_and_refuse_unowned_or_too_many_cameras",
        45,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m69_two_depth_cameras.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-two-depth-workers");
    let args = [
        "--physics-engine",
        "rapier",
        "--server",
        "--run",
        "--iterations",
        "3",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert!(
        String::from_utf8_lossy(&output.stdout).starts_with("simulation_ns=3000000 iterations=3\n")
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(!worker.exists(), "neither depth owner has image demand");

    let missing_owner = command(source, None, &args);
    assert_eq!(missing_owner.status.code(), Some(1), "{missing_owner:?}");
    assert!(missing_owner.stdout.is_empty());
    assert!(String::from_utf8_lossy(&missing_owner.stderr).contains("camera application owner"));
    let mixed = source.replacen("type=\"depth_camera\"", "type=\"camera\"", 1);
    assert_ne!(mixed, source);
    let start = source.find("<model name=\"rig_b\">").unwrap();
    let end = start + source[start..].find("</model>").unwrap() + "</model>".len();
    let with_more = |count: usize| {
        let more: String = (0..count)
            .map(|index| {
                source[start..end]
                    .replace("rig_b", &format!("rig_more_{index}"))
                    .replace("/m69/b/", &format!("/m69/more_{index}/"))
            })
            .collect();
        source.replace("</world>", &(more + "</world>"))
    };
    for accepted in [&mixed, &with_more(1)] {
        let result = command(accepted, Some(&worker), &args);
        assert!(result.status.success(), "{result:?}");
        assert!(!worker.exists());
    }
    let refused = command(&with_more(15), Some(&worker), &args);
    assert_eq!(refused.status.code(), Some(1), "{refused:?}");
    assert!(refused.stdout.is_empty());
    assert!(String::from_utf8_lossy(&refused.stderr).contains("at most 16 rendered cameras"));
    let metadata = source.replace(SENSORS, "");
    assert_ne!(metadata, source);
    for configured in [None, Some(worker.as_path())] {
        let result = command(&metadata, configured, &args);
        assert!(result.status.success(), "{result:?}");
        assert_eq!(result.stdout, output.stdout);
        assert!(result.stderr.is_empty(), "{result:?}");
    }
    assert!(!worker.exists());
}

// The three scenario listeners must not overlap Linux's inclusive automatic
// source-port range. This is fixture allocation, not a claim about which socket
// occupied the old fixed port. A failed single bind remains a real failure.
#[cfg(feature = "rgb-camera")]
fn camera_listener_ports(
    text: &str,
    unprivileged: &str,
) -> Result<([u16; 2], u16, [u16; 3]), &'static str> {
    if text.len() > 128 || !text.is_ascii() || unprivileged.len() > 128 || !unprivileged.is_ascii()
    {
        return Err("invalid bounded port-range text");
    }
    let mut scalar = unprivileged.split_ascii_whitespace();
    let first = scalar.next().ok_or("missing first-unprivileged port")?;
    if scalar.next().is_some() || !first.bytes().all(|byte| byte.is_ascii_digit()) {
        return Err("invalid first-unprivileged port");
    }
    let first = first
        .parse::<u16>()
        .map_err(|_| "first-unprivileged port exceeds u16")?;
    let minimum = first.max(1024);
    let mut fields = text.split_ascii_whitespace();
    let mut number = || {
        let field = fields.next().ok_or("missing port-range bound")?;
        if field.is_empty() || !field.bytes().all(|byte| byte.is_ascii_digit()) {
            return Err("invalid decimal port-range bound");
        }
        field
            .parse::<u16>()
            .map_err(|_| "port-range bound exceeds u16")
    };
    let low = number()?;
    let high = number()?;
    if fields.next().is_some() || low == 0 || low > high || low < first {
        return Err("invalid inclusive port range");
    }
    let mut candidates = (minimum..=u16::MAX).filter(|port| !(low..=high).contains(port));
    let ports = [
        candidates
            .next()
            .ok_or("fewer than three nonprivileged listener ports")?,
        candidates
            .next()
            .ok_or("fewer than three nonprivileged listener ports")?,
        candidates
            .next()
            .ok_or("fewer than three nonprivileged listener ports")?,
    ];
    Ok(([low, high], minimum, ports))
}

#[cfg(feature = "rgb-camera")]
fn actual_camera_listener_ports() -> ([u16; 2], u16, [u16; 3]) {
    use std::io::Read;

    // Called only after isolation::child has proven the private namespace.
    // Read at most one byte beyond the fixed text cap; no sysctl is changed.
    let bounded = |path: &str| {
        let mut bytes = Vec::new();
        fs::File::open(path)
            .unwrap()
            .take(129)
            .read_to_end(&mut bytes)
            .unwrap();
        assert!(bytes.len() <= 128, "port-setting text exceeds 128 bytes");
        String::from_utf8(bytes).unwrap()
    };
    let range = bounded("/proc/sys/net/ipv4/ip_local_port_range");
    let first = bounded("/proc/sys/net/ipv4/ip_unprivileged_port_start");
    camera_listener_ports(&range, &first).unwrap()
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_listener_port_selection_preserves_inclusive_bounds_and_distinctness() {
    for (text, expected) in [
        ("32768\t60999\n", [1024, 1025, 1026]),
        ("1024 65532", [65533, 65534, 65535]),
        ("1027 65535", [1024, 1025, 1026]),
        ("65535 65535", [1024, 1025, 1026]),
    ] {
        let ([low, high], minimum, ports) = camera_listener_ports(text, "1024").unwrap();
        assert_eq!(ports, expected, "{text}");
        assert!(
            ports
                .iter()
                .all(|port| *port >= minimum && !(low..=high).contains(port))
        );
        assert!(ports[0] < ports[1] && ports[1] < ports[2]);
    }
    // Both sides of the inclusive range can contribute to the three slots.
    assert_eq!(
        camera_listener_ports("1026 65534", "1024").unwrap().2,
        [1024, 1025, 65535]
    );
    assert_eq!(
        camera_listener_ports("1 1023", "0").unwrap(),
        ([1, 1023], 1024, [1024, 1025, 1026])
    );
    assert_eq!(
        camera_listener_ports("4099 65535", "4096").unwrap(),
        ([4099, 65535], 4096, [4096, 4097, 4098])
    );
    assert!(camera_listener_ports("4098 65535", "4096").is_err());
    assert!(camera_listener_ports("32768 60999", "65535").is_err());
    assert!(camera_listener_ports("65535 65535", "65535").is_err());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_listener_port_selection_refuses_malformed_and_insufficient_ranges() {
    for text in [
        "",
        "1024",
        "1024 65535 9",
        "0 65535",
        "65536 65536",
        "5000 4000",
        "-1 4000",
        "+1024 4000",
        "1024.0 4000",
        "1024 65535",
        "1 65535",
        "1026 65535",
        "1024 65533",
        "1024 65534",
        "1025 65535",
        "1025 65534",
        "1024 ６５５３５",
    ] {
        assert!(camera_listener_ports(text, "1024").is_err(), "{text}");
    }
    assert!(camera_listener_ports(&" ".repeat(129), "1024").is_err());
    for scalar in ["", "-1", "+1024", "65536", "1024 2048", "１０２４"] {
        assert!(
            camera_listener_ports("32768 60999", scalar).is_err(),
            "{scalar}"
        );
    }
    assert!(camera_listener_ports("32768 60999", &" ".repeat(129)).is_err());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses() {
    use std::net::{Ipv4Addr, TcpListener, TcpStream};

    if isolation::child(
        "camera_listener_reservations_exclude_automatic_sources_and_release_exact_addresses",
        20,
    ) {
        return;
    }
    let ([low, high], minimum, ports) = actual_camera_listener_ports();
    assert!(ports.iter().all(|port| *port >= minimum));
    let reservations = ports.map(|port| TcpListener::bind((Ipv4Addr::LOCALHOST, port)).unwrap());
    for reservation in &reservations {
        assert_eq!(
            TcpListener::bind(reservation.local_addr().unwrap())
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::AddrInUse
        );
    }
    // Never connect to the selected ports: that would create TCP close state on
    // the very addresses whose reservation release this control must observe.
    let automatic = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    automatic.set_nonblocking(true).unwrap();
    let deadline = Instant::now() + Duration::from_secs(1);
    let client = TcpStream::connect_timeout(
        &automatic.local_addr().unwrap(),
        deadline.saturating_duration_since(Instant::now()),
    )
    .unwrap();
    let source = client.local_addr().unwrap();
    assert!(
        (low..=high).contains(&source.port()),
        "{source}: {low}..={high}"
    );
    assert!(!ports.contains(&source.port()));
    let (accepted, peer) = loop {
        match automatic.accept() {
            Ok(connection) => break connection,
            Err(error) if error.kind() == std::io::ErrorKind::WouldBlock => {
                assert!(
                    Instant::now() < deadline,
                    "automatic-source accept was not ready"
                );
                thread::yield_now();
            }
            Err(error) => panic!("automatic-source accept failed: {error}"),
        }
    };
    assert_eq!(peer, source);
    drop((accepted, client, automatic));
    for reservation in reservations {
        let address = reservation.local_addr().unwrap();
        drop(reservation);
        let released = TcpListener::bind(address).unwrap();
        assert_eq!(released.local_addr().unwrap(), address);
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker() {
    use gz_sim_proto::{
        msgs::{Boolean, CameraInfo, Clock, WorldControl},
        prost::Message,
    };
    use std::{os::unix::process::CommandExt, sync::mpsc};
    use zenoh::Wait;

    if isolation::child(
        "listener_only_camera_cli_delivers_info_on_the_world_peer_without_a_worker",
        75,
    ) {
        return;
    }
    let (ephemeral_range, minimum_listener_port, listener_ports) = actual_camera_listener_ports();
    // Reserve every exact address before any scenario opens a client. There is
    // one bind per selected address, no alternate-port or bind retry path.
    let mut reservations = listener_ports.map(|port| {
        Some(std::net::TcpListener::bind((std::net::Ipv4Addr::LOCALHOST, port)).unwrap())
    });
    let rgb_pair = include_str!("../../../examples/m63_two_rgb_cameras.sdf");
    let depth_pair = include_str!("../../../examples/m69_two_depth_cameras.sdf");
    for (case, (xml, topics)) in [
        (CAMERA, vec![("/m5/rgb/camera_info", "rig/body/camera")]),
        (
            rgb_pair,
            vec![
                ("/m63/a/camera_info", "rig_a/body/camera"),
                ("/m63/b/camera_info", "rig_b/body/camera"),
            ],
        ),
        (
            depth_pair,
            vec![
                ("/m69/a/camera_info", "rig_a/body/camera"),
                ("/m69/b/camera_info", "rig_b/body/camera"),
            ],
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let directory = tempfile::tempdir().unwrap();
        let source = directory.path().join("world.sdf");
        let network = directory.path().join("zenoh.json");
        let worker = directory.path().join("absent-info-only-worker");
        let endpoint = format!("tcp/127.0.0.1:{}", listener_ports[case]);
        let partition = format!("listener-only-{case}");
        let key = |topic: &str| format!("@/{partition}@{topic}");
        fs::write(&source, xml).unwrap();
        // This is the installed network shape: one world listener, no connect
        // endpoints and no multicast discovery. There is no external router.
        fs::write(
            &network,
            serde_json::to_vec(&serde_json::json!({
                "listen":{"endpoints":[endpoint]},
                "scouting":{"multicast":{"enabled":false}}
            }))
            .unwrap(),
        )
        .unwrap();
        let stdout = directory.path().join("stdout");
        let stderr = directory.path().join("stderr");
        let mut command = Command::new("timeout");
        command
            .args(["--signal=KILL", "20s"])
            .arg(env!("CARGO_BIN_EXE_gz-sim-rs"))
            .arg(&source)
            .args([
                "--physics-engine",
                "rapier",
                "--server",
                "--iterations",
                "100",
                "--camera-worker",
            ])
            .arg(&worker)
            .env("ZENOH_CONFIG", &network)
            .env("GZ_PARTITION", &partition)
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_RELAY")
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH")
            .stdin(Stdio::null())
            .stdout(fs::File::create(&stdout).unwrap())
            .stderr(fs::File::create(&stderr).unwrap())
            .process_group(0);
        // Release only this scenario immediately before spawning its world
        // listener. This handoff is not atomic; a bind failure is never retried.
        drop(reservations[case].take().unwrap());
        let child = command.spawn().unwrap();
        let mut process = CameraProcess {
            child,
            stdout,
            stderr,
            complete: false,
        };
        let observer = zenoh::open(
            zenoh::Config::from_json5(
                &serde_json::json!({
                    "mode":"peer", "listen":{"endpoints":[]}, "connect":{"endpoints":[endpoint]},
                    "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}
                })
                .to_string(),
            )
            .unwrap(),
        )
        .wait()
        .unwrap();
        let infos: Vec<_> = topics
            .iter()
            .map(|(topic, _)| {
                observer
                    .declare_subscriber(key(topic))
                    .with(zenoh::handlers::FifoChannel::new(8))
                    .wait()
                    .unwrap()
            })
            .collect();
        let (send_clock, receive_clock) = mpsc::sync_channel(1);
        let clocks = observer
            .declare_subscriber(key("/world/default/clock"))
            .callback(move |sample| {
                let _ = send_clock.try_send(sample);
            })
            .wait()
            .unwrap();
        let first = receive_clock.recv_timeout(Duration::from_secs(5)).unwrap_or_else(|error| {
            use std::io::Read;

            let bounded = |path: &Path| -> String {
                let mut bytes = Vec::new();
                match fs::File::open(path).and_then(|file| file.take(4096).read_to_end(&mut bytes)) {
                    Ok(_) => String::from_utf8_lossy(&bytes).into_owned(),
                    Err(error) => format!("diagnostic read failed: {error}"),
                }
            };
            let status = process.child.try_wait();
            panic!(
                "first Clock failed: {error}; case={case} endpoint={endpoint} ephemeral_range={ephemeral_range:?} minimum_listener_port={minimum_listener_port} child_status={status:?}; CLI stdout (first 4096 bytes): {}; CLI stderr (first 4096 bytes): {}",
                bounded(&process.stdout), bounded(&process.stderr)
            );
        });
        assert_eq!(
            first.attachment().unwrap().to_bytes().as_ref(),
            b"gz.msgs.Clock"
        );
        let stamp = Clock::decode(first.payload().to_bytes().as_ref())
            .unwrap()
            .sim
            .unwrap();
        assert_eq!((stamp.sec, stamp.nsec), (0, 0));
        // Native discovery observes the actual camera registrations through the
        // world listener; declaration is not substituted for the data below.
        let registrations: Vec<_> = observer
            .liveliness()
            .get("@gz/**")
            .timeout(Duration::from_secs(1))
            .wait()
            .unwrap()
            .into_iter()
            .map(|reply| reply.into_result().unwrap().key_expr().to_string())
            .collect();
        for (topic, _) in &topics {
            assert!(
                registrations
                    .iter()
                    .any(|name| name.contains(&topic.replace('/', "%"))
                        && name.ends_with("/gz.msgs.CameraInfo/%/%")),
                "{registrations:?}"
            );
        }
        while receive_clock.try_recv().is_ok() {}
        let replies = observer
            .get(key("/world/default/control"))
            .payload(
                WorldControl {
                    pause: true,
                    multi_step: 1,
                    ..Default::default()
                }
                .encode_to_vec(),
            )
            .timeout(Duration::from_secs(5))
            .wait()
            .unwrap();
        let reply = replies
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap()
            .into_result()
            .unwrap();
        assert!(
            Boolean::decode(reply.payload().to_bytes().as_ref())
                .unwrap()
                .data
        );
        for (subscription, (_, frame)) in infos.iter().zip(&topics) {
            let sample = subscription
                .recv_timeout(Duration::from_secs(5))
                .unwrap()
                .unwrap();
            assert_eq!(
                sample.attachment().unwrap().to_bytes().as_ref(),
                b"gz.msgs.CameraInfo"
            );
            let info = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
            assert_eq!((info.width, info.height), (64, 64));
            let header = info.header.unwrap();
            let stamp = header.stamp.unwrap();
            assert_eq!((stamp.sec, stamp.nsec), (0, 1_000_000));
            assert_eq!(header.data[0].key, "frame_id");
            assert_eq!(header.data[0].value, [*frame]);
            assert!(subscription.try_recv().unwrap().is_none());
        }
        let clock_deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let remaining = clock_deadline.saturating_duration_since(Instant::now());
            assert!(!remaining.is_zero(), "single-step Clock was not observed");
            let observed = receive_clock.recv_timeout(remaining).unwrap();
            let stamp = Clock::decode(observed.payload().to_bytes().as_ref())
                .unwrap()
                .sim
                .unwrap();
            assert!(stamp.sec == 0 && matches!(stamp.nsec, 0 | 1_000_000));
            if stamp.nsec == 1_000_000 {
                break;
            }
        }
        // Signal the owned CLI once. Signalling timeout's whole group would
        // also make its wrapper forward SIGINT, turning one request into two.
        let parent = process.child.id();
        let children =
            fs::read_to_string(format!("/proc/{parent}/task/{parent}/children")).unwrap();
        let children: Vec<u32> = children
            .split_whitespace()
            .map(|pid| pid.parse().unwrap())
            .collect();
        assert_eq!(children.len(), 1);
        let cli = children[0];
        assert_eq!(
            fs::read_link(format!("/proc/{cli}/exe")).unwrap(),
            Path::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
                .canonicalize()
                .unwrap()
        );
        let cli = rustix::process::Pid::from_raw(i32::try_from(cli).unwrap()).unwrap();
        rustix::process::kill_process(cli, rustix::process::Signal::INT).unwrap();
        let until = Instant::now() + Duration::from_secs(5);
        let status = loop {
            if let Some(status) = process.child.try_wait().unwrap() {
                break status;
            }
            assert!(Instant::now() < until, "CLI did not retire after SIGINT");
            thread::sleep(Duration::from_millis(5));
        };
        assert!(
            status.success(),
            "{status}: {}",
            fs::read_to_string(&process.stderr).unwrap()
        );
        assert!(
            fs::read_to_string(&process.stdout)
                .unwrap()
                .starts_with("simulation_ns=1000000 iterations=1\n")
        );
        assert!(fs::read_to_string(&process.stderr).unwrap().is_empty());
        assert!(!worker.exists());
        process.complete = true;
        drop((infos, clocks));
        observer.close().wait().unwrap();
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn mixed_camera_opt_in_preserves_default_refusal_and_lazy_workers() {
    if isolation::child(
        "mixed_camera_opt_in_preserves_default_refusal_and_lazy_workers",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m71_mixed_cameras.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-mixed-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        !worker.exists(),
        "no image demand must keep both workers absent"
    );

    let default = command(
        source,
        Some(&worker),
        &["--server", "--run", "--iterations", "3"],
    );
    assert!(default.status.success(), "{default:?}");
    assert_eq!(default.stdout, output.stdout);
    assert!(!worker.exists());
    let missing = command(source, None, &args);
    assert_eq!(missing.status.code(), Some(2), "{missing:?}");
    assert!(String::from_utf8_lossy(&missing.stderr).contains("--camera-worker"));
    let offline = command(
        source,
        Some(&worker),
        &["--camera-mixed-pair", "--iterations", "0"],
    );
    assert_eq!(offline.status.code(), Some(2), "{offline:?}");
    assert!(String::from_utf8_lossy(&offline.stderr).contains("--server"));

    let without_intent = source.replace(SENSORS, "");
    assert_ne!(without_intent, source);
    let rgb = source.replace("type=\"depth_camera\"", "type=\"camera\"");
    let depth = source.replace("type=\"camera\"", "type=\"depth_camera\"");
    let begin = source.find("<model name=\"rig_b\">").unwrap();
    let end = begin + source[begin..].find("</model>").unwrap() + "</model>".len();
    let third = source.replace(
        "</world>",
        &(source[begin..end]
            .replace("rig_b", "rig_c")
            .replace("/m71/depth/", "/m71/third/")
            + "</world>"),
    );
    let duplicate = source.replace("/m71/depth/image", "/m71/rgb/camera_info");
    assert_ne!(third, source);
    assert_ne!(
        duplicate, source,
        "fixture mutation must create a cross-role alias"
    );
    for bad in [&without_intent, &rgb, &depth, &third, &duplicate] {
        let refused = command(bad, Some(&worker), &args);
        assert_eq!(refused.status.code(), Some(1), "{refused:?}");
        assert!(refused.stdout.is_empty());
        assert!(!worker.exists());
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn explicit_intrinsics_keep_workers_lazy_and_refuse_invalid_calibration() {
    if isolation::child(
        "explicit_intrinsics_keep_workers_lazy_and_refuse_invalid_calibration",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m72_camera_intrinsics.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-intrinsics-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(!worker.exists());
    for owner in 0..2 {
        for (tag, value) in [
            ("fx", "0"),
            ("fy", "-1"),
            ("cx", "nan"),
            ("cy", "inf"),
            ("s", "nan"),
            ("fx", "1e300"),
        ] {
            let open = format!("<{tag}>");
            let close = format!("</{tag}>");
            let start = source.match_indices(&open).nth(owner).unwrap().0 + open.len();
            let end = start + source[start..].find(&close).unwrap();
            let mut invalid = source.to_owned();
            invalid.replace_range(start..end, value);
            assert_ne!(invalid, source);
            let refused = command(&invalid, Some(&worker), &args);
            assert_eq!(refused.status.code(), Some(1), "{refused:?}");
            assert!(refused.stdout.is_empty(), "{refused:?}");
            assert!(!worker.exists());
        }
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn explicit_projection_keeps_workers_lazy_and_refuses_invalid_selected_matrices() {
    if isolation::child(
        "explicit_projection_keeps_workers_lazy_and_refuses_invalid_selected_matrices",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m73_camera_projection.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-projection-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let output = command(source, Some(&worker), &args);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(
        String::from_utf8_lossy(&output.stdout),
        "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n"
    );
    assert!(output.stderr.is_empty(), "{output:?}");
    assert!(
        !worker.exists(),
        "no demand must keep both renderer workers absent"
    );
    for owner in 0..2 {
        for (tag, value) in [
            ("p_fx", "0"),
            ("p_fy", "-1"),
            ("p_cx", "nan"),
            ("p_cy", "inf"),
            ("tx", "nan"),
            ("ty", "-inf"),
            ("p_fx", "1e300"),
            ("fx", "1e300"),
            ("s", "nan"),
        ] {
            let open = format!("<{tag}>");
            let close = format!("</{tag}>");
            let start = source.match_indices(&open).nth(owner).unwrap().0 + open.len();
            let end = start + source[start..].find(&close).unwrap();
            let mut invalid = source.to_owned();
            invalid.replace_range(start..end, value);
            assert_ne!(invalid, source);
            let refused = command(&invalid, Some(&worker), &args);
            assert_eq!(refused.status.code(), Some(1), "{refused:?}");
            assert!(refused.stdout.is_empty(), "{refused:?}");
            assert!(!worker.exists());
        }
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn signed_skew_keeps_workers_lazy_and_preserves_projection_refusals() {
    if isolation::child(
        "signed_skew_keeps_workers_lazy_and_preserves_projection_refusals",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m74_camera_skew.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-skew-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let expected = "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n";
    let projection = "<projection><p_fx>40</p_fx><p_fy>48</p_fy><p_cx>20</p_cx><p_cy>25</p_cy><tx>0</tx><ty>0</ty></projection>";
    let with_p = source.replace("</lens>", &format!("{projection}</lens>"));
    for xml in [source, &with_p] {
        let output = command(xml, Some(&worker), &args);
        assert!(output.status.success(), "{output:?}");
        assert_eq!(String::from_utf8_lossy(&output.stdout), expected);
        assert!(output.stderr.is_empty(), "{output:?}");
        assert!(!worker.exists());
        for owner in 0..2 {
            for value in ["nan", "inf", "-inf", "1e300", "1e-300"] {
                let start = xml.match_indices("<s>").nth(owner).unwrap().0 + 3;
                let end = start + xml[start..].find("</s>").unwrap();
                let mut invalid = xml.to_owned();
                invalid.replace_range(start..end, value);
                let refused = command(&invalid, Some(&worker), &args);
                assert_eq!(refused.status.code(), Some(1), "{refused:?}");
                assert!(refused.stdout.is_empty());
                assert!(!worker.exists());
            }
        }
    }
    let invalid = with_p.replacen("<tx>0</tx>", "<tx>nan</tx>", 1);
    let refused = command(&invalid, Some(&worker), &args);
    assert_eq!(refused.status.code(), Some(1), "{refused:?}");
    assert!(refused.stdout.is_empty());
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn visibility_masks_keep_workers_lazy_and_refuse_reserved_camera_bits() {
    if isolation::child(
        "visibility_masks_keep_workers_lazy_and_refuse_reserved_camera_bits",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m75_camera_visibility.sdf");
    assert_eq!(source.matches("<visibility_mask>").count(), 2);
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-visibility-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let expected = "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n";
    let set_mask = |xml: &str, owner: usize, value: u32| {
        let start = xml.match_indices("<visibility_mask>").nth(owner).unwrap().0
            + "<visibility_mask>".len();
        let end = start + xml[start..].find("</visibility_mask>").unwrap();
        let mut result = xml.to_owned();
        result.replace_range(start..end, &value.to_string());
        result
    };
    for mask in [0, 1, 2, 3, 0x0FFF_FFFF, u32::MAX] {
        let xml = set_mask(&set_mask(source, 0, mask), 1, mask);
        let output = command(&xml, Some(&worker), &args);
        assert!(output.status.success(), "{output:?}");
        assert_eq!(String::from_utf8_lossy(&output.stdout), expected);
        assert!(output.stderr.is_empty(), "{output:?}");
        assert!(!worker.exists());
    }
    for owner in 0..2 {
        for mask in [0x1000_0000, 0x1000_0001, 0x8000_0000, 0xFFFF_FFFE] {
            let xml = set_mask(source, owner, mask);
            let output = command(&xml, Some(&worker), &args);
            assert_eq!(output.status.code(), Some(1), "{output:?}");
            assert!(output.stdout.is_empty());
            assert!(!worker.exists());
        }
    }
    let empty = set_mask(&set_mask(source, 0, 0), 1, 0);
    let hidden_invalid = empty.replacen(
        "<visibility_flags>4</visibility_flags>",
        "<visibility_flags>268435456</visibility_flags>",
        1,
    );
    assert_ne!(hidden_invalid, empty);
    let output = command(&hidden_invalid, Some(&worker), &args);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    assert!(output.stdout.is_empty());
    assert!(!worker.exists());
}

#[cfg(feature = "rgb-camera")]
#[test]
fn projection_offsets_keep_workers_lazy_and_refuse_nonfinite_selected_offsets() {
    if isolation::child(
        "projection_offsets_keep_workers_lazy_and_refuse_nonfinite_selected_offsets",
        60,
    ) {
        return;
    }
    let source = include_str!("../../../examples/m76_camera_projection_offsets.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-projection-offset-worker");
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-mixed-pair",
    ];
    let expected = "simulation_ns=3000000 iterations=3\ndefault::backdrop::body 6 0 1\ndefault::occluder_a::body 2 -2 1\ndefault::occluder_b::body 3 2 1\ndefault::rig_a::body 0 -2 1\ndefault::rig_b::body 0 2 1\n";
    let replace = |xml: &str, owner: usize, tag: &str, value: &str| {
        let open = format!("<{tag}>");
        let close = format!("</{tag}>");
        let start = xml.match_indices(&open).nth(owner).unwrap().0 + open.len();
        let end = start + xml[start..].find(&close).unwrap();
        let mut changed = xml.to_owned();
        changed.replace_range(start..end, value);
        changed
    };
    for owner in 0..2 {
        for (tx, ty) in [("-0.125", "0.25"), ("1e300", "-1e300"), ("-0", "0")] {
            let xml = replace(&replace(source, owner, "tx", tx), owner, "ty", ty);
            let output = command(&xml, Some(&worker), &args);
            assert!(output.status.success(), "{output:?}");
            assert_eq!(String::from_utf8_lossy(&output.stdout), expected);
            assert!(output.stderr.is_empty(), "{output:?}");
            assert!(!worker.exists(), "no demand must leave workers absent");
        }
        for tag in ["tx", "ty"] {
            for value in ["nan", "inf", "-inf"] {
                let xml = replace(source, owner, tag, value);
                let output = command(&xml, Some(&worker), &args);
                assert_eq!(output.status.code(), Some(1), "{output:?}");
                assert!(output.stdout.is_empty(), "{output:?}");
                assert!(!worker.exists());
            }
        }
    }
}

#[cfg(feature = "rgb-camera")]
#[test]
fn synchronized_rgbd_cli_runs_both_modes_lazily_and_rejects_invalid_families_before_io() {
    if isolation::child(
        "synchronized_rgbd_cli_runs_both_modes_lazily_and_rejects_invalid_families_before_io",
        80,
    ) {
        return;
    }
    let source = include_str!("../../gz-camera-output/tests/fixtures/synchronized-rgbd.sdf");
    let directory = tempfile::tempdir().unwrap();
    let worker = directory.path().join("absent-r14-worker");
    let base = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-rgbd-pair",
    ];
    for cloud in [None, Some("/r14/points")] {
        let mut args = base.to_vec();
        if let Some(topic) = cloud {
            args.extend(["--camera-xyzrgb-topic", topic]);
        }
        let result = command(source, Some(&worker), &args);
        assert!(result.status.success(), "{result:?}");
        assert_eq!(
            result.stdout,
            b"simulation_ns=3000000 iterations=3\ndefault::rig::body 0 0 0\n"
        );
        assert!(result.stderr.is_empty(), "{result:?}");
        assert!(!worker.exists(), "no image/cloud demand starts no worker");
    }
    let args = [
        "--server",
        "--run",
        "--iterations",
        "3",
        "--camera-rgbd-pair",
        "--camera-xyzrgb-topic",
        "/r14/points",
    ];
    // Co-location, calibration, rate, dimensions and enabled world intent all
    // belong to the existing synchronized admission before any world IO.
    let shifted = source.replacen(
        "<sensor name=\"depth\" type=\"depth_camera\">",
        "<sensor name=\"depth\" type=\"depth_camera\"><pose>0 0.1 0 0 0 0</pose>",
        1,
    );
    let rate = source.replacen(
        "<update_rate>100</update_rate>",
        "<update_rate>50</update_rate>",
        1,
    );
    let calibration = source.replacen(
        "<horizontal_fov>1.5707963267948966</horizontal_fov>",
        "<horizontal_fov>1.2</horizontal_fov>",
        1,
    );
    let dimensions = source.replacen(
        "<width>64</width><height>64</height>",
        "<width>320</width><height>240</height>",
        1,
    );
    let no_intent = source.replace(SENSORS, "");
    for bad in [
        &shifted,
        &rate,
        &calibration,
        &dimensions,
        &no_intent,
        EMPTY,
    ] {
        assert_ne!(bad, source);
        let result = command(bad, Some(&worker), &args);
        assert_eq!(result.status.code(), Some(1), "{result:?}");
        assert!(result.stdout.is_empty(), "{result:?}");
        assert!(!worker.exists());
    }
    for topic in [
        "relative/cloud",
        "/r14/*",
        "/r11/rgb/image",
        "/r11/depth/info",
    ] {
        let result = command(
            source,
            Some(&worker),
            &[
                "--server",
                "--run",
                "--iterations",
                "3",
                "--camera-rgbd-pair",
                "--camera-xyzrgb-topic",
                topic,
            ],
        );
        assert_eq!(result.status.code(), Some(1), "{result:?}");
        assert!(result.stdout.is_empty(), "{result:?}");
        assert!(!worker.exists());
    }
}
