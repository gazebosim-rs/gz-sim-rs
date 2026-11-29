// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;
#[path = "../../../tests/support/zenoh_peer.rs"]
mod selected_native;

use gz_camera_output::{CameraServer, CameraServerOptions, Progress};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    io::{Read, Write},
    net::TcpListener,
    num::NonZeroUsize,
    path::Path,
    process::{Child, Command, Stdio},
    thread,
    time::{Duration, Instant},
};

fn configuration(listen: &[String]) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\"".into()),
        ("listen/endpoints", serde_json::to_string(listen).unwrap()),
        ("connect/endpoints", "[]".into()),
        ("scouting/multicast/enabled", "false".into()),
        ("scouting/gossip/enabled", "false".into()),
    ] {
        config.insert_json5(key, &value).unwrap();
    }
    config
}

struct Native(Child);
impl Drop for Native {
    fn drop(&mut self) {
        if matches!(self.0.try_wait(), Ok(None)) {
            let _ = self.0.kill();
        }
        let _ = self.0.wait();
    }
}

impl Native {
    fn line(&mut self, deadline: Instant) -> String {
        use rustix::event::{PollFd, PollFlags, Timespec, poll};
        let mut line = Vec::new();
        loop {
            assert!(line.len() < 128, "native trigger line cap");
            let remaining = deadline
                .checked_duration_since(Instant::now())
                .expect("native trigger line deadline");
            let timeout = Timespec {
                tv_sec: remaining.as_secs().try_into().unwrap(),
                tv_nsec: remaining.subsec_nanos().into(),
            };
            let stream = self.0.stdout.as_mut().unwrap();
            assert_eq!(
                poll(
                    &mut [PollFd::new(&*stream, PollFlags::IN | PollFlags::HUP)],
                    Some(&timeout)
                )
                .unwrap(),
                1
            );
            let mut byte = [0];
            stream
                .read_exact(&mut byte)
                .expect("native trigger output closed");
            line.push(byte[0]);
            if byte[0] == b'\n' {
                return String::from_utf8(line).unwrap();
            }
        }
    }

    fn send(&mut self, command: &[u8]) {
        let input = self.0.stdin.as_mut().unwrap();
        input.write_all(command).unwrap();
        input.flush().unwrap();
    }
}

fn publish_frame(app: &mut CameraServer) {
    let deadline = Instant::now() + Duration::from_secs(20);
    let (mut snapshot, mut submitted) = (false, false);
    loop {
        match app.pump().unwrap().unwrap() {
            Progress::SnapshotAccepted => snapshot = true,
            Progress::CaptureSubmitted => {
                assert!(snapshot);
                submitted = true;
            }
            Progress::FrameReady => {
                assert!(submitted);
                break;
            }
            Progress::Pending | Progress::Backpressure => thread::yield_now(),
            other => panic!("unexpected trigger capture: {other:?}"),
        }
        assert!(
            Instant::now() < deadline,
            "triggered software capture deadline"
        );
    }
    // A ready buffer is not an actual image publication.
    assert_eq!(app.pump().unwrap(), Some(Progress::ImagePublished));
}

#[test]
fn native_boolean_events_capture_two_early_depth_frames_without_periodic_output() {
    if isolation::child(
        "native_boolean_events_capture_two_early_depth_frames_without_periodic_output",
        90,
    ) {
        return;
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap();
    let native = selected_native::NativePeer::build(root, "camera");
    let source = include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace("<world name=\"default\">", "<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>")
        .replace("type=\"camera\"", "type=\"depth_camera\"")
        .replace("<topic>/explicit-camera</topic>", "<topic>/m117/image</topic><frame_id>camera_frame</frame_id><update_rate>10</update_rate>")
        .replace("<camera>", "<camera><triggered>true</triggered><trigger_topic>/m117/trigger</trigger_topic><camera_info_topic>/m117/info</camera_info_topic>")
        .replace("</link>", "<visual name='box'><pose>5 0 0 0 0 0</pose><geometry><box><size>1 1 1</size></box></geometry><material><diffuse>1 0 0 1</diffuse></material></visual></link>");
    let mut sim = load_world_with_sdf_step(
        &source,
        "m117-real-triggered-depth.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.set_paused(false);
    assert_eq!(sim.step_duration(), Duration::from_millis(1));
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let endpoint = format!("tcp/{}", listener.local_addr().unwrap());
    let transport = configuration(std::slice::from_ref(&endpoint));
    let options = ServerOptions {
        partition: format!("m117-triggered-depth-{}", std::process::id()),
        ..Default::default()
    };
    let camera = CameraServerOptions {
        worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
        origin: [1_000_000_000., 0., 0.],
        zenoh: transport.clone(),
    };
    drop(listener);
    let mut app = CameraServer::new_triggered_depth_with_server_session(
        sim,
        "default",
        options,
        transport,
        NonZeroUsize::new(4).unwrap(),
        &camera,
    )
    .unwrap();
    assert_eq!(app.camera_trigger_pending(), Some(false));
    let directory = tempfile::tempdir().unwrap();
    let config = directory.path().join("zenoh.json");
    std::fs::write(
        &config,
        serde_json::to_vec(&serde_json::json!({
            "mode":"peer", "listen":{"endpoints":[]}, "connect":{"endpoints":[endpoint]},
            "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},
            "transport":{"shared_memory":{"enabled":false}}
        }))
        .unwrap(),
    )
    .unwrap();
    let mut command = Command::new(&native.binary);
    native.configure_runtime(&mut command);
    command
        .arg("triggered-depth")
        .env("GZ_IP", "127.0.0.1")
        .env("GZ_PARTITION", &app.server().options().partition)
        .env("ZENOH_CONFIG", config)
        .env("RUST_LOG", "error")
        .env("GZ_TRANSPORT_TOPIC_STATISTICS", "0")
        .env_remove("GZ_TRANSPORT_USERNAME")
        .env_remove("GZ_TRANSPORT_PASSWORD")
        .env_remove("GZ_RELAY")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut peer = Native(command.spawn().unwrap());
    let deadline = Instant::now() + Duration::from_secs(20);
    assert_eq!(peer.line(deadline), "ready triggered depth\n");
    while app.camera_demand().unwrap() != Some((true, true)) {
        assert!(
            Instant::now() < deadline,
            "native image/info demand discovery"
        );
        assert!(peer.0.try_wait().unwrap().is_none());
        thread::yield_now();
    }
    // Interest alone must not start capture, even on the first normally-due step.
    for millisecond in 1..=5 {
        let frame = app.update(&camera).unwrap();
        assert_eq!(frame.info.sim_time, Duration::from_millis(millisecond));
        assert_eq!(frame.requested, None);
        assert_eq!(frame.pumped, Some(Progress::NoDemand));
        assert_eq!(app.camera_trigger_pending(), Some(false));
    }
    for (index, event) in [b"false\n".as_slice(), b"true\n".as_slice()]
        .into_iter()
        .enumerate()
    {
        let before = app.server().simulation().elapsed();
        peer.send(event);
        assert_eq!(
            peer.line(deadline),
            if index == 0 {
                "sent false\n"
            } else {
                "sent true\n"
            }
        );
        // Local C++ Publish is not admission. Observe Rust's actual input latch
        // before advancing the fixed timestamp, without polling the physics loop.
        while app.camera_trigger_pending() != Some(true) {
            assert!(
                Instant::now() < deadline,
                "native Boolean did not reach Rust's latch"
            );
            assert!(peer.0.try_wait().unwrap().is_none());
            assert_eq!(app.server().simulation().elapsed(), before);
            thread::yield_now();
        }
        if index == 0 {
            assert!(
                app.server_mut()
                    .apply_local_control(gz_sim_proto::msgs::WorldControl {
                        pause: true,
                        ..Default::default()
                    })
            );
            let paused = app.update(&camera).unwrap();
            assert_eq!(paused.info.sim_time, before);
            assert_eq!(paused.info.dt, Duration::ZERO);
            assert_eq!(paused.requested, None);
            assert_eq!(paused.pumped, Some(Progress::NoDemand));
            assert_eq!(app.camera_trigger_pending(), Some(true));
            assert!(
                app.server_mut()
                    .apply_local_control(gz_sim_proto::msgs::WorldControl {
                        pause: false,
                        ..Default::default()
                    })
            );
        }
        let frame = app.update(&camera).unwrap();
        let expected = Duration::from_millis(6 + index as u64);
        assert_eq!(frame.info.sim_time, expected);
        assert_eq!(frame.requested, Some(Progress::Pending));
        assert_eq!(app.camera_trigger_pending(), Some(false));
        publish_frame(&mut app);
        assert_eq!(
            peer.line(deadline),
            format!("frame {index} {}\n", expected.as_nanos())
        );
    }
    // Cross the 100 ms authored period with both native subscriptions still live.
    // Every step must decline acquisition, rather than hiding output by no demand.
    for millisecond in 8..=125 {
        let frame = app.update(&camera).unwrap();
        assert_eq!(frame.info.sim_time, Duration::from_millis(millisecond));
        assert_eq!(frame.requested, None);
        assert_eq!(frame.pumped, Some(Progress::NoDemand));
        assert_eq!(app.camera_trigger_pending(), Some(false));
    }
    assert_eq!(app.camera_demand().unwrap(), Some((true, true)));
    peer.send(b"quiet\n");
    assert_eq!(peer.line(deadline), "done triggered depth\n");
    let status = loop {
        if let Some(status) = peer.0.try_wait().unwrap() {
            break status;
        }
        assert!(
            Instant::now() < deadline,
            "native trigger observer exit deadline"
        );
        thread::yield_now();
    };
    let mut stdout = Vec::new();
    let mut stderr = Vec::new();
    peer.0
        .stdout
        .take()
        .unwrap()
        .take(1025)
        .read_to_end(&mut stdout)
        .unwrap();
    peer.0
        .stderr
        .take()
        .unwrap()
        .take(4097)
        .read_to_end(&mut stderr)
        .unwrap();
    assert!(stdout.is_empty(), "unexpected extra native output");
    assert!(
        stderr.len() <= 4096 && stderr.is_empty(),
        "{}",
        String::from_utf8_lossy(&stderr)
    );
    assert_eq!(status.code(), Some(0));
    let camera_id = app
        .server()
        .simulation()
        .world()
        .iter_entities()
        .find(|entity| entity.contains::<gz_sim_scene::CameraSensor>())
        .unwrap()
        .get::<gz_sim_core::EntityId>()
        .unwrap()
        .get();
    let (_, lifetime) = app.camera_worker_diagnostics(camera_id).unwrap();
    assert!(!lifetime.is_retired());
    app.shutdown();
    assert_eq!(app.camera_trigger_pending(), None);
    // This observes client ownership retirement; the Weak witness is not an
    // independent OS exit-code or native-renderer equivalence claim.
    assert!(lifetime.is_retired());
}
