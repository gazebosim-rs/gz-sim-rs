// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_render_client::{Client, ClientError, ShutdownOutcome, SubmitError, TrustedWorker};
use gz_render_protocol::{Reply, Request, Stamp, Visual};
use std::{
    path::PathBuf,
    thread,
    time::{Duration, Instant},
};
// The pidfd pins the exact worker identity. WNOWAIT observes without reaping.
fn live_worker_fd(client: &Client) -> rustix::fd::OwnedFd {
    use rustix::fd::AsFd;
    use rustix::process::{Pid, PidfdFlags, WaitId, WaitIdOptions, pidfd_open, waitid};
    let pid = Pid::from_raw(client.worker_pid().unwrap() as i32).unwrap();
    let fd = pidfd_open(pid, PidfdFlags::empty()).unwrap();
    let options = WaitIdOptions::EXITED | WaitIdOptions::NOHANG | WaitIdOptions::NOWAIT;
    assert!(matches!(
        waitid(WaitId::PidFd(fd.as_fd()), options),
        Ok(None)
    ));
    fd
}
fn assert_reaped(fd: &rustix::fd::OwnedFd) {
    use rustix::fd::AsFd;
    use rustix::process::{WaitId, WaitIdOptions, waitid};
    let options = WaitIdOptions::EXITED | WaitIdOptions::NOHANG | WaitIdOptions::NOWAIT;
    assert!(matches!(
        waitid(WaitId::PidFd(fd.as_fd()), options),
        Err(rustix::io::Errno::CHILD)
    ));
}
fn start(binary: PathBuf) -> Result<Client, ClientError> {
    Client::start(TrustedWorker::from_operator_config(binary)?)
}
fn wait(client: &Client) -> Reply {
    let deadline = Instant::now() + Duration::from_secs(20);
    while Instant::now() < deadline {
        match client.try_reply() {
            Ok(Some(reply)) => return reply,
            Ok(None) => thread::sleep(Duration::from_millis(5)),
            Err(error) => panic!("worker failed: {error:?}"),
        }
    }
    panic!("worker timed out")
}
#[test]
fn real_worker_roundtrip_and_join() {
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    let lifetime = client.diagnostic_lifetime();
    assert!(!lifetime.is_retired());
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let worker = live_worker_fd(&client);
    assert!(matches!(
        client.try_send(Request::Capture { request_id: 4 }),
        Err(SubmitError::NoSnapshot(Request::Capture { request_id: 4 }))
    ));
    let invalid = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 3,
            seconds: 0,
            nanoseconds: 1_000_000_000,
        },
        origin: [0.0; 3],
        visuals: vec![],
    };
    assert!(matches!(
        client.try_send(invalid),
        Err(SubmitError::Invalid(Request::Snapshot { .. }))
    ));
    client
        .try_send(Request::Snapshot {
            request_id: 1,
            stamp: Stamp {
                epoch: 3,
                seconds: 4,
                nanoseconds: 5,
            },
            origin: [1e12; 3],
            visuals: vec![Visual {
                id: 1,
                translation: [1e12; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
                size: [2.0; 3],
                color: [1.0, 0.0, 0.0],
            }],
        })
        .unwrap();
    assert!(matches!(
        wait(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    let duplicate = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 3,
            seconds: 4,
            nanoseconds: 5,
        },
        origin: [1e12; 3],
        visuals: vec![],
    };
    assert!(matches!(
        client.try_send(duplicate),
        Err(SubmitError::Stale(Request::Snapshot { request_id: 1, .. }))
    ));
    client.try_send(Request::Capture { request_id: 6 }).unwrap();
    match wait(&client) {
        Reply::Frame {
            request_id,
            stamp,
            rgba,
        } => {
            assert_eq!(
                (request_id, stamp.epoch, stamp.seconds, stamp.nanoseconds),
                (6, 3, 4, 5)
            );
            let offset = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    assert!(matches!(
        client.try_send(Request::Capture { request_id: 6 }),
        Err(SubmitError::Stale(Request::Capture { request_id: 6 }))
    ));
    client.try_send(Request::Capture { request_id: 7 }).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Frame {
            request_id: 7,
            stamp: Stamp {
                epoch: 3,
                seconds: 4,
                nanoseconds: 5
            },
            ..
        }
    ));
    assert_eq!(
        client.shutdown(Duration::from_secs(10)).unwrap(),
        ShutdownOutcome::Graceful
    );
    assert!(client.diagnostic_shutdown_complete());
    assert_reaped(&worker);
    drop(client);
    let remaining = usize::from(!lifetime.is_retired());
    assert_eq!(remaining, 0);
    assert_reaped(&worker);
}
#[test]
fn last_handle_drop_shuts_down_worker_and_joins_threads() {
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let client = start(binary).unwrap();
    let lifetime = client.diagnostic_lifetime();
    assert!(!lifetime.is_retired());
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let worker = live_worker_fd(&client);
    drop(client);
    let remaining = usize::from(!lifetime.is_retired());
    assert_eq!(remaining, 0);
    assert_reaped(&worker);
}

#[test]
fn killed_real_worker_is_reported_and_reaped() {
    use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let pid = Pid::from_raw(client.worker_pid().unwrap() as i32).unwrap();
    let fd = pidfd_open(pid, PidfdFlags::empty()).unwrap();
    pidfd_send_signal(&fd, Signal::KILL).unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Err(ClientError::WorkerExited(None)) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected killed-worker result: {other:?}"),
        }
    }
    assert!(matches!(
        client.try_send(Request::Capture { request_id: 88 }),
        Err(SubmitError::Closed(Request::Capture { request_id: 88 }))
    ));
    assert_eq!(
        client.shutdown(Duration::from_secs(5)).unwrap(),
        ShutdownOutcome::Exited(None)
    );
    assert_eq!(client.worker_pid(), None);
}

#[test]
fn calibrated_snapshot_roundtrips_through_client_and_worker() {
    use gz_render_protocol::Camera;
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 9,
        seconds: 4,
        nanoseconds: 5,
    };
    client
        .try_send(Request::CalibratedSnapshot {
            request_id: 1,
            stamp,
            origin: [1e12; 3],
            visuals: vec![Visual {
                id: 1,
                translation: [1e12 + 4.0, 1e12, 1e12],
                rotation: [0.0, 0.0, 0.0, 1.0],
                size: [1.0; 3],
                color: [1.0, 0.0, 0.0],
            }],
            camera: Box::new(Camera {
                width: 64,
                height: 64,
                fx: 32.0,
                fy: 32.0,
                cx: 16.0,
                cy: 40.0,
                skew: 0.0,
                tx: 0.0,
                ty: 0.0,
                near: 0.1,
                far: 10.0,
                translation: [1e12; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
            }),
        })
        .unwrap();
    assert!(matches!(
        wait(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    client.try_send(Request::Capture { request_id: 2 }).unwrap();
    match wait(&client) {
        Reply::Frame {
            request_id: 2,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            assert_eq!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    assert_eq!(
        client.shutdown(Duration::from_secs(10)).unwrap(),
        ShutdownOutcome::Graceful
    );
}

#[test]
fn sdf_camera_extracts_committed_pose_and_renders_box() {
    use gz_render_scene::extract_camera;
    use gz_sim_core::EntityId;
    use gz_sim_scene::{Name, PhysicsEngine, load_world_with_sdf_step};

    let source = include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf").replace(
        "</link>",
        "<visual name='box'><pose>5 0 0 0 0 0</pose><geometry><box><size>1 1 1</size></box></geometry><material><diffuse>1 0 0 1</diffuse></material></visual></link>",
    );
    let mut sim = load_world_with_sdf_step(
        &source,
        "camera-frame.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let camera_id = sim
        .world()
        .iter_entities()
        .find_map(|entity| {
            (entity.get::<Name>()?.0 == "default::robot::body::camera")
                .then(|| entity.get::<EntityId>().unwrap().get())
        })
        .unwrap();
    sim.step_exact(1).unwrap();
    let stamp = Stamp {
        epoch: sim.epoch(),
        seconds: sim.elapsed().as_secs(),
        nanoseconds: sim.elapsed().subsec_nanos(),
    };
    let request = extract_camera(&sim, camera_id, 1, [1_000_000_000.0, 0.0, 0.0]).unwrap();
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    client.try_send(request).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    client.try_send(Request::Capture { request_id: 2 }).unwrap();
    match wait(&client) {
        Reply::Frame {
            request_id: 2,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let center = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[center..center + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    assert_eq!(
        client.shutdown(Duration::from_secs(10)).unwrap(),
        ShutdownOutcome::Graceful
    );
}

#[path = "support/depth.rs"]
mod metric_depth;

#[test]
fn client_accepts_real_metric_depth_with_correlated_stamp_and_join() {
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    let lifetime = client.diagnostic_lifetime();
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 8,
        seconds: 2,
        nanoseconds: 9,
    };
    client
        .try_send(metric_depth::snapshot(1, stamp, 3.0))
        .unwrap();
    assert!(matches!(
        wait(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    client.try_send(Request::Capture { request_id: 1 }).unwrap();
    let Reply::DepthFrame {
        request_id: 1,
        stamp: actual,
        metres_le,
    } = wait(&client)
    else {
        panic!("expected correlated metric-depth frame");
    };
    assert_eq!(actual, stamp);
    metric_depth::assert_box_depth(&metres_le, 2.5);
    assert_eq!(
        client.shutdown(Duration::from_secs(5)).unwrap(),
        ShutdownOutcome::Graceful
    );
    drop(client);
    assert!(lifetime.is_retired());
}

#[test]
fn rejected_depth_snapshot_keeps_real_client_and_worker_committed_to_color() {
    let binary = PathBuf::from(env!("CARGO_BIN_EXE_gz-render-worker"));
    let mut client = start(binary).unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 4,
        seconds: 2,
        nanoseconds: 7,
    };
    client
        .try_send(metric_depth::color_snapshot(1, stamp, 3.0))
        .unwrap();
    assert!(matches!(
        wait(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    client
        .try_send(metric_depth::snapshot(
            2,
            Stamp {
                nanoseconds: 8,
                ..stamp
            },
            // Too far to render.
            1e300,
        ))
        .unwrap();
    assert!(matches!(
        wait(&client),
        Reply::Error {
            kind: gz_render_protocol::FailureKind::InvalidSnapshot,
            request_id: Some(2),
            ..
        }
    ));
    client.try_send(Request::Capture { request_id: 1 }).unwrap();
    let Reply::Frame {
        request_id: 1,
        stamp: actual,
        rgba,
    } = wait(&client)
    else {
        panic!("rejected depth admission changed the committed color kind");
    };
    assert_eq!(actual, stamp);
    assert_eq!(rgba.len(), 64 * 64 * 4);
    let center = (32 * 64 + 32) * 4;
    assert_ne!(&rgba[center..center + 3], &rgba[..3]);
    assert_eq!(
        client.shutdown(Duration::from_secs(5)).unwrap(),
        ShutdownOutcome::Graceful
    );
}
