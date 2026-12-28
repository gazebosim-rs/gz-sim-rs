// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn client() -> (Client, Receiver<Request>) {
    let (input, rx) = mpsc::sync_channel(1);
    let (_out, output) = mpsc::sync_channel(1);
    let (_fail, failed) = mpsc::sync_channel(1);
    let (_finish, finished) = mpsc::sync_channel(1);
    (
        Client {
            token: 0,
            worker_pid: Arc::new(AtomicU32::new(0)),
            input: Some(input),
            output,
            failed,
            stop: Arc::new(AtomicBool::new(false)),
            output_blocked: Arc::new(AtomicBool::new(false)),
            ready: Arc::new(AtomicBool::new(true)),
            snapshots: Arc::new(Mutex::new(SnapshotCorrelation::default())),
            done: Arc::new(AtomicBool::new(false)),
            shutdown_requested: Arc::new(AtomicBool::new(false)),
            finished,
            supervisor: None,
            retiring_since: None,
        },
        rx,
    )
}
fn snapshot() -> Request {
    Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![],
    }
}
fn capture() -> Request {
    Request::Capture { request_id: 1 }
}
fn cancel() -> Request {
    Request::Cancel { request_id: 1 }
}
fn prepare(client: &Client) {
    let mut state = client.snapshots.lock().unwrap();
    let stamp = Stamp {
        epoch: 1,
        seconds: 0,
        nanoseconds: 0,
    };
    state.committed_stamp = Some(stamp);
    state.pending_capture = Some((1, stamp, false));
}
#[test]
fn contended_or_poisoned_state_returns_the_original_request() {
    let (client, _rx) = client();
    let guard = client.snapshots.lock().unwrap();
    for make_request in [snapshot as fn() -> Request, capture, cancel, shape_snapshot] {
        match client.try_send(make_request()) {
            Err(SubmitError::Busy(returned)) => assert_eq!(returned, make_request()),
            other => panic!("unexpected submission: {other:?}"),
        }
    }
    drop(guard);
    let lock = client.snapshots.clone();
    assert!(
        thread::spawn(move || {
            let _guard = lock.lock().unwrap();
            panic!("poison state");
        })
        .join()
        .is_err()
    );
    for make_request in [snapshot as fn() -> Request, capture, cancel, shape_snapshot] {
        match client.try_send(make_request()) {
            Err(SubmitError::Closed(returned)) => assert_eq!(returned, make_request()),
            other => panic!("unexpected submission: {other:?}"),
        }
    }
}
#[test]
fn full_and_closed_input_returns_the_original_request() {
    for request in [snapshot(), capture(), cancel(), Request::Shutdown] {
        let (client, rx) = client();
        prepare(&client);
        if matches!(request, Request::Capture { .. }) {
            client.snapshots.lock().unwrap().pending_capture = None;
        }
        client
            .input
            .as_ref()
            .unwrap()
            .try_send(Request::Shutdown)
            .unwrap();
        assert!(matches!(
            client.try_send(request),
            Err(SubmitError::Busy(_))
        ));
        drop(rx);
        let request = match client.snapshots.lock().unwrap().pending_capture {
            Some(_) => cancel(),
            None => capture(),
        };
        assert!(matches!(
            client.try_send(request),
            Err(SubmitError::Closed(_))
        ));
    }
    let (client, rx) = client();
    drop(rx);
    assert!(matches!(
        client.try_send(snapshot()),
        Err(SubmitError::Closed(_))
    ));
    assert!(matches!(
        client.try_send(Request::Shutdown),
        Err(SubmitError::Closed(_))
    ));
}

#[cfg(unix)]
fn fixture_peer(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures")
        .join(name)
}
#[cfg(unix)]
fn delayed_peer() -> PathBuf {
    fixture_peer("delayed-peer.sh")
}
#[cfg(unix)]
fn wait_error(client: &Client, expected: fn(&ClientError) -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Err(error) => {
                assert!(expected(&error), "unexpected client error: {error:?}");
                return;
            }
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected reply: {other:?}"),
        }
    }
}
#[cfg(unix)]
#[test]
fn reader_reports_a_disconnected_reply_consumer() {
    let path = delayed_peer();
    let mut client =
        Client::start(TrustedWorker::from_operator_config(path.clone()).unwrap()).unwrap();
    let (_sender, replacement) = mpsc::sync_channel(1);
    drop(std::mem::replace(&mut client.output, replacement));
    wait_error(&client, |error| matches!(error, ClientError::Closed));
    client.shutdown(Duration::from_secs(5)).unwrap();
}
#[cfg(unix)]
#[test]
fn reader_reports_poisoned_correlation_state() {
    let path = delayed_peer();
    let mut client =
        Client::start(TrustedWorker::from_operator_config(path.clone()).unwrap()).unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Ok(Some(Reply::Ready { .. })) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected handshake: {other:?}"),
        }
    }
    let state = client.snapshots.clone();
    assert!(
        thread::spawn(move || {
            let _guard = state.lock().unwrap();
            panic!("poison correlation state");
        })
        .join()
        .is_err()
    );
    client.try_send(Request::Shutdown).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolCorrelation)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn shutdown_control_is_delivered_when_input_is_available() {
    let (client, rx) = client();
    client.try_send(Request::Shutdown).unwrap();
    assert_eq!(rx.try_recv().unwrap(), Request::Shutdown);
}

#[test]
fn diagnostics_reflect_worker_and_lifecycle_state() {
    let (client, _rx) = client();
    assert_eq!(client.worker_pid(), None);
    assert!(!client.is_stopping());
    assert!(!client.is_output_blocked());
    assert_eq!(client.diagnostic_thread_prefix(), "r0000000000000");
    client.worker_pid.store(123, Ordering::Release);
    client.stop.store(true, Ordering::Release);
    client.output_blocked.store(true, Ordering::Release);
    assert_eq!(client.worker_pid(), Some(123));
    assert!(client.is_stopping());
    assert!(client.is_output_blocked());
}

#[cfg(unix)]
#[test]
fn reader_commits_matching_snapshot_from_a_live_peer() {
    let path = delayed_peer();
    let mut client =
        Client::start(TrustedWorker::from_operator_config(path.clone()).unwrap()).unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut ready = false;
    loop {
        match client.try_reply() {
            Ok(Some(Reply::Ready { .. })) if !ready => {
                ready = true;
                client.try_send(snapshot()).unwrap();
            }
            Ok(Some(Reply::SnapshotAccepted { request_id: 1 })) if ready => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected peer reply: {other:?}"),
        }
    }
    client.try_send(capture()).unwrap();
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn missing_configured_worker_fails_asynchronously_without_a_pid() {
    let path =
        std::env::temp_dir().join(format!("gz-no-such-render-worker-{}", std::process::id()));
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    // Real asynchronous spawn failure closes admission before Ready, while
    // preserving both the caller's request and the original IO diagnostic.
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_send(snapshot()) {
            Err(SubmitError::Closed(returned)) => {
                assert_eq!(returned, snapshot());
                break;
            }
            Err(SubmitError::NotReady(_)) if Instant::now() < deadline => {
                thread::sleep(Duration::from_millis(5));
            }
            other => panic!("startup failure did not close admission: {other:?}"),
        }
    }
    wait_error(
        &client,
        |error| matches!(error, ClientError::Io(error) if error.kind() == io::ErrorKind::NotFound),
    );
    assert_eq!(client.worker_pid(), None);
    assert_eq!(
        client.shutdown(Duration::from_secs(5)).unwrap(),
        ShutdownOutcome::Exited(None)
    );
}

#[cfg(target_os = "linux")]
#[test]
fn isolated_io_thread_exhaustion_cleans_up_worker() {
    use std::os::unix::fs::PermissionsExt;
    if std::env::var_os("GZ_RENDER_LIMIT_CHILD").is_some() {
        let path = std::env::temp_dir().join(format!("gz-limit-peer-{}", std::process::id()));
        std::fs::write(&path, "#!/bin/sh\nwhile :; do :; done\n").unwrap();
        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o700)).unwrap();
        let mut client =
            Client::start(TrustedWorker::from_operator_config(path.clone()).unwrap()).unwrap();
        wait_error(
            &client,
            |error| matches!(error, ClientError::Io(error) if error.kind() == io::ErrorKind::WouldBlock),
        );
        assert_eq!(
            client.shutdown(Duration::from_secs(5)).unwrap(),
            ShutdownOutcome::Exited(None)
        );
        assert_eq!(client.worker_pid(), None);
        std::fs::remove_file(path).unwrap();
        return;
    }
    for limit in ["4", "5"] {
        let output = Command::new("unshare")
            .args(["-Ur", "bash", "-c", "ulimit -u \"$1\"; exec \"$2\" --exact tests::isolated_io_thread_exhaustion_cleans_up_worker --test-threads=1", "fixture", limit])
            .arg(std::env::current_exe().unwrap())
            .env("GZ_RENDER_LIMIT_CHILD", "1")
            .output().unwrap();
        assert!(
            output.status.success(),
            "limit {limit}: stdout={} stderr={}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }
}

#[cfg(target_os = "linux")]
#[test]
fn monitor_reports_when_its_own_child_was_already_reaped() {
    if std::env::var_os("GZ_RENDER_REAP_CHILD").is_some() {
        use rustix::process::{Pid, WaitOptions, waitpid};
        let mut child = Command::new("/bin/true").spawn().unwrap();
        let pid = Pid::from_raw(child.id() as i32).unwrap();
        assert!(waitpid(Some(pid), WaitOptions::empty()).unwrap().is_some());
        let (tx, rx) = mpsc::sync_channel(1);
        monitor_child(&mut child, &AtomicBool::new(false), &tx);
        assert!(
            matches!(rx.try_recv(), Ok(ClientError::Io(error)) if error.raw_os_error() == Some(rustix::io::Errno::CHILD.raw_os_error()))
        );
        assert_eq!(
            child.wait().unwrap_err().raw_os_error(),
            Some(rustix::io::Errno::CHILD.raw_os_error())
        );
        return;
    }
    let output = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "tests::monitor_reports_when_its_own_child_was_already_reaped",
        ])
        .env("GZ_RENDER_REAP_CHILD", "1")
        .output()
        .unwrap();
    assert!(
        output.status.success(),
        "stdout={} stderr={}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
}

#[cfg(unix)]
#[test]
fn live_peer_with_wrong_protocol_version_is_rejected() {
    let path = fixture_peer("wrong-version-peer.sh");
    let mut client =
        Client::start(TrustedWorker::from_operator_config(path.clone()).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn monitor_honors_stop_without_reaping_the_running_child() {
    let mut child = Command::new("sleep").arg("60").spawn().unwrap();
    let (tx, rx) = mpsc::sync_channel(1);
    monitor_child(&mut child, &AtomicBool::new(true), &tx);
    assert!(child.try_wait().unwrap().is_none());
    assert!(matches!(rx.try_recv(), Err(TryRecvError::Empty)));
    child.kill().unwrap();
    child.wait().unwrap();
}

#[test]
fn rejects_invalid_unready_and_closed_submissions() {
    let (mut client, _rx) = client();
    assert!(matches!(
        client.try_send(Request::Capture { request_id: 0 }),
        Err(SubmitError::Invalid(Request::Capture { request_id: 0 }))
    ));
    client.ready.store(false, Ordering::Release);
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::NotReady(Request::Capture { request_id: 1 }))
    ));
    client.ready.store(true, Ordering::Release);
    client.stop.store(true, Ordering::Release);
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Closed(Request::Capture { request_id: 1 }))
    ));
    client.stop.store(false, Ordering::Release);
    client.input.take();
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Closed(Request::Capture { request_id: 1 }))
    ));
}

#[test]
fn stale_and_overlapping_requests_preserve_their_identity() {
    let (client, rx) = client();
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::NoSnapshot(Request::Capture { request_id: 1 }))
    ));
    client.try_send(snapshot()).unwrap();
    assert_eq!(rx.try_recv().unwrap(), snapshot());
    assert!(matches!(
        client.try_send(snapshot()),
        Err(SubmitError::Stale(Request::Snapshot { request_id: 1, .. }))
    ));
    let newer = Request::Snapshot {
        request_id: 2,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![],
    };
    assert!(matches!(
        client.try_send(newer),
        Err(SubmitError::Busy(Request::Snapshot { request_id: 2, .. }))
    ));
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(Request::Capture { request_id: 1 }))
    ));
    assert!(matches!(
        client.try_send(cancel()),
        Err(SubmitError::Stale(Request::Cancel { request_id: 1 }))
    ));
    {
        let mut state = client.snapshots.lock().unwrap();
        state.pending_id = None;
        state.last_capture_id = 1;
    }
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Stale(Request::Capture { request_id: 1 }))
    ));
    prepare(&client);
    client.try_send(cancel()).unwrap();
    assert_eq!(rx.try_recv().unwrap(), cancel());
    assert!(matches!(
        client.try_send(cancel()),
        Err(SubmitError::Busy(Request::Cancel { request_id: 1 }))
    ));
}

#[test]
fn timeout_keeps_supervisor_owned_until_drop_can_join_it() {
    let (mut client, _input) = client();
    let lifetime = client.diagnostic_lifetime();
    let (release, blocked) = mpsc::sync_channel::<()>(0);
    let (finished, result) = mpsc::sync_channel(1);
    let supervisor_lifetime = client.done.clone();
    client.finished = result;
    client.supervisor = Some(thread::spawn(move || {
        if blocked.recv().is_ok() {
            supervisor_lifetime.store(true, Ordering::Release);
            let _ = finished.send(Some(0));
        }
    }));
    assert!(!lifetime.is_retired());
    assert!(matches!(
        client.shutdown(Duration::ZERO),
        Err(ClientError::Timeout)
    ));
    assert!(client.supervisor.is_some());
    assert!(!client.diagnostic_shutdown_complete());
    assert!(!lifetime.is_retired());
    let (started, start_rx) = mpsc::sync_channel(0);
    let (dropped, drop_rx) = mpsc::sync_channel(1);
    let owner = thread::spawn(move || {
        started.send(()).unwrap();
        drop(client);
        dropped.send(()).unwrap();
    });
    start_rx.recv().unwrap();
    // The gate stays closed beyond Drop's existing 3 s bounded shutdown attempt.
    // Returning here would detach the still-live supervisor.
    assert!(matches!(
        drop_rx.recv_timeout(Duration::from_millis(3200)),
        Err(mpsc::RecvTimeoutError::Timeout)
    ));
    assert!(!lifetime.is_retired());
    release.send(()).unwrap();
    drop_rx.recv_timeout(Duration::from_secs(5)).unwrap();
    owner.join().unwrap();
    assert!(lifetime.is_retired());
}

#[test]
fn lifetime_witness_does_not_keep_state_alive_or_miss_a_live_io_owner() {
    let (client, _input) = client();
    let witness = client.diagnostic_lifetime();
    let io_owner = client.done.clone();
    assert!(!witness.is_retired());
    drop(client);
    assert!(!witness.is_retired());
    drop(io_owner);
    assert!(witness.is_retired());
}

#[test]
fn shutdown_diagnostic_requires_both_join_and_io_retirement() {
    let (mut client, _input) = client();
    let io_owner = client.done.clone();
    let (finished, result) = mpsc::sync_channel(1);
    client.finished = result;
    client.supervisor = Some(thread::spawn(move || {
        finished.send(Some(0)).unwrap();
    }));
    assert!(!client.diagnostic_shutdown_complete());
    drop(io_owner);
    assert!(!client.diagnostic_shutdown_complete());
    let io_owner = client.done.clone();
    client.shutdown(Duration::from_secs(5)).unwrap();
    assert!(!client.diagnostic_shutdown_complete());
    drop(io_owner);
    assert!(client.diagnostic_shutdown_complete());
}

#[test]
fn calibrated_snapshot_uses_snapshot_correlation_and_backpressure() {
    let (client, rx) = client();
    let request = Request::CalibratedSnapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![],
        camera: Box::new(gz_render_protocol::Camera {
            width: 64,
            height: 64,
            fx: 32.0,
            fy: 32.0,
            cx: 32.0,
            cy: 32.0,
            skew: 0.0,
            tx: 0.0,
            ty: 0.0,
            near: 0.1,
            far: 10.0,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
    };
    client.try_send(request).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::CalibratedSnapshot { request_id: 1, .. }
    ));
    assert!(matches!(
        client.try_send(snapshot()),
        Err(SubmitError::Stale(_))
    ));
    let mut next = snapshot();
    if let Request::Snapshot {
        ref mut request_id, ..
    } = next
    {
        *request_id = 2;
    }
    assert!(matches!(client.try_send(next), Err(SubmitError::Busy(_))));
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
}

fn depth_snapshot() -> Request {
    Request::CalibratedDepthSnapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![],
        camera: Box::new(gz_render_protocol::Camera {
            width: 64,
            height: 64,
            fx: 32.0,
            fy: 32.0,
            cx: 32.0,
            cy: 32.0,
            skew: 0.0,
            tx: 0.0,
            ty: 0.0,
            near: 0.1,
            far: 10.0,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
    }
}

#[test]
fn depth_submission_retains_mode_and_same_snapshot_backpressure() {
    let (client, rx) = client();
    client.try_send(depth_snapshot()).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::CalibratedDepthSnapshot { request_id: 1, .. }
    ));
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_kind, Some(CaptureKind::Depth));
        assert_eq!(state.committed_kind, CaptureKind::Rgb);
        assert!(state.committed_stamp.is_none());
    }
    assert!(matches!(
        client.try_send(snapshot()),
        Err(SubmitError::Stale(_))
    ));
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
    let mut next = depth_snapshot();
    if let Request::CalibratedDepthSnapshot { request_id, .. } = &mut next {
        *request_id = 2;
    }
    assert!(matches!(client.try_send(next), Err(SubmitError::Busy(_))));
}

#[cfg(unix)]
#[test]
fn live_peer_cannot_reply_with_the_other_capture_kind() {
    let mut sized_rgb = shape_snapshot();
    let mut sized_depth = depth_shape_snapshot();
    for request in [&mut sized_rgb, &mut sized_depth] {
        let (Request::CalibratedShapeSnapshot { camera, .. }
        | Request::CalibratedDepthShapeSnapshot { camera, .. }) = request
        else {
            panic!("expected calibrated shape camera");
        };
        camera.width = 320;
        camera.height = 240;
        camera.fx = 160.;
        camera.fy = 160.;
        camera.cx = 160.;
        camera.cy = 120.;
    }
    for (request, depth, dimensions) in [
        (snapshot(), false, [64, 64]),
        (depth_snapshot(), true, [64, 64]),
        (shape_snapshot(), false, [64, 64]),
        (sized_rgb, false, [320, 240]),
        (sized_depth, true, [320, 240]),
    ] {
        assert_eq!(request.dimensions(), Some(dimensions));
        let path = fixture_peer("wrong-kind-peer.py");
        let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
        let deadline = Instant::now() + Duration::from_secs(5);
        let mut submitted = false;
        loop {
            match client.try_reply() {
                Ok(Some(Reply::Ready {
                    version: PROTOCOL_VERSION,
                })) if !submitted => {
                    client.try_send(request).unwrap();
                    submitted = true;
                    break;
                }
                Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
                other => panic!("unexpected startup reply: {other:?}"),
            }
        }
        assert!(submitted);
        loop {
            match client.try_reply() {
                Ok(Some(Reply::SnapshotAccepted { request_id: 1 })) => break,
                Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
                other => panic!("unexpected snapshot reply: {other:?}"),
            }
        }
        let stamp = {
            let state = client.snapshots.lock().unwrap();
            assert_eq!(state.pending_id, None);
            assert_eq!(state.pending_dimensions, None);
            assert_eq!(state.committed_dimensions, dimensions);
            assert_eq!(
                state.committed_kind,
                if depth {
                    CaptureKind::Depth
                } else {
                    CaptureKind::Rgb
                }
            );
            state.committed_stamp.expect("accepted snapshot stamp")
        };
        client.try_send(Request::Capture { request_id: 2 }).unwrap();
        wait_error(&client, |error| {
            matches!(error, ClientError::ProtocolCorrelation)
        });
        {
            let state = client.snapshots.lock().unwrap();
            assert_eq!(state.committed_dimensions, dimensions);
            assert_eq!(
                state.committed_kind,
                if depth {
                    CaptureKind::Depth
                } else {
                    CaptureKind::Rgb
                }
            );
            assert_eq!(state.pending_capture, Some((2, stamp, false)));
        }
        client.shutdown(Duration::from_secs(5)).unwrap();
        assert!(client.is_stopping());
        assert_eq!(client.worker_pid(), None);
        assert!(client.diagnostic_shutdown_complete());
    }
}

#[cfg(unix)]
#[test]
fn live_matching_frames_release_the_capture_slot_without_losing_snapshot_identity() {
    fn next(client: &Client) -> Reply {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            match client.try_reply() {
                Ok(Some(reply)) => return reply,
                Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
                other => panic!("unexpected matching-frame peer reply: {other:?}"),
            }
        }
    }

    for (depth, dimensions) in [
        (false, [64, 64]),
        (true, [64, 64]),
        (false, [320, 240]),
        (true, [320, 240]),
    ] {
        let mut request = if depth {
            depth_shape_snapshot()
        } else {
            shape_snapshot()
        };
        let stamp = Stamp {
            epoch: 6,
            seconds: 2,
            nanoseconds: 3,
        };
        let (Request::CalibratedShapeSnapshot {
            camera,
            stamp: time,
            ..
        }
        | Request::CalibratedDepthShapeSnapshot {
            camera,
            stamp: time,
            ..
        }) = &mut request
        else {
            panic!("expected calibrated shape camera");
        };
        *time = stamp;
        camera.width = dimensions[0];
        camera.height = dimensions[1];
        camera.fx = f64::from(dimensions[0]) / 2.;
        camera.fy = camera.fx;
        camera.cx = camera.fx;
        camera.cy = f64::from(dimensions[1]) / 2.;
        let path = fixture_peer("matching-frame-peer.py");
        let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
        assert_eq!(
            next(&client),
            Reply::Ready {
                version: PROTOCOL_VERSION
            }
        );
        assert!(client.worker_pid().is_some());
        client.try_send(request).unwrap();
        assert_eq!(next(&client), Reply::SnapshotAccepted { request_id: 1 });
        {
            let state = client.snapshots.lock().unwrap();
            assert_eq!(state.pending_id, None);
            assert_eq!(state.pending_stamp, None);
            assert_eq!(state.pending_dimensions, None);
            assert_eq!(state.pending_kind, None);
            assert_eq!(state.committed_stamp, Some(stamp));
            assert_eq!(state.committed_dimensions, dimensions);
            assert_eq!(
                state.committed_kind,
                if depth {
                    CaptureKind::Depth
                } else {
                    CaptureKind::Rgb
                }
            );
        }
        // The second capture uses the same accepted snapshot and a new request ID.
        // A matching frame must release its slot without clearing the snapshot.
        for id in [2, 3] {
            client
                .try_send(Request::Capture { request_id: id })
                .unwrap();
            let bytes = dimensions[0] as usize * dimensions[1] as usize;
            let expected = match (depth, dimensions) {
                (false, [64, 64]) => Reply::Frame {
                    request_id: id,
                    stamp,
                    rgba: [17, 34, 51, 255].repeat(bytes),
                },
                (true, [64, 64]) => Reply::DepthFrame {
                    request_id: id,
                    stamp,
                    metres_le: 1.25_f32.to_le_bytes().repeat(bytes),
                },
                (false, [320, 240]) => Reply::SizedFrame {
                    request_id: id,
                    stamp,
                    width: 320,
                    height: 240,
                    rgba: [17, 34, 51, 255].repeat(bytes),
                },
                (true, [320, 240]) => Reply::SizedDepthFrame {
                    request_id: id,
                    stamp,
                    width: 320,
                    height: 240,
                    metres_le: 1.25_f32.to_le_bytes().repeat(bytes),
                },
                _ => unreachable!("closed test target matrix"),
            };
            assert_eq!(next(&client), expected);
            {
                let state = client.snapshots.lock().unwrap();
                assert_eq!(state.pending_capture, None);
                assert_eq!(state.pending_capture_kind, CaptureKind::Rgb);
                assert_eq!(state.pending_cancel, None);
                assert_eq!(state.committed_stamp, Some(stamp));
                assert_eq!(state.committed_dimensions, dimensions);
                assert_eq!(
                    state.committed_kind,
                    if depth {
                        CaptureKind::Depth
                    } else {
                        CaptureKind::Rgb
                    }
                );
                assert_eq!(state.last_capture_id, id);
            }
            assert!(matches!(
                client.try_send(Request::Capture { request_id: id }),
                Err(SubmitError::Stale(Request::Capture { request_id })) if request_id == id
            ));
        }
        client.shutdown(Duration::from_secs(5)).unwrap();
        assert!(client.is_stopping());
        assert_eq!(client.worker_pid(), None);
        assert!(client.diagnostic_shutdown_complete());
    }
}

#[cfg(unix)]
#[test]
fn former_version_two_peer_is_refused_at_startup() {
    let path = fixture_peer("legacy-version-peer.sh");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

fn shape_snapshot() -> Request {
    let Request::CalibratedDepthSnapshot {
        request_id,
        stamp,
        origin,
        camera,
        ..
    } = depth_snapshot()
    else {
        unreachable!()
    };
    Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin,
        camera,
        visuals: vec![gz_render_protocol::ShapeVisual {
            id: 1,
            translation: [4.0, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
            geometry: gz_render_protocol::Geometry::Cylinder {
                radius: 1.0,
                length: 2.0,
            },
            color: [1.0, 0.0, 0.0],
        }],
        lighting: None,
    }
}
#[test]
fn calibrated_shapes_use_existing_rgb_snapshot_and_capture_correlation() {
    let (client, rx) = client();
    client.try_send(shape_snapshot()).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::CalibratedShapeSnapshot { request_id: 1, .. }
    ));
    let expected = Stamp {
        epoch: 1,
        seconds: 0,
        nanoseconds: 0,
    };
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_id, Some(1));
        assert_eq!(state.pending_stamp, Some(expected));
        assert_eq!(state.pending_kind, Some(CaptureKind::Rgb));
        assert!(state.committed_stamp.is_none());
    }
    assert!(matches!(
        client.try_send(snapshot()),
        Err(SubmitError::Stale(_))
    ));
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
    {
        let mut state = client.snapshots.lock().unwrap();
        state.pending_id = None;
        state.pending_stamp = None;
        state.pending_kind = None;
        state.committed_stamp = Some(expected);
        state.committed_kind = CaptureKind::Rgb;
    }
    client.try_send(capture()).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::Capture { request_id: 1 }
    ));
    let state = client.snapshots.lock().unwrap();
    assert_eq!(state.pending_capture, Some((1, expected, false)));
    assert_eq!(state.pending_capture_kind, CaptureKind::Rgb);
}
#[cfg(unix)]
#[test]
fn former_version_three_worker_is_refused_at_startup() {
    let path = fixture_peer("version-three-peer.sh");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn former_version_four_worker_is_refused_without_sphere_fallback() {
    let path = fixture_peer("version-four-peer.sh");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    assert!(!client.ready.load(Ordering::Acquire));
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn sphere_snapshot_retains_rgb_correlation_and_atomic_invalid_submission() {
    let (client, rx) = client();
    let mut sphere = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut sphere {
        visuals[0].geometry = gz_render_protocol::Geometry::Sphere { radius: 1.25 };
    }
    let mut invalid = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut invalid {
        visuals[0].geometry = gz_render_protocol::Geometry::Sphere {
            radius: f64::INFINITY,
        };
    }
    assert!(matches!(
        client.try_send(invalid),
        Err(SubmitError::Invalid(_))
    ));
    assert!(rx.try_recv().is_err());
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.last_id, 0);
        assert!(state.pending_id.is_none());
        assert!(state.committed_stamp.is_none());
    }
    client.try_send(sphere).unwrap();
    let sent = rx.recv().unwrap();
    let Request::CalibratedShapeSnapshot { visuals, stamp, .. } = sent else {
        panic!("sphere must retain the calibrated RGB request")
    };
    assert_eq!(
        visuals[0].geometry,
        gz_render_protocol::Geometry::Sphere { radius: 1.25 }
    );
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
    {
        let mut state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_kind, Some(CaptureKind::Rgb));
        assert_eq!(state.pending_stamp, Some(stamp));
        state.pending_id = None;
        state.pending_stamp = None;
        state.pending_kind = None;
        state.committed_stamp = Some(stamp);
        state.committed_kind = CaptureKind::Rgb;
    }
    client.try_send(capture()).unwrap();
    assert_eq!(rx.recv().unwrap(), capture());
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_capture, Some((1, stamp, false)));
        assert_eq!(state.pending_capture_kind, CaptureKind::Rgb);
    }
    client.try_send(cancel()).unwrap();
    assert_eq!(rx.recv().unwrap(), cancel());
    assert_eq!(
        client.snapshots.lock().unwrap().pending_cancel,
        Some((1, false))
    );
}

#[cfg(unix)]
#[test]
fn former_version_five_worker_is_refused_without_ellipsoid_fallback() {
    let path = fixture_peer("version-five-peer.sh");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    assert!(!client.ready.load(Ordering::Acquire));
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn ellipsoid_snapshot_retains_rgb_correlation_and_atomic_invalid_submission() {
    let (client, rx) = client();
    let mut ellipsoid = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut ellipsoid {
        visuals[0].geometry = gz_render_protocol::Geometry::Ellipsoid {
            radii: [0.5, 1.5, 0.75],
        };
    }
    let mut invalid = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut invalid {
        visuals[0].geometry = gz_render_protocol::Geometry::Ellipsoid {
            radii: [0.5, f64::INFINITY, 0.75],
        };
    }
    assert!(matches!(
        client.try_send(invalid),
        Err(SubmitError::Invalid(_))
    ));
    assert!(rx.try_recv().is_err());
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.last_id, 0);
        assert!(state.pending_id.is_none());
        assert!(state.committed_stamp.is_none());
    }
    client.try_send(ellipsoid).unwrap();
    let sent = rx.recv().unwrap();
    let Request::CalibratedShapeSnapshot { visuals, stamp, .. } = sent else {
        panic!("ellipsoid must retain the calibrated RGB request")
    };
    assert_eq!(
        visuals[0].geometry,
        gz_render_protocol::Geometry::Ellipsoid {
            radii: [0.5, 1.5, 0.75]
        }
    );
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
    {
        let mut state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_kind, Some(CaptureKind::Rgb));
        assert_eq!(state.pending_stamp, Some(stamp));
        state.pending_id = None;
        state.pending_stamp = None;
        state.pending_kind = None;
        state.committed_stamp = Some(stamp);
        state.committed_kind = CaptureKind::Rgb;
    }
    client.try_send(capture()).unwrap();
    assert_eq!(rx.recv().unwrap(), capture());
    {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_capture, Some((1, stamp, false)));
        assert_eq!(state.pending_capture_kind, CaptureKind::Rgb);
    }
    client.try_send(cancel()).unwrap();
    assert_eq!(rx.recv().unwrap(), cancel());
    assert_eq!(
        client.snapshots.lock().unwrap().pending_cancel,
        Some((1, false))
    );
}

fn depth_shape_snapshot() -> Request {
    let Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        ..
    } = shape_snapshot()
    else {
        unreachable!()
    };
    Request::CalibratedDepthShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
    }
}

#[cfg(unix)]
#[test]
fn former_version_six_worker_is_refused_without_depth_shape_fallback() {
    let path = fixture_peer("version-six-peer.sh");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    assert!(!client.ready.load(Ordering::Acquire));
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[test]
fn depth_shape_submission_preserves_atomic_depth_correlation_and_slot_ownership() {
    let (client, rx) = client();
    let mut invalid = depth_shape_snapshot();
    if let Request::CalibratedDepthShapeSnapshot { visuals, .. } = &mut invalid {
        visuals[0].translation[1] = f64::NAN;
    }
    assert!(matches!(
        client.try_send(invalid),
        Err(SubmitError::Invalid(_))
    ));
    assert!(rx.try_recv().is_err());
    assert_eq!(client.snapshots.lock().unwrap().last_id, 0);
    client.try_send(depth_shape_snapshot()).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::CalibratedDepthShapeSnapshot { request_id: 1, .. }
    ));
    let stamp = {
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_kind, Some(CaptureKind::Depth));
        assert_eq!(state.committed_kind, CaptureKind::Rgb);
        assert!(state.committed_stamp.is_none());
        state.pending_stamp.unwrap()
    };
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
    {
        let mut state = client.snapshots.lock().unwrap();
        state.pending_id = None;
        state.pending_stamp = None;
        state.pending_kind = None;
        state.committed_stamp = Some(stamp);
        state.committed_kind = CaptureKind::Depth;
    }
    client.try_send(capture()).unwrap();
    assert_eq!(rx.recv().unwrap(), capture());
    assert_eq!(
        client.snapshots.lock().unwrap().pending_capture_kind,
        CaptureKind::Depth
    );
    assert_eq!(
        client.snapshots.lock().unwrap().pending_capture,
        Some((1, stamp, false))
    );
    client.try_send(cancel()).unwrap();
    assert_eq!(rx.recv().unwrap(), cancel());
    assert_eq!(
        client.snapshots.lock().unwrap().pending_cancel,
        Some((1, false))
    );
}

#[cfg(unix)]
#[test]
fn live_depth_shape_peer_cannot_substitute_an_rgb_capture() {
    let path = fixture_peer("wrong-depth-shape-kind-peer.py");
    let mut client = Client::start(TrustedWorker::from_operator_config(path).unwrap()).unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Ok(Some(Reply::Ready {
                version: PROTOCOL_VERSION,
            })) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected startup reply: {other:?}"),
        }
    }
    client.try_send(depth_shape_snapshot()).unwrap();
    loop {
        match client.try_reply() {
            Ok(Some(Reply::SnapshotAccepted { request_id: 1 })) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected depth shape acceptance: {other:?}"),
        }
    }
    client.try_send(Request::Capture { request_id: 2 }).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolCorrelation)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn former_version_seven_worker_and_wrong_sized_capture_are_refused() {
    let mut old = Client::start(
        TrustedWorker::from_operator_config(fixture_peer("version-seven-peer.sh")).unwrap(),
    )
    .unwrap();
    wait_error(&old, |error| matches!(error, ClientError::ProtocolVersion));
    old.shutdown(Duration::from_secs(5)).unwrap();
    let mut client = Client::start(
        TrustedWorker::from_operator_config(fixture_peer("wrong-size-peer.py")).unwrap(),
    )
    .unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Ok(Some(Reply::Ready {
                version: PROTOCOL_VERSION,
            })) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected startup {other:?}"),
        }
    }
    let mut request = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { camera, .. } = &mut request {
        camera.width = 320;
        camera.height = 240;
        camera.fx = 160.;
        camera.fy = 160.;
        camera.cx = 160.;
        camera.cy = 120.;
    } else {
        panic!("expected calibrated snapshot");
    }
    client.try_send(request).unwrap();
    loop {
        match client.try_reply() {
            Ok(Some(Reply::SnapshotAccepted { request_id: 1 })) => break,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            other => panic!("unexpected snapshot {other:?}"),
        }
    }
    client.try_send(Request::Capture { request_id: 2 }).unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolCorrelation)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

fn rgbd_snapshot(fault: u8) -> Request {
    let Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        mut origin,
        visuals,
        camera,
        ..
    } = shape_snapshot()
    else {
        unreachable!()
    };
    origin[0] = f64::from(fault);
    Request::CalibratedRgbdShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        lighting: None,
    }
}

#[cfg(unix)]
fn rgbd_next(client: &Client) -> Reply {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match client.try_reply() {
            Ok(Some(reply)) => return reply,
            Ok(None) if Instant::now() < deadline => thread::sleep(Duration::from_millis(2)),
            other => panic!("RGBD correlation fixture reply: {other:?}"),
        }
    }
}

#[cfg(unix)]
fn rgbd_peer(request: Request) -> (Client, Stamp) {
    let stamp = match &request {
        Request::CalibratedRgbdShapeSnapshot { stamp, .. }
        | Request::CalibratedShapeSnapshot { stamp, .. }
        | Request::CalibratedDepthShapeSnapshot { stamp, .. } => *stamp,
        _ => unreachable!(),
    };
    let client = Client::start(
        TrustedWorker::from_operator_config(fixture_peer("rgbd-correlation-peer.py")).unwrap(),
    )
    .unwrap();
    assert_eq!(
        rgbd_next(&client),
        Reply::Ready {
            version: PROTOCOL_VERSION
        }
    );
    client.try_send(request).unwrap();
    assert_eq!(
        rgbd_next(&client),
        Reply::SnapshotAccepted { request_id: 1 }
    );
    (client, stamp)
}

#[test]
fn paired_submission_owns_a_distinct_mode_and_refuses_an_invalid_camera_before_enqueue() {
    let (client, rx) = client();
    let mut invalid = rgbd_snapshot(0);
    if let Request::CalibratedRgbdShapeSnapshot { camera, .. } = &mut invalid {
        camera.skew = 0.5;
    }
    assert!(matches!(
        client.try_send(invalid),
        Err(SubmitError::Invalid(_))
    ));
    assert!(rx.try_recv().is_err());
    assert_eq!(client.snapshots.lock().unwrap().last_id, 0);
    client.try_send(rgbd_snapshot(0)).unwrap();
    assert!(matches!(
        rx.recv().unwrap(),
        Request::CalibratedRgbdShapeSnapshot { request_id: 1, .. }
    ));
    let state = client.snapshots.lock().unwrap();
    assert_eq!(state.pending_kind, Some(CaptureKind::Rgbd));
    assert_eq!(state.pending_dimensions, Some([64, 64]));
    assert!(state.committed_stamp.is_none());
    drop(state);
    assert!(matches!(
        client.try_send(capture()),
        Err(SubmitError::Busy(_))
    ));
}

#[cfg(unix)]
#[test]
fn former_version_eight_worker_is_refused_without_rgbd_fallback() {
    let mut client = Client::start(
        TrustedWorker::from_operator_config(fixture_peer("version-eight-peer.sh")).unwrap(),
    )
    .unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    assert!(!client.ready.load(Ordering::Acquire));
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn former_version_nine_worker_is_refused_before_its_json_pixels() {
    let mut client = Client::start(
        TrustedWorker::from_operator_config(fixture_peer("version-nine-peer.sh")).unwrap(),
    )
    .unwrap();
    wait_error(&client, |error| {
        matches!(error, ClientError::ProtocolVersion)
    });
    client.shutdown(Duration::from_secs(5)).unwrap();
}

#[cfg(unix)]
#[test]
fn live_pair_reply_preserves_both_planes_and_releases_only_the_capture_slot() {
    let (mut client, stamp) = rgbd_peer(rgbd_snapshot(0));
    for id in [2, 3] {
        assert_eq!(
            client.snapshots.lock().unwrap().committed_kind,
            CaptureKind::Rgbd
        );
        client
            .try_send(Request::Capture { request_id: id })
            .unwrap();
        assert_eq!(
            rgbd_next(&client),
            Reply::RgbdFrame {
                request_id: id,
                stamp,
                width: 64,
                height: 64,
                rgba: [17, 34, 51, 255].repeat(4096),
                metres_le: 1.25_f32.to_le_bytes().repeat(4096),
            }
        );
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_capture, None);
        assert_eq!(state.pending_cancel, None);
        assert_eq!(state.committed_kind, CaptureKind::Rgbd);
        assert_eq!(state.committed_stamp, Some(stamp));
        assert_eq!(state.committed_dimensions, [64, 64]);
        assert_eq!(state.last_capture_id, id);
    }
    client.shutdown(Duration::from_secs(5)).unwrap();
    assert_eq!(client.worker_pid(), None);
}

#[cfg(unix)]
#[test]
fn paired_capture_rejects_scalar_substitution_and_valid_but_wrong_identity_or_stamp() {
    for fault in [1, 2, 3, 4] {
        let (mut client, stamp) = rgbd_peer(rgbd_snapshot(fault));
        client.try_send(Request::Capture { request_id: 2 }).unwrap();
        wait_error(&client, |error| {
            matches!(error, ClientError::ProtocolCorrelation)
        });
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_capture, Some((2, stamp, false)));
        assert_eq!(state.pending_capture_kind, CaptureKind::Rgbd);
        drop(state);
        client.shutdown(Duration::from_secs(5)).unwrap();
    }
    for request in [shape_snapshot(), depth_shape_snapshot()] {
        let (mut client, _) = rgbd_peer(request);
        client.try_send(Request::Capture { request_id: 2 }).unwrap();
        wait_error(&client, |error| {
            matches!(error, ClientError::ProtocolCorrelation)
        });
        client.shutdown(Duration::from_secs(5)).unwrap();
    }
}

#[cfg(unix)]
#[test]
fn paired_capture_rejects_either_corrupt_plane_without_exposing_the_other() {
    for fault in [5, 6, 7, 8, 9] {
        let (mut client, stamp) = rgbd_peer(rgbd_snapshot(fault));
        client.try_send(Request::Capture { request_id: 2 }).unwrap();
        wait_error(&client, |error| matches!(error, ClientError::Io(_)));
        let state = client.snapshots.lock().unwrap();
        assert_eq!(state.pending_capture, Some((2, stamp, false)));
        assert_eq!(state.pending_capture_kind, CaptureKind::Rgbd);
        drop(state);
        client.shutdown(Duration::from_secs(5)).unwrap();
    }
}

#[cfg(unix)]
#[test]
fn paired_cancel_keeps_the_slot_through_ack_and_refuses_a_late_completed_pair() {
    for fault in [11, 12] {
        let (mut client, _) = rgbd_peer(rgbd_snapshot(fault));
        client.try_send(Request::Capture { request_id: 2 }).unwrap();
        assert!(matches!(
            client.try_send(Request::Capture { request_id: 3 }),
            Err(SubmitError::Busy(_))
        ));
        let mut request = Request::Cancel { request_id: 2 };
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            match client.try_send(request) {
                Ok(()) => break,
                Err(SubmitError::Busy(returned)) if Instant::now() < deadline => {
                    request = returned;
                    thread::sleep(Duration::from_millis(2));
                }
                other => panic!("cancel admission: {other:?}"),
            }
        }
        assert_eq!(rgbd_next(&client), Reply::CancelAccepted { request_id: 2 });
        assert_eq!(rgbd_next(&client), Reply::Cancelled { request_id: 2 });
        assert_eq!(client.snapshots.lock().unwrap().pending_capture, None);
        if fault == 12 {
            wait_error(&client, |error| {
                matches!(error, ClientError::ProtocolCorrelation)
            });
        } else {
            assert_eq!(client.snapshots.lock().unwrap().pending_cancel, None);
            assert_eq!(
                client.snapshots.lock().unwrap().committed_kind,
                CaptureKind::Rgbd
            );
        }
        client.shutdown(Duration::from_secs(5)).unwrap();
    }
}

#[test]
fn the_grace_of_a_worker_that_does_not_exit_counts_from_the_first_request() {
    let (mut client, requests) = client();
    let (finish, finished) = mpsc::sync_channel(1);
    client.finished = finished;
    let stop = client.stop.clone();
    client.supervisor = Some(std::thread::spawn(move || {
        while !stop.load(Ordering::Acquire) {
            std::thread::yield_now();
        }
        finish.send(None).unwrap();
    }));
    client.request_shutdown();
    assert!(matches!(requests.try_recv(), Ok(Request::Shutdown)));
    assert!(!client.stop.load(Ordering::Acquire));
    std::thread::sleep(Duration::from_secs(1));
    let waited = Instant::now();
    assert_eq!(
        client.shutdown(Duration::from_secs(2)).unwrap(),
        ShutdownOutcome::Forced
    );
    assert!(waited.elapsed() < Duration::from_millis(900));
}
