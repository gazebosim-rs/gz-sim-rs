// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_render_protocol::{FailureKind, Reply, Request, Stamp, Visual, read_reply, write_request};
use std::{
    io::{self, Read, Write},
    process::{Child, Command, Stdio},
    sync::mpsc::{self, Receiver},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

struct Worker {
    child: Child,
    replies: Option<Receiver<io::Result<Option<Reply>>>>,
    reader: Option<JoinHandle<()>>,
}
fn worker_command() -> Command {
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-render-worker"));
    command.arg(std::process::id().to_string());
    if let Some(profile) = std::env::var_os("GZ_RENDER_WORKER_PROFILE") {
        command.env("LLVM_PROFILE_FILE", profile);
    }
    command
}
impl Worker {
    fn start() -> Self {
        Self::start_with_icd(None)
    }
    fn start_with_icd(icd: Option<&str>) -> Self {
        let mut command = worker_command();
        if let Some(icd) = icd {
            command.env("VK_ICD_FILENAMES", icd);
        }
        Self::from_command(command)
    }
    fn from_command(mut command: Command) -> Self {
        command.stdin(Stdio::piped()).stdout(Stdio::piped());
        let mut child = command.spawn().unwrap();
        let mut stdout = child.stdout.take().unwrap();
        let (tx, replies) = mpsc::sync_channel(1);
        let reader = thread::spawn(move || {
            loop {
                let result = read_reply(&mut stdout);
                let terminal = !matches!(result, Ok(Some(_)));
                if tx.send(result).is_err() || terminal {
                    break;
                }
            }
        });
        Self {
            child,
            replies: Some(replies),
            reader: Some(reader),
        }
    }
    fn send(&mut self, request: Request) {
        let stdin = self.child.stdin.as_mut().unwrap();
        write_request(stdin, &request).unwrap();
        stdin.flush().unwrap();
    }
    fn next(&self) -> Reply {
        self.replies
            .as_ref()
            .unwrap()
            .recv_timeout(Duration::from_secs(30))
            .expect("worker reply timed out")
            .expect("worker reply failed")
            .expect("worker exited before reply")
    }
    fn finish(&mut self) {
        self.send(Request::Shutdown);
        assert!(self.wait_exit().success());
    }
    fn wait_exit(&mut self) -> std::process::ExitStatus {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            match self.child.try_wait().unwrap() {
                Some(status) => return status,
                None if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
                None => panic!(
                    "worker shutdown timed out for PID {}: {}",
                    self.child.id(),
                    shutdown_observation(self.child.id())
                ),
            }
        }
    }
}
// Sample before Drop kills and reaps the child. On a busy runner any individual
// proc entry may already be gone when the timeout is reported.
fn shutdown_observation(pid: u32) -> String {
    use std::{fs, path::PathBuf};
    let process = PathBuf::from(format!("/proc/{pid}"));
    let output = fs::read_link(process.join("fd/1")).ok();
    let peers = output.as_ref().and_then(|pipe| {
        Some(
            fs::read_dir("/proc/self/fd")
                .ok()?
                .flatten()
                .filter(|fd| fs::read_link(fd.path()).as_ref().ok() == Some(pipe))
                .count(),
        )
    });
    let mut threads = Vec::new();
    if let Ok(entries) = fs::read_dir(process.join("task")) {
        for entry in entries.flatten() {
            let path = entry.path();
            let name = fs::read_to_string(path.join("comm")).unwrap_or_default();
            let name = name.trim();
            if entry.file_name().to_str() == Some(&pid.to_string())
                || name.starts_with("render-input")
                || name.starts_with("render-exit")
            {
                let wait = fs::read_to_string(path.join("wchan")).unwrap_or_default();
                threads.push(format!("{name}={}", wait.trim()));
            }
        }
    }
    threads.sort();
    format!("stdout={output:?}, matching parent descriptors={peers:?}, thread waits={threads:?}")
}
impl Drop for Worker {
    fn drop(&mut self) {
        self.replies.take();
        let _ = self.child.kill();
        let _ = self.child.wait();
        if let Some(reader) = self.reader.take() {
            let _ = reader.join();
        }
    }
}
#[test]
fn direct_worker_renders_a_stamped_snapshot_and_exits() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    worker.send(Request::Cancel { request_id: 99 });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::UnknownCapture,
            request_id: Some(99),
            ..
        }
    ));
    worker.send(Request::Capture { request_id: 100 });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::Capture,
            request_id: Some(100),
            ..
        }
    ));
    worker.send(Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 4,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![Visual {
            id: 1,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [0.0; 3],
            color: [1.0; 3],
        }],
    });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::InvalidSnapshot,
            request_id: Some(1),
            ..
        }
    ));
    let stamp = Stamp {
        epoch: 4,
        seconds: 5,
        nanoseconds: 6,
    };
    worker.send(Request::Snapshot {
        request_id: 2,
        stamp,
        origin: [1e12; 3],
        visuals: vec![Visual {
            id: 1,
            translation: [1e12; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [2.0; 3],
            color: [1.0, 0.0, 0.0],
        }],
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 2 }
    ));
    worker.send(Request::Snapshot {
        request_id: 1,
        stamp,
        origin: [0.0; 3],
        visuals: vec![],
    });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::StaleRequest,
            request_id: Some(1),
            ..
        }
    ));
    worker.send(Request::Snapshot {
        request_id: 3,
        stamp: Stamp {
            epoch: 3,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![],
    });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::StaleRequest,
            request_id: Some(3),
            ..
        }
    ));
    worker.send(Request::Capture { request_id: 1 });
    match worker.next() {
        Reply::Frame {
            request_id,
            stamp: observed,
            rgba,
        } => {
            assert_eq!(request_id, 1);
            assert_eq!(observed, stamp);
            let offset = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
        }
        other => panic!("unexpected reply: {other:?}"),
    }
    worker.finish();
}

#[test]
fn unusable_vulkan_adapter_returns_a_startup_error() {
    let mut worker = Worker::start_with_icd(Some("/nonexistent/gz-render-icd.json"));
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::Startup,
            request_id: None,
            ..
        }
    ));
    assert!(!worker.wait_exit().success());
}

#[cfg(target_os = "linux")]
#[test]
fn input_thread_failure_precedes_renderer_initialization() {
    let mut command = Command::new("unshare");
    command
        .args([
            "-Ur",
            "bash",
            "-c",
            "ulimit -u 1; exec \"$1\" \"$PPID\"",
            "fixture",
            env!("CARGO_BIN_EXE_gz-render-worker"),
        ])
        .env("VK_ICD_FILENAMES", "/nonexistent/gz-render-icd.json");
    if let Some(profile) = std::env::var_os("GZ_RENDER_WORKER_PROFILE") {
        command.env("LLVM_PROFILE_FILE", profile);
    }
    let output = command.output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("input thread startup failed"));
    assert!(matches!(
        read_reply(&mut output.stdout.as_slice()).unwrap(),
        Some(Reply::Error {
            kind: FailureKind::Startup,
            request_id: None,
            ..
        })
    ));
}

#[cfg(target_os = "linux")]
#[test]
fn input_thread_failure_with_full_output_exits_with_io_error() {
    let full = std::fs::OpenOptions::new()
        .write(true)
        .open("/dev/full")
        .unwrap();
    let mut command = Command::new("unshare");
    command
        .args([
            "-Ur",
            "bash",
            "-c",
            "ulimit -u 1; exec \"$1\" \"$PPID\"",
            "fixture",
            env!("CARGO_BIN_EXE_gz-render-worker"),
        ])
        .env("VK_ICD_FILENAMES", "/nonexistent/gz-render-icd.json")
        .stdout(Stdio::from(full));
    if let Some(profile) = std::env::var_os("GZ_RENDER_WORKER_PROFILE") {
        command.env("LLVM_PROFILE_FILE", profile);
    }
    let output = command.output().unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("No space left on device"));
}

#[cfg(target_os = "linux")]
#[test]
fn renderer_startup_failure_with_full_output_exits_with_io_error() {
    let full = std::fs::OpenOptions::new()
        .write(true)
        .open("/dev/full")
        .unwrap();
    let output = worker_command()
        .env("VK_ICD_FILENAMES", "/nonexistent/gz-render-icd.json")
        .stdout(Stdio::from(full))
        .stderr(Stdio::piped())
        .output()
        .unwrap();
    assert!(!output.status.success());
    assert!(String::from_utf8_lossy(&output.stderr).contains("No space left on device"));
}
#[test]
fn oversized_wire_frame_reports_protocol_failure() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stdin = worker.child.stdin.as_mut().unwrap();
    stdin.write_all(&u32::MAX.to_le_bytes()).unwrap();
    stdin.flush().unwrap();
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::Protocol,
            request_id: None,
            ..
        }
    ));
    assert!(!worker.wait_exit().success());
}

#[test]
fn missing_or_invalid_parent_argument_is_rejected() {
    for argument in [None, Some("not-a-pid")] {
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-render-worker"));
        if let Some(profile) = std::env::var_os("GZ_RENDER_WORKER_PROFILE") {
            command.env("LLVM_PROFILE_FILE", profile);
        }
        if let Some(argument) = argument {
            command.arg(argument);
        }
        let result = command.output().unwrap();
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
        let stderr = String::from_utf8(result.stderr).unwrap();
        assert!(stderr.contains(if argument.is_none() {
            "parent pid required"
        } else {
            "InvalidDigit"
        }));
    }
}

#[test]
fn eof_exits_cleanly_and_a_wrong_parent_is_rejected() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    drop(worker.child.stdin.take());
    assert!(worker.wait_exit().success());
    let status = Command::new(env!("CARGO_BIN_EXE_gz-render-worker"))
        .arg("0")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .unwrap();
    assert!(!status.success());
}

#[test]
fn disconnected_output_reports_failure_and_worker_exits() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    drop(worker.replies.take());
    worker.send(Request::Cancel { request_id: 99 });
    worker.reader.take().unwrap().join().unwrap();
    worker.send(Request::Cancel { request_id: 100 });
    assert!(!worker.wait_exit().success());
}

#[cfg(target_os = "linux")]
#[test]
fn the_last_reply_pipe_reader_controls_when_the_worker_observes_disconnect() {
    use std::os::fd::AsFd;
    let mut child = worker_command()
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut output = child.stdout.take().unwrap();
    let mut last_reader = std::fs::File::from(output.as_fd().try_clone_to_owned().unwrap());
    let mut worker = Worker {
        child,
        replies: None,
        reader: None,
    };
    assert!(matches!(
        read_reply(&mut output).unwrap(),
        Some(Reply::Ready { .. })
    ));
    drop(output);
    worker.send(Request::Cancel { request_id: 99 });
    assert!(matches!(
        read_reply(&mut last_reader).unwrap(),
        Some(Reply::Error {
            request_id: Some(99),
            kind: FailureKind::UnknownCapture,
            ..
        })
    ));
    let held = shutdown_observation(worker.child.id());
    assert!(
        held.contains("matching parent descriptors=Some(1)"),
        "{held}"
    );
    drop(last_reader);
    let released = shutdown_observation(worker.child.id());
    assert!(
        released.contains("matching parent descriptors=Some(0)"),
        "{released}"
    );
    worker.send(Request::Cancel { request_id: 100 });
    assert!(!worker.wait_exit().success());
}

#[test]
fn idle_worker_exits_after_its_only_reply_reader_leaves() {
    let mut child = worker_command()
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut replies = child.stdout.take().unwrap();
    let mut worker = Worker {
        child,
        replies: None,
        reader: None,
    };
    assert!(matches!(
        read_reply(&mut replies).unwrap(),
        Some(Reply::Ready { .. })
    ));
    drop(replies);
    // Keep the command pipe open. An idle renderer has no next reply to flush.
    assert!(!worker.wait_exit().success());
}

#[test]
fn disconnected_output_after_frame_terminates_worker_on_next_frame() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 3,
        seconds: 2,
        nanoseconds: 1,
    };
    worker.send(Request::Snapshot {
        request_id: 1,
        stamp,
        origin: [0.0; 3],
        visuals: vec![],
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 1 });
    assert!(
        matches!(worker.next(), Reply::Frame { request_id: 1, stamp: observed, .. } if observed == stamp)
    );
    drop(worker.replies.take());
    worker.send(Request::Capture { request_id: 2 });
    let deadline = Instant::now() + Duration::from_secs(30);
    while !worker.reader.as_ref().unwrap().is_finished() {
        assert!(Instant::now() < deadline, "second capture timed out");
        thread::sleep(Duration::from_millis(5));
    }
    worker.reader.take().unwrap().join().unwrap();
    worker.send(Request::Capture { request_id: 3 });
    assert!(!worker.wait_exit().success());
}

#[test]
fn closed_output_terminates_worker_on_deterministic_error_replies() {
    let stamp = Stamp {
        epoch: 1,
        seconds: 0,
        nanoseconds: 0,
    };
    let requests = [
        Request::Cancel { request_id: 9 },
        Request::Capture { request_id: 10 },
        Request::Snapshot {
            request_id: 1,
            stamp,
            origin: [0.0; 3],
            visuals: vec![],
        },
        Request::Snapshot {
            request_id: 1,
            stamp,
            origin: [0.0; 3],
            visuals: vec![Visual {
                id: 1,
                translation: [0.0; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
                size: [0.0; 3],
                color: [1.0; 3],
            }],
        },
    ];
    for (index, request) in requests.into_iter().enumerate() {
        let child = worker_command()
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let mut worker = Worker {
            child,
            replies: None,
            reader: None,
        };
        let mut output = worker.child.stdout.take().unwrap();
        assert!(matches!(
            read_reply(&mut output).unwrap(),
            Some(Reply::Ready {
                version: gz_render_protocol::PROTOCOL_VERSION
            })
        ));
        if index == 2 {
            worker.send(Request::Snapshot {
                request_id: 1,
                stamp,
                origin: [0.0; 3],
                visuals: vec![],
            });
            assert!(matches!(
                read_reply(&mut output).unwrap(),
                Some(Reply::SnapshotAccepted { request_id: 1 })
            ));
        }
        drop(output);
        worker.send(request);
        assert!(!worker.wait_exit().success());
    }
}

#[test]
fn closed_output_terminates_on_protocol_stale_time_and_snapshot_replies() {
    for case in 0..3 {
        let child = worker_command()
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let mut worker = Worker {
            child,
            replies: None,
            reader: None,
        };
        let mut output = worker.child.stdout.take().unwrap();
        assert!(matches!(
            read_reply(&mut output).unwrap(),
            Some(Reply::Ready {
                version: gz_render_protocol::PROTOCOL_VERSION
            })
        ));
        if case == 1 {
            worker.send(Request::Snapshot {
                request_id: 1,
                stamp: Stamp {
                    epoch: 2,
                    seconds: 0,
                    nanoseconds: 0,
                },
                origin: [0.0; 3],
                visuals: vec![],
            });
            assert!(matches!(
                read_reply(&mut output).unwrap(),
                Some(Reply::SnapshotAccepted { request_id: 1 })
            ));
        }
        drop(output);
        if case == 0 {
            let stdin = worker.child.stdin.as_mut().unwrap();
            stdin.write_all(&u32::MAX.to_le_bytes()).unwrap();
            stdin.flush().unwrap();
        } else {
            worker.send(Request::Snapshot {
                request_id: if case == 1 { 2 } else { 1 },
                stamp: Stamp {
                    epoch: 1,
                    seconds: 0,
                    nanoseconds: 0,
                },
                origin: [0.0; 3],
                visuals: vec![],
            });
        }
        assert!(!worker.wait_exit().success());
        let mut stderr = String::new();
        worker
            .child
            .stderr
            .take()
            .unwrap()
            .read_to_string(&mut stderr)
            .unwrap();
        assert!(
            stderr.contains("BrokenPipe"),
            "unexpected worker error: {stderr}"
        );
    }
}

#[test]
fn overlapping_capture_and_cancellation_replies_are_coherent() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    worker.send(Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 2,
            nanoseconds: 3,
        },
        origin: [0.0; 3],
        visuals: vec![],
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    let mut batch = Vec::new();
    for request in [
        Request::Capture { request_id: 1 },
        Request::Capture { request_id: 2 },
        Request::Cancel { request_id: 1 },
    ] {
        write_request(&mut batch, &request).unwrap();
    }
    let stdin = worker.child.stdin.as_mut().unwrap();
    stdin.write_all(&batch).unwrap();
    stdin.flush().unwrap();
    let (
        mut first_frame,
        mut first_cancelled,
        mut second_frame,
        mut second_busy,
        mut accepted,
        mut unknown,
    ) = (false, false, false, false, false, false);
    for _ in 0..3 {
        match worker.next() {
            Reply::Frame {
                request_id: 1,
                stamp,
                ..
            } => {
                assert_eq!(
                    stamp,
                    Stamp {
                        epoch: 1,
                        seconds: 2,
                        nanoseconds: 3
                    }
                );
                assert!(!first_frame);
                first_frame = true;
            }
            Reply::Frame {
                request_id: 2,
                stamp,
                ..
            } => {
                assert_eq!(
                    stamp,
                    Stamp {
                        epoch: 1,
                        seconds: 2,
                        nanoseconds: 3
                    }
                );
                assert!(!second_frame);
                second_frame = true;
            }
            Reply::Busy { request_id: 2 } => {
                assert!(!second_busy);
                second_busy = true;
            }
            Reply::CancelAccepted { request_id: 1 } => {
                assert!(!accepted);
                accepted = true;
            }
            Reply::Cancelled { request_id: 1 } => {
                assert!(!first_cancelled);
                first_cancelled = true;
            }
            Reply::Error {
                kind: FailureKind::UnknownCapture,
                request_id: Some(1),
                ..
            } => {
                assert!(!unknown);
                unknown = true;
            }
            other => panic!("unexpected overlap reply: {other:?}"),
        }
    }
    assert_ne!(first_frame, first_cancelled);
    assert_ne!(second_frame, second_busy);
    assert_ne!(accepted, unknown);
    assert_eq!(accepted, first_cancelled);
    worker.finish();
}

#[test]
fn replacement_snapshot_invalidates_pending_capture_and_removes_visual() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let old_stamp = Stamp {
        epoch: 1,
        seconds: 1,
        nanoseconds: 0,
    };
    let new_stamp = Stamp {
        epoch: 2,
        seconds: 0,
        nanoseconds: 0,
    };
    worker.send(Request::Snapshot {
        request_id: 1,
        stamp: old_stamp,
        origin: [0.0; 3],
        visuals: vec![Visual {
            id: 1,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [2.0; 3],
            color: [1.0, 0.0, 0.0],
        }],
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    let mut batch = Vec::new();
    write_request(&mut batch, &Request::Capture { request_id: 1 }).unwrap();
    write_request(
        &mut batch,
        &Request::Snapshot {
            request_id: 2,
            stamp: new_stamp,
            origin: [0.0; 3],
            visuals: vec![],
        },
    )
    .unwrap();
    let stdin = worker.child.stdin.as_mut().unwrap();
    stdin.write_all(&batch).unwrap();
    stdin.flush().unwrap();
    let (mut cancelled, mut old_frame, mut accepted, mut busy) = (false, false, false, false);
    for _ in 0..2 {
        match worker.next() {
            Reply::Cancelled { request_id: 1 } => {
                assert!(!cancelled);
                cancelled = true;
            }
            Reply::Frame {
                request_id: 1,
                stamp,
                ..
            } => {
                assert_eq!(stamp, old_stamp);
                assert!(!old_frame);
                old_frame = true;
            }
            Reply::SnapshotAccepted { request_id: 2 } => {
                assert!(!accepted);
                accepted = true;
            }
            Reply::SnapshotBusy { request_id: 2 } => {
                assert!(!busy);
                busy = true;
            }
            other => panic!("unexpected replacement reply: {other:?}"),
        }
    }
    assert_ne!(cancelled, old_frame);
    assert_ne!(accepted, busy);
    assert!(!cancelled || accepted);
    if busy {
        let deadline = Instant::now() + Duration::from_secs(10);
        for id in 3..=130 {
            worker.send(Request::Snapshot {
                request_id: id,
                stamp: new_stamp,
                origin: [0.0; 3],
                visuals: vec![],
            });
            match worker.next() {
                Reply::SnapshotAccepted { request_id } if request_id == id => {
                    accepted = true;
                    break;
                }
                Reply::SnapshotBusy { request_id }
                    if request_id == id && Instant::now() < deadline =>
                {
                    thread::sleep(Duration::from_millis(5))
                }
                other => panic!("unexpected retry reply: {other:?}"),
            }
        }
    }
    assert!(accepted, "replacement snapshot remained busy");
    worker.send(Request::Capture { request_id: 2 });
    match worker.next() {
        Reply::Frame {
            request_id: 2,
            stamp,
            rgba,
        } => {
            assert_eq!(stamp, new_stamp);
            let offset = (32 * 64 + 32) * 4;
            assert_ne!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
        }
        other => panic!("unexpected new frame: {other:?}"),
    }
    worker.finish();
}

#[cfg(target_os = "linux")]
#[test]
fn startup_output_failure_exits_without_ready() {
    let full = std::fs::OpenOptions::new()
        .write(true)
        .open("/dev/full")
        .unwrap();
    let child = worker_command()
        .stdin(Stdio::null())
        .stdout(Stdio::from(full))
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut worker = Worker {
        child,
        replies: None,
        reader: None,
    };
    assert!(!worker.wait_exit().success());
}

#[test]
fn burst_of_snapshots_has_correlated_bounded_outcomes() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 9,
        seconds: 1,
        nanoseconds: 0,
    };
    let mut batch = Vec::new();
    for request_id in 1..=32 {
        write_request(
            &mut batch,
            &Request::Snapshot {
                request_id,
                stamp,
                origin: [0.0; 3],
                visuals: vec![],
            },
        )
        .unwrap();
    }
    let stdin = worker.child.stdin.as_mut().unwrap();
    stdin.write_all(&batch).unwrap();
    stdin.flush().unwrap();
    let mut accepted = 0;
    for expected in 1..=32 {
        match worker.next() {
            Reply::SnapshotAccepted { request_id } if request_id == expected => accepted += 1,
            Reply::SnapshotBusy { request_id } if request_id == expected => {}
            other => panic!("unexpected snapshot burst reply: {other:?}"),
        }
    }
    assert!(accepted > 0);
    worker.finish();
}

#[cfg(target_os = "linux")]
#[test]
fn worker_exits_after_parent_death_with_capture_requested() {
    use rustix::{
        event::{PollFd, PollFlags, Timespec, poll},
        process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal},
    };
    if let Some(path) = std::env::var_os("GZ_RENDER_PARENT_DEATH_HANDSHAKE") {
        let child = worker_command()
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let mut worker = Worker {
            child,
            replies: None,
            reader: None,
        };
        let mut output = worker.child.stdout.take().unwrap();
        assert!(matches!(
            read_reply(&mut output).unwrap(),
            Some(Reply::Ready {
                version: gz_render_protocol::PROTOCOL_VERSION
            })
        ));
        let stdin = worker.child.stdin.as_mut().unwrap();
        write_request(
            stdin,
            &Request::Snapshot {
                request_id: 1,
                stamp: Stamp {
                    epoch: 1,
                    seconds: 0,
                    nanoseconds: 0,
                },
                origin: [0.0; 3],
                visuals: vec![],
            },
        )
        .unwrap();
        stdin.flush().unwrap();
        assert!(matches!(
            read_reply(&mut output).unwrap(),
            Some(Reply::SnapshotAccepted { request_id: 1 })
        ));
        write_request(stdin, &Request::Capture { request_id: 1 }).unwrap();
        stdin.flush().unwrap();
        let path = std::path::PathBuf::from(path);
        let pending = path.with_extension("pending");
        std::fs::write(&pending, worker.child.id().to_string()).unwrap();
        std::fs::rename(pending, path).unwrap();
        loop {
            thread::park();
        }
    }
    let path = std::env::temp_dir().join(format!("gz-render-parent-death-{}", std::process::id()));
    let child = Command::new(std::env::current_exe().unwrap())
        .args([
            "--exact",
            "worker_exits_after_parent_death_with_capture_requested",
            "--nocapture",
        ])
        .env("GZ_RENDER_PARENT_DEATH_HANDSHAKE", &path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut helper = Worker {
        child,
        replies: None,
        reader: None,
    };
    let deadline = Instant::now() + Duration::from_secs(30);
    let pid = loop {
        if let Ok(value) = std::fs::read_to_string(&path) {
            break value.parse::<i32>().unwrap();
        }
        assert!(
            helper.child.try_wait().unwrap().is_none(),
            "parent helper exited before handshake"
        );
        assert!(
            Instant::now() < deadline,
            "parent helper handshake timed out"
        );
        thread::sleep(Duration::from_millis(5));
    };
    std::fs::remove_file(path).unwrap();
    let pidfd = pidfd_open(Pid::from_raw(pid).unwrap(), PidfdFlags::empty()).unwrap();
    helper.child.kill().unwrap();
    helper.child.wait().unwrap();
    let mut fds = [PollFd::new(&pidfd, PollFlags::IN)];
    let timeout = Timespec {
        tv_sec: 10,
        tv_nsec: 0,
    };
    if poll(&mut fds, Some(&timeout)).unwrap() == 0 {
        let _ = pidfd_send_signal(&pidfd, Signal::KILL);
        panic!("worker remained alive after parent death");
    }
    assert!(fds[0].revents().contains(PollFlags::IN));
}

#[test]
fn canonical_scene_snapshots_render_remove_and_reset() {
    use gz_sim_core::EntityId;
    use gz_sim_scene::{
        Name, PhysicsEngine, VisualMaterial, load_world_with_sdf_step, remove_model,
        reset_loaded_world,
    };
    let xml = r#"<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>
      <model name='robot'><static>true</static><link name='body'>
      <collision name='collision'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>
      <visual name='box'><geometry><box><size>2 2 2</size></box></geometry>
      <material><diffuse>1 0 0 1</diffuse></material></visual>
      </link></model></world></sdf>"#;
    let mut sim = load_world_with_sdf_step(
        xml,
        "render-scene",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let model = sim
        .world()
        .iter_entities()
        .find(|entity| {
            entity
                .get::<Name>()
                .is_some_and(|name| name.0 == "default::robot")
        })
        .unwrap();
    let model_id = model.get::<EntityId>().unwrap().get();
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    worker.send(gz_render_scene::extract(&sim, 1, [0.0; 3]).unwrap());
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 2 });
    match worker.next() {
        Reply::Frame {
            request_id: 2,
            stamp,
            rgba,
        } => {
            assert_eq!(
                stamp,
                Stamp {
                    epoch: 0,
                    seconds: 0,
                    nanoseconds: 0
                }
            );
            let offset = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
        }
        other => panic!("unexpected initial frame: {other:?}"),
    }
    let visual = sim
        .world()
        .iter_entities()
        .find(|entity| {
            entity
                .get::<Name>()
                .is_some_and(|name| name.0 == "default::robot::body::box")
        })
        .unwrap()
        .id();
    sim.world_mut()
        .get_mut::<VisualMaterial>(visual)
        .unwrap()
        .0
        .diffuse = [0.0, 1.0, 0.0, 1.0];
    sim.step_exact(1).unwrap();
    worker.send(gz_render_scene::extract(&sim, 3, [0.0; 3]).unwrap());
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 3 }
    ));
    worker.send(Request::Capture { request_id: 4 });
    match worker.next() {
        Reply::Frame {
            request_id: 4,
            stamp,
            rgba,
        } => {
            assert_eq!(stamp.epoch, 0);
            assert_eq!(stamp.nanoseconds, sim.elapsed().subsec_nanos());
            let offset = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[offset..offset + 4], &[0, 255, 0, 255]);
        }
        other => panic!("unexpected updated frame: {other:?}"),
    }
    sim.step_exact(1).unwrap();
    remove_model(&mut sim, model_id).unwrap();
    worker.send(gz_render_scene::extract(&sim, 5, [0.0; 3]).unwrap());
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 5 }
    ));
    worker.send(Request::Capture { request_id: 6 });
    match worker.next() {
        Reply::Frame {
            request_id: 6,
            stamp,
            rgba,
        } => {
            assert_eq!(stamp.epoch, 0);
            assert_eq!(stamp.nanoseconds, sim.elapsed().subsec_nanos());
            let offset = (32 * 64 + 32) * 4;
            assert_ne!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
            assert_ne!(&rgba[offset..offset + 4], &[0, 255, 0, 255]);
        }
        other => panic!("unexpected removed frame: {other:?}"),
    }
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    worker.send(gz_render_scene::extract(&sim, 7, [0.0; 3]).unwrap());
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 7 }
    ));
    worker.send(Request::Capture { request_id: 8 });
    match worker.next() {
        Reply::Frame {
            request_id: 8,
            stamp,
            rgba,
        } => {
            assert_eq!(
                stamp,
                Stamp {
                    epoch: 1,
                    seconds: 0,
                    nanoseconds: 0
                }
            );
            let offset = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[offset..offset + 4], &[255, 0, 0, 255]);
        }
        other => panic!("unexpected reset frame: {other:?}"),
    }
    worker.finish();
}

#[test]
fn calibrated_snapshot_renders_shifted_pixels_and_rejects_unsupported_projection() {
    use gz_render_protocol::Camera;
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 2,
        seconds: 0,
        nanoseconds: 7_000_000,
    };
    let origin = [1e12; 3];
    let camera = Camera {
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
        translation: origin,
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let visual = Visual {
        id: 1,
        translation: [1e12 + 4.0, 1e12, 1e12],
        rotation: [0.0, 0.0, 0.0, 1.0],
        size: [1.0; 3],
        color: [1.0, 0.0, 0.0],
    };
    worker.send(Request::CalibratedSnapshot {
        request_id: 1,
        stamp,
        origin,
        visuals: vec![visual],
        camera: Box::new(camera),
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 2 });
    match worker.next() {
        Reply::Frame {
            request_id: 2,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            let center = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
            assert_ne!(&rgba[center..center + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    let camera = Camera {
        width: 64,
        height: 64,
        fx: 32.0,
        fy: 32.0,
        cx: 16.0,
        cy: 40.0,
        // Finite skew is supported; retain the correlated invalid-calibration
        // refusal with a finite but unrepresentable shear coefficient.
        skew: 1e300,
        tx: 0.0,
        ty: 0.0,
        near: 0.1,
        far: 10.0,
        translation: origin,
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    worker.send(Request::CalibratedSnapshot {
        request_id: 3,
        stamp,
        origin,
        visuals: vec![],
        camera: Box::new(camera),
    });
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::InvalidSnapshot,
            request_id: Some(3),
            ..
        }
    ));
    worker.send(Request::Capture { request_id: 4 });
    match worker.next() {
        Reply::Frame {
            request_id: 4,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            assert_eq!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    let base = Camera {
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
        translation: origin,
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let mut invalid_dimensions = base.clone();
    invalid_dimensions.width = 4097;
    let mut invalid_pose = base;
    invalid_pose.rotation = [0.0; 4];
    for (request_id, camera) in [(5, invalid_dimensions), (6, invalid_pose)] {
        worker.send(Request::CalibratedSnapshot {
            request_id,
            stamp,
            origin,
            visuals: vec![],
            camera: Box::new(camera),
        });
        assert!(matches!(worker.next(), Reply::Error {
            kind: FailureKind::InvalidSnapshot, request_id: Some(actual), ..
        } if actual == request_id));
    }
    worker.send(Request::Capture { request_id: 7 });
    match worker.next() {
        Reply::Frame {
            request_id: 7,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            assert_eq!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    let clipped_camera = Camera {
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
        far: 3.0,
        translation: origin,
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let visual = Visual {
        id: 1,
        translation: [1e12 + 4.0, 1e12, 1e12],
        rotation: [0.0, 0.0, 0.0, 1.0],
        size: [1.0; 3],
        color: [1.0, 0.0, 0.0],
    };
    worker.send(Request::CalibratedSnapshot {
        request_id: 8,
        stamp,
        origin,
        visuals: vec![visual],
        camera: Box::new(clipped_camera),
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 8 }
    ));
    worker.send(Request::Capture { request_id: 9 });
    match worker.next() {
        Reply::Frame {
            request_id: 9,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            assert_ne!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    worker.finish();
}

#[test]
fn calibrated_camera_renders_canonical_scene_snapshot() {
    use gz_render_protocol::Camera;
    use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
    let xml = r#"<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>
      <model name='robot'><static>true</static><pose>4 0 0 0 0 0</pose><link name='body'>
      <collision name='collision'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>
      <visual name='box'><geometry><box><size>1 1 1</size></box></geometry>
      <material><diffuse>1 0 0 1</diffuse></material></visual>
      </link></model></world></sdf>"#;
    let mut sim = load_world_with_sdf_step(
        xml,
        "camera-scene",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.step_exact(1).unwrap();
    assert!(!sim.elapsed().is_zero());
    let request = gz_render_scene::extract(&sim, 1, [0.0; 3]).unwrap();
    let Request::Snapshot {
        request_id,
        stamp,
        origin,
        visuals,
    } = request
    else {
        panic!("scene extraction did not produce a snapshot");
    };
    assert_eq!(stamp.seconds, sim.elapsed().as_secs());
    assert_eq!(stamp.nanoseconds, sim.elapsed().subsec_nanos());
    let camera = Camera {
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
        translation: [0.0; 3],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    worker.send(Request::CalibratedSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera: Box::new(camera),
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 2 });
    match worker.next() {
        Reply::Frame {
            request_id: 2,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            let shifted = (40 * 64 + 16) * 4;
            let center = (32 * 64 + 32) * 4;
            assert_eq!(&rgba[shifted..shifted + 4], &[255, 0, 0, 255]);
            assert_ne!(&rgba[center..center + 4], &[255, 0, 0, 255]);
        }
        reply => panic!("unexpected reply: {reply:?}"),
    }
    worker.finish();
}

#[cfg(target_os = "linux")]
#[test]
fn exit_guard_admission_refusal_precedes_gpu_initialization() {
    let mut command = Command::new("unshare");
    command
        .args([
            "-Ur",
            "bash",
            "-c",
            "ulimit -u 2; exec \"$1\" \"$PPID\"",
            "fixture",
            env!("CARGO_BIN_EXE_gz-render-worker"),
        ])
        .env("VK_ICD_FILENAMES", "/nonexistent/gz-render-icd.json")
        .stderr(Stdio::piped());
    if let Some(profile) = std::env::var_os("GZ_RENDER_WORKER_PROFILE") {
        command.env("LLVM_PROFILE_FILE", profile);
    }
    // Keep stdin open: the first input thread must remain admitted while the
    // second thread hits its isolated quota, rather than racing with EOF.
    let mut worker = Worker::from_command(command);
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::Startup,
            request_id: None,
            ..
        }
    ));
    assert!(!worker.wait_exit().success());
    let mut stderr = String::new();
    worker
        .child
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut stderr)
        .unwrap();
    assert!(
        stderr.contains("exit deadline thread startup failed"),
        "{stderr}"
    );
    assert!(!stderr.contains("renderer startup failed"));
}

#[cfg(target_os = "linux")]
#[test]
fn lost_reply_peer_does_not_wait_for_a_native_exit_handler() {
    use std::os::unix::process::ExitStatusExt;
    let directory = tempfile::tempdir().unwrap();
    let library = directory.path().join("exit_stall.so");
    let source =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/exit_stall.c");
    let compile = Command::new("cc")
        .args(["-shared", "-fPIC", "-O0", "-Wall", "-Wextra", "-Werror"])
        .arg(source)
        .arg("-o")
        .arg(&library)
        .env_remove("LD_PRELOAD")
        .env_remove("LD_AUDIT")
        .output()
        .unwrap();
    assert!(compile.status.success(), "{compile:?}");
    let marker = directory.path().join("native-exit-entered");
    let mut command = worker_command();
    command
        .env("LD_PRELOAD", &library)
        .env_remove("LD_AUDIT")
        .env("GZ_RENDER_NATIVE_EXIT_MARKER", &marker);
    let mut worker = Worker::from_command(command);
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    drop(worker.replies.take());
    worker.send(Request::Cancel { request_id: 99 });
    worker.reader.take().unwrap().join().unwrap();
    let started = Instant::now();
    worker.send(Request::Cancel { request_id: 100 });
    let status = worker.wait_exit();
    assert_eq!(status.signal(), Some(9));
    assert!(started.elapsed() < Duration::from_secs(10));
    assert_eq!(
        std::fs::read_to_string(marker).unwrap(),
        format!("native_exit_entered pid={}\n", worker.child.id())
    );
}

#[cfg(unix)]
#[test]
fn lost_reply_peer_cannot_block_termination_on_saturated_stderr() {
    use std::{os::fd::OwnedFd, os::unix::net::UnixStream, os::unix::process::ExitStatusExt};
    let (_reader, mut writer) = UnixStream::pair().unwrap();
    let child_stderr: OwnedFd = writer.try_clone().unwrap().into();
    let mut command = worker_command();
    command.stderr(Stdio::from(child_stderr));
    let mut worker = Worker::from_command(command);
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    // This endpoint belongs only to the test and this child. Fill AFTER Ready
    // so startup logging cannot be the blocked operation under observation.
    writer.set_nonblocking(true).unwrap();
    let mut bytes = 0;
    for data in [&[0xA5; 4096][..], &[0xA5][..]] {
        loop {
            match writer.write(data) {
                Ok(count) => {
                    assert!(count > 0);
                    bytes += count;
                    assert!(bytes < 16 * 1024 * 1024, "stderr fixture did not saturate");
                }
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
                Err(error) => panic!("stderr fill failed: {error}"),
            }
        }
    }
    assert!(bytes > 0);
    writer.set_nonblocking(false).unwrap();
    drop(worker.replies.take());
    worker.send(Request::Cancel { request_id: 99 });
    worker.reader.take().unwrap().join().unwrap();
    let started = Instant::now();
    worker.send(Request::Cancel { request_id: 100 });
    let status = worker.wait_exit();
    assert_eq!(status.signal(), Some(9));
    assert!(started.elapsed() < Duration::from_secs(10));
    drop(writer);
}

#[path = "support/depth.rs"]
mod metric_depth;

#[test]
fn metric_depth_survives_invalid_snapshot_and_roundtrips_color_modes() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 2,
        seconds: 0,
        nanoseconds: 1,
    };
    worker.send(metric_depth::snapshot(1, stamp, 3.0));
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 1 });
    let Reply::DepthFrame {
        request_id: 1,
        stamp: actual,
        metres_le,
    } = worker.next()
    else {
        panic!("expected calibrated metric depth");
    };
    assert_eq!(actual, stamp);
    metric_depth::assert_box_depth(&metres_le, 2.5);
    worker.send(metric_depth::snapshot(
        2,
        Stamp {
            nanoseconds: 2,
            ..stamp
        },
        // Too far to render.
        1e300,
    ));
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::InvalidSnapshot,
            request_id: Some(2),
            ..
        }
    ));
    worker.send(Request::Capture { request_id: 2 });
    let Reply::DepthFrame {
        request_id: 2,
        stamp: actual,
        metres_le,
    } = worker.next()
    else {
        panic!("invalid admission changed the committed depth snapshot");
    };
    assert_eq!(actual, stamp);
    metric_depth::assert_box_depth(&metres_le, 2.5);
    let color_stamp = Stamp {
        nanoseconds: 3,
        ..stamp
    };
    let Request::CalibratedDepthSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
    } = metric_depth::snapshot(3, color_stamp, 3.0)
    else {
        unreachable!()
    };
    worker.send(Request::CalibratedSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
    });
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 3 }
    ));
    worker.send(Request::Capture { request_id: 3 });
    let Reply::Frame {
        request_id: 3,
        stamp: actual,
        rgba,
    } = worker.next()
    else {
        panic!("color mode did not return the original frame type");
    };
    assert_eq!(actual, color_stamp);
    assert_eq!(rgba.len(), 64 * 64 * 4);
    let center = (32 * 64 + 32) * 4;
    assert_ne!(&rgba[center..center + 3], &rgba[..3]);
    let next_epoch = Stamp {
        epoch: 3,
        seconds: 0,
        nanoseconds: 0,
    };
    worker.send(metric_depth::snapshot(4, next_epoch, 4.0));
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 4 }
    ));
    worker.send(Request::Capture { request_id: 4 });
    let Reply::DepthFrame {
        request_id: 4,
        stamp: actual,
        metres_le,
    } = worker.next()
    else {
        panic!("depth mode did not resume after color");
    };
    assert_eq!(actual, next_epoch);
    metric_depth::assert_box_depth(&metres_le, 3.5);
    worker.finish();
}

#[test]
fn real_inflight_replacement_retires_the_old_kind_and_then_captures_the_new_kind() {
    for old_depth in [true, false] {
        let mut worker = Worker::start();
        assert!(matches!(
            worker.next(),
            Reply::Ready {
                version: gz_render_protocol::PROTOCOL_VERSION
            }
        ));
        let old_stamp = Stamp {
            epoch: 2,
            seconds: 1,
            nanoseconds: 0,
        };
        let new_stamp = Stamp {
            epoch: 3,
            seconds: 0,
            nanoseconds: 0,
        };
        let make = |depth, id, stamp, x| {
            if depth {
                metric_depth::snapshot(id, stamp, x)
            } else {
                metric_depth::color_snapshot(id, stamp, x)
            }
        };
        worker.send(make(old_depth, 1, old_stamp, 3.0));
        assert!(matches!(
            worker.next(),
            Reply::SnapshotAccepted { request_id: 1 }
        ));
        // Prove the original scene/pipelines can complete a real readback first.
        // Otherwise a replacement could cancel before the first GPU submission.
        worker.send(Request::Capture { request_id: 1 });
        match worker.next() {
            Reply::DepthFrame {
                request_id: 1,
                stamp,
                metres_le,
            } if old_depth => {
                assert_eq!(stamp, old_stamp);
                metric_depth::assert_box_depth(&metres_le, 2.5);
            }
            Reply::Frame {
                request_id: 1,
                stamp,
                rgba,
            } if !old_depth => {
                assert_eq!(stamp, old_stamp);
                assert_eq!(rgba.len(), 64 * 64 * 4);
            }
            other => panic!("original readback did not become ready: {other:?}"),
        }
        let mut batch = Vec::new();
        write_request(&mut batch, &Request::Capture { request_id: 2 }).unwrap();
        write_request(&mut batch, &make(!old_depth, 2, new_stamp, 4.0)).unwrap();
        let stdin = worker.child.stdin.as_mut().unwrap();
        stdin.write_all(&batch).unwrap();
        stdin.flush().unwrap();
        let (mut cancelled, mut old_frame, mut accepted, mut busy) = (false, false, false, false);
        for _ in 0..2 {
            match worker.next() {
                Reply::Cancelled { request_id: 2 } => {
                    assert!(!cancelled);
                    cancelled = true;
                }
                Reply::DepthFrame {
                    request_id: 2,
                    stamp,
                    metres_le,
                } if old_depth => {
                    assert_eq!(stamp, old_stamp);
                    assert!(!old_frame);
                    metric_depth::assert_box_depth(&metres_le, 2.5);
                    old_frame = true;
                }
                Reply::Frame {
                    request_id: 2,
                    stamp,
                    rgba,
                } if !old_depth => {
                    assert_eq!(stamp, old_stamp);
                    assert_eq!(rgba.len(), 64 * 64 * 4);
                    assert!(!old_frame);
                    old_frame = true;
                }
                Reply::SnapshotAccepted { request_id: 2 } => {
                    assert!(!accepted);
                    accepted = true;
                }
                Reply::SnapshotBusy { request_id: 2 } => {
                    assert!(!busy);
                    busy = true;
                }
                other => panic!("unexpected cross-kind replacement reply: {other:?}"),
            }
        }
        assert_ne!(cancelled, old_frame);
        assert_ne!(accepted, busy);
        assert!(!cancelled || accepted);
        if busy {
            let deadline = Instant::now() + Duration::from_secs(10);
            for id in 3..=130 {
                worker.send(make(!old_depth, id, new_stamp, 4.0));
                match worker.next() {
                    Reply::SnapshotAccepted { request_id } if request_id == id => {
                        accepted = true;
                        break;
                    }
                    Reply::SnapshotBusy { request_id }
                        if request_id == id && Instant::now() < deadline =>
                    {
                        thread::sleep(Duration::from_millis(5))
                    }
                    other => panic!("unexpected bounded replacement admission: {other:?}"),
                }
            }
        }
        assert!(accepted, "opposite-kind replacement remained busy");
        worker.send(Request::Capture { request_id: 3 });
        match worker.next() {
            Reply::DepthFrame {
                request_id: 3,
                stamp,
                metres_le,
            } if !old_depth => {
                assert_eq!(stamp, new_stamp);
                metric_depth::assert_box_depth(&metres_le, 3.5);
            }
            Reply::Frame {
                request_id: 3,
                stamp,
                rgba,
            } if old_depth => {
                assert_eq!(stamp, new_stamp);
                assert_eq!(rgba.len(), 64 * 64 * 4);
                let center = (32 * 64 + 32) * 4;
                assert_ne!(&rgba[center..center + 3], &rgba[..3]);
            }
            other => panic!("new kind failed after old capture retirement: {other:?}"),
        }
        worker.finish();
    }
}

fn cylinder_snapshot(request_id: u64, stamp: Stamp) -> Request {
    use gz_render_protocol::{Geometry, ShapeVisual};
    Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin: [1e12, 0.0, 0.0],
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
            translation: [1e12, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
        visuals: vec![
            ShapeVisual {
                id: 1,
                translation: [1e12 + 4.0, 0.0, 0.0],
                rotation: [
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                ],
                geometry: Geometry::Cylinder {
                    radius: 1.0,
                    length: 2.0,
                },
                color: [1.0, 0.0, 0.0],
            },
            ShapeVisual {
                id: 2,
                translation: [1e12 + 7.0, 0.0, 0.0],
                rotation: [0.0, 0.0, 0.0, 1.0],
                geometry: Geometry::Box {
                    size: [0.2, 6.0, 6.0],
                },
                color: [0.0, 0.0, 1.0],
            },
        ],
        lighting: None,
    }
}
#[test]
fn worker_cylinder_snapshots_keep_shared_stamps_atomic_refusal_and_epoch_ordering() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 8,
        seconds: 6,
        nanoseconds: 9,
    };
    worker.send(cylinder_snapshot(1, stamp));
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 1 }
    ));
    worker.send(Request::Capture { request_id: 1 });
    let first = match worker.next() {
        Reply::Frame {
            request_id: 1,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            rgba
        }
        other => panic!("actual cylinder worker reply: {other:?}"),
    };
    let pixel = |image: &[u8], x: usize, y: usize| {
        let offset = (y * 64 + x) * 4;
        [
            image[offset],
            image[offset + 1],
            image[offset + 2],
            image[offset + 3],
        ]
    };
    assert_eq!(first.len(), 64 * 64 * 4);
    assert_eq!(pixel(&first, 32, 32), [255, 0, 0, 255]);
    assert_eq!(
        pixel(&first, 40, 40),
        [0, 0, 255, 255],
        "endcap AABB corner is not a red proxy box"
    );
    for fault in ["duplicate", "negative-radius", "underflow"] {
        let request_id = match fault {
            "duplicate" => 2,
            "negative-radius" => 3,
            _ => 4,
        };
        let mut request = cylinder_snapshot(request_id, stamp);
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            match fault {
                "duplicate" => visuals[1].id = visuals[0].id,
                "negative-radius" => {
                    visuals[0].geometry = gz_render_protocol::Geometry::Cylinder {
                        radius: -1.0,
                        length: 2.0,
                    }
                }
                _ => {
                    visuals[0].geometry = gz_render_protocol::Geometry::Cylinder {
                        radius: 1e-100,
                        length: 2.0,
                    }
                }
            }
        }
        // Finite wire values reach the renderer's atomic semantic preflight.
        worker.send(request);
        assert!(
            matches!(worker.next(), Reply::Error { kind: FailureKind::InvalidSnapshot, request_id: Some(id), .. } if id == request_id)
        );
        worker.send(Request::Capture { request_id });
        match worker.next() {
            Reply::Frame {
                request_id: id,
                stamp: actual,
                rgba,
            } => {
                assert_eq!((id, actual), (request_id, stamp));
                assert_eq!(rgba, first);
            }
            other => panic!("rejected shape changed the committed frame: {other:?}"),
        }
    }
    worker.send(cylinder_snapshot(5, Stamp { epoch: 7, ..stamp }));
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::StaleRequest,
            request_id: Some(5),
            ..
        }
    ));
    let successor = Stamp {
        epoch: 9,
        seconds: 0,
        nanoseconds: 0,
    };
    let mut empty = cylinder_snapshot(6, successor);
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut empty {
        visuals.clear();
    }
    worker.send(empty);
    assert!(matches!(
        worker.next(),
        Reply::SnapshotAccepted { request_id: 6 }
    ));
    worker.send(Request::Capture { request_id: 5 });
    match worker.next() {
        Reply::Frame {
            request_id: 5,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, successor);
            assert_eq!(rgba.len(), first.len());
            assert!(rgba.chunks_exact(4).all(|pixel| pixel == [43, 44, 47, 255]));
        }
        other => panic!("empty successor shape scene: {other:?}"),
    }
    worker.finish();
}

#[test]
fn worker_sphere_snapshot_keeps_mixed_geometry_atomic_refusal_and_epoch_reset() {
    use gz_render_protocol::Geometry;
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    let stamp = Stamp {
        epoch: 8,
        seconds: 6,
        nanoseconds: 9,
    };
    let sphere_request = |request_id, stamp| {
        let mut request = cylinder_snapshot(request_id, stamp);
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[0].geometry = Geometry::Sphere { radius: 1.0 };
            visuals[0].rotation = [0.0, 0.0, 0.0, 1.0];
            let mut cylinder = visuals[0].clone();
            cylinder.id = 3;
            cylinder.translation[1] = 2.0;
            cylinder.geometry = Geometry::Cylinder {
                radius: 0.25,
                length: 1.0,
            };
            cylinder.color = [0.0, 1.0, 0.0];
            visuals.push(cylinder);
        }
        request
    };
    worker.send(sphere_request(1, stamp));
    assert_eq!(worker.next(), Reply::SnapshotAccepted { request_id: 1 });
    worker.send(Request::Capture { request_id: 1 });
    let first = match worker.next() {
        Reply::Frame {
            request_id: 1,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, stamp);
            assert_eq!(rgba.len(), 64 * 64 * 4);
            rgba
        }
        other => panic!("sphere RGB result: {other:?}"),
    };
    let pixel = |x: usize, y: usize| &first[(y * 64 + x) * 4..(y * 64 + x) * 4 + 4];
    assert_eq!(pixel(32, 32), [255, 0, 0, 255]);
    assert_eq!(
        pixel(40, 40),
        [0, 0, 255, 255],
        "sphere silhouette is not an AABB proxy"
    );
    for (index, radius) in [0.0, -1.0, 1e-100, f64::MAX, f64::from(f32::MAX)]
        .into_iter()
        .enumerate()
    {
        let id = index as u64 + 2;
        let mut request = sphere_request(id, stamp);
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[0].geometry = Geometry::Sphere { radius };
        }
        assert!(
            request.wire_valid(),
            "finite semantic faults must reach scene preflight"
        );
        worker.send(request);
        assert!(
            matches!(worker.next(), Reply::Error { kind: FailureKind::InvalidSnapshot, request_id:Some(actual), .. } if actual==id)
        );
        worker.send(Request::Capture { request_id: id });
        match worker.next() {
            Reply::Frame {
                request_id: actual_id,
                stamp: actual_stamp,
                rgba,
            } => {
                assert_eq!((actual_id, actual_stamp), (id, stamp));
                assert_eq!(rgba, first, "invalid radius changed committed frame");
            }
            other => panic!("atomic sphere refusal: {other:?}"),
        }
    }
    let old_id = 7;
    worker.send(sphere_request(old_id, Stamp { epoch: 7, ..stamp }));
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::StaleRequest,
            request_id: Some(7),
            ..
        }
    ));
    let successor = Stamp {
        epoch: 9,
        seconds: 0,
        nanoseconds: 0,
    };
    let mut empty = sphere_request(8, successor);
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut empty {
        visuals.clear();
    }
    worker.send(empty);
    assert_eq!(worker.next(), Reply::SnapshotAccepted { request_id: 8 });
    worker.send(Request::Capture { request_id: 7 });
    match worker.next() {
        Reply::Frame {
            request_id: 7,
            stamp: actual,
            rgba,
        } => {
            assert_eq!(actual, successor);
            assert_eq!(rgba.len(), first.len());
            assert!(rgba.chunks_exact(4).all(|p| p == [43, 44, 47, 255]));
        }
        other => panic!("new epoch did not retire sphere scene: {other:?}"),
    }
    worker.finish();
}

#[path = "private/scalar_resolution.rs"]
mod scalar_resolution;
