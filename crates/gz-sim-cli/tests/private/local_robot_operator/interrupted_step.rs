// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::{TIMEOUT, run_operator, start_server};
use serde_json::Value;
use std::{
    net::{Ipv4Addr, TcpListener, TcpStream},
    path::{Path, PathBuf},
    thread,
};
use tungstenite::{Message, WebSocket};

fn json(frame: &Message) -> Value {
    serde_json::from_str(frame.to_text().unwrap()).unwrap()
}

fn connect(port: u16) -> TcpStream {
    let stream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
    stream.set_read_timeout(Some(TIMEOUT)).unwrap();
    stream.set_write_timeout(Some(TIMEOUT)).unwrap();
    stream
}

fn read_kind(socket: &mut WebSocket<TcpStream>, kind: &str) -> Message {
    loop {
        let frame = socket.read().unwrap();
        if frame.is_text() && json(&frame)["kind"] == kind {
            return frame;
        }
    }
}

#[derive(Clone, Copy)]
enum Cut {
    BeforeDelivery,
    WrongReceiptKind,
    MissingOutcome,
    WrongClock(&'static str, u64),
    RunningReceipt,
    BrokenText,
    Binary,
    AfterCommit,
}

/// The operator sees the real server's initial state. Cut either the outgoing
/// step or its committed reply, so both unknown outcomes are reproducible.
fn interrupt(port: u16, executable: &Path, cut: Cut) {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let proxy_port = listener.local_addr().unwrap().port();
    let proxy = thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        stream.set_read_timeout(Some(TIMEOUT)).unwrap();
        stream.set_write_timeout(Some(TIMEOUT)).unwrap();
        let mut client = tungstenite::accept(stream).unwrap();
        let (mut server, _) =
            tungstenite::client(format!("ws://127.0.0.1:{port}/?operator=1"), connect(port))
                .unwrap();
        let ping = tungstenite::Bytes::from_static(&[1, 2, 3]);
        client.send(Message::Ping(ping.clone())).unwrap();
        assert_eq!(client.read().unwrap(), Message::Pong(ping));
        client.send(read_kind(&mut server, "scene")).unwrap();
        let step = read_kind(&mut client, "operator_step");
        let request = json(&step);
        assert_eq!(request["epoch"], 0);
        assert_eq!(request["tick"], 0);
        let mut accepted = serde_json::json!({"version":1,"kind":"ack","request_id":1,"ok":true,
            "epoch":0,"seconds":0,"nanoseconds":1_000_000,"paused":true,"error":null});
        let invalid = match cut {
            Cut::WrongReceiptKind => Some(
                serde_json::json!({"version":1,"kind":"operator_reply","request_id":1,"accepted":true}),
            ),
            Cut::MissingOutcome => {
                Some(serde_json::json!({"version":1,"kind":"ack","request_id":1,"accepted":true}))
            }
            Cut::WrongClock(field, value) => {
                accepted[field] = value.into();
                Some(accepted)
            }
            Cut::RunningReceipt => {
                accepted["paused"] = false.into();
                Some(accepted)
            }
            Cut::BrokenText => {
                client.send(Message::Text("{".into())).unwrap();
                None
            }
            Cut::Binary => {
                client.send(Message::Binary(vec![42].into())).unwrap();
                None
            }
            _ => None,
        };
        if let Some(invalid) = invalid {
            client
                .send(Message::Text(invalid.to_string().into()))
                .unwrap();
        }
        if matches!(cut, Cut::AfterCommit) {
            server.send(step).unwrap();
            let mut receipt = json(&read_kind(&mut server, "ack"));
            assert_eq!(receipt["request_id"], request["request_id"]);
            assert_eq!(receipt["ok"], true);
            assert_eq!(receipt["nanoseconds"], 1_000_000);
            // A stale receipt must not turn an unknown outcome into a success.
            receipt["request_id"] = Value::from(2);
            client
                .send(Message::Text(receipt.to_string().into()))
                .unwrap();
        }
        if matches!(cut, Cut::AfterCommit) {
            let close = tungstenite::protocol::CloseFrame {
                code: tungstenite::protocol::frame::coding::CloseCode::Away,
                reason: "operator link closing".into(),
            };
            client.close(Some(close.clone())).unwrap();
            assert_eq!(client.read().unwrap(), Message::Close(Some(close)));
        }
    });
    let result = run_operator(executable, proxy_port, &["step", "0", "0"]);
    assert!(!result.status.success());
    assert!(result.stdout.is_empty());
    let message = String::from_utf8(result.stderr).unwrap();
    assert!(message.contains("Command outcome unknown"), "{message}");
    assert!(
        message.contains(&format!("--port {proxy_port} status")),
        "{message}"
    );
    proxy.join().unwrap();
}

fn rotor_paths() -> (PathBuf, PathBuf, PathBuf) {
    match std::env::var_os("GZ_TEST_LOCAL_CPU_INSTALL") {
        Some(path) => {
            let root = PathBuf::from(path);
            (
                root.join("share/gz-sim/upstream_joint_force.sdf"),
                root.join("bin/gz-sim-rs"),
                root.join("bin/gz-sim-control"),
            )
        }
        None => (
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../examples/worlds/upstream_joint_force.sdf"),
            PathBuf::from(env!("CARGO_BIN_EXE_gz-sim-rs")),
            PathBuf::from(env!("CARGO_BIN_EXE_gz-sim-control")),
        ),
    }
}

#[test]
fn installed_rotor_reconciles_a_step_lost_before_delivery_or_after_commit() {
    let (world, server, client) = rotor_paths();
    let (_network, mut process, port) = start_server(&world, &server);
    let command = |args: &[&str], accepted: bool| {
        let result = run_operator(&client, port, args);
        assert_eq!(result.status.success(), accepted, "{args:?}: {result:?}");
        serde_json::from_slice::<Value>(&result.stdout).unwrap()
    };
    let poses = |epoch: u64, tick: u64| {
        let status = command(&["status"], true);
        let scene = &status["scene"];
        assert_eq!(scene["paused"], true);
        assert_eq!(scene["epoch"], epoch);
        assert_eq!(scene["seconds"], 0);
        assert_eq!(scene["nanoseconds"], tick * 1_000_000);
        assert_eq!(scene["visuals"].as_array().unwrap().len(), 3);
        scene["visuals"].clone()
    };
    let initial = poses(0, 0);
    for cut in [
        Cut::BeforeDelivery,
        Cut::WrongReceiptKind,
        Cut::MissingOutcome,
        Cut::WrongClock("epoch", 1),
        Cut::WrongClock("seconds", 1),
        Cut::WrongClock("nanoseconds", 0),
        Cut::RunningReceipt,
        Cut::BrokenText,
        Cut::Binary,
    ] {
        interrupt(port, &client, cut);
        assert_eq!(poses(0, 0), initial);
    }
    interrupt(port, &client, Cut::AfterCommit);
    let first = poses(0, 1);
    assert_ne!(first, initial);
    assert_eq!(command(&["step", "0", "0"], false)["ok"], false);
    assert_eq!(poses(0, 1), first);
    assert_eq!(command(&["step", "0", "1"], true)["ok"], true);
    let second = poses(0, 2);

    assert_eq!(command(&["reset"], true)["epoch"], 1);
    assert_eq!(poses(1, 0), initial);
    assert_eq!(command(&["step", "0", "0"], false)["ok"], false);
    assert_eq!(poses(1, 0), initial);
    for (tick, expected) in [(0, first), (1, second)] {
        assert_eq!(command(&["step", "1", &tick.to_string()], true)["ok"], true);
        assert_eq!(poses(1, tick + 1), expected);
    }
    let pid = rustix::process::Pid::from_child(process.0.as_ref().unwrap());
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).unwrap();
    assert!(process.wait(TIMEOUT).status.success());
}

#[cfg(target_os = "linux")]
#[test]
fn installed_rotor_preserves_the_known_command_outcome_when_receipt_output_fills() {
    use super::Process;
    use std::{
        fs::File,
        process::{Command, Stdio},
    };

    let (world, server, client) = rotor_paths();
    let (_network, mut server, port) = start_server(&world, &server);
    let status = || {
        let result = run_operator(&client, port, &["status"]);
        assert!(result.status.success(), "{result:?}");
        serde_json::from_slice::<Value>(&result.stdout).unwrap()["scene"].clone()
    };
    let initial = status();
    assert_eq!(initial["nanoseconds"], 0);
    let full_output = |arguments: &[&str]| {
        let full = File::options().write(true).open("/dev/full").unwrap();
        let child = Command::new(&client)
            .args(["--port", &port.to_string()])
            .args(arguments)
            .stdout(full)
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let result = Process(Some(child)).wait(TIMEOUT);
        assert_eq!(result.status.code(), Some(1), "{result:?}");
        String::from_utf8(result.stderr).unwrap()
    };
    let step = |outcome: &str| {
        let error = full_output(&["step", "0", "0"]);
        assert!(
            error.contains(&format!("Server {outcome} the command")),
            "{error}"
        );
        assert!(error.contains(&format!("--port {port} status")), "{error}");
    };
    step("accepted");
    let committed = status();
    assert_eq!(committed["epoch"], 0);
    assert_eq!(committed["nanoseconds"], 1_000_000);
    assert_eq!(committed["paused"], true);
    assert_ne!(committed["visuals"], initial["visuals"]);

    step("refused");
    assert!(!full_output(&["status"]).is_empty());
    let retry = status();
    assert_eq!(retry["epoch"], committed["epoch"]);
    assert_eq!(retry["nanoseconds"], committed["nanoseconds"]);
    assert_eq!(retry["visuals"], committed["visuals"]);

    let counted = full_output(&["step", "0", "1", "--count", "3"]);
    assert!(counted.contains("Server accepted the command"), "{counted}");
    assert!(counted.contains("Step 1 of 3 stopped"), "{counted}");
    // A failed receipt sink must stop the sequence after its first committed interval.
    let stopped = status();
    assert_eq!(stopped["epoch"], 0);
    assert_eq!(stopped["nanoseconds"], 2_000_000);
    assert_eq!(stopped["paused"], true);
    let pid = rustix::process::Pid::from_child(server.0.as_ref().unwrap());
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).unwrap();
    assert!(server.wait(TIMEOUT).status.success());
}

#[test]
fn installed_rotor_retries_a_closed_upgrade_before_sending_one_step() {
    use std::io::{BufRead, BufReader};
    let (world, server, client) = rotor_paths();
    let (_network, _process, port) = start_server(&world, &server);
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let proxy_port = listener.local_addr().unwrap().port();
    let proxy = thread::spawn(move || {
        let close_upgrade = || {
            // Close a complete HTTP request before accepting any WebSocket.
            let (first, _) = listener.accept().unwrap();
            first.set_read_timeout(Some(TIMEOUT)).unwrap();
            let mut http = BufReader::new(first);
            let mut line = String::new();
            http.read_line(&mut line).unwrap();
            assert!(line.starts_with("GET /?operator=1&recovery=1 HTTP/1.1"));
            loop {
                line.clear();
                assert!(http.read_line(&mut line).unwrap() > 0);
                if line == "\r\n" {
                    break;
                }
            }
        };
        close_upgrade();

        let (next, _) = listener.accept().unwrap();
        next.set_read_timeout(Some(TIMEOUT)).unwrap();
        next.set_write_timeout(Some(TIMEOUT)).unwrap();
        let mut client = tungstenite::accept(next).unwrap();
        let (mut server, _) =
            tungstenite::client(format!("ws://127.0.0.1:{port}/?operator=1"), connect(port))
                .unwrap();
        let initial = read_kind(&mut server, "scene");
        client.send(initial.clone()).unwrap();
        // Status exits after observing the scene and sends no mutation frame.
        match client.read() {
            Err(tungstenite::Error::Protocol(
                tungstenite::error::ProtocolError::ResetWithoutClosingHandshake,
            )) => {}
            Err(tungstenite::Error::Io(error))
                if matches!(
                    error.kind(),
                    std::io::ErrorKind::ConnectionReset
                        | std::io::ErrorKind::ConnectionAborted
                        | std::io::ErrorKind::UnexpectedEof
                ) => {}
            other => panic!("status did not retire without a command: {other:?}"),
        }
        drop(client);
        // Retain the real server peer while checking a separately refused
        // upgrade before the original single-step command.
        close_upgrade();
        let (next, _) = listener.accept().unwrap();
        next.set_read_timeout(Some(TIMEOUT)).unwrap();
        next.set_write_timeout(Some(TIMEOUT)).unwrap();
        let mut client = tungstenite::accept(next).unwrap();
        client.send(initial).unwrap();
        let step = read_kind(&mut client, "operator_step");
        assert_eq!(json(&step)["tick"], 0);
        server.send(step).unwrap();
        client.send(read_kind(&mut server, "ack")).unwrap();
    });
    let initial = run_operator(&client, proxy_port, &["status"]);
    assert!(initial.status.success(), "{initial:?}");
    let initial: Value = serde_json::from_slice(&initial.stdout).unwrap();
    assert_eq!(initial["scene"]["epoch"], 0);
    assert_eq!(initial["scene"]["nanoseconds"], 0);
    assert_eq!(initial["scene"]["paused"], true);
    let result = run_operator(&client, proxy_port, &["step", "0", "0"]);
    assert!(result.status.success(), "{result:?}");
    let receipt: Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(receipt["ok"], true);
    assert_eq!(receipt["nanoseconds"], 1_000_000);
    proxy.join().unwrap();

    let status = run_operator(&client, port, &["status"]);
    assert!(status.status.success(), "{status:?}");
    let state: Value = serde_json::from_slice(&status.stdout).unwrap();
    assert_eq!(state["scene"]["nanoseconds"], 1_000_000);
    assert_eq!(state["scene"]["paused"], true);
}

#[test]
fn installed_rotor_keeps_an_occupied_operator_seat() {
    let (world, server, client) = rotor_paths();
    let (_network, _process, port) = start_server(&world, &server);
    let (mut owner, _) =
        tungstenite::client(format!("ws://127.0.0.1:{port}/?operator=1"), connect(port)).unwrap();
    assert_eq!(json(&read_kind(&mut owner, "scene"))["nanoseconds"], 0);
    let start = std::time::Instant::now();
    let result = run_operator(&client, port, &["step", "0", "0"]);
    assert!(!result.status.success());
    assert!(result.stdout.is_empty());
    assert!(!String::from_utf8_lossy(&result.stderr).contains("Command outcome unknown"));
    assert!(start.elapsed() < std::time::Duration::from_secs(6));

    // The original client still owns the paused tick and can advance it once.
    let request =
        serde_json::json!({"version":1,"kind":"operator_step","request_id":2,"epoch":0,"tick":0});
    owner
        .send(Message::Text(request.to_string().into()))
        .unwrap();
    let ack = json(&read_kind(&mut owner, "ack"));
    assert_eq!(ack["request_id"], 2);
    assert_eq!(ack["ok"], true);
    assert_eq!(ack["nanoseconds"], 1_000_000);
}
