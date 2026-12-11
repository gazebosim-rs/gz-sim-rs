// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Counted CLI commands traverse the ordinary executable and maintained operator socket.
use super::{SDF, TIMEOUT, operator, run_operator, start, start_server_with_engine};
use serde_json::{Value, json};
use std::{
    net::{Ipv4Addr, TcpListener, TcpStream},
    path::Path,
    thread,
};
use tungstenite::{Message, WebSocket};

fn receipts(output: &[u8]) -> Vec<Value> {
    std::str::from_utf8(output)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect()
}

fn counted(port: u16, epoch: u64, tick: u64, count: u32, accepted: bool) -> Vec<Value> {
    let result = run_operator(
        Path::new(env!("CARGO_BIN_EXE_gz-sim-control")),
        port,
        &[
            "step",
            &epoch.to_string(),
            &tick.to_string(),
            "--count",
            &count.to_string(),
        ],
    );
    assert_eq!(result.status.success(), accepted, "{result:?}");
    receipts(&result.stdout)
}

fn check_receipts(replies: &[Value], epoch: u64, tick: u64, count: u32) {
    assert_eq!(replies.len(), count as usize);
    for (index, reply) in replies.iter().enumerate() {
        let elapsed = std::time::Duration::from_millis(tick + index as u64 + 1);
        assert_eq!(reply["version"], 1);
        assert_eq!(reply["kind"], "ack");
        assert_eq!(reply["request_id"], index as u64 + 1);
        assert_eq!(reply["ok"], true);
        assert_eq!(reply["epoch"], epoch);
        assert_eq!(reply["seconds"], elapsed.as_secs());
        assert_eq!(reply["nanoseconds"], elapsed.subsec_nanos());
        assert_eq!(reply["paused"], true);
    }
}

#[test]
fn counted_steps_match_independent_physics_and_remain_checked_across_reset() {
    use gz_sim_scene::{EntityKind, Name, PhysicsEngine, WorldPose, load_world_with_sdf_step};
    use std::collections::BTreeMap;
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(SDF);
    let xml = std::fs::read_to_string(&path).unwrap();
    let mut reference = load_world_with_sdf_step(
        &xml,
        SDF,
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
    .unwrap();
    let (_network, _process, port) = start(&path);
    let initial = operator(port, &["status"], true)["scene"].clone();
    check_receipts(&counted(port, 0, 0, 3, true), 0, 0, 3);
    reference.step_exact(3).unwrap();
    let scene = operator(port, &["status"], true)["scene"].clone();
    let poses: BTreeMap<_, _> = reference
        .world_mut()
        .query::<(&Name, &WorldPose, &EntityKind)>()
        .iter(reference.world())
        .filter(|(_, _, kind)| **kind == EntityKind::Visual)
        .map(|(name, pose, _)| (name.0.clone(), *pose))
        .collect();
    let visuals = scene["visuals"].as_array().unwrap();
    assert_eq!(visuals.len(), poses.len());
    for visual in visuals {
        let pose = &poses[visual["name"].as_str().unwrap()];
        assert_eq!(visual["translation"], json!(pose.translation));
        assert_eq!(visual["rotation"], json!(pose.rotation));
    }
    assert_ne!(scene["visuals"], initial["visuals"]);
    for (epoch, tick) in [(0, 0), (1, 3)] {
        let denied = counted(port, epoch, tick, 3, false);
        assert_eq!(denied.len(), 1);
        assert_eq!(denied[0]["ok"], false);
        assert_eq!(denied[0]["nanoseconds"], 3_000_000);
        assert_eq!(
            operator(port, &["status"], true)["scene"]["visuals"],
            scene["visuals"]
        );
    }
    assert_eq!(operator(port, &["reset"], true)["epoch"], 1);
    assert_eq!(
        operator(port, &["status"], true)["scene"]["visuals"],
        initial["visuals"]
    );
    assert_eq!(counted(port, 0, 0, 3, false)[0]["epoch"], 1);
    check_receipts(&counted(port, 1, 0, 3, true), 1, 0, 3);
    assert_eq!(
        operator(port, &["status"], true)["scene"]["visuals"],
        scene["visuals"]
    );
}

#[test]
fn counted_steps_use_the_rapier_m8_server_without_changing_the_wire_contract() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/m8_diff_drive.sdf");
    let executable = Path::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    let (_network, _process, port) = start_server_with_engine(&path, executable, "rapier");
    check_receipts(&counted(port, 0, 0, 4, true), 0, 0, 4);
    let state = operator(port, &["status"], true)["scene"].clone();
    assert_eq!(state["epoch"], 0);
    assert_eq!(state["nanoseconds"], 4_000_000);
    assert_eq!(state["paused"], true);
    assert!(!state["visuals"].as_array().unwrap().is_empty());
    assert_eq!(operator(port, &["reset"], true)["epoch"], 1);
    check_receipts(&counted(port, 1, 0, 2, true), 1, 0, 2);
}

#[derive(Clone, Copy, Debug)]
enum Cut {
    Refused,
    BeforeDelivery,
    AfterCommit,
    WrongEpoch,
    WrongTime,
    Running,
    WrongVersion,
    MissingOutcome,
    StaleThenValid,
}

fn read(socket: &mut WebSocket<TcpStream>, kind: &str) -> Value {
    loop {
        if let Message::Text(text) = socket.read().unwrap() {
            let message: Value = serde_json::from_str(&text).unwrap();
            if message["kind"] == kind {
                return message;
            }
        }
    }
}

fn send(socket: &mut WebSocket<TcpStream>, value: &Value) {
    socket
        .send(Message::Text(value.to_string().into()))
        .unwrap();
}

fn second_receipt_cut(port: u16, epoch: u64, cut: Cut) -> std::process::Output {
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let proxy_port = listener.local_addr().unwrap().port();
    let proxy = thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        stream.set_read_timeout(Some(TIMEOUT)).unwrap();
        stream.set_write_timeout(Some(TIMEOUT)).unwrap();
        let mut client = tungstenite::accept(stream).unwrap();
        let upstream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
        upstream.set_read_timeout(Some(TIMEOUT)).unwrap();
        upstream.set_write_timeout(Some(TIMEOUT)).unwrap();
        let (mut server, _) =
            tungstenite::client(format!("ws://127.0.0.1:{port}/?operator=1"), upstream).unwrap();
        send(&mut client, &read(&mut server, "scene"));
        let mut first = None;
        for id in 1..=3 {
            let mut request = read(&mut client, "operator_step");
            assert_eq!(
                request,
                json!({"version":1,"kind":"operator_step","request_id":id,"epoch":epoch,"tick":id-1})
            );
            if id == 2 && matches!(cut, Cut::BeforeDelivery) {
                return;
            }
            if id == 2 && matches!(cut, Cut::Refused) {
                request["tick"] = 0.into();
            }
            send(&mut server, &request);
            let mut ack = read(&mut server, "ack");
            assert_eq!(ack["request_id"], id);
            assert_eq!(ack["ok"], !(id == 2 && matches!(cut, Cut::Refused)));
            if id == 1 {
                first = Some(ack.clone());
            } else if id == 2 {
                match cut {
                    Cut::AfterCommit => return,
                    Cut::WrongEpoch => ack["epoch"] = (epoch + 1).into(),
                    Cut::WrongTime => ack["nanoseconds"] = 1_000_000.into(),
                    Cut::Running => ack["paused"] = false.into(),
                    Cut::WrongVersion => ack["version"] = 2.into(),
                    Cut::MissingOutcome => {
                        ack.as_object_mut().unwrap().remove("ok");
                    }
                    Cut::StaleThenValid => send(&mut client, first.as_ref().unwrap()),
                    _ => {}
                }
            }
            send(&mut client, &ack);
            if id == 2 && !matches!(cut, Cut::StaleThenValid) {
                // A refused or unverified second receipt must not admit a third request.
                assert!(!matches!(client.read(), Ok(Message::Text(_))));
                return;
            }
        }
        assert!(!matches!(client.read(), Ok(Message::Text(_))));
    });
    let result = run_operator(
        Path::new(env!("CARGO_BIN_EXE_gz-sim-control")),
        proxy_port,
        &["step", &epoch.to_string(), "0", "--count", "3"],
    );
    proxy.join().unwrap();
    result
}

#[test]
fn counted_steps_stop_on_partial_refusal_or_unknown_outcome_and_never_replay() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(SDF);
    let (_network, _process, port) = start(&path);
    for (epoch, cut) in [
        Cut::Refused,
        Cut::BeforeDelivery,
        Cut::AfterCommit,
        Cut::WrongEpoch,
        Cut::WrongTime,
        Cut::Running,
        Cut::WrongVersion,
        Cut::MissingOutcome,
        Cut::StaleThenValid,
    ]
    .into_iter()
    .enumerate()
    {
        let epoch = epoch as u64;
        let result = second_receipt_cut(port, epoch, cut);
        let replies = receipts(&result.stdout);
        let success = matches!(cut, Cut::StaleThenValid);
        assert_eq!(result.status.success(), success, "{cut:?}: {result:?}");
        if success {
            check_receipts(&replies, epoch, 0, 3);
        } else {
            check_receipts(&replies[..1], epoch, 0, 1);
            let error = String::from_utf8(result.stderr).unwrap();
            assert!(error.contains("Step 2 of 3 stopped"), "{cut:?}: {error}");
            if matches!(cut, Cut::Refused) {
                assert_eq!(replies.len(), 2);
                assert_eq!(replies[1]["ok"], false);
                assert!(!error.contains("Command outcome unknown"));
            } else {
                assert_eq!(replies.len(), 1);
                assert!(
                    error.contains("Command outcome unknown"),
                    "{cut:?}: {error}"
                );
            }
        }
        let committed = match cut {
            Cut::BeforeDelivery | Cut::Refused => 1,
            Cut::StaleThenValid => 3,
            _ => 2,
        };
        let state = operator(port, &["status"], true)["scene"].clone();
        assert_eq!(state["epoch"], epoch);
        assert_eq!(state["nanoseconds"], committed * 1_000_000);
        assert_eq!(state["paused"], true);
        assert_eq!(counted(port, epoch, 0, 3, false)[0]["ok"], false);
        check_receipts(
            &counted(port, epoch, committed, 1, true),
            epoch,
            committed,
            1,
        );
        assert_eq!(operator(port, &["reset"], true)["epoch"], epoch + 1);
    }
}

#[test]
fn invalid_step_count_and_overflow_fail_before_contacting_a_server() {
    let executable = Path::new(env!("CARGO_BIN_EXE_gz-sim-control"));
    for (tick, count, expected) in [
        ("0", "0", "invalid value"),
        ("0", "10001", "invalid value"),
        ("18446744073709551615", "1", "step range exceeds"),
        ("18446744073709541616", "10000", "step range exceeds"),
    ] {
        let result = run_operator(executable, 0, &["step", "0", tick, "--count", count]);
        assert!(!result.status.success());
        assert!(result.stdout.is_empty());
        let error = String::from_utf8(result.stderr).unwrap();
        assert!(error.contains(expected), "{error}");
        assert!(!error.contains("Command outcome unknown"), "{error}");
    }
}
