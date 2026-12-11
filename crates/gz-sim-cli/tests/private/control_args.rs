// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn step_count_preserves_single_step_and_accepts_only_the_bounded_range() {
    for (suffix, expected) in [(None, 1), (Some("1"), 1), (Some("10000"), 10_000)] {
        let mut args = vec!["gz-sim-control", "--port", "19014", "step", "7", "999"];
        if let Some(count) = suffix {
            args.extend(["--count", count]);
        }
        let parsed = Args::try_parse_from(args).unwrap();
        assert!(
            matches!(parsed.command, Command::Step { epoch: 7, tick: 999, count } if count == expected)
        );
    }
    for count in ["0", "10001", "-1", "18446744073709551615", "no", ""] {
        assert!(
            Args::try_parse_from([
                "gz-sim-control",
                "--port",
                "19014",
                "step",
                "0",
                "0",
                "--count",
                count,
            ])
            .is_err(),
            "accepted count {count:?}"
        );
    }
    assert!(
        Args::try_parse_from(["gz-sim-control", "--port", "19014", "play", "--count", "2",])
            .is_err()
    );
}

#[test]
fn the_complete_step_range_must_fit_before_any_connection() {
    assert!(validate_step_range(u64::MAX - 1, 1).is_ok());
    assert!(validate_step_range(u64::MAX - 10_000, 10_000).is_ok());
    assert!(validate_step_range(u64::MAX, 1).is_err());
    assert!(validate_step_range(u64::MAX - 9_999, 10_000).is_err());
}

#[test]
fn expired_operation_deadline_does_not_send_another_step() {
    use std::{net::TcpListener, thread};
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let addr = listener.local_addr().unwrap();
    let peer = thread::spawn(move || {
        let (stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(3)))
            .unwrap();
        let mut socket = tungstenite::accept(stream).unwrap();
        assert!(!matches!(socket.read(), Ok(Message::Text(_))));
    });
    let (mut ws, _) =
        tungstenite::client(format!("ws://{addr}/"), TcpStream::connect(addr).unwrap()).unwrap();
    let request = json!({"version":1,"kind":"operator_step","request_id":2,"epoch":0,"tick":1});
    assert!(send_and_receive(&mut ws, &request, Instant::now()).is_err());
    drop(ws);
    peer.join().unwrap();
}
