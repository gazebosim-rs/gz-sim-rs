// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn heartbeats_and_clean_disconnect_preserve_the_parked_scene_and_operator_offer() {
    use tungstenite::protocol::{CloseFrame, frame::coding::CloseCode};

    let server = Server::start(true);
    let mut viewer = server.connect("");
    let initial = read(&mut viewer);
    let (mut operator, offer) = server.operator();
    let mut expected = initial.clone();
    expected["sequence"] = json!(initial["sequence"].as_u64().unwrap() + 1);
    assert_eq!(read(&mut viewer), expected);
    assert_eq!(read(&mut operator), offer);
    for peer in [&mut viewer, &mut operator] {
        let payload = vec![2, 7, 1, 8];
        peer.send(Message::Ping(payload.clone().into())).unwrap();
        assert_eq!(peer.read().unwrap(), Message::Pong(payload.into()));
        let close = CloseFrame {
            code: CloseCode::Away,
            reason: "reconnecting to the paused world".into(),
        };
        peer.close(Some(close.clone())).unwrap();
        assert_eq!(peer.read().unwrap(), Message::Close(Some(close)));
    }
    let (mut fresh, current) = server.operator();
    assert_eq!(current, offer);
    assert_eq!(post(&mut fresh, request(&current, 1))["accepted"], true);
    server.finish(true);
}
