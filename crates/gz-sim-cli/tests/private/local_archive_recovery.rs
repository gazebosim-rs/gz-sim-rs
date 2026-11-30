// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{ArchiveVisuals, web};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use serde_json::{Value, json};
use std::{
    fs,
    time::{Duration, Instant},
};

fn falling_box() -> [(String, String); 2] {
    const XML: &str = r#"<sdf version="1.12"><world name="default">
       <gravity>0 0 -9.8</gravity>
       <model name="box"><pose>0 0 2 0 0 0</pose><link name="body">
       <inertial><mass>1</mass><inertia><ixx>0.2</ixx><iyy>0.2</iyy><izz>0.2</izz></inertia></inertial>
       <collision name="shell"><geometry><box><size>1 1 1</size></box></geometry></collision>
       <visual name="surface"><geometry><box><size>1 1 1</size></box></geometry></visual>
       </link></model></world></sdf>"#;
    let sdf = sdformat::load_str(XML, "box.sdf", &sdformat::NoResources).unwrap();
    let mut sim = load_world_with_sdf_step(
        XML,
        "box.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
    .unwrap();
    let visuals = ArchiveVisuals::new(&sim).unwrap();
    let initial = visuals.frame(&sim, &sdf, "default", 1).unwrap();
    sim.step_exact(10).unwrap();
    let next = visuals.frame(&sim, &sdf, "default", 2).unwrap();
    let height = |scene: &str| {
        serde_json::from_str::<Value>(scene).unwrap()["visuals"][0]["translation"][2]
            .as_f64()
            .unwrap()
    };
    assert!(height(&next.0) < height(&initial.0));
    [initial, next]
}

#[test]
fn admitted_motion_survives_disk_changes_and_new_players_refuse_incomplete_archives() {
    let frames = falling_box();
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("motion");
    export_archive(&path, Default::default(), frames.clone()).unwrap();
    let now = Instant::now();
    let mut active = playback::Player::open(&path, now).unwrap();
    let first = active.present().unwrap();
    let manifest_path = path.join("manifest.json");
    let stream_path = path.join("frames.jsonl");
    let manifest = fs::read(&manifest_path).unwrap();
    let original = fs::read(&stream_path).unwrap();
    let records: Vec<Value> = std::str::from_utf8(&original)
        .unwrap()
        .lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect();
    for (index, field, value, expected) in [
        (
            0,
            "version",
            json!(9),
            "recording header missing or invalid",
        ),
        (
            3,
            "frames",
            json!(1),
            "recording footer missing or trailing records",
        ),
        (
            2,
            "outcomes",
            json!([{"action":"pause","model_id":3,"ok":true,"request":"","result":""}]),
            "invalid recorded control outcome",
        ),
    ] {
        let mut damaged = records.clone();
        damaged[index][field] = value;
        let bytes: Vec<u8> = damaged
            .iter()
            .flat_map(|row| {
                let mut line = serde_json::to_vec(row).unwrap();
                line.push(b'\n');
                line
            })
            .collect();
        let mut meta: archive::Manifest = serde_json::from_slice(&manifest).unwrap();
        meta.stream_sha256 = archive::digest(&bytes);
        meta.stream_bytes = bytes.len() as u64;
        fs::write(&stream_path, bytes).unwrap();
        fs::write(&manifest_path, serde_json::to_vec(&meta).unwrap()).unwrap();
        assert_eq!(
            playback::Player::open(&path, now)
                .err()
                .unwrap()
                .to_string(),
            expected
        );
    }
    fs::remove_file(&stream_path).unwrap();
    assert!(playback::Player::open(&path, now).is_err());
    let resume = web::Control::decode(
        r#"{"version":1,"kind":"control","request_id":1,"action":"resume"}"#,
        0,
    )
    .unwrap();
    active.control(&resume, now).unwrap();
    active.accept(first.credit);
    assert!(active.advance(now + Duration::from_secs(1)).unwrap());
    let last = active.present().unwrap();
    let displayed: Value = serde_json::from_str(&last.scene).unwrap();
    let simulated: Value = serde_json::from_str(&frames[1].0).unwrap();
    assert_eq!(displayed["visuals"], simulated["visuals"]);
    assert_eq!(displayed["nanoseconds"], simulated["nanoseconds"]);
    fs::write(&stream_path, original).unwrap();
    fs::write(&manifest_path, manifest).unwrap();
    assert!(playback::Player::open(&path, now).is_ok());
}

#[test]
fn finalization_io_failures_do_not_seal_a_partial_motion_capture() {
    let frames = falling_box();
    let temp = tempfile::tempdir().unwrap();
    for failure in ["missing stream", "pending occupied", "manifest occupied"] {
        let path = temp.path().join(failure);
        let mut writer = writer::Recorder::start(&path, None).unwrap();
        for (scene, catalog) in &frames {
            writer
                .submit_offline(scene.clone(), catalog.clone())
                .unwrap();
        }
        let manifest = path.join("manifest.json");
        match failure {
            "missing stream" => fs::remove_file(path.join("frames.jsonl")).unwrap(),
            "pending occupied" => fs::create_dir(path.join("manifest.pending")).unwrap(),
            _ => fs::create_dir(&manifest).unwrap(),
        }
        assert!(writer.finish().is_err(), "{failure}");
        assert!(!manifest.is_file());
        assert!(playback::Player::open(&path, Instant::now()).is_err());
    }
    let path = temp.path().join("fresh");
    export_archive(&path, Default::default(), frames).unwrap();
    assert_eq!(archive::Archive::open(&path).unwrap().stamps.len(), 2);
}

#[test]
fn rejected_capture_cuts_do_not_replace_the_last_measured_frame() {
    use crate::web::{lifecycle::Catalog, snapshot::Scene};
    let [(first_scene, first_catalog), (last_scene, last_catalog)] = falling_box();
    let first = Scene::decode(&first_scene, |_| false).unwrap();
    let last = Scene::decode(&last_scene, |_| false).unwrap();
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("cuts");
    assert!(Capture::start(&path, None, &first, &last_catalog).is_err());
    assert!(!path.exists());
    let mut capture = Capture::start(&path, None, &first, &first_catalog).unwrap();
    let outcome = world_outcome(&web::Action::Pause, String::new(), String::new(), false);
    assert!(
        capture
            .record(&last, &last_catalog, vec![outcome; 9])
            .is_err()
    );
    assert!(capture.record(&last, &first_catalog, vec![]).is_err());
    capture
        .finish(&last, &Catalog::decode(&last_catalog, &last).unwrap())
        .unwrap();
    let archive = archive::Archive::open(&path).unwrap();
    assert_eq!(archive.stamps.len(), 2);
    assert_eq!(archive.stamps[1].sequence, last.sequence());
    assert!(archive.frame(1).unwrap().outcomes.is_empty());
}

#[test]
fn paused_replay_heartbeats_and_reconnection_preserve_the_recorded_fall() {
    use std::{
        net::{Ipv4Addr, TcpListener, TcpStream},
        sync::atomic::{AtomicBool, Ordering},
        thread,
    };
    use tungstenite::{Message, WebSocket};

    fn tuple(socket: &mut WebSocket<TcpStream>, last: &str) -> [Value; 4] {
        let values = std::array::from_fn(|_| {
            let Message::Text(text) = socket.read().unwrap() else {
                panic!("expected playback text frame")
            };
            serde_json::from_str::<Value>(&text).unwrap()
        });
        for (value, kind) in
            values
                .iter()
                .zip(["scene", "lifecycle_catalog", "replay_status", last])
        {
            assert_eq!(value["kind"], kind);
        }
        assert_eq!(values[0]["sequence"], values[1]["scene_sequence"]);
        assert_eq!(values[0]["sequence"], values[2]["scene_sequence"]);
        values
    }
    fn send(socket: &mut WebSocket<TcpStream>, frame: Value) {
        socket
            .send(Message::Text(frame.to_string().into()))
            .unwrap();
    }

    let frames = falling_box();
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("socket");
    export_archive(&path, Default::default(), frames.clone()).unwrap();
    let mut player = playback::Player::open(&path, Instant::now()).unwrap();
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let addr = listener.local_addr().unwrap();
    let stop = AtomicBool::new(false);
    thread::scope(|scope| {
        // Signal the serving thread even if a socket assertion unwinds.
        struct Stop<'a>(&'a AtomicBool);
        impl Drop for Stop<'_> {
            fn drop(&mut self) {
                self.0.store(true, Ordering::Release);
            }
        }
        scope.spawn(|| endpoint::serve(listener, &stop, &mut player).unwrap());
        let _stop = Stop(&stop);
        let connect = || {
            let stream = TcpStream::connect(addr).unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(4)))
                .unwrap();
            tungstenite::client(
                format!("ws://{addr}/?replay=1&lifecycle=1&lifecycle_credit=1"),
                stream,
            )
            .unwrap()
            .0
        };
        let mut socket = connect();
        let first = tuple(&mut socket, "publication_credit");
        send(
            &mut socket,
            json!({"version":1,"kind":"publication_ready","token":first[3]["token"]}),
        );
        let beat = tuple(&mut socket, "publication_credit");
        assert_eq!(beat[2]["recorded_sequence"], first[2]["recorded_sequence"]);
        assert_eq!(beat[0]["visuals"], first[0]["visuals"]);
        assert!(beat[0]["sequence"].as_u64() > first[0]["sequence"].as_u64());
        send(
            &mut socket,
            json!({"version":1,"kind":"lifecycle","request_id":1,"action":"get_state"}),
        );
        assert!(socket.read().is_err());
        let mut socket = connect();
        let current = tuple(&mut socket, "publication_credit");
        assert_eq!(current[0]["visuals"], first[0]["visuals"]);
        send(
            &mut socket,
            json!({"version":1,"kind":"control","request_id":1,"action":"resume"}),
        );
        assert_eq!(tuple(&mut socket, "ack")[3]["ok"], true);
        send(
            &mut socket,
            json!({"version":1,"kind":"publication_ready","token":current[3]["token"]}),
        );
        // A Resume refresh can again publish the first frame before its physical delay expires.
        let mut next = tuple(&mut socket, "publication_credit");
        if next[2]["frame"] == 1 {
            send(
                &mut socket,
                json!({"version":1,"kind":"publication_ready","token":next[3]["token"]}),
            );
            next = tuple(&mut socket, "publication_credit");
        }
        assert_eq!(next[2]["frame"], 2);
        assert_eq!(next[2]["finished"], true);
        let last: Value = serde_json::from_str(&frames[1].0).unwrap();
        assert_eq!(next[0]["nanoseconds"], last["nanoseconds"]);
        assert_eq!(next[0]["visuals"], last["visuals"]);
    });
}
