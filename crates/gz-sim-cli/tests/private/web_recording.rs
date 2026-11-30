// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Current-delivery capture through real native Rapier and the maintained socket.
use super::*;

#[test]
fn real_native_browser_mutations_motion_reset_and_raw_outcomes_are_recorded_before_coalescing() {
    let mut fixture = Fixture::new(true);
    assert!(fixture.bridge.recording.is_none());
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("capture");
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    fixture.address = listener.local_addr().unwrap();
    let bridge = Bridge::with_recording_options(
        fixture.server.simulation(),
        "default",
        listener,
        Some(&fixture.sdf),
        Some(&path),
        None,
    )
    .unwrap();
    drop(std::mem::replace(&mut fixture.bridge, bridge));
    let mut socket = fixture.connect("/?lifecycle=1");
    let (initial, catalog) = fixture.bootstrap(&mut socket);
    let world = initial["world_id"].as_u64().unwrap();
    let dynamic_visual = catalog["models"]
        .as_array()
        .unwrap()
        .iter()
        .find(|model| model["name"] == "default::box")
        .unwrap()["visual_ids"][0]
        .as_u64()
        .unwrap();
    let initial_position = initial["visuals"]
        .as_array()
        .unwrap()
        .iter()
        .find(|visual| visual["id"] == dynamic_visual)
        .unwrap()["translation"]
        .clone();
    let (_, _, added) = fixture.command(
        &mut socket,
        spawn(1, world, 0, template(&catalog, "box"), [4.0, 1.0, 3.0]),
    );
    assert_eq!(added["ok"], true);
    let id = added["model_id"].as_u64().unwrap();
    let (_, _, removed) = fixture.command(&mut socket, target(2, world, 0, "remove", id));
    assert_eq!(removed["ok"], true);
    let (moving, _, resumed) = fixture.command(
        &mut socket,
        json!({"version":1,"kind":"control","request_id":3,"action":"resume"}),
    );
    assert_eq!(resumed["ok"], true);
    assert_eq!(moving["nanoseconds"], 5_000_000);
    let moving_visual = moving["visuals"]
        .as_array()
        .unwrap()
        .iter()
        .find(|visual| visual["id"] == dynamic_visual)
        .unwrap();
    assert_eq!(moving_visual["id"], dynamic_visual);
    assert!(
        moving_visual["translation"][2].as_f64().unwrap() < initial_position[2].as_f64().unwrap(),
        "the same native dynamic body must fall during the recorded advancing tick"
    );
    let (_, _, paused) = fixture.command(
        &mut socket,
        json!({"version":1,"kind":"control","request_id":4,"action":"pause"}),
    );
    assert_eq!(paused["ok"], true);
    let (_, _, reset) = fixture.command(
        &mut socket,
        json!({"version":1,"kind":"control","request_id":5,"action":"reset"}),
    );
    assert_eq!(reset["ok"], true);
    fixture
        .bridge
        .finish_recording(fixture.server.simulation(), "default")
        .unwrap();
    let frames = super::super::recording::admitted_frames(&path).unwrap();
    assert_eq!(frames.len(), 6);
    assert_eq!(frames[0]["scene"]["epoch"], 0);
    assert_eq!(frames[0]["scene"]["nanoseconds"], 0);
    assert_eq!(frames[1]["outcomes"][0]["action"], "spawn");
    assert_eq!(frames[1]["outcomes"][0]["model_id"], id);
    assert_eq!(frames[2]["outcomes"][0]["action"], "remove");
    assert_eq!(
        frames[1]["scene"]["nanoseconds"],
        frames[2]["scene"]["nanoseconds"]
    );
    assert_eq!(frames[3]["scene"], moving);
    assert_eq!(frames[5]["scene"]["epoch"], 1);
    assert_eq!(frames[5]["scene"]["nanoseconds"], 0);
    let initial_ids: Vec<_> = initial["visuals"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v["id"].clone())
        .collect();
    let final_ids: Vec<_> = frames[5]["scene"]["visuals"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v["id"].clone())
        .collect();
    assert_eq!(initial_ids, final_ids);
    for (frame, action) in frames[1..]
        .iter()
        .zip(["spawn", "remove", "resume", "pause", "reset"])
    {
        let outcome = &frame["outcomes"][0];
        assert_eq!(outcome["ok"], true);
        let request: Value = serde_json::from_str(outcome["request"].as_str().unwrap()).unwrap();
        assert_eq!(request["action"], action);
        let result: Value = serde_json::from_str(outcome["result"].as_str().unwrap()).unwrap();
        assert_eq!(result["ok"], true);
    }
    assert!(fixture.bridge.recording.is_none());
    socket.close(None).unwrap();
    drop(socket);
}

#[test]
fn public_recording_constructor_preserves_native_state_and_refuses_existing_output() {
    let fixture = Fixture::new(true);
    let before = native(fixture.server.simulation());
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("capture");
    let mut bridge = Bridge::new_recording(
        fixture.server.simulation(),
        "default",
        0,
        &fixture.sdf,
        &path,
    )
    .unwrap();
    bridge
        .finish_recording(fixture.server.simulation(), "default")
        .unwrap();
    drop(bridge);
    let frames = super::super::recording::admitted_frames(&path).unwrap();
    assert_eq!(frames.len(), 1);
    assert_eq!(frames[0]["scene"]["epoch"], 0);
    assert_eq!(frames[0]["scene"]["seconds"], 0);
    assert_eq!(frames[0]["scene"]["nanoseconds"], 0);
    assert_eq!(native(fixture.server.simulation()), before);
    assert!(
        Bridge::new_recording(
            fixture.server.simulation(),
            "default",
            0,
            &fixture.sdf,
            &path,
        )
        .is_err()
    );
    assert_eq!(native(fixture.server.simulation()), before);
    assert_eq!(
        super::super::recording::admitted_frames(&path).unwrap(),
        frames
    );
}

#[test]
fn a_failed_final_snapshot_or_catalog_never_seals_an_earlier_cut() {
    for condition in ["sequence", "world", "model"] {
        let fixture = Fixture::new(true);
        let tmp = tempfile::tempdir().unwrap();
        let path = tmp.path().join("unsealed");
        let mut sim = fixture.server.into_simulation();
        let mut bridge = Bridge::new_recording(&sim, "default", 0, &fixture.sdf, &path).unwrap();
        if condition == "sequence" {
            bridge.sequence = u64::MAX;
            bridge.connected.store(1, Ordering::Release);
            assert!(bridge.publish(&sim, "default", Vec::new()).is_err());
        }
        if condition == "model" {
            let model = sim
                .world()
                .iter_entities()
                .find(|entity| {
                    entity.get::<gz_sim_scene::EntityKind>()
                        == Some(&gz_sim_scene::EntityKind::Model)
                })
                .unwrap()
                .id();
            sim.world_mut()
                .entity_mut(model)
                .remove::<gz_sim_scene::Name>();
        }
        let world = if condition == "world" {
            "x".repeat(257)
        } else {
            "default".into()
        };
        assert!(
            bridge.finish_recording(&sim, &world).is_err(),
            "{condition}"
        );
        assert!(
            super::super::recording::admitted_frames(&path).is_err(),
            "{condition}"
        );
    }
}

#[test]
fn failed_preflight_keeps_the_spawn_queued_and_its_publication_replayable() {
    let mut fixture = Fixture::new(true);
    let directory = tempfile::tempdir().unwrap();
    let archive = directory.path().join("retry");
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    fixture.address = listener.local_addr().unwrap();
    fixture.bridge = Bridge::with_recording_options(
        fixture.server.simulation(),
        "default",
        listener,
        Some(&fixture.sdf),
        Some(&archive),
        None,
    )
    .unwrap();

    let mut socket = fixture.connect("/?lifecycle=1");
    let (initial, catalog) = fixture.bootstrap(&mut socket);
    let first_id = next_entity_id(fixture.server.simulation().world()).unwrap();
    let edit = spawn(
        1,
        initial["world_id"].as_u64().unwrap(),
        0,
        template(&catalog, "box"),
        [2.0, 1.0, 3.0],
    );
    socket.send(Message::Text(edit.to_string().into())).unwrap();
    wait("spawn did not reach live bridge", || {
        assert!(fixture.bridge.controls(&mut fixture.server).is_empty());
        !fixture
            .bridge
            .lifecycle
            .as_ref()
            .unwrap()
            .pending
            .is_empty()
    });
    let invalid_name = "x".repeat(257);
    assert!(
        fixture
            .bridge
            .apply_lifecycle(&mut fixture.server, &invalid_name)
            .is_err()
    );
    assert_eq!(
        first_id,
        next_entity_id(fixture.server.simulation().world()).unwrap()
    );
    fixture
        .bridge
        .apply_lifecycle(&mut fixture.server, "default")
        .unwrap();
    assert_eq!(
        model_state(fixture.server.simulation(), first_id)
            .unwrap()
            .translation,
        [2.0, 1.0, 3.0]
    );

    let last_sequence = fixture.bridge.sequence;
    assert!(
        fixture
            .bridge
            .publish(fixture.server.simulation(), &invalid_name, vec![])
            .is_err()
    );
    assert_eq!(fixture.bridge.sequence, last_sequence);
    fixture
        .bridge
        .publish(fixture.server.simulation(), "default", vec![])
        .unwrap();
    let (scene, catalog) = fixture.bootstrap(&mut socket);
    let ack = read(&mut socket);
    assert_eq!(ack["model_id"], first_id);
    assert_eq!(ack["scene_sequence"], scene["sequence"]);
    assert_eq!(catalog["scene_sequence"], last_sequence + 1);
    assert_eq!(ack["ok"], true);

    assert!(
        fixture
            .bridge
            .finish_recording(fixture.server.simulation(), &invalid_name)
            .is_err()
    );
    assert!(!archive.join("manifest.json").exists());
    fixture
        .bridge
        .finish_recording(fixture.server.simulation(), "default")
        .unwrap();
    let frames = recording::admitted_frames(&archive).unwrap();
    let last = frames.last().unwrap();
    assert_eq!(last["scene"]["visuals"], scene["visuals"]);
    let outcomes = last["outcomes"].as_array().unwrap();
    assert_eq!(outcomes.len(), 1);
    assert_eq!(outcomes[0]["model_id"], first_id);
    assert_eq!(
        serde_json::from_str::<Value>(outcomes[0]["result"].as_str().unwrap()).unwrap(),
        ack
    );
}

#[test]
fn recording_admission_errors_leave_the_output_and_existing_listener_usable() {
    let fixture = Fixture::new(true);
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("capture");
    for (world, sdf) in [("default", None), ("wrong-world", Some(&fixture.sdf))] {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        assert!(
            Bridge::with_recording_options(
                fixture.server.simulation(),
                world,
                listener,
                sdf,
                Some(&path),
                None
            )
            .is_err()
        );
        assert!(!path.exists());
    }
    let reserved = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let port = reserved.local_addr().unwrap().port();
    assert_eq!(
        Bridge::new_recording(
            fixture.server.simulation(),
            "default",
            port,
            &fixture.sdf,
            &path
        )
        .err()
        .unwrap()
        .kind(),
        io::ErrorKind::AddrInUse
    );
    assert!(!path.exists());
    let endpoint = Bridge::with_recording_options(
        fixture.server.simulation(),
        "default",
        reserved,
        Some(&fixture.sdf),
        Some(&path),
        None,
    )
    .unwrap();
    drop(endpoint);
    assert!(!path.join("manifest.json").exists());
}
