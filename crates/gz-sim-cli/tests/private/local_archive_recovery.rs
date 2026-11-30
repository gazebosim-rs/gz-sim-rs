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
