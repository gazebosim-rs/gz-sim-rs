// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Verify the measured courses produced by the profile's ordinary example binaries.

use super::archive::Archive;
use serde_json::{Value, json};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

fn read(root: &Path, file: &str) -> Value {
    let path = root.join(file);
    serde_json::from_slice(&fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display())))
        .unwrap()
}

fn edge_and_paused_removal(root: &Path) {
    let report = read(root, "edge.json");
    let edge = &report["edge"];
    let contact = &edge["first_resumed_impulse"];
    let tick = edge["toe_crossing_tick"].as_u64().unwrap();
    assert!(tick > 0 && tick < contact["tick"].as_u64().unwrap());
    assert_eq!(edge["edge_seed_expiry_tick"], tick);
    assert_eq!(
        edge["cache_at_edit_or_promotion"]["expiry"],
        "AnchorOutsideFace"
    );
    for lane in ["dynamic_ns", "switched_ns"] {
        assert!(contact[lane][0].as_f64().unwrap() > 0.0);
    }

    let paused = &report["paused_removal"];
    let before = &paused["cache_at_edit_or_promotion"]["before"];
    let after = &paused["cache_at_edit_or_promotion"]["after"];
    assert!(paused["paused_updates"].as_u64().unwrap() > 0);
    assert!(before[0]["normal_ns"].as_f64().unwrap() > 0.0);
    assert!(before[1]["normal_ns"].as_f64().unwrap() > 0.0);
    assert_eq!(*after, json!([before[0], null]));
}

fn supported_feet(root: &Path) {
    for name in ["rock", "feet"] {
        let summary = read(root, &format!("{name}/summary.json"));
        let trajectory = read(root, &format!("{name}/trajectory.json"));
        let frames = trajectory["frames"].as_array().unwrap();
        assert_eq!(
            summary["end_tick"].as_u64().unwrap() + 1,
            frames.len() as u64
        );
        for (tick, frame) in frames.iter().enumerate() {
            assert_eq!(frame["tick"], tick as u64);
        }
        if name == "rock" {
            let tick = summary["crossing_tick"].as_u64().unwrap();
            assert!(tick > 0 && tick < summary["promotion_tick"].as_u64().unwrap());
            assert_eq!(summary["expiry_tick"], tick);
            assert!(
                frames[tick as usize - 1]["switched"]["edge_distance_m"]
                    .as_f64()
                    .unwrap()
                    <= 0.0
            );
            assert!(
                frames[tick as usize]["switched"]["edge_distance_m"]
                    .as_f64()
                    .unwrap()
                    > 0.0
            );
            assert_eq!(summary["promotion"]["after_cache"]["points"], 0);
        } else {
            let tick = summary["loss_tick"].as_u64().unwrap() as usize;
            assert_eq!(frames[tick - 1]["support_b_present"], true);
            assert_eq!(frames[tick]["support_b_present"], false);
            let loss = &summary["loss"];
            assert!(loss["switched_before"][1]["normal_ns"].as_f64().unwrap() > 0.0);
            assert_eq!(
                loss["switched_after"],
                json!([loss["switched_before"][0], null])
            );
            assert_eq!(
                summary["lost_pad_total_normal_ns_after_removal_switched_reference"],
                json!([0.0, 0.0])
            );
        }
    }
}

fn landing_and_traction(root: &Path) {
    let robot = read(root, "humanoid/result.json");
    let landing = read(root, "humanoid/landing.json");
    let step = &robot["placements"][0];
    let touchdown = step["landing_tick"].as_u64().unwrap();
    assert_eq!(robot["last"]["tick"], 8000);
    assert!(robot["first_fall"].is_null());
    assert!(step["unloaded_ticks"].as_u64().unwrap() > 0);
    assert!(
        landing["refined_intervals"]
            .as_array()
            .unwrap()
            .iter()
            .any(|w| {
                w["start"].as_u64().unwrap() <= touchdown && touchdown < w["end"].as_u64().unwrap()
            })
    );
    for foot in [0, 1] {
        assert!(
            robot["peak_foot_vertical_impulse_ns"][foot]
                .as_f64()
                .unwrap()
                > 0.0
        );
    }
    let grip = read(root, "gripper/summary.json");
    assert_eq!(grip["case"], "miss");
    assert_eq!(grip["comparison"]["pass"], true);
    assert!(
        read(root, "gripper/adaptive/landing.json")["refined_ticks"]
            .as_u64()
            .unwrap()
            > 0
    );
    for lane in ["adaptive", "fine"] {
        assert!(grip[lane]["airborne_ticks"].as_u64().unwrap() > 0);
        assert_eq!(grip[lane]["final_phase"], "Missed");
        assert!(grip[lane]["last_basin_force_n"].as_f64().unwrap() > 0.0);
    }
    let drive = read(root, "traction/result.json");
    assert_eq!(drive["surface"], "dry-to-ice");
    for wheel in [0, 1] {
        for field in [
            "first_exit_load_ms",
            "wheel_normal_impulse_ns",
            "loaded_slip_path_m",
        ] {
            assert!(drive[field][wheel].as_f64().unwrap() > 0.0);
        }
    }
    let braking = drive["braking_path_m"].as_f64().unwrap();
    assert!(braking > 0.0 && drive["axle_path_m"].as_f64().unwrap() > braking);
}

#[test]
#[ignore = "requires the six candidate-built local course outputs"]
fn measured_local_courses() {
    let root = PathBuf::from(std::env::var_os("GZ_LOCAL_SCENE_COURSES").unwrap());
    edge_and_paused_removal(&root);
    supported_feet(&root);
    landing_and_traction(&root);
    let mut replays = Vec::new();
    for name in [
        "humanoid/replay",
        "traction/replay",
        "gripper/adaptive/replay",
        "gripper/fine/replay",
        "gripper/adaptive/landing-replay",
        "gripper/fine/landing-replay",
    ] {
        let archive = Archive::open(&root.join(name)).unwrap();
        assert!(archive.stamps.len() > 1);
        assert!(archive.stamps.windows(2).all(|pair| {
            (pair[0].seconds, pair[0].nanoseconds) < (pair[1].seconds, pair[1].nanoseconds)
        }));
        for ordinal in 0..archive.stamps.len() {
            assert!(
                archive
                    .frame(ordinal)
                    .unwrap()
                    .scene
                    .visual_ids()
                    .next()
                    .is_some()
            );
        }
        replays.push(json!({"replay": name, "frames": archive.stamps.len()}));
    }
    let receipt = serde_json::to_vec_pretty(&replays).unwrap();
    fs::File::create_new(root.join("verified-replays.json"))
        .unwrap()
        .write_all(&receipt)
        .unwrap();
}
