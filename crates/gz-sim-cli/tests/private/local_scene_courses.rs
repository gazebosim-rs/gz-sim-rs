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

fn number(value: &Value) -> f64 {
    value.as_f64().unwrap()
}

fn sole_event<'a>(report: &'a Value, key: &str, selected: &str) -> &'a Value {
    let rows = report.as_array().unwrap();
    let row = rows.iter().find(|row| row[key] == selected).unwrap();
    let [event] = row["events"].as_array().unwrap().as_slice() else {
        panic!("expected one {selected} event");
    };
    event
}

fn projected_contacts(root: &Path) -> Value {
    let edge = read(root, "foot-edge/public.json");
    let event = sole_event(&edge, "label", "edge");
    let loaded = event["loaded_quadrant"].as_u64().unwrap();
    let released = event["released_quadrant"].as_u64().unwrap();
    assert!(loaded < 4 && released < 4 && loaded != released);
    assert!(event["at_ns"].as_u64().unwrap() > 0);
    assert!(number(&event["j_ns"][2]) > 0.0 && number(&event["unloaded_after"][2]) > 0.0);
    let edge_reaction = number(&event["normal_public_ns"]);
    assert!(edge_reaction > 0.0);

    let face = read(root, "foot-face/public.json");
    let event = sole_event(&face, "mode", "normal");
    assert_eq!(event["mode"], "Face");
    let face_reaction = number(&event["normal_ns"]);
    assert!(face_reaction > 0.0);
    for field in ["lo_loads_ns", "hi_loads_ns"] {
        let loads = event[field].as_array().unwrap();
        assert_eq!(loads.len(), 4);
        assert!(loads.iter().all(|load| number(load) >= 0.0));
        assert!((loads.iter().map(number).sum::<f64>() - face_reaction).abs() < 1e-9);
    }
    for field in ["cop_error", "normal_error_ns", "equivalent_error"] {
        assert!(number(&event[field]).abs() < 1e-9);
    }
    json!({"edge_reaction_ns": edge_reaction, "face_reaction_ns": face_reaction})
}

fn sliding_and_sticking(root: &Path, stroke: usize) -> Value {
    let delivered = read(
        root,
        &format!("foot-span/case-0062-stroke-{stroke}/delivered_events.json"),
    );
    let spans = delivered["spans"].as_array().unwrap();
    assert!(!spans.is_empty());
    for span in spans {
        assert!(span["duration_ns"].as_u64().unwrap() > 0);
        if stroke == 1 {
            assert!(
                number(&span["minimum_slip_m_s"]) > 0.0 && number(&span["friction_work_j"]) < 0.0
            );
        } else {
            assert!(
                number(&span["minimum_normal_n"]) > 0.0
                    && number(&span["minimum_cone_margin_n"]) >= 0.0
            );
        }
    }
    let [transfer] = delivered["transfers"].as_array().unwrap().as_slice() else {
        panic!("expected one transfer in stroke {stroke}");
    };
    let pieces = transfer["pieces"].as_array().unwrap();
    assert!(pieces.len() >= 2);
    if stroke != 2 {
        assert!(
            pieces
                .windows(2)
                .any(|pair| pair[0]["feature"] != pair[1]["feature"])
        );
    }
    assert!(pieces.iter().any(|piece| !piece["impact"].is_null()));
    // The reported transfer includes forces during each span plus any impulse at its end.
    let mut normal = 0.0;
    for piece in pieces {
        assert!(number(&piece["duration_s"]) > 0.0);
        normal += number(&piece["normal_ns"]);
        let impact = &piece["impact"];
        if !impact.is_null() {
            normal += (0..3)
                .map(|i| number(&impact["j_ns"][i]) * number(&impact["normal"][i]))
                .sum::<f64>();
        }
    }
    assert!(normal > 0.0 && (normal - number(&transfer["normal_ns"])).abs() < 1e-9);
    json!({"stroke":stroke, "spans":spans.len(), "transfer_pieces":pieces.len(), "transferred_ns":normal})
}

fn prospective_contact(root: &Path) -> Vec<Value> {
    let timing = read(root, "foot-timing/native.json");
    let case = timing["cases"]
        .as_array()
        .unwrap()
        .iter()
        .find(|case| case["id"] == 84)
        .unwrap();
    assert_eq!(case["reference"].as_array().unwrap().len(), 5);
    [false, true]
        .into_iter()
        .map(|pad_first| {
            let trial = |prospective| {
                case["trials"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|t| {
                        t["pad_first"] == pad_first
                            && t["profile"]["calls"] == 8
                            && t["profile"]["prospective"].as_bool() == Some(prospective)
                    })
                    .unwrap()
            };
            let fixed = trial(false);
            let adaptive = trial(true);
            assert_eq!(fixed["retimed_calls"], 0);
            assert!(adaptive["retimed_calls"].as_u64().unwrap() > 0);
            assert!(number(&adaptive["metrics"]["impulse_ns"][2]) > 0.0);
            let onset = adaptive["onset_end_error_ns"].as_i64().unwrap().abs();
            let impulse = number(&adaptive["metrics"]["impulse_vector_error_ns"]);
            assert!(onset < fixed["onset_end_error_ns"].as_i64().unwrap().abs());
            assert!(impulse < number(&fixed["metrics"]["impulse_vector_error_ns"]));
            json!({"pad_first":pad_first,"onset_error_ns":onset,"impulse_error_ns":impulse})
        })
        .collect()
}

#[test]
#[ignore = "requires the candidate-built local course outputs"]
fn measured_local_courses() {
    let root = PathBuf::from(std::env::var_os("GZ_LOCAL_SCENE_COURSES").unwrap());
    edge_and_paused_removal(&root);
    supported_feet(&root);
    landing_and_traction(&root);
    if std::env::var("GZ_LOCAL_SCENE_PROFILE").as_deref() == Ok("headless") {
        let receipt = json!({
            "projection": projected_contacts(&root),
            "strokes": (1..=3).map(|stroke| sliding_and_sticking(&root, stroke)).collect::<Vec<_>>(),
            "timing": prospective_contact(&root),
        });
        fs::File::create_new(root.join("verified-foot-contacts.json"))
            .unwrap()
            .write_all(&serde_json::to_vec_pretty(&receipt).unwrap())
            .unwrap();
    }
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
