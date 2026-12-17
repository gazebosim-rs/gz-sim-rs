// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use sha2::{Digest, Sha256};
use std::{fs, io::Write, path::Path};
use tempfile::tempdir;

fn save(path: &Path, value: &Value) {
    fs::write(path, serde_json::to_vec(value).unwrap()).unwrap();
}
fn fixture(dir: &Path, seed: u64, tracked: bool, error: f64) {
    fs::create_dir_all(dir.join("replay")).unwrap();
    let frames = 521;
    let ticks = 26_000;
    let attr = if tracked {
        r#" track_touchdown="true""#
    } else {
        ""
    };
    let (edges, h) = observations::evidence::terrain(seed);
    let limits = [-1000, edges[0], edges[1], edges[2], 1500];
    let decks=["floor","tile1","tile2","tile3"].into_iter().enumerate().map(|(i,name)| {
        let x=(limits[i]+limits[i+1]) as f64/2000.;
        let z=([0,h[0],h[1],0][i] as f64-20.)/1000.;
        let l=(limits[i+1]-limits[i]) as f64/1000.;
        format!(r#"<model name="{name}"><static>true</static><pose>{x} 0 {z} 0 0 0</pose><link name="ground"><collision name="support"><geometry><box><size>{l} 2 0.04</size></box></geometry></collision></link></model>"#)
    }).collect::<String>();
    fs::write(
        dir.join("world.sdf"),
        format!(r#"<sdf><world>{decks}<footsteps motion="walk" sense_terrain="true"{attr}/></world></sdf>"#),
    )
    .unwrap();
    let mut events = fs::File::create(dir.join("touchdowns.jsonl")).unwrap();
    let mut steps = vec![];
    for i in 0..STEPS {
        let target = 0.1 * (i + 1) as f64;
        let event = json!({"foot":1-i%2,"unloaded_since_ms":i*3000+1000,"touchdown_ms":i*3000+2000,
                 "touchdown_x_m":target+error,"preceding_com_velocity_m_s":[0.1,0.,-0.2],"normal_impulse_ns":2.,"chosen_x_m":target});
        writeln!(events, "{event}").unwrap();
        steps.push(json!({
            "tracking_ticks":if tracked {999} else {0},"peak_tracking_correction_m":if tracked {0.02} else {0.},
            "impact_impulse_ns":2., "impulse_20ms_ns":7., "incoming_foot_com_velocity_m_s":[0.1,0.,-0.2],
            "swing_foot": (["right","left"][i%2]),
            "liftoff_ms":i*3000+1000, "first_impact_ms":i*3000+2000,
            "advance_m":0.1, "clearance_m":0.03, "opposite_support_fraction":1.0,
            "landing":{"touchdown_x_m":target+error,
            "decision":{"step_index":i,"swing_foot":1-i%2,"nominal_x_m":target,"chosen_x_m":target,"lift_height_m":0.04}}
        }));
    }
    let mut trace = fs::File::create(dir.join("trace.jsonl")).unwrap();
    let mut stream = Vec::new();
    writeln!(stream, "{}", json!({"kind":"header","version":1})).unwrap();
    for i in 0..frames {
        let t = i * 50;
        let mut loaded = [true; 2];
        let mut feet = [[0.0; 3]; 2];
        let mut decision = None;
        if let Some(s) = steps.get(t / 3000) {
            if t > 0 {
                decision = Some(&s["landing"]["decision"]);
            }
            let foot = 1 - (t / 3000) % 2;
            loaded[foot] = !(1000..2000).contains(&(t % 3000));
            if t % 3000 == 2000 {
                feet[foot][0] = s["landing"]["touchdown_x_m"].as_f64().unwrap();
            }
        }
        let feedback = if tracked && (1001..2000).contains(&(t % 3000)) && t < 24000 {
            Some(
                json!({"step_index":t/3000,"swing_foot":1-(t/3000)%2,"chosen_x_m":steps[t/3000]["landing"]["decision"]["chosen_x_m"],"correction_m":0.015}),
            )
        } else {
            None
        };
        let f = json!({"tracking":feedback,"tick":t,"time_ns":t*1_000_000,"loaded":loaded,"tilt_rad":0.,
          "sole_clearance_m":[0.,0.],"com_m":[0.6*t as f64/ticks as f64,0.,1.],
          "velocity_m_s":[0.,0.,0.],"foot_centers_m":feet,"foothold":decision});
        writeln!(trace, "{f}").unwrap();
        writeln!(stream, "{}", json!({"kind":"frame","ordinal":i+1})).unwrap();
    }
    writeln!(stream, "{}", json!({"kind":"footer","frames":frames})).unwrap();
    fs::write(dir.join("replay/frames.jsonl"), &stream).unwrap();
    save(
        &dir.join("replay/manifest.json"),
        &json!({"version":1,"complete":true,"frames":frames,
         "stream_bytes":stream.len(),"stream_sha256":<[u8;32]>::from(Sha256::digest(&stream))}),
    );
    let course = if tracked {
        json!({"tracked":{"seed":seed}})
    } else {
        json!({"unseen":{"seed":seed,"sensed":true}})
    };
    save(
        &dir.join("result.json"),
        &json!({"course":course,"steps":steps,"mass_kg":75.,
      "supports":vec![json!({"vertical_normal_impulse_ns":2.});4],"advance_m":0.6,"final_lateral_m":0.,
      "peak_tilt_rad":0.1,"peak_penetration_m":0.0005,"peak_penetration_ms":100,"final_speed_m_s":0.,
      "final_double_support_ms":3001,"refined_ticks":16,"reset_verified":true}),
    );
    save(
        &dir.join("timing.json"),
        &json!({"ticks":ticks,"p50_ns":10,"p95_ns":if tracked {25} else {20},
        "p99_ns":30,"total_ns":300000,"placement_ticks_ns":vec![20;8]}),
    );
}
fn args(path: &Path, cohort: Cohort) -> Args {
    Args {
        root: path.to_owned(),
        cohort,
        require_timing: true,
        soft_touchdown: false,
        planted_transfer: false,
        cushion_recontact: false,
        previous_cushion: None,
        return_load_step: None,
        earlier_support_step: None,
        both_feet: false,
        archived_candidate: false,
        unseen_seed: vec![],
    }
}
#[test]
fn complete_fresh_cohort_reports_every_error_even_when_one_course_loses() {
    let root = tempdir().unwrap();
    for &seed in Cohort::Holdout.seeds() {
        let path = root.path().join(format!("seed-{seed}"));
        fixture(&path.join("sensed"), seed, false, 0.01);
        fixture(
            &path.join("tracked"),
            seed,
            true,
            if seed == 1601 { 0.015 } else { -0.002 },
        );
    }
    let (pass, r) = run(args(root.path(), Cohort::Holdout));
    assert!(pass, "{r}");
    assert_eq!(r["qualified_paired_placements"], 24);
    assert_eq!(r["improved_course_count"], 2);
    assert_eq!(r["accuracy"]["lower_absolute_error_count"], 16);
    assert!(r["accuracy"]["mean_absolute_improved"].as_bool().unwrap());
    assert!(r["accuracy"]["worst_absolute_change_m"].as_f64().unwrap() > 0.);
    assert_eq!(r["mean_of_paired_p95_tick_changes_ns"], 5.);
    assert_eq!(r["courses"][0]["placements"].as_array().unwrap().len(), 8);
    let (pass, r) = run(args(root.path(), Cohort::Previous));
    assert!(!pass);
    assert!(r["accuracy"].is_null());
    assert_eq!(r["qualified_paired_placements"], 0);
}
#[test]
fn lost_and_missing_steps_cannot_qualify_an_incomplete_cohort() {
    let root = tempdir().unwrap();
    let dir = root.path().join("seed-73");
    let tracked = dir.join("tracked");
    fixture(&tracked, 73, true, 0.02);
    fixture(&dir.join("sensed"), 73, false, 0.01);
    let check = || run(args(root.path(), Cohort::Development));
    let (pass, r) = check();
    assert!(pass);
    assert_eq!(r["accuracy"]["mean_absolute_improved"], false);
    let path = tracked.join("result.json");
    let mut result: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    result["steps"].as_array_mut().unwrap().pop();
    save(&path, &result);
    let (pass, r) = check();
    assert!(!pass);
    assert!(r["accuracy"].is_null());
    assert!(
        r["courses"][0]["tracked"]["failure"]
            .as_str()
            .unwrap()
            .contains("7 of 8")
    );
    fs::write(tracked.join("failure.txt"), "simulation fell").unwrap();
    assert!(
        check().1["courses"][0]["tracked"]["failure"]
            .as_str()
            .unwrap()
            .contains("fell")
    );
}
#[test]
fn mismatched_world_start_or_timing_cannot_make_an_accuracy_claim() {
    let root = tempdir().unwrap();
    let a = root.path().join("sensed");
    let b = root.path().join("tracked");
    fixture(&a, 73, false, 0.01);
    fixture(&b, 73, true, 0.);
    let load = || Run::read(&a, 73, Lane::Sensed).unwrap();
    let load_b = || Run::read(&b, 73, Lane::Tracked).unwrap();
    fs::remove_file(b.join("timing.json")).unwrap();
    assert!(load().pair(&load_b(), false).is_err());
    fs::remove_file(a.join("timing.json")).unwrap();
    assert!(load().pair(&load_b(), true).is_err());
    assert!(load().pair(&load_b(), false).is_ok());
    let path = b.join("trace.jsonl");
    let text = fs::read_to_string(&path).unwrap();
    let (first, remaining) = text.split_once('\n').unwrap();
    let mut first: Value = serde_json::from_str(first).unwrap();
    for reactions in [json!([]), json!(null), json!({}), json!([{"support": 1}])] {
        first["ground_reactions"] = reactions.clone();
        fs::write(&path, format!("{first}\n{remaining}")).unwrap();
        let observed = Run::read(&b, 73, Lane::Tracked);
        if reactions == json!([]) {
            load().pair(&observed.unwrap(), false).unwrap();
        } else {
            assert!(observed.is_err());
        }
    }
    fs::write(
        &path,
        text.replacen('{', r#"{"additional_start_state":9,"#, 1),
    )
    .unwrap();
    assert!(load().pair(&load_b(), false).is_err());
    fs::write(&path, text).unwrap();
    let world = b.join("world.sdf");
    fs::write(
        &world,
        fs::read_to_string(&world)
            .unwrap()
            .replace("</sdf>", "<deck/></sdf>"),
    )
    .unwrap();
    assert!(load().pair(&load_b(), false).is_err());
}
#[test]
fn physical_integrity_and_timing_failures_are_visible() {
    let root = tempdir().unwrap();
    let dir = root.path();
    fixture(dir, 73, true, 0.);
    let load = || Run::read(dir, 73, Lane::Tracked);
    let path = dir.join("result.json");
    let original: Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    for (key, value) in [
        ("peak_penetration_m", json!(0.001)),
        ("reset_verified", json!(false)),
        ("final_double_support_ms", json!(999)),
    ] {
        let mut r = original.clone();
        r[key] = value;
        save(&path, &r);
        assert!(load().is_err(), "{key}");
    }
    let mut r = original.clone();
    r["steps"][3]["landing"]["decision"]["step_index"] = json!(1);
    save(&path, &r);
    assert!(load().is_err());
    save(&path, &original);
    assert!(Run::read(dir, 74, Lane::Tracked).is_err());
    let t = dir.join("timing.json");
    let mut r: Value = serde_json::from_slice(&fs::read(&t).unwrap()).unwrap();
    r["p99_ns"] = json!(1);
    save(&t, &r);
    assert!(load().is_err());
    fs::remove_file(t).unwrap();
    fs::write(dir.join("replay/frames.jsonl"), "truncated").unwrap();
    assert!(load().is_err());
}
#[test]
fn sampled_contact_and_terminal_motion_cross_check_the_full_rate_report() {
    let root = tempdir().unwrap();
    let dir = root.path();
    fixture(dir, 73, true, 0.);
    let path = dir.join("trace.jsonl");
    let bytes = fs::read_to_string(&path).unwrap();
    for (i, key, value) in [
        (1, "tick", json!(100)),
        (30, "loaded", json!([true, true])),
        (30, "sole_clearance_m", json!([-0.01, 0.])),
        (520, "com_m", json!([0., 0., 1.])),
    ] {
        let mut lines: Vec<_> = bytes.lines().map(str::to_owned).collect();
        let mut frame: Value = serde_json::from_str(&lines[i]).unwrap();
        frame[key] = value;
        lines[i] = frame.to_string();
        fs::write(&path, lines.join("\n")).unwrap();
        assert!(Run::read(dir, 73, Lane::Tracked).is_err(), "{key}");
    }
    fs::write(&path, bytes.lines().next().unwrap()).unwrap();
    assert!(Run::read(dir, 73, Lane::Tracked).is_err());
}

#[test]
fn millisecond_events_identify_the_longest_flight_and_first_impulse() {
    let root = tempdir().unwrap();
    let dir = root.path();
    fixture(dir, 73, true, 0.);
    let path = dir.join("touchdowns.jsonl");
    let text = fs::read_to_string(&path).unwrap();
    let mut rows: Vec<Value> = text
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    let original = rows[0].clone();
    let write = |rows: &[Value]| {
        fs::write(
            &path,
            rows.iter()
                .map(Value::to_string)
                .collect::<Vec<_>>()
                .join("\n"),
        )
        .unwrap()
    };
    for (field, val) in [
        ("normal_impulse_ns", json!(0.001)),
        ("foot", json!(2)),
        ("preceding_com_velocity_m_s", json!([0., 0., 0.])),
        ("chosen_x_m", Value::Null),
        ("touchdown_x_m", json!(0.9)),
        ("touchdown_ms", json!(2001)),
    ] {
        rows[0] = original.clone();
        rows[0][field] = val;
        write(&rows);
        assert!(Run::read(dir, 73, Lane::Tracked).is_err(), "{field}");
    }
    rows[0] = original.clone();
    let mut short = original.clone();
    short["unloaded_since_ms"] = json!(611);
    short["touchdown_ms"] = json!(614);
    rows.insert(0, short);
    write(&rows);
    assert!(Run::read(dir, 73, Lane::Tracked).is_ok());
    rows[0]["touchdown_ms"] = json!(1000);
    write(&rows);
    assert!(Run::read(dir, 73, Lane::Tracked).is_err());
    write(&rows[2..]);
    assert!(Run::read(dir, 73, Lane::Tracked).is_err());
}
#[test]
fn bad_terrain_cannot_be_relabelled_as_a_fresh_seed() {
    let root = tempdir().unwrap();
    let dir = root.path();
    fixture(dir, 529, false, 0.);
    let path = dir.join("world.sdf");
    let xml = fs::read_to_string(&path).unwrap();
    for bad in [
        xml.replace(r#"name="tile2""#, r#"name="tile0""#),
        xml.replacen("<static>true", "<static>false", 1),
        xml.replace(" 2 0.04</size>", " 2 0.041</size>"),
        xml.replace("<pose>", r#"<pose relative_to="moving">"#),
        xml.replace("<geometry>", "<pose>1 0 0 0 0 0</pose><geometry>"),
    ] {
        fs::write(&path, bad).unwrap();
        assert!(Run::read(dir, 529, Lane::Sensed).is_err());
    }
    fixture(dir, 1601, false, 0.);
    fs::write(&path, xml).unwrap();
    assert!(Run::read(dir, 1601, Lane::Sensed).is_err());
}

#[test]
fn prior_courses_have_separate_scores_and_optional_benchmarks() {
    let root = tempdir().unwrap();
    for &seed in Cohort::Previous.seeds() {
        let dir = root.path().join(format!("seed-{seed}"));
        for name in ["sensed", "tracked"] {
            let path = dir.join(name);
            fixture(&path, seed, name == "tracked", 0.01);
            fs::remove_file(path.join("timing.json")).unwrap();
        }
    }
    let (pass, r) = run(Args {
        require_timing: false,
        ..args(root.path(), Cohort::Previous)
    });
    assert!(pass, "{r}");
    assert_eq!(r["improved_course_count"], 0);
    assert!(r["mean_of_paired_p95_tick_changes_ns"].is_null());
    let (pass, r) = run(args(root.path(), Cohort::Previous));
    assert!(!pass);
    assert_eq!(
        r["courses"][0]["failure"],
        "paired benchmark evidence missing"
    );
    assert!(r["accuracy"].is_null());
}

#[test]
fn a_relabelled_open_loop_recording_cannot_pass_as_active_feedback() {
    let root = tempdir().unwrap();
    let a = root.path().join("sensed");
    let b = root.path().join("tracked");
    fixture(&a, 73, false, 0.01);
    fixture(&b, 73, true, 0.01);
    let report = b.join("result.json");
    let mut r: Value = serde_json::from_slice(&fs::read(&report).unwrap()).unwrap();
    let original = r.clone();
    r["steps"][0]["tracking_ticks"] = json!(0);
    save(&report, &r);
    assert!(Run::read(&b, 73, Lane::Tracked).is_err());
    save(&report, &original);
    let trace = b.join("trace.jsonl");
    fs::copy(a.join("trace.jsonl"), &trace).unwrap();
    assert!(Run::read(&b, 73, Lane::Tracked).is_err());
    fixture(&b, 73, true, 0.01);
    let text = fs::read_to_string(&trace).unwrap();
    for field in [
        ("correction_m", json!(0.055)),
        ("correction_m", json!(0.025)),
        ("swing_foot", json!(2)),
        ("step_index", json!(8)),
    ] {
        let mut lines: Vec<_> = text.lines().map(str::to_owned).collect();
        let mut f: Value = serde_json::from_str(&lines[24]).unwrap();
        f["tracking"][field.0] = field.1;
        lines[24] = f.to_string();
        fs::write(&trace, lines.join("\n")).unwrap();
        assert!(Run::read(&b, 73, Lane::Tracked).is_err(), "{}", field.0);
    }
}

#[path = "soft/tests.rs"]
mod soft_touchdown;

#[test]
fn generated_terrain_matches_reserved_course_dimensions() {
    for (seed, edges, heights) in [
        (73, [170, 389, 576], [4, 5]),
        (127, [190, 344, 521], [8, 3]),
        (701, [180, 343, 515], [5, 6]),
        (2027, [182, 355, 544], [5, 4]),
        (529, [171, 368, 520], [5, 3]),
        (1601, [165, 383, 524], [6, 2]),
        (907, [170, 310, 473], [7, 4]),
        (2081, [178, 322, 462], [3, 7]),
        (5927, [160, 321, 475], [4, 6]),
        (4093, [189, 356, 489], [7, 4]),
        (1373, [169, 372, 516], [7, 2]),
        (3259, [164, 352, 508], [5, 4]),
        (8087, [172, 346, 513], [6, 5]),
        (1559, [185, 399, 573], [4, 6]),
        (3167, [160, 371, 537], [6, 3]),
        (6863, [185, 356, 496], [8, 3]),
    ] {
        assert_eq!(observations::evidence::terrain(seed), (edges, heights));
    }
}

#[test]
fn return_step_requires_a_numbered_step_and_explicit_comparison() {
    let common = [
        "score",
        ".",
        "--cushion-recontact",
        "--previous-cushion",
        "old",
        "--unseen-seed",
        "1061",
    ];
    assert!(Args::try_parse_from(["score", ".", "--both-feet"]).is_err());
    assert!(Args::try_parse_from(["score", ".", "--archived-candidate"]).is_err());
    assert!(
        Args::try_parse_from(common.into_iter().chain([
            "--both-feet",
            "--earlier-support-step",
            "7"
        ]))
        .is_ok()
    );
    assert!(
        Args::try_parse_from(
            common
                .into_iter()
                .chain(["--both-feet", "--return-load-step", "7"])
        )
        .is_err()
    );
    for flag in ["--return-load-step", "--earlier-support-step"] {
        for step in ["0", "9"] {
            assert!(Args::try_parse_from(common.into_iter().chain([flag, step])).is_err());
        }
        assert!(Args::try_parse_from(common.into_iter().chain([flag, "7"])).is_ok());
        assert!(Args::try_parse_from(["score", ".", flag, "7"]).is_err());
    }
    assert!(
        Args::try_parse_from(common.into_iter().chain([
            "--return-load-step",
            "7",
            "--earlier-support-step",
            "7"
        ]))
        .is_err()
    );
}
