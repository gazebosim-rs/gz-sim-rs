// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Construct a complete pair where both feet maintain load after each touchdown.
fn recording(dir: &Path, cushioned: bool) {
    plant_fixture(dir, true);
    let world = dir.join("world.sdf");
    let sdf = fs::read_to_string(&world).unwrap().replace("<world>", "<world><gravity>0 0 -9.81</gravity><physics><max_step_size>0.001</max_step_size></physics>");
    fs::write(&world, sdf).unwrap();
    if cushioned {
        let w = dir.join("world.sdf");
        let xml = fs::read_to_string(&w).unwrap();
        fs::write(
            &w,
            xml.replace(
                r#" planted_transfer="true""#,
                r#" planted_transfer="true" cushion_recontact="true""#,
            ),
        )
        .unwrap();
        let r = dir.join("result.json");
        let mut report: Value = serde_json::from_slice(&fs::read(&r).unwrap()).unwrap();
        report["course"] = json!({"cushioned":{"seed":73}});
        for s in report["steps"].as_array_mut().unwrap() {
            s["recontact_cushion_ticks"] = json!(0);
        }
        save(&r, &report);
    }
    let result = dir.join("result.json");
    let mut r: Value = serde_json::from_slice(&fs::read(&result).unwrap()).unwrap();
    // A full-rate burst in placement two falls entirely between replay samples.
    r["steps"][1]["tracking_ticks"] = json!(19);
    save(&result, &r);
    for (filename, stride) in [("trace.jsonl", 50), ("contact-loads.jsonl", 1)] {
        let file = dir.join(filename);
        let before = fs::read_to_string(&file).unwrap();
        let mut writer = BufWriter::new(fs::File::create(file).unwrap());
        for (index, line) in before.lines().enumerate() {
            let tick = index * stride;
            let mut speeds = [0.01; 2];
            if tick / 3000 < 8 && (1000..2000).contains(&(tick % 3000)) {
                speeds[1 - (tick / 3000) % 2] = 0.;
            }
            let step = tick / 3000;
            let phase = tick % 3000;
            let burst = if step == 1 { 1001..1020 } else { 1001..2000 };
            let tracking = (step < 8 && burst.contains(&phase)).then(|| json!({
                "step_index":step,"swing_foot":1-step%2,"chosen_x_m":r["steps"][step]["landing"]["decision"]["chosen_x_m"],
                "foot_x_m":0.,"foot_velocity_x_m_s":0.,"correction_m":if phase==1001 {0.02} else {0.015}
            }));
            if stride == 1 {
                write!(writer, r#"{{"loaded_slip_m_s":{speeds:?},"#).unwrap();
                if let Some(c) = tracking {
                    write!(writer, r#""tracking":{c},"#).unwrap();
                }
            } else {
                let witnesses = [speeds; 4];
                let mut f: Value = serde_json::from_str(line).unwrap();
                f["tracking"] = json!(tracking);
                f["witness_slip_m_s"] = json!(witnesses);
                writeln!(writer, "{f}").unwrap();
                continue;
            }
            writeln!(writer, "{}", line.strip_prefix('{').unwrap()).unwrap();
        }
    }
}
#[test]
fn a_recorded_pair_reconciles_full_rate_speeds_and_late_gaps_without_claiming_improvement() {
    let root = tempdir().unwrap();
    let sd = root.path().join("seed-73");
    let candidate = sd.join("cushioned");
    recording(&sd.join("planted"), false);
    recording(&candidate, true);
    let check = |cohort| {
        let mut a = args(root.path(), cohort);
        a.cushion_recontact = true;
        run(a)
    };
    let (pass, record) = check(Cohort::Development);
    assert_eq!(record["evidence_complete"], true, "{record}");
    assert!(!pass);
    let score = &record["comparison"]["cushioned"]["first_second"];
    assert_eq!(score["total_reloads"], 0);
    assert_eq!(score["worst_combined_20ms_from_reload_ns"], Value::Null);
    assert!((score["mean_both_feet_loaded_slip_m"].as_f64().unwrap() - 0.02).abs() < 1e-12);
    for c in [Cohort::Previous, Cohort::Holdout] {
        assert_eq!(check(c).1["evidence_complete"], false);
    }
    let f = candidate.join("contact-loads.jsonl");
    let src = fs::read_to_string(&f).unwrap();
    let rejected = |m: &str| {
        let (pass, r) = check(Cohort::Development);
        assert!(!pass && r["comparison"].is_null(), "{r}");
        assert!(
            r["courses"][0]["cushioned"]["failure"]
                .as_str()
                .unwrap()
                .contains(m),
            "{r}"
        );
    };
    change_row(&src, &f, 0, |r| {
        r["loaded_slip_m_s"] = Value::Null;
    });
    rejected("missing loaded");
    change_row(&src, &f, 50, |r| {
        r["loaded_slip_m_s"][1] = json!(0.02);
    });
    rejected("deck witnesses");
    change_row(&src, &f, 1051, |r| {
        r["loaded_slip_m_s"][1] = json!(0.02);
    });
    rejected("invalid loaded");
    change_row(&src, &f, 4001, |r| {
        r["tracking"] = Value::Null;
    });
    rejected("feedback count or peak");
    change_row(&src, &f, 4001, |r| {
        r["tracking"]["correction_m"] = json!(0.016);
    });
    rejected("feedback count or peak");
    change_row(&src, &f, 1050, |r| {
        r["tracking"]["foot_velocity_x_m_s"] = json!(0.5);
    });
    rejected("feedback disagrees");
    change_row(&src, &f, 4001, |r| {
        r["tracking"]["foot_x_m"] = json!(0.1);
    });
    rejected("invalid full-rate");
    fs::write(&f, &src).unwrap();
    let f = candidate.join("result.json");
    let mut r: Value = serde_json::from_slice(&fs::read(&f).unwrap()).unwrap();
    r["steps"][0]["recontact_cushion_ticks"] = json!(1);
    save(&f, &r);
    rejected("incorrect recontact command count");
}

#[test]
fn recorded_gravity_and_solver_clock_must_match_the_momentum_balance() {
    let sdf = "<sdf><world><gravity>0  0 -9.810</gravity><physics><max_step_size>0.0010</max_step_size></physics></world></sdf>";
    let valid = |s: &str| {
        crate::observations::evidence::check_clock_and_gravity(
            &roxmltree::Document::parse(s).unwrap(),
        )
        .is_ok()
    };
    assert!(valid(sdf));
    for invalid in [
        sdf.replace("-9.810", "9.81"),
        sdf.replace("0  0 -9.810", "1 0 -9.81"),
        sdf.replace("0.0010", "0.01"),
        sdf.replace("0.0010", ""),
        sdf.replace("<gravity>0  0 -9.810</gravity>", ""),
        sdf.replace("<physics>", "<physics/><physics>"),
        sdf.replace("<world>", "<world/><world>"),
    ] {
        assert!(!valid(&invalid), "{invalid}");
    }
}

#[test]
fn comparing_cushion_revisions_requires_matching_courses_and_reports_equal_peaks() {
    let tmp = tempdir().unwrap();
    let root = tmp.path().join("current");
    let previous = tmp.path().join("previous");
    let dir = root.join("seed-73");
    recording(&dir.join("planted"), false);
    recording(&dir.join("cushioned"), true);
    let old = previous.join("seed-73/cushioned");
    let options = |seeds: &[u64]| {
        let mut options = args(&root, Cohort::Holdout);
        options.unseen_seed = seeds.to_owned();
        options.cushion_recontact = true;
        options.previous_cushion = Some(previous.clone());
        options
    };
    let check = |seeds: &[u64]| run(options(seeds));
    assert_eq!(check(&[73, 73]).1["failure"], "duplicate course seed");
    let (ok, missing) = check(&[73]);
    assert!(!ok);
    assert_eq!(missing["courses"][0]["previous_cushion"]["valid"], false);
    assert!(missing["revision"].is_null());

    recording(&old, true);
    let (ok, report) = check(&[73]);
    assert!(!ok, "identical recordings cannot demonstrate improvement");
    assert_eq!(report["evidence_complete"], true);
    assert_eq!(report["cohort"], json!([73]));
    assert_eq!(report["revision"]["change_ns"], 0.0);
    assert_eq!(report["courses"][0]["cushion_revision_p95_change_ns"], 0);
    let mut strict = options(&[73]);
    strict.both_feet = true;
    let (pass, missing) = run(strict);
    assert!(!pass && missing["evidence_complete"] == false);
    assert!(
        missing["courses"][0]["cushioned"]["failure"]
            .as_str()
            .unwrap()
            .contains("missing current candidate foot-origin velocity")
    );
    // A pre-phase recording can have foot-origin velocity while using the
    // equal-share law. It cannot stand in for the current strict candidate.
    let loads_path = dir.join("cushioned/contact-loads.jsonl");
    let original_loads = fs::read_to_string(&loads_path).unwrap();
    change_row(&original_loads, &loads_path, 0, |row| {
        row["foot_origin_velocity_m_s"] = json!([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]);
    });
    let mut strict = options(&[73]);
    strict.both_feet = true;
    let (pass, missing) = run(strict);
    assert!(!pass);
    assert!(
        missing["courses"][0]["cushioned"]["failure"]
            .as_str()
            .unwrap()
            .contains("missing current candidate recontact model")
    );
    let report_path = dir.join("cushioned/result.json");
    let original = fs::read(&report_path).unwrap();
    let mut previous_model: Value = serde_json::from_slice(&original).unwrap();
    for model in [
        "partial-load-v1",
        "two-step-footprint-v1",
        "three-step-footprint-v1",
    ] {
        previous_model["recontact_model"] = json!(model);
        fs::write(&report_path, serde_json::to_vec(&previous_model).unwrap()).unwrap();
        let mut strict = options(&[73]);
        strict.both_feet = true;
        let (pass, superseded) = run(strict);
        assert!(!pass);
        assert!(
            superseded["courses"][0]["cushioned"]["failure"]
                .as_str()
                .unwrap()
                .contains("missing current candidate recontact model")
        );
    }
    fs::write(&report_path, original).unwrap();
    fs::write(&loads_path, original_loads).unwrap();

    let result_path = dir.join("cushioned/result.json");
    let original_report = fs::read(&result_path).unwrap();
    let mut marked: Value = serde_json::from_slice(&original_report).unwrap();
    for (model, error) in [
        (
            "partial-load-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "terminal-partial-load-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "walking-partial-load-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "penultimate-partial-load-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "two-step-footprint-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "three-step-footprint-v1",
            "missing current candidate foot-origin velocity",
        ),
        (
            "four-step-footprint-v1",
            "missing current candidate foot-origin velocity",
        ),
        ("unknown-law", "unknown variant"),
    ] {
        marked["recontact_model"] = json!(model);
        fs::write(&result_path, serde_json::to_vec(&marked).unwrap()).unwrap();
        let (pass, result) = check(&[73]);
        assert!(!pass);
        assert!(
            result["courses"][0]["cushioned"]["failure"]
                .as_str()
                .unwrap()
                .contains(error)
        );
    }
    fs::write(&result_path, original_report).unwrap();
    let mut archived = options(&[73]);
    archived.both_feet = true;
    archived.archived_candidate = true;
    let (pass, raw) = run(archived);
    assert!(pass, "{raw}");
    assert_eq!(raw["candidate_rebound_readback_required"], false);
    let verdict = &raw["courses"][0]["earlier_support"];
    assert_eq!(verdict["step"], Value::Null);
    assert_eq!(verdict["steps"][0]["both_feet"]["preserved"], true);
    // Outside every post-landing window and before the last decimated frame,
    // add slide on one foot while reducing total travel across both feet.
    let loads = dir.join("cushioned/contact-loads.jsonl");
    let original = fs::read_to_string(&loads).unwrap();
    for side in 0..2 {
        change_row(&original, &loads, 25999, |row| {
            let speeds = &mut row["loaded_slip_m_s"];
            speeds[side] = json!(speeds[side].as_f64().unwrap() + 0.001);
            speeds[1 - side] = json!(speeds[1 - side].as_f64().unwrap() - 0.002);
        });
        let mut audit = options(&[73]);
        audit.both_feet = true;
        audit.archived_candidate = true;
        let (ok, data) = run(audit);
        assert!(!ok && data["evidence_complete"] == true, "{data}");
        let score = &data["courses"][0]["earlier_support"];
        assert_eq!(score["all_steps_preserved_support_impact_and_slip"], true);
        let course = &score["whole_course_loaded_slip"];
        assert_eq!(course["preserved"], false);
        let history = &course["left_right_history"][side];
        assert_eq!(history["first_excess_ms"], 25999);
        assert_eq!(history["final_excess_since_ms"], 25999);
        assert_eq!(history["peak_excess_ms"], 25999);
        assert!(course["left_right_history"][1 - side]["first_excess_ms"].is_null());
        let delta = course["current_left_right_m"][side].as_f64().unwrap()
            - course["previous_left_right_m"][side].as_f64().unwrap();
        assert!((delta - 1e-6).abs() < 1e-14);
    }
    fs::write(&loads, original).unwrap();
    let mut earlier = options(&[73]);
    earlier.both_feet = true;
    earlier.archived_candidate = true;
    earlier.earlier_support_step = Some(7);
    let (pass, same) = run(earlier);
    assert!(!pass);
    assert_eq!(
        same["courses"][0]["earlier_support"]["selected_step_earlier"],
        false
    );
    let world = old.join("world.sdf");
    let altered = fs::read_to_string(&world)
        .unwrap()
        .replace("</world>", "<!-- different terrain -->\n</world>");
    fs::write(world, altered).unwrap();
    assert_eq!(check(&[73]).1["evidence_complete"], false);
}

#[test]
fn light_response_tracks_the_declared_final_placement() {
    use crate::observations::{PartialResponse, RecontactModel::*};
    for steps in [1, 2, 8, 9, 10, 12] {
        for i in 0..steps {
            let expected = match steps - i {
                1 => PartialResponse::Standing,
                2 => PartialResponse::Walking,
                _ => PartialResponse::Disabled,
            };
            assert_eq!(Penultimate.partial_response(i, steps), expected);
            assert_eq!(
                FourStepFootprint.partial_response(i, steps),
                if matches!(steps - i, 3..=5) {
                    PartialResponse::Walking
                } else {
                    expected
                }
            );
            assert_eq!(
                ThreeStepFootprint.partial_response(i, steps),
                if matches!(steps - i, 3 | 4) {
                    PartialResponse::Walking
                } else {
                    expected
                }
            );
            assert_eq!(
                Footprint.partial_response(i, steps),
                if steps - i == 3 {
                    PartialResponse::Walking
                } else {
                    expected
                }
            );
            assert_eq!(
                AllSteps.partial_response(i, steps),
                PartialResponse::Standing
            );
            if i + 1 == steps {
                assert_eq!(
                    TerminalOnly.partial_response(i, steps),
                    PartialResponse::Standing
                );
                assert_eq!(
                    Walking.partial_response(i, steps),
                    PartialResponse::Standing
                );
            } else {
                assert_eq!(
                    TerminalOnly.partial_response(i, steps),
                    PartialResponse::Disabled
                );
                assert_eq!(Walking.partial_response(i, steps), PartialResponse::Walking);
            }
        }
    }
}
