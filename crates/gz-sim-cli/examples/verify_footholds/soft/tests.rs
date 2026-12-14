// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::io::BufWriter;

fn data(dir: &Path, softened: bool) {
    fixture(dir, 73, true, 0.0004);
    let report_path = dir.join("result.json");
    let mut report: Value = serde_json::from_slice(&fs::read(&report_path).unwrap()).unwrap();
    if softened {
        report["course"] = json!({"softened":{"seed":73}});
        let p = dir.join("world.sdf");
        let xml = fs::read_to_string(&p).unwrap();
        fs::write(
            p,
            xml.replace(
                r#"track_touchdown="true""#,
                r#"track_touchdown="true" soft_touchdown="true""#,
            ),
        )
        .unwrap();
    }
    let tracefile = dir.join("trace.jsonl");
    let raw_trace = fs::read_to_string(&tracefile).unwrap();
    let mut frames = raw_trace
        .lines()
        .map(|line| serde_json::from_str::<Value>(line).unwrap());
    let mut trace = BufWriter::new(fs::File::create(tracefile).unwrap());
    let mut loads = BufWriter::new(fs::File::create(dir.join("contact-loads.jsonl")).unwrap());
    let impact = if softened { 0.5 } else { 2. };
    let mut totals = [0.; 4];
    let events = dir.join("touchdowns.jsonl");
    let previous = fs::read_to_string(&events).unwrap();
    let mut log = fs::File::create(events).unwrap();
    for line in previous.lines() {
        let mut event: Value = serde_json::from_str(line).unwrap();
        event["normal_impulse_ns"] = json!(impact);
        writeln!(log, "{event}").unwrap();
    }
    for t in 0..=26_000 {
        let mut j = [0.25; 2];
        let mut x = [0.; 2];
        let mut vz = [0.; 2];
        let step = t / 3000;
        let foot = 1 - step % 2;
        let phase = t % 3000;
        if step < 8 {
            j[foot] = match phase {
                1000..2000 => 0.,
                2000 => impact,
                2080..2100 => 3.,
                2390..2410 => 0.75,
                _ => 0.25,
            };
            if phase == 2000 {
                x[foot] = report["steps"][step]["landing"]["touchdown_x_m"]
                    .as_f64()
                    .unwrap();
            }
            if phase == 1999 {
                vz[foot] = -0.2;
            }
        }
        let mut deck = [[0.; 2]; 4];
        deck[t % 4] = j;
        totals[t % 4] += j[0] + j[1];
        // No real physics is needed to check end-inclusive sample and window bookkeeping.
        writeln!(loads,r#"{{"tick_ms":{t},"upward_impulse_ns":{j:?},"deck_impulse_ns":{deck:?},"foot_x_m":{x:?},"foot_vz_m_s":{vz:?},"com_z_m":1,"com_vz_m_s":0}}"#).unwrap();
        if t % 50 == 0 {
            let mut f = frames.next().unwrap();
            if let Some(d) = f["foothold"].as_object_mut() {
                d.insert("takeoff_z_m".into(), json!(0.));
                d.insert("support_z_m".into(), json!(0.));
            }
            f["deck_impulse_ns"] = json!(deck);
            f["floor_impulse_ns"] = json!(j);
            f["foot_com_velocity_m_s"] = json!([[0., 0., vz[0]], [0., 0., vz[1]]]);
            if softened && step < 8 && phase == 1800 {
                let phase = 1799.0 * 7. / 3.;
                let dz = 0.04
                    * 0.5
                    * ((std::f64::consts::PI * (phase - 3400.) / 1330.).cos()
                        - (std::f64::consts::PI * (phase - 4030.) / 850.).cos());
                f["soft_touchdown"] =
                    json!({"step_index":step,"swing_foot":foot,"height_adjustment_m":dz});
            }
            writeln!(trace, "{f}").unwrap();
        }
    }
    for (i, s) in report["supports"]
        .as_array_mut()
        .unwrap()
        .iter_mut()
        .enumerate()
    {
        s["vertical_normal_impulse_ns"] = json!(totals[i]);
    }
    for s in report["steps"].as_array_mut().unwrap() {
        s["soft_approach_ticks"] = json!(usize::from(softened));
        s["impact_impulse_ns"] = json!(impact);
        s["impulse_20ms_ns"] = json!(impact + 19. * 0.25);
        s["impulse_100ms_ns"] = json!(impact + 79. * 0.25 + 20. * 3.);
    }
    save(&report_path, &report);
}

fn evaluate(root: &Path, cohort: Cohort) -> (bool, Value) {
    let mut a = args(root, cohort);
    a.soft_touchdown = true;
    run(a)
}

#[test]
fn load_windows_include_both_endpoints_and_expose_delayed_weight_transfer() {
    let root = tempdir().unwrap();
    let pair = root.path().join("seed-73");
    data(&pair.join("tracked"), false);
    data(&pair.join("softened"), true);
    let (pass, r) = evaluate(root.path(), Cohort::Development);
    assert!(pass, "{r}");
    let s = &r["courses"][0]["placements"][7]["softened"];
    assert_eq!(s["landing_1_20_100ms_ns"], json!([0.5, 5.25, 80.25]));
    assert_eq!(s["other_1_20_100ms_ns"], json!([0.25, 5., 25.]));
    assert_eq!(s["both_feet_1_20_100ms_ns"], json!([0.75, 10.25, 105.25]));
    assert_eq!(s["peak_1ms_within_100ms_ns"], 3.);
    assert_eq!(s["peak_offset_ms"], 80);
    assert_eq!(s["peak_20ms_within_100ms_ns"], 60.);
    assert_eq!(s["peak_20ms_start_offset_ms"], 80);
    let balance = s["vertical_momentum_residual_100ms_ns"].as_f64().unwrap();
    assert!((balance - (105.25 - 75. * 9.81 * 0.1)).abs() < 1e-12);
    assert_eq!(
        r["comparison"]["lower_landing_impulse_count_1_20_100ms"],
        json!([8, 8, 8])
    );
    assert_eq!(r["mean_of_paired_p95_tick_changes_ns"], 0.);
    for cohort in [Cohort::Holdout, Cohort::Previous] {
        let (pass, r) = evaluate(root.path(), cohort);
        assert!(!pass && r["comparison"].is_null());
        assert_eq!(r["expected_paired_placements"], 24);
    }
    let p = pair.join("softened/timing.json");
    fs::remove_file(p).unwrap();
    let (pass, r) = evaluate(root.path(), Cohort::Development);
    assert!(!pass && r["comparison"].is_null());
    assert!(
        r["courses"][0]["failure"]
            .as_str()
            .unwrap()
            .contains("benchmark")
    );
}

fn change_row(original: &str, file: &Path, index: usize, edit: impl FnOnce(&mut Value)) {
    let mut lines = original.lines().map(str::to_owned).collect::<Vec<_>>();
    let mut row: Value = serde_json::from_str(&lines[index]).unwrap();
    edit(&mut row);
    lines[index] = row.to_string();
    fs::write(file, lines.join("\n") + "\n").unwrap();
}

#[test]
fn a_corrupt_millisecond_or_relabelled_command_invalidates_the_complete_pair() {
    let root = tempdir().unwrap();
    let pair = root.path().join("seed-73");
    let tracked = pair.join("tracked");
    let soft = pair.join("softened");
    data(&tracked, false);
    data(&soft, true);
    let loads = soft.join("contact-loads.jsonl");
    let original = fs::read_to_string(&loads).unwrap();
    let reject = |reason: &str| {
        let (ok, r) = evaluate(root.path(), Cohort::Development);
        assert!(!ok && r["comparison"].is_null());
        assert!(
            r["courses"][0]["softened"]["failure"]
                .as_str()
                .unwrap()
                .contains(reason),
            "{r}"
        );
    };
    change_row(&original, &loads, 1, |v| v["tick_ms"] = json!(2));
    reject("clock");
    change_row(&original, &loads, 3, |v| {
        v["deck_impulse_ns"][0][0] = json!(-0.1)
    });
    reject("negative");
    change_row(&original, &loads, 2, |v| {
        v["upward_impulse_ns"][1] = json!(0.75)
    });
    reject("deck reactions");
    change_row(&original, &loads, 50, |v| v["foot_x_m"][0] = json!(0.1));
    reject("decimated trace");
    fs::write(&loads, original.lines().next().unwrap()).unwrap();
    reject("duration");
    fs::write(&loads, original).unwrap();
    let f = soft.join("trace.jsonl");
    let original = fs::read_to_string(&f).unwrap();
    change_row(&original, &f, 36, |v| v["soft_touchdown"] = Value::Null);
    reject("missing soft-touchdown");
    change_row(&original, &f, 36, |v| {
        v["soft_touchdown"]["swing_foot"] = json!(0)
    });
    reject("unexpected soft-touchdown");
    change_row(&original, &f, 36, |v| {
        v["soft_touchdown"]["height_adjustment_m"] = json!(0.01)
    });
    reject("soft descent height");
    fs::write(f, original).unwrap();
    let f = soft.join("result.json");
    let original: Value = serde_json::from_slice(&fs::read(&f).unwrap()).unwrap();
    for (field, value) in [
        ("impulse_20ms_ns", 7.),
        ("impulse_100ms_ns", 90.),
        ("opposite_support_fraction", 0.999),
    ] {
        let mut v = original.clone();
        v["steps"][0][field] = json!(value);
        save(&f, &v);
        reject("placement 1");
    }
    let mut v = original;
    v["steps"][0]
        .as_object_mut()
        .unwrap()
        .remove("soft_approach_ticks");
    save(&f, &v);
    reject("missing soft approach tick count");
}

#[path = "plant_tests.rs"]
mod plant;
