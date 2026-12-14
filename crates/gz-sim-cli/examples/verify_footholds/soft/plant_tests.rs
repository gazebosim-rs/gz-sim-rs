// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn plant_fixture(dir: &Path, planted: bool) {
    data(dir, true);
    if planted {
        let world = dir.join("world.sdf");
        let xml = fs::read_to_string(&world).unwrap().replace(
            r#"soft_touchdown="true""#,
            r#"soft_touchdown="true" planted_transfer="true""#,
        );
        fs::write(world, xml).unwrap();
        let report = dir.join("result.json");
        let mut r: Value = serde_json::from_slice(&fs::read(&report).unwrap()).unwrap();
        r["course"] = json!({"planted":{"seed":73}});
        for s in r["steps"].as_array_mut().unwrap() {
            s["planted_transfer_ticks"] = json!(749);
        }
        save(&report, &r);
    }
    for (file, stride) in [("contact-loads.jsonl", 1), ("trace.jsonl", 50)] {
        let path = dir.join(file);
        let text = fs::read_to_string(&path).unwrap();
        let mut writer = BufWriter::new(fs::File::create(path).unwrap());
        for (n, line) in text.lines().enumerate() {
            let tick = n * stride;
            let index = tick / 3000;
            let phase = tick % 3000;
            let substeps = if tick == 0 {
                0
            } else if index < 8 && (2000..2002).contains(&phase) {
                4
            } else {
                1
            };
            write!(writer, r#"{{"landing_substeps":{substeps},"#).unwrap();
            if planted && index < 8 && (2001..2750).contains(&phase) {
                let previous = match phase {
                    2001 => 0.5,
                    2081..=2100 => 3.0,
                    2391..=2410 => 0.75,
                    _ => 0.25,
                };
                let age = phase as f64 - 2000.;
                let cosine = |v: f64| 0.5 * (1. - (v.clamp(0., 1.) * std::f64::consts::PI).cos());
                let weight = cosine(age / 75.) * (1. - cosine((age - 500.) / 250.));
                let plant = json!({
                    "step_index":index, "swing_foot":1-index%2, "touchdown_tick":index*3000+2000,
                    "previous_impulse_ns":previous, "extension_m":0.00125*weight,
                    "horizontal_adjustment_m":0.001*weight, "minimum_share":0.22*weight
                });
                write!(writer, r#""planted_transfer":{plant},"#).unwrap();
            }
            writeln!(writer, "{}", line.strip_prefix('{').unwrap()).unwrap();
        }
    }
}
#[test]
fn paired_planting_reconciles_commands_substeps_and_late_loads() {
    let root = tempdir().unwrap();
    let seed = root.path().join("seed-73");
    let planted = seed.join("planted");
    plant_fixture(&seed.join("softened"), false);
    plant_fixture(&planted, true);
    let compare = |cohort| {
        let mut a = args(root.path(), cohort);
        a.planted_transfer = true;
        run(a)
    };
    let (ok, r) = compare(Cohort::Development);
    assert!(!ok); // identical contact measurements, with no benefit to transfer
    assert_eq!(r["evidence_complete"], true, "{r}");
    let course = &r["courses"][0];
    assert_eq!(course["planted"]["refined_ticks"], 16);
    let w = &course["placements"][0]["planted"]["full_400ms"];
    assert_eq!(w["refined_ticks"], 2);
    assert_eq!(w["late"]["final_share"], 0.5);
    // The 15 N·s pulse straddles the 400 ms boundary by ten ticks on each side.
    assert_eq!(w["late"]["peak_20ms_ns"], 15.);
    assert_eq!(
        w["late"]["max_absolute_drift_m"],
        course["placements"][0]["planted"]["touchdown_m"]
    );
    assert_eq!(w["peak_minimum_share"], 0.22);
    assert!(
        !compare(Cohort::Previous).1["evidence_complete"]
            .as_bool()
            .unwrap()
    );
    assert!(
        !compare(Cohort::Holdout).1["evidence_complete"]
            .as_bool()
            .unwrap()
    );
    let file = planted.join("contact-loads.jsonl");
    let original = fs::read_to_string(&file).unwrap();
    let reject = |reason: &str| {
        let (ok, r) = compare(Cohort::Development);
        assert!(!ok && r["comparison"].is_null());
        assert!(
            r["courses"][0]["planted"]["failure"]
                .as_str()
                .unwrap()
                .contains(reason),
            "{r}"
        );
    };
    change_row(&original, &file, 1, |r| r["landing_substeps"] = json!(2));
    reject("invalid solver count");
    change_row(&original, &file, 1, |r| r["landing_substeps"] = json!(4));
    reject("refined total");
    change_row(&original, &file, 2100, |r| {
        r["planted_transfer"]["previous_impulse_ns"] = json!(0.1)
    });
    reject("inconsistent planted response");
    change_row(&original, &file, 2100, |r| {
        r["planted_transfer"]["step_index"] = json!(8)
    });
    reject("unknown planted step");
    for missing in [2001, 2087] {
        change_row(&original, &file, missing, |r| {
            r["planted_transfer"] = Value::Null
        });
        reject("delayed or interrupted");
    }
    for (field, value) in [
        ("minimum_share", 0.02),
        ("extension_m", 0.0001),
        ("horizontal_adjustment_m", -0.08),
    ] {
        change_row(&original, &file, 2020, |r| {
            r["planted_transfer"][field] = json!(value)
        });
        reject("inconsistent planted response");
    }
    // With zero measured error after the airborne term fades, even a small
    // nonzero horizontal adjustment contradicts the previous sample.
    change_row(&original, &file, 2019, |row| {
        row["foot_x_m"][1] = course["placements"][0]["planted"]["target_m"].clone()
    });
    reject("inconsistent planted response");
    let response: Value = serde_json::from_str(original.lines().nth(2100).unwrap()).unwrap();
    change_row(&original, &file, 0, |r| {
        r["planted_transfer"] = response["planted_transfer"].clone()
    });
    reject("response at reset");
    change_row(&original, &file, 2100, |r| {
        r["planted_transfer"] = Value::Null
    });
    reject("decimated trace");
    fs::write(&file, original).unwrap();
    let report = planted.join("result.json");
    let mut v: Value = serde_json::from_slice(&fs::read(&report).unwrap()).unwrap();
    v["steps"][0]["planted_transfer_ticks"] = json!(2);
    save(&report, &v);
    reject("missing planted response");
}

#[path = "recontact_recording_tests.rs"]
mod recontact;
