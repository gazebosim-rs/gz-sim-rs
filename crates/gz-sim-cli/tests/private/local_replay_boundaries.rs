// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn divergent_observations_stop_at_the_first_motor_state_and_expose_only_finished_epochs() {
    let dir = tempfile::tempdir().unwrap();
    let xml = file(dir.path(), "robot.sdf", XML);
    let journal = file(
        dir.path(),
        "control.json",
        r#"{"seed":"comparison","commands":[{"op":"step","count":2},{"op":"paused_tick"},{"op":"reset"},{"op":"step","count":1}]}"#,
    );
    let baseline = run(&xml, &journal, &[]);
    assert!(baseline.status.success());
    let raw = String::from_utf8(baseline.stdout).unwrap();
    let clean: Vec<_> = raw.lines().map(str::to_owned).collect();
    assert_eq!(clean.len(), 7);
    for line in 1..clean.len() {
        let mut rows = clean.clone();
        let mut divergent: Value = serde_json::from_str(&rows[line]).unwrap();
        divergent["step"] = json!(888);
        rows[line] = divergent.to_string();
        let mut trace = rows.join("\n");
        trace.push('\n');
        let expected = file(dir.path(), "reference.jsonl", &trace);
        let path = dir.path().join(format!("capture-{line}"));
        let result = run(
            &xml,
            &journal,
            &[
                "--verify",
                expected.to_str().unwrap(),
                "--record",
                path.to_str().unwrap(),
            ],
        );
        assert!(!result.status.success());
        let diagnostic = String::from_utf8_lossy(&result.stderr);
        assert!(
            diagnostic.contains(&format!(
                "physics replay differs at trace line {}",
                line + 1
            )),
            "{diagnostic}"
        );
        assert_eq!(path.join("epoch-0/manifest.json").is_file(), line >= 5);
        assert!(!path.join("epoch-1/manifest.json").exists());
    }
}

#[test]
fn a_full_viewer_scene_refuses_the_next_visual_and_preserves_the_previous_robot_epoch() {
    let dir = tempfile::tempdir().unwrap();
    let extra = 128 - XML.matches("<visual ").count();
    let markers = (0..extra).map(|id| format!(r#"<visual name="marker{id}"><geometry><box><size>.001 .001 .001</size></box></geometry></visual>"#)).collect::<String>();
    let xml = XML.replacen("</link>", &format!("{markers}</link>"), 1);
    let world = file(dir.path(), "robot.sdf", &xml);
    let journal = file(
        dir.path(),
        "steps.json",
        r#"{"seed":"visual-limit","commands":[{"op":"step","count":1},{"op":"reset"},{"op":"spawn","template":"default::parcel","alias":"delivery","position":[0,0,1]}]}"#,
    );
    let physical = success(run(&world, &journal, &[]));
    assert_eq!(physical.last().unwrap()["command"], 3);
    let output = dir.path().join("capture");
    let result = run(&world, &journal, &["--record", output.to_str().unwrap()]);
    assert!(!result.status.success());
    assert!(
        String::from_utf8_lossy(&result.stderr).contains("exceeds 128 visuals"),
        "{result:?}"
    );
    let epoch = output.join("epoch-0");
    let manifest: Value =
        serde_json::from_slice(&fs::read(epoch.join("manifest.json")).unwrap()).unwrap();
    assert_eq!(manifest["frames"], 2);
    let records = fs::read_to_string(epoch.join("frames.jsonl")).unwrap();
    let scenes: Vec<Value> = records
        .lines()
        .map(|row| serde_json::from_str::<Value>(row).unwrap())
        .filter_map(|row| {
            row["scene"]
                .as_str()
                .map(|s| serde_json::from_str(s).unwrap())
        })
        .collect();
    assert_eq!(scenes[0]["visuals"].as_array().unwrap().len(), 128);
    assert_eq!(scenes[1]["nanoseconds"], 1_000_000);
    assert!(!output.join("epoch-1/manifest.json").exists());
    // The same world at startup with one further marker also fails admission before a physics observation.
    let too_many = file(dir.path(), "larger.sdf", &xml.replacen("</link>", r#"<visual name="last"><geometry><sphere><radius>.001</radius></sphere></geometry></visual></link>"#,1));
    let denied = dir.path().join("too-many");
    let result = run(&too_many, &journal, &["--record", denied.to_str().unwrap()]);
    assert!(!result.status.success());
    assert!(String::from_utf8_lossy(&result.stderr).contains("exceeds 128 visuals"));
    assert!(!denied.join("epoch-0/manifest.json").exists());
}

#[test]
fn invalid_world_wrench_and_overflowing_point_moment_stop_after_the_committed_robot_tick() {
    let dir = tempfile::tempdir().unwrap();
    let world = file(dir.path(), "robot.sdf", XML);
    for (name, rejected) in [
        (
            "fixed",
            json!({"op":"wrench","link":"default::stand::post","force":[0,0,5],"torque":[0,0,0]}),
        ),
        (
            "overflow",
            json!({"op":"point_force","link":"default::parcel::box","point_in_link_m":[1e200,0,0],"world_force_n":[0,1e200,0]}),
        ),
    ] {
        let input = json!({"seed":"load-rejection","commands":[{"op":"step","count":1}, rejected]});
        let journal = file(dir.path(), name, &input.to_string());
        let path = dir.path().join(format!("record-{name}"));
        let out = run(&world, &journal, &["--record", path.to_str().unwrap()]);
        assert!(!out.status.success(), "{name}");
        assert!(!out.stderr.is_empty());
        assert!(!path.join("epoch-0/manifest.json").exists());
        let trace = String::from_utf8(out.stdout).unwrap();
        let last: Value = serde_json::from_str(trace.lines().last().unwrap()).unwrap();
        assert_eq!(last["command"], 1);
        assert_eq!(last["step"], 1);
    }
}

#[test]
fn frame_budget_applies_to_periodic_final_and_pre_reset_robot_samples() {
    let root = tempfile::tempdir().unwrap();
    // One contact-only body keeps a full 4096-frame epoch inexpensive to reproduce.
    let world = file(
        root.path(),
        "drop.sdf",
        r#"<sdf version="1.12"><world name="default"><physics name="p" type="ode"><max_step_size>0.001</max_step_size></physics><model name="ball"><link name="body"><inertial><mass>1</mass><inertia><ixx>.1</ixx><iyy>.1</iyy><izz>.1</izz></inertia></inertial><collision name="collision"><geometry><sphere><radius>.1</radius></sphere></geometry></collision><visual name="ball"><geometry><sphere><radius>.1</radius></sphere></geometry></visual></link></model></world></sdf>"#,
    );
    for (name, count, every, reset) in [
        ("periodic", 4096, 1, false),
        ("final", 8191, 2, false),
        ("reset", 8191, 2, true),
    ] {
        let mut commands = vec![json!({"op":"step","count":count})];
        if reset {
            commands.push(json!({"op":"reset"}));
        }
        let journal = file(
            root.path(),
            "commands.json",
            &json!({"seed":"capacity","commands":commands}).to_string(),
        );
        let out = root.path().join(name);
        let trace = root.path().join(format!("{name}.jsonl"));
        let result = run(
            &world,
            &journal,
            &[
                "--record",
                out.to_str().unwrap(),
                "--record-every",
                &every.to_string(),
                "--trace",
                trace.to_str().unwrap(),
            ],
        );
        assert!(!result.status.success());
        assert!(
            String::from_utf8_lossy(&result.stderr)
                .contains("one epoch exceeds 4096 display frames"),
            "{name}: {result:?}"
        );
        assert!(!out.join("epoch-0/manifest.json").exists());
        assert!(!out.join("epoch-1").exists());
        let trace = fs::read_to_string(trace).unwrap();
        let final_row: Value = serde_json::from_str(trace.lines().last().unwrap()).unwrap();
        assert_eq!(final_row["step"], count);
    }
}
