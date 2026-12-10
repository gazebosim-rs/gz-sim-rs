// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn all_courses_reproduce_initial_contact_after_reset() -> Result<()> {
    for course in ALL {
        let mut sim = load(&course.world())?;
        let mut reference = Vec::new();
        walk(&mut sim, course, 64, false, |_, s| {
            reference.push(s);
            Ok(())
        })?;
        reset_loaded_world(&mut sim, |_| ())?;
        walk(&mut sim, course, 64, false, |_, s| {
            let r = &reference[s.robot.tick];
            assert_eq!(r, &s, "{course:?}");
            r.verify_repeat(&s)
        })?;
    }
    Ok(())
}

#[test]
fn delayed_recontact_replays_and_corrupt_measurements_fail_closed() -> Result<()> {
    let output = tempfile::tempdir()?;
    let course = Course::Drop;
    let (report, mut trace) = run(output.path(), course, true)?;
    assert!(report.reset_verified);
    let data = serde_json::to_value(&report)?;
    assert_eq!(data["support_loss_ms"], 7501);
    let regain = data["support_return_ms"].as_u64().unwrap();
    assert!((7510..=7540).contains(&regain));
    assert_eq!(data["steps"].as_array().unwrap().len(), 6);
    let folder = output.path().join("drop");
    assert_eq!(
        fs::read_to_string(folder.join("trace.jsonl"))?
            .lines()
            .count(),
        401
    );
    let manifest: serde_json::Value =
        serde_json::from_reader(File::open(folder.join("replay/manifest.json"))?)?;
    assert_eq!(manifest["complete"], true);
    assert_eq!(manifest["frames"], 401);
    assert!(run(output.path(), course, false).is_err());
    assert!(Report::measure(Course::Push, &trace).is_err());
    assert!(Report::measure(course, &trace[1..]).is_err());
    // A failed export must never leave a passing result alongside partial data.
    for conflict in ["world.sdf", "trace.jsonl", "replay", "result.json"] {
        let dst = tempfile::tempdir()?;
        let item = dst.path().join(conflict);
        if conflict == "replay" {
            fs::write(&item, b"existing")?;
        } else {
            fs::create_dir(&item)?;
        }
        let xml = course.world();
        let sdf = sdformat::load_str(&xml, "terrain_walk.sdf", &sdformat::NoResources)?;
        let sim = load(&xml)?;
        let first = gz_sim_cli::primitive_frame(&sim, &sdf, "default", 1)?;
        assert!(save(dst.path(), &xml, &trace[..1], vec![first], &report).is_err());
        assert!(!dst.path().join("result.json").is_file());
    }
    let row = serde_json::to_vec(&trace[0])?;
    for capacity in [0, row.len()] {
        let mut buf = vec![0; capacity];
        assert!(write_trace(&mut buf[..], &trace[..1]).is_err());
    }
    let mut reject = |tick: usize, edit: fn(&mut Frame)| {
        let original = trace[tick].clone();
        edit(&mut trace[tick]);
        assert!(trace[tick].verify_repeat(&original).is_err());
        assert!(Report::measure(course, &trace).is_err());
        trace[tick] = original;
    };
    reject(200, |f| f.robot.tick = usize::MAX);
    reject(300, |f| f.robot.mass_kg = f64::INFINITY);
    reject(400, |f| f.robot.velocity_m_s[0] = f64::NAN);
    reject(500, |f| f.robot.sole_clearance_m[0] = -0.001);
    reject(600, |f| f.deck_impulse_ns.clear());
    reject(700, |f| f.witness_slip_m_s[0][1] = f64::NAN);
    reject(800, |f| f.robot.loaded[1] = !f.robot.loaded[1]);
    reject(DROP_TICK, |f| f.friction[0][0] = 0.18);
    reject(DROP_TICK, unload);
    reject(TICKS, unload);
    reject(TICKS, |f| f.robot.com_m[0] = 0.);
    reject(TICKS, |f| f.robot.com_m[1] = 0.06);
    reject(TICKS, |f| f.robot.velocity_m_s[0] = 0.06);
    let mut weak = trace.clone();
    for f in &mut weak {
        for i in 0..2 {
            if f.robot.loaded[i] {
                f.robot.floor_impulse_ns[i] = 0.01;
                f.deck_impulse_ns[0][i] = 0.01;
            }
        }
    }
    assert!(
        Report::measure(course, &weak)
            .unwrap_err()
            .to_string()
            .contains("unused support")
    );
    let mut missing = trace.clone();
    for f in &mut missing[DROP_TICK + 1..=DROP_TICK + 100] {
        unload(f);
    }
    assert!(
        Report::measure(course, &missing)
            .unwrap_err()
            .to_string()
            .contains("support did not return")
    );
    for f in &mut missing[..CYCLE] {
        f.robot.loaded[1] = true;
        f.robot.floor_impulse_ns[1] = 0.1;
        f.deck_impulse_ns[0][1] = 0.1;
        f.friction[0][1] = 0.5;
    }
    assert!(
        Report::measure(course, &missing)
            .unwrap_err()
            .to_string()
            .contains("no swing")
    );
    for f in &mut trace[..CYCLE] {
        unload(f);
    }
    assert!(Report::measure(course, &trace).is_err());
    Ok(())
}

fn unload(f: &mut Frame) {
    f.robot.loaded = [false; 2];
    f.robot.floor_impulse_ns = [0.; 2];
    f.deck_impulse_ns.fill([0.; 2]);
}

#[test]
fn selecting_a_course_requires_its_complete_support_set() -> Result<()> {
    assert!(Args::try_parse_from(["terrain_walk", "output", "--course", "ridge"]).is_ok());
    assert!(Args::try_parse_from(["terrain_walk", "output", "--course", "unknown"]).is_err());
    let mut sim = load(&Course::Level.world())?;
    assert!(bind(&mut sim, Course::Ridge).is_err());
    Ok(())
}

#[test]
fn recorder_rejects_missing_geometry_and_interrupted_capture() -> Result<()> {
    let dir = tempfile::tempdir()?;
    assert!(
        execute(Args {
            output: dir.path().to_owned(),
            course: None,
            benchmark: false
        })
        .is_err()
    );
    assert!(load("<sdf>").is_err());
    let mut empty = load(
        r#"<sdf version="1.12"><world name="default"><physics name="tick" type="ignored"><max_step_size>0.001</max_step_size></physics></world></sdf>"#,
    )?;
    assert!(walk(&mut empty, Course::Level, 1, false, |_, _| Ok(())).is_err());
    let mut sim = load(&Course::Level.world())?;
    assert!(
        walk(&mut sim, Course::Level, 1, false, |_, _| Err(
            "capture stopped".into()
        ))
        .is_err()
    );
    let (_, floor) = bind(&mut sim, Course::Level)?;
    let mut st = gz_sim_scene::model_state(&sim, floor)?;
    st.translation[2] -= 0.3;
    gz_sim_scene::set_model_state(&mut sim, floor, st)?;
    assert!(
        walk(&mut sim, Course::Level, 1, false, |_, _| Ok(()))
            .unwrap_err()
            .to_string()
            .contains("foot left")
    );
    // A round extra support loads as a valid SDF body, but cannot enter
    // the box-only refinement policy.
    let xml = Course::Ridge.world();
    let (start, extra) = xml.split_once(r#"<model name="tile1">"#).unwrap();
    let (_, after) = extra.split_once("</box>").unwrap();
    let (before, _) = extra.split_once("<box>").unwrap();
    let round = format!(
        r#"{start}<model name="tile1">{before}<sphere><radius>0.01</radius></sphere>{after}"#
    );
    let mut sim = load(&round)?;
    assert!(bind(&mut sim, Course::Ridge).is_err());
    let mut sim = load(&Course::Ridge.world())?;
    let world = sim.world_mut();
    let tile = world
        .query::<(bevy_ecs::entity::Entity, &Name)>()
        .iter(world)
        .find(|(_, n)| n.0 == "default::tile1::ground")
        .unwrap()
        .0;
    world.entity_mut(tile).remove::<BodyHandle>();
    assert!(bind(&mut sim, Course::Ridge).is_err());
    let mut sim = load(&Course::Level.world())?;
    let world = sim.world_mut();
    let model = world
        .query::<&mut Name>()
        .iter_mut(world)
        .find(|n| n.0 == "default::humanoid")
        .unwrap();
    model.into_inner().0 = "other".to_string();
    assert!(bind(&mut sim, Course::Level).is_err());
    Ok(())
}
