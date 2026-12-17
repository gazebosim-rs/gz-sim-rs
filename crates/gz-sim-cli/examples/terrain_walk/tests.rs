// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn all_courses_reproduce_initial_contact_after_reset() -> Result<()> {
    for course in ALL {
        let mut sim = load(&course.world())?;
        let mut reference = Vec::new();
        walk(&mut sim, course, 64, WalkOptions::default(), |_, s| {
            reference.push(s);
            Ok(())
        })?;
        reset_loaded_world(&mut sim, |_| ())?;
        walk(&mut sim, course, 64, WalkOptions::default(), |_, s| {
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
    super::coverage_tests::reject_inconsistent_recordings(&report, &trace)?;
    assert!(report.reset_verified);
    assert!(Report::compare_landings(&report, &report).is_err());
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
            follow_through: None,
            compare_return_peak: vec![],
            show_support: false,
            output: dir.path().to_owned(),
            course: None,
            unseen_seed: vec![],
            tracked_first: false,
            tread_change: None,
            soft_touchdown: false,
            planted_transfer: false,
            cushion_recontact: false,
            baseline_first: false,
            track_touchdown: false,
            ground_reactions: false,
            benchmark: false
        })
        .is_err()
    );
    assert!(load("<sdf>").is_err());
    let mut empty = load(
        r#"<sdf version="1.12"><world name="default"><physics name="tick" type="ignored"><max_step_size>0.001</max_step_size></physics></world></sdf>"#,
    )?;
    assert!(
        walk(
            &mut empty,
            Course::Level,
            1,
            WalkOptions::default(),
            |_, _| Ok(())
        )
        .is_err()
    );
    let mut sim = load(&Course::Level.world())?;
    assert!(
        walk(
            &mut sim,
            Course::Level,
            1,
            WalkOptions::default(),
            |_, _| Err("capture stopped".into())
        )
        .is_err()
    );
    let (_, floor) = bind(&mut sim, Course::Level)?;
    let mut st = gz_sim_scene::model_state(&sim, floor)?;
    st.translation[2] -= 0.3;
    gz_sim_scene::set_model_state(&mut sim, floor, st)?;
    assert!(
        walk(
            &mut sim,
            Course::Level,
            1,
            WalkOptions::default(),
            |_, _| Ok(())
        )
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

#[test]
fn generated_worlds_vary_only_the_geometry_and_controller_switch() -> Result<()> {
    let seed = 73;
    let fixed = Course::Unseen {
        seed,
        sensed: false,
    }
    .world();
    let sensed = Course::Unseen { seed, sensed: true }.world();
    assert_eq!(fixed, sensed.replace(r#" sense_terrain="true""#, ""));
    assert_eq!(
        fixed,
        Course::Unseen {
            seed,
            sensed: false
        }
        .world()
    );
    assert_ne!(
        fixed,
        Course::Unseen {
            seed: 74,
            sensed: false
        }
        .world()
    );
    let args = Args::try_parse_from([
        "terrain_walk",
        "output",
        "--unseen-seed",
        "73",
        "--unseen-seed",
        "74",
    ])?;
    assert_eq!(args.unseen_seed, vec![73, 74]);
    let tmp = tempfile::tempdir()?;
    let path = tmp.path().join("duplicate");
    assert!(
        execute(Args {
            follow_through: None,
            compare_return_peak: vec![],
            show_support: false,
            output: path.clone(),
            course: None,
            unseen_seed: vec![73, 73],
            tracked_first: false,
            tread_change: None,
            soft_touchdown: false,
            planted_transfer: false,
            cushion_recontact: false,
            baseline_first: false,
            track_touchdown: false,
            ground_reactions: false,
            benchmark: false
        })
        .is_err()
    );
    assert!(!path.exists());
    assert!(
        Args::try_parse_from([
            "terrain_walk",
            "output",
            "--unseen-seed",
            "73",
            "--course",
            "steps"
        ])
        .is_err()
    );
    let decks = Course::Unseen { seed, sensed: true }.decks();
    for seed in 0..256 {
        let sample = Course::Unseen {
            seed,
            sensed: false,
        }
        .decks();
        assert!((0.003..=0.008).contains(&sample[1].start_z));
        assert!((0.001..=0.007).contains(&sample[2].start_z));
        assert!((sample[1].start_z - sample[2].start_z).abs() >= 0.00099);
    }
    assert_eq!(decks.len(), 4);
    for pair in decks.windows(2) {
        assert_eq!(pair[0].end_x, pair[1].start_x);
    }
    assert!(decks[0].end_x >= 0.16 && decks[0].end_x <= 0.19);
    assert!((0.003..=0.008).contains(&decks[1].start_z));
    assert!((0.001..=0.007).contains(&decks[2].start_z));
    Ok(())
}

#[test]
fn generated_walk_rejects_stale_or_invalid_landing_decisions() -> Result<()> {
    let course = Course::Unseen {
        seed: 73,
        sensed: true,
    };
    let mut sim = load(&course.world())?;
    let mut frames = Vec::new();
    walk(&mut sim, course, 1, WalkOptions::default(), |_, f| {
        frames.push(f);
        Ok(())
    })?;
    let first = frames.pop().unwrap();
    measure::MeasuredLanding::observe(course, 0, 1, std::slice::from_ref(&first), &first)?;
    assert!(measure::MeasuredLanding::observe(course, 0, 1, &frames, &first).is_err());
    assert!(
        measure::MeasuredLanding::observe(course, 1, 1, std::slice::from_ref(&first), &first)
            .is_err()
    );
    assert!(
        measure::MeasuredLanding::observe(course, 0, 0, std::slice::from_ref(&first), &first)
            .is_err()
    );
    let mut bad = first.clone();
    bad.foothold.as_mut().unwrap().lift_height_m = f64::NAN;
    assert!(
        measure::MeasuredLanding::observe(course, 0, 1, std::slice::from_ref(&first), &bad)
            .is_err()
    );
    let fixed = Course::Unseen {
        seed: 73,
        sensed: false,
    };
    assert!(
        measure::MeasuredLanding::observe(fixed, 0, 1, std::slice::from_ref(&first), &first)
            .is_err()
    );
    Ok(())
}

#[test]
fn moving_a_tread_while_paused_changes_the_next_sensed_placement() -> Result<()> {
    let course = Course::Unseen {
        seed: 73,
        sensed: true,
    };
    let mut sim = load(&course.world())?;
    let (robot, _) = bind(&mut sim, course)?;
    let world = sim.world_mut();
    let tile = world
        .query::<(&Name, &EntityId)>()
        .iter(world)
        .find(|(n, _)| n.0 == "default::tile1")
        .unwrap()
        .1
        .get();
    let decision = |sim: &Simulation| {
        sim.world()
            .resource::<JointPostures>()
            .get(robot.id)
            .unwrap()
            .foothold_decision()
            .copied()
    };
    sim.set_paused(true);
    sim.step_exact(CYCLE as u64)?;
    let prior = decision(&sim).unwrap();
    sim.step_exact(1)?;
    let original = decision(&sim).unwrap();
    reset_loaded_world(&mut sim, |_| ())?;
    bind(&mut sim, course)?;
    sim.set_paused(true);
    sim.step_exact(CYCLE as u64)?;
    assert_eq!(decision(&sim), Some(prior));
    let mut surface = gz_sim_scene::model_state(&sim, tile)?;
    surface.translation[2] += 0.006;
    gz_sim_scene::set_model_state(&mut sim, tile, surface)?;
    sim.tick()?;
    assert_eq!(decision(&sim), Some(prior));
    sim.step_exact(1)?;
    let updated = decision(&sim).unwrap();
    assert_eq!(updated.step_index, 1);
    assert!(updated.support_z_m - original.support_z_m > 0.0059);
    Ok(())
}

#[test]
fn incomplete_walks_retain_both_recordings_and_report_each_failure() -> Result<()> {
    let dir = tempfile::tempdir()?;
    // A strong lateral push takes the robot outside its valid walking envelope.
    let err=compare_seeds(dir.path(),&[73],WalkOptions::default(),Pair::Fixed,false,|course|{
        let impulse=r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="10" end_tick="210" xyz="0 4000 0"/></plugin>"#;
        course.world().replace("</world>",&format!("{impulse}</world>"))
    }).unwrap_err();
    for mode in ["fixed", "sensed"] {
        assert!(err.to_string().contains(&format!("seed 73 {mode}:")));
        let path = dir.path().join("seed-73").join(mode);
        assert!(path.join("failure.txt").is_file());
        let manifest: serde_json::Value =
            serde_json::from_reader(File::open(path.join("replay/manifest.json"))?)?;
        assert_eq!(manifest["complete"], true);
        assert!(manifest["frames"].as_u64().unwrap() > 0);
        assert!(!path.join("result.json").exists());
    }
    assert!(!dir.path().join("seed-73/comparison.json").exists());
    assert!(
        compare_seeds(
            dir.path(),
            &[73],
            WalkOptions::default(),
            Pair::Fixed,
            false,
            Course::world
        )
        .is_err()
    );
    Ok(())
}

#[test]
fn a_missing_deck_and_an_incomplete_gait_are_distinguishable() -> Result<()> {
    let generated = Course::Unseen {
        seed: 73,
        sensed: true,
    };
    let dir = tempfile::tempdir()?;
    let missing = simulate(dir.path(), generated, false, Course::Level.world()).unwrap_err();
    assert!(
        missing
            .to_string()
            .contains("missing default::tile1::ground")
    );
    assert!(!dir.path().join("sensed/replay").exists());
    let dir = tempfile::tempdir()?;
    let xml = generated.world().replace("count=\"8\"", "count=\"6\"");
    let err = simulate(dir.path(), generated, false, xml).unwrap_err();
    assert!(
        err.to_string().contains("no swing") || err.to_string().contains("invalid step"),
        "{err}"
    );
    let folder = dir.path().join("sensed");
    let manifest: serde_json::Value =
        serde_json::from_reader(File::open(folder.join("replay/manifest.json"))?)?;
    assert_eq!(manifest["frames"], 521);
    assert!(!folder.join("result.json").exists());
    Ok(())
}

#[test]
fn tracked_walks_share_the_sensed_world_and_require_generated_steps() -> Result<()> {
    let seed = 73;
    let tracked = Course::Tracked { seed };
    let sensed = Course::Unseen { seed, sensed: true };
    assert_eq!(
        tracked.world().replace(r#" track_touchdown="true""#, ""),
        sensed.world()
    );
    assert_eq!(tracked.ticks(), sensed.ticks());
    assert_eq!(tracked.name(), "tracked");
    assert!(Args::try_parse_from(["terrain_walk", "output", "--track-touchdown"]).is_err());
    let args = Args::try_parse_from([
        "terrain_walk",
        "output",
        "--track-touchdown",
        "--unseen-seed",
        "73",
    ])?;
    assert!(args.track_touchdown);
    assert!(StepTiming::measure(vec![], tracked).is_none());
    let costs = (1..=6001).rev().collect();
    let timing = StepTiming::measure(costs, tracked).unwrap();
    assert_eq!(timing.placement_ticks_ns, [6001, 3001, 1]);
    assert_eq!(
        (timing.p50_ns, timing.p95_ns, timing.p99_ns),
        (3001, 5701, 5941)
    );
    assert_eq!(timing.total_ns, 6001 * 3001);
    Ok(())
}

#[test]
fn feedback_comparison_records_both_native_lanes_and_first_loaded_intervals() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let out = dir.path().join("walks");
    execute(Args {
        follow_through: None,
        compare_return_peak: vec![],
        show_support: false,
        output: out.clone(),
        course: None,
        unseen_seed: vec![73],
        ground_reactions: false,
        benchmark: true,
        tread_change: None,
        tracked_first: true,
        soft_touchdown: false,
        planted_transfer: false,
        cushion_recontact: false,
        baseline_first: false,
        track_touchdown: true,
    })?;
    let out = out.join("seed-73");
    super::coverage_tests::verify_comparison_frames(&out)?;
    let read =
        |p: PathBuf| -> Result<serde_json::Value> { Ok(serde_json::from_reader(File::open(p)?)?) };
    assert_eq!(
        read(out.join("comparison-replay/manifest.json"))?["frames"],
        521
    );
    for (mode, tracked) in [("sensed", false), ("tracked", true)] {
        let path = out.join(mode);
        let report = read(path.join("result.json"))?;
        let timing = read(path.join("timing.json"))?;
        assert_eq!(timing["ticks"], 26000);
        assert_eq!(timing["placement_ticks_ns"].as_array().unwrap().len(), 8);
        let steps = report["steps"].as_array().unwrap();
        let events: Vec<serde_json::Value> = fs::read_to_string(path.join("touchdowns.jsonl"))?
            .lines()
            .map(serde_json::from_str)
            .collect::<std::result::Result<_, _>>()?;
        for (i, step) in steps.iter().enumerate() {
            assert_eq!(step["tracking_ticks"].as_u64().unwrap() > 0, tracked);
            let event = events
                .iter()
                .find(|e| e["foot"] == 1 - i % 2 && e["touchdown_ms"] == step["first_impact_ms"])
                .unwrap();
            assert_eq!(event["touchdown_x_m"], step["landing"]["touchdown_x_m"]);
            assert_eq!(event["unloaded_since_ms"], step["liftoff_ms"]);
            assert_eq!(event["normal_impulse_ns"], step["impact_impulse_ns"]);
            assert_eq!(
                event["preceding_com_velocity_m_s"],
                step["incoming_foot_com_velocity_m_s"]
            );
            assert!(
                step["impulse_20ms_ns"].as_f64().unwrap()
                    >= step["impact_impulse_ns"].as_f64().unwrap()
            );
        }
    }
    Ok(())
}

#[test]
fn soft_landing_pairs_keep_all_physical_inputs_and_require_a_course() -> Result<()> {
    let seed = 73;
    let old = Course::Tracked { seed };
    let new = Course::Softened { seed };
    assert_eq!(
        new.world().replace(r#" soft_touchdown="true""#, ""),
        old.world()
    );
    for change in [TreadChange::Raise, TreadChange::Lower, TreadChange::Steady] {
        let held = Course::Changing {
            change,
            refresh: true,
        };
        let soft = Course::ChangingSoft { change };
        assert_eq!(
            soft.world().replace(r#" soft_touchdown="true""#, ""),
            held.world()
        );
        assert_eq!(held.ticks(), soft.ticks());
    }
    let tmp = tempfile::tempdir()?;
    let path = tmp.path().join("missing");
    for option in ["--soft-touchdown", "--tracked-first"] {
        assert!(Args::try_parse_from(["terrain_walk", path.to_str().unwrap(), option]).is_err());
        assert!(!path.exists());
    }
    assert!(
        Args::try_parse_from([
            "terrain_walk",
            "out",
            "--soft-touchdown",
            "--track-touchdown",
            "--unseen-seed",
            "73"
        ])
        .is_err()
    );
    Ok(())
}

#[test]
fn native_contact_history_retains_both_feet_and_every_deck_even_below_threshold() -> Result<()> {
    let course = Course::Tracked { seed: 73 };
    let mut sim = load(&course.world())?;
    let mut frames = vec![];
    walk(&mut sim, course, 32, WalkOptions::default(), |_, f| {
        frames.push(f);
        Ok(())
    })?;
    let mut bytes = Vec::new();
    measure::write_loads(&mut bytes, &frames, Pair::Soft)?;
    let lines = std::str::from_utf8(&bytes)?
        .lines()
        .map(serde_json::from_str)
        .collect::<std::result::Result<Vec<serde_json::Value>, _>>()?;
    assert_eq!(lines.len(), 33);
    for (f, line) in frames.iter().zip(&lines) {
        assert_eq!(line["tick_ms"], f.robot.tick);
        assert_eq!(
            line["deck_impulse_ns"],
            serde_json::to_value(&f.deck_impulse_ns)?
        );
        assert_eq!(
            line["upward_impulse_ns"],
            serde_json::to_value(f.robot.floor_impulse_ns)?
        );
        assert_eq!(
            line["foot_vz_m_s"],
            serde_json::to_value(f.foot_com_velocity_m_s.map(|v| v[2]))?
        );
        assert_eq!(line["com_vz_m_s"], f.robot.velocity_m_s[2]);
    }
    let first_len = std::str::from_utf8(&bytes)?.lines().next().unwrap().len();
    for capacity in [0, first_len] {
        let mut out = vec![0; capacity];
        assert!(measure::write_loads(&mut out[..], &frames, Pair::Soft).is_err());
    }
    Ok(())
}

#[test]
fn transfer_comparisons_require_identical_soft_walks_up_to_landing() -> Result<()> {
    let enabled = r#" planted_transfer="true""#;
    let old = Course::Softened { seed: 73 };
    let new = Course::Planted { seed: 73 };
    assert_eq!(new.world().replace(enabled, ""), old.world());
    for change in [TreadChange::Steady, TreadChange::Lower, TreadChange::Raise] {
        assert_eq!(
            Course::ChangingPlanted { change }
                .world()
                .replace(enabled, ""),
            Course::ChangingSoft { change }.world()
        );
    }
    let args = [
        "terrain_walk",
        "walk",
        "--planted-transfer",
        "--unseen-seed",
        "73",
    ];
    assert!(Args::try_parse_from(&args[..3]).is_err());
    assert!(Args::try_parse_from(args.into_iter().chain(["--soft-touchdown"])).is_err());
    assert!(Args::try_parse_from(args.into_iter().chain(["--baseline-first"]))?.baseline_first);
    Ok(())
}

#[test]
fn transfer_uses_the_previous_ticks_measured_impulse() -> Result<()> {
    let course = Course::Planted { seed: 73 };
    let mut sim = load(&course.world())?;
    let mut cycle = Vec::new();
    walk(
        &mut sim,
        course,
        2300,
        WalkOptions::default(),
        |_, frame| {
            cycle.push(frame);
            Ok(())
        },
    )?;
    let touchdown = (1500..2300).find(|&i| cycle[i].robot.loaded[1]).unwrap();
    assert!(measure::transfer_ticks(course, &cycle, 0, touchdown)?.unwrap() > 0);
    assert!(measure::transfer_ticks(course, &cycle[..=touchdown], 0, touchdown).is_err());
    let i = cycle
        .iter()
        .position(|s| s.planted_transfer.is_some())
        .unwrap();
    let original = cycle[i].planted_transfer.unwrap();
    let mut invalid = original;
    invalid.previous_impulse_ns += 0.01;
    cycle[i].planted_transfer = Some(invalid);
    assert!(measure::transfer_ticks(course, &cycle, 0, touchdown).is_err());
    invalid = original;
    invalid.minimum_share = f64::NAN;
    cycle[i].planted_transfer = Some(invalid);
    assert!(measure::transfer_ticks(course, &cycle, 0, touchdown).is_err());
    cycle[i].planted_transfer = None;
    assert!(measure::transfer_ticks(course, &cycle, 0, touchdown).is_err());
    cycle[i].planted_transfer = Some(original);
    cycle[touchdown].planted_transfer = Some(original);
    assert!(measure::transfer_ticks(course, &cycle, 0, touchdown).is_err());
    Ok(())
}

#[test]
fn late_footfall_owns_the_command_that_finishes_its_cycle() -> Result<()> {
    use gz_sim_scene::joint_posture::footsteps::PlantedTransfer;
    for course in [
        Course::Planted { seed: 17016 },
        Course::Cushioned { seed: 17016 },
    ] {
        let mut sim = load(&course.world())?;
        let mut cycle = Vec::new();
        walk(
            &mut sim,
            course,
            9001,
            WalkOptions::default(),
            |_, frame| {
                if frame.robot.tick >= 6000 {
                    cycle.push(frame);
                }
                Ok(())
            },
        )?;
        let touchdown = 8331;
        let end = CYCLE;
        let last = cycle[end].planted_transfer.unwrap();
        assert_eq!(
            (last.step_index, last.swing_foot, last.touchdown_tick),
            (2, 1, touchdown as u64)
        );
        assert_eq!(
            last.previous_impulse_ns,
            cycle[end - 1].robot.floor_impulse_ns[1]
        );
        assert!(cycle[end + 1].planted_transfer.is_none());
        assert_eq!(
            measure::transfer_ticks(course, &cycle[..=end], 2, touchdown)?,
            Some(669)
        );
        // For the following step the very same sample is only its initial state.
        assert_eq!(
            measure::transfer_ticks(Course::Drop, &cycle[end..], 3, 0)?,
            None
        );
        for bad in [
            PlantedTransfer {
                step_index: 3,
                ..last
            },
            PlantedTransfer {
                previous_impulse_ns: 0.,
                ..last
            },
        ] {
            cycle[end].planted_transfer = Some(bad);
            assert!(measure::transfer_ticks(course, &cycle[..=end], 2, touchdown).is_err());
        }
    }
    Ok(())
}

#[test]
fn raised_tread_keeps_the_second_foothold_through_the_third_landing() -> Result<()> {
    let course = Course::ChangingPlanted {
        change: TreadChange::Raise,
    };
    let mut sim = load(&course.world())?;
    let mut second = None;
    let mut third = false;
    walk(
        &mut sim,
        course,
        3 * CYCLE,
        WalkOptions::default(),
        |_, f| {
            let s = &f.robot;
            if let Some(command) = f.planted_transfer {
                if command.step_index == 1 {
                    second.get_or_insert((s.tick, s.foot_centers_m[0][0]));
                }
                third |= command.step_index == 2;
            }
            // An early handoff let the left foot retreat by more than 30 mm
            // after the first 400 ms. The robot then fell during the next step.
            if let Some((start, x)) = second
                && s.tick - start < 1000
            {
                assert!(x - s.foot_centers_m[0][0] < 0.025);
            }
            assert!(s.tilt_rad < 0.30 && s.com_m[2] > 0.80);
            Ok(())
        },
    )?;
    assert!(second.is_some() && third);
    Ok(())
}

#[test]
fn recontact_world_pair_and_impulse_weighted_slip() -> Result<()> {
    let switch = r#" cushion_recontact="true""#;
    for (a, b) in [
        (Course::Cushioned { seed: 73 }, Course::Planted { seed: 73 }),
        (
            Course::ChangingCushioned {
                change: TreadChange::Lower,
            },
            Course::ChangingPlanted {
                change: TreadChange::Lower,
            },
        ),
    ] {
        assert_eq!(a.world().replace(switch, ""), b.world());
    }
    assert!(Args::try_parse_from(["terrain_walk", "out", "--cushion-recontact"]).is_err());
    assert!(
        Args::try_parse_from([
            "terrain_walk",
            "out",
            "--planted-transfer",
            "--cushion-recontact",
            "--unseen-seed",
            "73"
        ])
        .is_err()
    );
    let course = Course::Cushioned { seed: 73 };
    let mut sim = load(&course.world())?;
    let (robot, _) = bind(&mut sim, course)?;
    let mut frame = Frame::observe(&sim, &robot, 0)?;
    frame.robot.loaded = [true, false];
    frame.deck_impulse_ns = vec![[0.4, 0.], [0.1, 0.], [-0.2, 0.]];
    frame.witness_slip_m_s = vec![[1., 3.], [2., 5.], [100., 0.]];
    let mut bytes = Vec::new();
    measure::write_loads(&mut bytes, &[frame], Pair::Cushioned)?;
    let row: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert!((row["loaded_slip_m_s"][0].as_f64().unwrap() - 1.2).abs() < 1e-12);
    assert_eq!(row["loaded_slip_m_s"][1], 0.);
    Ok(())
}

#[test]
fn full_rate_history_keeps_a_tracking_command_between_display_frames() -> Result<()> {
    use gz_sim_scene::joint_posture::footsteps::TouchdownTracking;

    let course = Course::Cushioned { seed: 73 };
    let mut sim = load(&course.world())?;
    let (robot, _) = bind(&mut sim, course)?;
    let mut frame = Frame::observe(&sim, &robot, 0)?;
    frame.robot.tick = 101;
    let command = TouchdownTracking {
        step_index: 0,
        swing_foot: 1,
        chosen_x_m: 0.14,
        foot_x_m: 0.12,
        foot_velocity_x_m_s: 0.05,
        correction_m: 0.018,
    };
    frame.tracking = Some(command);
    for pair in [Pair::Cushioned, Pair::Planted] {
        let mut out = Vec::new();
        measure::write_loads(&mut out, std::slice::from_ref(&frame), pair)?;
        let row: serde_json::Value = serde_json::from_slice(&out)?;
        assert_eq!(row["tick_ms"], 101);
        if pair == Pair::Cushioned {
            assert_eq!(row["tracking"], serde_json::to_value(command)?);
        } else {
            assert!(row.get("tracking").is_none());
        }
    }
    Ok(())
}

#[test]
fn ground_reaction_recording_reconciles_each_support_and_reset() -> Result<()> {
    let course = Course::Cushioned { seed: 1061 };
    let options = WalkOptions {
        follow_through: None,
        ground_reactions: true,
        benchmark: false,
    };
    let mut sim = load(&course.world())?;
    let collect = |sim: &mut Simulation, options| -> Result<Vec<Frame>> {
        let mut frames = Vec::new();
        walk(sim, course, 30, options, |_, f| {
            frames.push(f);
            Ok(())
        })?;
        Ok(frames)
    };
    let first = collect(&mut sim, options)?;
    reset_loaded_world(&mut sim, |_| ())?;
    let again = collect(&mut sim, options)?;
    assert_eq!(first, again);
    reset_loaded_world(&mut sim, |_| ())?;
    let ordinary = collect(&mut sim, WalkOptions::default())?;
    let mut encoded = vec![];
    measure::write_loads(&mut encoded, &first, Pair::Cushioned)?;
    let mut saw_contact = false;
    for (tick, line) in std::str::from_utf8(&encoded)?.lines().enumerate() {
        let r: serde_json::Value = serde_json::from_str(line)?;
        assert_eq!(first[tick].robot, ordinary[tick].robot);
        for (actual, expected) in r["com_velocity_m_s"]
            .as_array()
            .unwrap()
            .iter()
            .zip(ordinary[tick].robot.velocity_m_s)
        {
            assert!((actual.as_f64().unwrap() - expected).abs() < 1e-14);
        }
        let supports = r["ground_reactions"].as_array().unwrap();
        if tick == 0 {
            assert!(supports.is_empty());
        }
        saw_contact |= !supports.is_empty();
        let mut per_deck = vec![[0.; 2]; 4];
        for entry in supports {
            let foot = entry["foot"].as_u64().unwrap() as usize;
            let deck = entry["deck"].as_u64().unwrap() as usize;
            per_deck[deck][foot] += entry["normal_ns"][2].as_f64().unwrap();
        }
        for (actual, expected) in per_deck.iter().zip(&ordinary[tick].deck_impulse_ns) {
            for (a, b) in actual.iter().zip(expected) {
                assert!((a - b).abs() < 1e-12);
            }
        }
    }
    assert!(saw_contact);
    assert!(Args::try_parse_from(["terrain_walk", "out", "--ground-reactions"]).is_err());
    Ok(())
}
