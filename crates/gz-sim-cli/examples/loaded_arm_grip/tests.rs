// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use serde_json::Value;

#[test]
fn published_sweep_brackets_motion_dependent_pressure_and_releases_load() -> Result<()> {
    let base = tempfile::tempdir()?;
    let out = base.path().join("case");
    run(Args {
        output: out.clone(),
        verify_reset: true,
    })?;
    let read = |path: PathBuf| -> Result<Value> { Ok(serde_json::from_slice(&fs::read(path)?)?) };
    let master = read(out.join("result.json"))?;
    let cases = master["cases"].as_array().unwrap();
    assert_eq!(cases.len(), 13);
    assert_eq!(master["verified_reset"], true);
    for grams in [100, 200, 400] {
        let by_name = |suffix: &str| {
            cases
                .iter()
                .find(|r| r["name"] == format!("{grams}g-{suffix}"))
                .unwrap()
        };
        let hold = by_name("hold");
        let slip = by_name("slip");
        let threshold = f64::from(grams) / 1000. * (9.81 + 2.) / (2. * 0.5);
        let force = |r: &Value| r["mean_normal_n"][0].as_f64().unwrap();
        assert!(force(slip) < threshold && threshold < force(hold));
        assert_eq!(by_name("drop")["outcome"], "dropped");
        assert!(
            by_name("drop")["landing_tick"].as_u64().unwrap()
                > by_name("drop")["loss_tick"].as_u64().unwrap()
        );
        assert_eq!(hold["outcome"], "held");
        assert_eq!(slip["outcome"], "slipped");
        assert!(slip["max_relative_drop_m"].as_f64().unwrap() > 0.02);
        let release = by_name("release");
        assert_eq!(release["outcome"], "released");
        assert!(release["loss_tick"].as_u64().unwrap() > u64::from(RELEASE));
        assert!(release["landing_tick"].as_u64().unwrap() > release["loss_tick"].as_u64().unwrap());
        assert_eq!(read(out.join(format!("{grams}g-hold/result.json")))?, *hold);
        assert!(
            out.join(format!("{grams}g-drop/replay/frames.jsonl"))
                .is_file()
        );
    }
    let steady = cases.iter().find(|r| r["name"] == "200g-steady").unwrap();
    let accelerating = cases.iter().find(|r| r["name"] == "200g-slip").unwrap();
    assert_eq!(steady["outcome"], "held");
    assert_eq!(
        steady["command_per_finger_n"],
        accelerating["command_per_finger_n"]
    );
    let log = |name: &str| fs::read_to_string(out.join(name).join("trace.jsonl"));
    let steady = log("200g-steady")?;
    let accelerating = log("200g-slip")?;
    assert!(
        steady
            .lines()
            .take(PRELOAD as usize + 1)
            .eq(accelerating.lines().take(PRELOAD as usize + 1))
    );
    let existing = run(Args {
        output: out,
        verify_reset: false,
    })
    .unwrap_err();
    assert!(existing.to_string().contains("output already exists"));
    Ok(())
}

#[test]
fn interrupted_contact_does_not_count_as_sustained_loss() {
    let mut trace = vec![
        Sample {
            tick: 0,
            pad_z_m: 0.,
            pad_vz_m_s: 0.,
            parcel_z_m: 0.,
            parcel_vz_m_s: 0.,
            normal_n: [0.; 2],
            vertical_n: [0.; 2],
            receiver_n: 0.,
            other_vertical_n: 0.,
            jaw_command_n: 0.,
            lift_command_n: 0.
        };
        9
    ];
    for (i, s) in trace.iter_mut().enumerate() {
        s.tick = i as u32;
    }
    trace[3].normal_n[1] = 1.;
    assert_eq!(first_sustained(&trace, |s| s.normal_n == [0.; 2]), Some(4));
    assert_eq!(
        first_sustained(&trace[..8], |s| s.normal_n == [0.; 2]),
        None
    );
}

#[test]
fn checks_reject_wrong_outcomes_loads_and_stationary_grasps() -> Result<()> {
    let xml = centered_world(0.2)?;
    let sdf = sdformat::load_str(&xml, "world.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        &xml,
        "world.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let visual = gz_sim_cli::ArchiveVisuals::new(&sim)?;
    let e = episode(Trial::Hold, 0.2, &mut sim, &sdf, &visual, false)?;
    let mut report = summarize("test".into(), Trial::Hold, 0.2, &e.trace);
    validate(Trial::Hold, &report)?;
    assert!(validate(Trial::Drop, &report).is_err());
    report.pad_speed_at_preload_m_s = 0.;
    assert!(validate(Trial::Hold, &report).is_err());
    report.pad_speed_at_preload_m_s = 0.1;
    report.mean_normal_n[0] = f64::NAN;
    assert!(validate(Trial::Hold, &report).is_err());
    Ok(())
}

#[test]
fn malformed_world_wrong_clock_and_broken_recording_destinations_are_refused() -> Result<()> {
    let parent = tempfile::tempdir()?;
    let dir = parent.path();
    let xml = centered_world(0.2)?;
    let execute =
        |path: &Path, xml: &str| simulate_case(path, "test".into(), Trial::Hold, 0.2, xml, false);
    assert!(set_centered_inertia(&mut "bad xml".to_owned(), 0.2).is_err());
    assert!(set_centered_inertia(&mut "<sdf/>".to_owned(), 0.2).is_err());
    assert!(execute(dir, "<broken").is_err());
    assert!(
        execute(
            dir,
            &xml.replace("world name=\"default\"", "world name=\"renamed\"")
        )
        .is_err()
    );
    assert!(
        execute(
            dir,
            &xml.replace(">0.0002</max_step_size>", ">0.0004</max_step_size>")
        )
        .is_err()
    );
    assert!(execute(dir, &xml.replace(">0.5</mu", ">0.1</mu")).is_err());
    assert!(fs::read_dir(dir)?.next().is_none());

    for name in ["replay", "trace.jsonl", "world.sdf", "result.json"] {
        let owned = tempfile::tempdir_in(dir)?;
        let target = owned.path().join(name);
        if name == "replay" {
            fs::write(&target, "occupied")?;
        } else {
            fs::create_dir(&target)?;
        }
        assert!(execute(owned.path(), &xml).is_err());
    }
    fs::create_dir(dir.join("200g-hold"))?;
    assert!(run_case(dir, 200, Trial::Hold, false).is_err());
    assert!(
        run(Args {
            output: dir.join("absent").join("out"),
            verify_reset: false
        })
        .is_err()
    );
    Ok(())
}

#[test]
fn reset_journal_rejects_missing_and_changed_samples() -> Result<()> {
    let xml = centered_world(0.2)?;
    let mut sim = load_world_with_sdf_step(
        &xml,
        "world.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let rig = rig::Rig::with_offset(&mut sim, 0.);
    let sample = Sample::from_reading(0, rig.read(&sim), 0., 0.);
    let trace = [sample.clone()];
    assert!(verify_repeat(&trace, &[]).is_err());
    let mut changed = [sample];
    changed[0].jaw_command_n = 0.1;
    assert!(
        verify_repeat(&trace, &changed)
            .unwrap_err()
            .to_string()
            .contains("tick 0")
    );
    Ok(())
}

#[test]
fn a_broken_trace_stream_does_not_claim_complete_output() {
    use std::io;
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Fault {
        Record,
        Newline,
        Flush,
    }
    struct Broken(Fault);
    impl Write for Broken {
        fn write(&mut self, b: &[u8]) -> io::Result<usize> {
            if self.0 == Fault::Record || (self.0 == Fault::Newline && b == b"\n") {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            if self.0 == Fault::Flush {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            Ok(())
        }
    }
    let row = Sample {
        tick: 1,
        pad_z_m: 0.3,
        pad_vz_m_s: 0.,
        parcel_z_m: 0.3,
        parcel_vz_m_s: 0.,
        normal_n: [2.; 2],
        vertical_n: [1.; 2],
        receiver_n: 0.,
        other_vertical_n: 0.,
        jaw_command_n: 2.,
        lift_command_n: 0.,
    };
    for fault in [Fault::Record, Fault::Newline, Fault::Flush] {
        assert!(write_trace(Broken(fault), std::slice::from_ref(&row)).is_err());
    }
}

#[test]
fn an_offset_fixture_keeps_its_mirrored_center_and_the_new_box_is_centered() -> Result<()> {
    for mirror in [false, true] {
        let xml = rig::world(0.2, mirror, 0., 0., 0.19, false)?;
        let mut sim = load_world_with_sdf_step(
            &xml,
            "world.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )?;
        let reading = rig::Rig::new(&mut sim, mirror).read(&sim);
        let offset = if mirror { -0.0045 } else { 0.0045 };
        assert!((reading.parcel_com[0] - offset).abs() < 1e-12);
    }
    let xml = centered_world(0.2)?;
    let mut sim = load_world_with_sdf_step(
        &xml,
        "world.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let reading = rig::Rig::with_offset(&mut sim, 0.).read(&sim);
    assert!(reading.parcel_com[0].abs() < 1e-12);
    Ok(())
}
