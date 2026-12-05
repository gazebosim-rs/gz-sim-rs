// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn load(xml: &str, engine: PhysicsEngine) -> Result<Simulation> {
    Ok(load_world_with_sdf_step(
        xml,
        "turn.sdf",
        "default",
        &sdformat::NoResources,
        engine,
    )?)
}

#[test]
fn malformed_course_and_missing_ground_refuse_to_produce_a_report() -> Result<()> {
    let out = tempfile::tempdir()?;
    let args = Args::parse_from(["drive", "out", "turn-stop"]);
    let xml = course::world(&args);
    let sdf = sdformat::load_str(&xml, "turn.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml, PhysicsEngine::MultiFidelity)?;
    let other_clock = xml.replace(">0.001</max_step_size>", ">0.002</max_step_size>");
    assert!(
        execute(1.07, &args, out.path(), &other_clock, &sdf, &mut sim)
            .unwrap_err()
            .to_string()
            .contains("1 ms primary clock")
    );

    let missing_tile = xml.replace("approach_left", "missing_tile");
    let mut incomplete = load(&missing_tile, PhysicsEngine::MultiFidelity)?;
    for (scene, robot) in [(&xml, &mut incomplete), (&missing_tile, &mut sim)] {
        let err = execute(1.07, &args, out.path(), scene, &sdf, robot).unwrap_err();
        assert!(
            err.to_string()
                .contains("missing default::approach_left::surface")
        );
    }
    let no_world = xml.replace("<world name=\"default\">", "<world name=\"other\">");
    assert!(execute(1.07, &args, out.path(), &no_world, &sdf, &mut sim).is_err());
    let body = sim
        .world()
        .iter_entities()
        .find(|entity| {
            entity
                .get::<gz_sim_scene::Name>()
                .is_some_and(|name| name.0 == "default::vehicle::left_wheel")
        })
        .unwrap()
        .get::<gz_sim_scene::BodyHandle>()
        .unwrap()
        .id();
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(body)
    );
    assert!(
        Run::new(&sim)
            .err()
            .unwrap()
            .to_string()
            .contains("missing bound body")
    );
    assert_eq!(fs::read_dir(out.path())?.count(), 0);
    Ok(())
}

#[test]
fn invalid_drive_input_and_mismatched_catalog_abort_before_recording() -> Result<()> {
    let args = Args::parse_from(["drive", "out", "turn-stop"]);
    let xml = course::world(&args);
    let mut sim = load(&xml, PhysicsEngine::MultiFidelity)?;
    let mut run = Run::new(&sim)?;
    let error = run.step(&mut sim, [f64::NAN, 0.], 1, false).unwrap_err();
    assert!(error.to_string().contains("finite"));
    assert!(run.trial.costs.is_empty());
    let other = xml.replace("<world name=\"default\">", "<world name=\"other\">");
    let other_sdf = sdformat::load_str(&other, "other.sdf", &sdformat::NoResources)?;
    assert!(run.frame(&sim, &other_sdf).is_err());
    assert!(run.trial.frames.is_empty());
    let out = tempfile::tempdir()?;
    assert!(execute(1.07, &args, out.path(), &xml, &other_sdf, &mut sim).is_err());
    assert_eq!(fs::read_dir(out.path())?.count(), 0);
    Ok(())
}

#[test]
fn write_failures_for_either_recording_propagate_to_the_operator() -> Result<()> {
    let args = Args::parse_from(["drive", "out", "--surface", "dry", "turn-stop"]);
    let xml = course::world(&args);
    let sdf = sdformat::load_str(&xml, "turn.sdf", &sdformat::NoResources)?;
    for name in [
        "world.sdf",
        "result.json",
        "timings.json",
        "trace.jsonl",
        "replay",
        "fine-trace.jsonl",
        "fine-replay",
    ] {
        let out = tempfile::tempdir()?;
        let blocked = out.path().join(name);
        if name.ends_with("replay") {
            fs::write(&blocked, "operator file")?;
        } else {
            fs::create_dir(&blocked)?;
        }
        let mut sim = load(&xml, PhysicsEngine::MultiFidelity)?;
        assert!(
            execute(1.07, &args, out.path(), &xml, &sdf, &mut sim).is_err(),
            "{name}"
        );
        if name.ends_with("replay") {
            assert_eq!(fs::read_to_string(blocked)?, "operator file");
        } else {
            assert!(blocked.is_dir());
        }
    }
    Ok(())
}

#[cfg(target_os = "linux")]
#[test]
fn a_full_filesystem_is_reported_on_buffered_trace_writes_and_flush() -> Result<()> {
    use std::os::unix::fs::symlink;

    let args = Args::parse_from(["drive", "out", "turn-stop"]);
    let sim = load(&course::world(&args), PhysicsEngine::MultiFidelity)?;
    for samples in [1, 512] {
        let out = tempfile::tempdir()?;
        symlink("/dev/full", out.path().join("trace.jsonl"))?;
        let mut run = Run::new(&sim)?;
        run.trial.samples.resize(samples, Sample::default());
        let err = run.save(out.path(), false).unwrap_err();
        assert!(err.to_string().contains("No space left on device"));
        assert!(!out.path().join("replay").exists());
    }
    Ok(())
}

#[test]
fn a_fault_at_either_solver_tick_aborts_the_incomplete_public_interval() -> Result<()> {
    use bevy_ecs::prelude::Res;
    use gz_sim_core::{Phase, StepFault, UpdateInfo};

    let args = Args::parse_from(["drive", "out", "--surface", "dry", "turn-stop"]);
    let xml = course::world(&args);
    for failed_tick in [1, 2] {
        let mut sim = load(&xml, PhysicsEngine::MultiFidelity)?;
        let sdf = sdformat::load_str(&xml, "turn.sdf", &sdformat::NoResources)?;
        sim.add_systems(
            Phase::Finalize,
            move |info: Res<UpdateInfo>, fault: Res<StepFault>| {
                if info.iteration == failed_tick {
                    fault.report(std::io::Error::other("contact sensor fault"));
                }
            },
        );
        let out = tempfile::tempdir()?;
        assert!(execute(1.07, &args, out.path(), &xml, &sdf, &mut sim).is_err());
        assert_eq!(sim.fault().unwrap().to_string(), "contact sensor fault");
        assert_eq!(fs::read_dir(out.path())?.count(), 0);

        let mut fine = load(&xml, PhysicsEngine::MultiFidelity)?;
        let mut run = Run::new(&fine)?;
        fine.add_systems(
            Phase::Finalize,
            move |info: Res<UpdateInfo>, fault: Res<StepFault>| {
                if info.iteration == failed_tick {
                    fault.report(std::io::Error::other("unavailable wheel contact"));
                }
            },
        );
        assert!(run.step(&mut fine, [0., 0.], 4, false).is_err());
        assert_eq!(
            fine.fault().unwrap().to_string(),
            "unavailable wheel contact"
        );
        assert_eq!(run.trial.samples.len(), 1);
        assert!(run.trial.costs.is_empty());
    }
    Ok(())
}
