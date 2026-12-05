// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn args() -> Args {
    Args::parse_from(["humanoid_terrain", "out", "--ticks", "12000"])
}
fn load(xml: &str) -> Result<Simulation> {
    Ok(load_world_with_sdf_step(
        xml,
        "course.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?)
}

#[test]
fn load_and_poses_of_both_real_supports_repeat_across_reset() -> Result<()> {
    let a = args();
    let mut sim = load(&course(&a)?)?;
    let episode = |sim: &mut Simulation| -> Result<Vec<Sample>> {
        let robot = Robot::bind(sim, true)?;
        let mut cuts = vec![];
        let mut last = 0;
        for t in [500, 3200, 4900, 9000, 16500] {
            sim.step_exact(t - last)?;
            last = t;
            cuts.push(robot.observe(sim, t as u64, false)?);
        }
        Ok(cuts)
    };
    let first = episode(&mut sim)?;
    assert!(first[0].floor_impulse_ns.iter().all(|v| *v > 0.1));
    assert_eq!(first[1].floor_impulse_ns[1], 0.);
    assert!(first[2].sill_impulse_ns[1] > 0.001);
    assert!(first[4].sill_impulse_ns[0] > 0.001);
    gz_sim_scene::reset_loaded_world(&mut sim, |_| ())?;
    assert_eq!(first, episode(&mut sim)?);
    Ok(())
}

#[test]
fn invalid_requests_leave_existing_output_alone() -> Result<()> {
    let mut a = args();
    a.push_at = u64::MAX;
    assert!(course(&a).is_err());
    a.push_at = 3380;
    a.push_n = f64::INFINITY;
    assert!(course(&a).is_err());
    a.push_n = 1.;
    a.push_ticks = 0;
    assert!(course(&a).is_err());
    a.push_ticks = 80;
    a.ticks = 100;
    assert!(course(&a).is_err());
    a.push_n = 0.;
    a.reference_substeps = 2;
    assert!(course(&a).is_err());
    let out = tempfile::tempdir()?;
    let path = out.path().join("saved");
    std::fs::write(&path, b"preserve")?;
    a.output = path.clone();
    assert!(publish(a).is_err());
    assert_eq!(std::fs::read(path)?, b"preserve");
    let mut a = args();
    a.output = out.path().join("absent/trial");
    assert!(publish(a).is_err());
    let mut a = args();
    a.height_mm = 0.;
    a.ticks = 1;
    a.output = out.path().join("one");
    publish(a)?;
    let mut a = args();
    a.output = out.path().join("invalid");
    a.push_n = 1.;
    a.push_ticks = 0;
    assert!(publish(a).is_err());
    assert!(!out.path().join("invalid").exists());
    Ok(())
}

#[test]
fn swing_requires_sustained_stance_and_landing_before_recovery() {
    let mut report = ResultData {
        placements: vec![Placement::default()],
        ..Default::default()
    };
    let mut sample = |t, l, r| {
        report.update(Sample {
            tick: t,
            pelvis_height_m: 0.88,
            rear_sole_x_m: [0.2; 2],
            floor_impulse_ns: [l, r],
            ..Default::default()
        })
    };
    for t in 2200..2600 {
        sample(t, 0.7, 0.);
    }
    sample(2600, 0.35, 0.35);
    for t in 2601..3201 {
        sample(t, 0.7, 0.);
    }
    for t in 3201..3701 {
        sample(t, 0.35, 0.35);
    }
    assert_eq!(report.placements[0].unloaded_ticks, 600);
    assert_eq!(report.placements[0].landing_tick, Some(3201));
    assert!(report.recovered);
    report.update(Sample {
        tick: 3701,
        pelvis_height_m: 0.3,
        ..Default::default()
    });
    assert_eq!(report.first_fall, Some(3701));
    assert!(!report.recovered);
}

#[test]
fn touchdown_requires_sustained_stance_immediately_before_contact() {
    let mut placement = Placement::default();
    let mut feed = |tick, stance, swing| {
        let sample = Sample {
            tick,
            floor_impulse_ns: [stance, swing],
            ..Default::default()
        };
        placement.observe(tick, 0, &sample);
        placement.landing_tick
    };
    for tick in 2200..2700 {
        assert_eq!(feed(tick, 0.7, 0.), None);
    }
    // Losing verified stance before the swing foot touches resets the clock.
    assert_eq!(feed(2700, 0.05, 0.), None);
    assert_eq!(feed(2701, 0.3, 0.4), None);
    for tick in 2702..3202 {
        assert_eq!(feed(tick, 0.7, 0.), None);
    }
    assert_eq!(feed(3202, 0.3, 0.4), Some(3202));
    assert_eq!(placement.unloaded_ticks, 500);
}

#[test]
fn stale_scene_bindings_refuse_measurement() -> Result<()> {
    let xml = course(&args())?;
    let mut sim = load(&xml)?;
    let mut r = Robot::bind(&sim, true)?;
    let floor = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::floor::ground")
        })
        .unwrap()
        .id();
    sim.world_mut().entity_mut(floor).remove::<BodyHandle>();
    assert!(Robot::bind(&sim, true).is_err());
    r.id = u64::MAX;
    assert!(r.observe(&sim, 0, false).is_err());
    let mut sim = load(&xml)?;
    let id = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::humanoid"))
        .unwrap()
        .id();
    sim.world_mut().entity_mut(id).remove::<EntityId>();
    assert!(Robot::bind(&sim, true).is_err());
    sim.world_mut().entity_mut(id).remove::<Name>();
    assert!(Robot::bind(&sim, true).is_err());
    assert!(
        Robot::bind(
            &load(&course(&Args {
                height_mm: 0.,
                ..args()
            })?)?,
            true
        )
        .is_err()
    );
    Ok(())
}

#[test]
fn partial_rig_and_retired_support_cannot_produce_a_whole_robot_receipt() -> Result<()> {
    let shortened = BASE
        .lines()
        .filter(|line| !line.contains("<actuator joint=\"right_wrist_pitch\""))
        .collect::<Vec<_>>()
        .join("\n");
    assert!(Robot::bind(&load(&shortened)?, false).is_err());
    let xml = course(&args())?;
    let mut sim = load(&xml)?;
    let rig = Robot::bind(&sim, true)?;
    sim.step_exact(10)?;
    let sill = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::sill"))
        .and_then(|e| e.get::<EntityId>().map(|id| id.get()))
        .unwrap();
    gz_sim_scene::remove_model(&mut sim, sill)?;
    assert!(rig.observe(&sim, 10, true).is_err());
    assert!(Robot::bind(&sim, true).is_err());
    sim.world_mut().insert_resource(JointPostures::default());
    assert!(Robot::bind(&sim, false).is_err());
    Ok(())
}

#[test]
fn missing_body_and_joint_state_abort_sampling() -> Result<()> {
    let xml = course(&args())?;
    for (name, joint) in [
        ("default::humanoid::left_hip_roll", true),
        ("default::humanoid::chest", false),
    ] {
        let mut sim = load(&xml)?;
        let rig = Robot::bind(&sim, true)?;
        let entity = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
            .unwrap();
        if joint {
            let id = entity.get::<gz_sim_scene::JointHandle>().unwrap().id();
            assert!(
                sim.world_mut()
                    .resource_mut::<PhysicsBackend>()
                    .remove_joint(id)
            );
        } else {
            let id = entity.get::<BodyHandle>().unwrap().id();
            assert!(sim.world_mut().resource_mut::<PhysicsBackend>().remove(id));
        }
        assert!(rig.observe(&sim, 0, false).is_err());
    }
    let mut sim = load(&xml)?;
    let chest = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::humanoid::chest")
        })
        .unwrap()
        .id();
    sim.world_mut().entity_mut(chest).remove::<BodyHandle>();
    assert!(Robot::bind(&sim, true).is_err());
    Ok(())
}

#[test]
fn invalid_output_entries_or_full_media_cannot_report_a_finished_trial() -> Result<()> {
    let mut a = args();
    a.ticks = 2;
    let parent = tempfile::tempdir()?;
    assert!(run(&a, &parent.path().join("missing")).is_err());
    for leaf in ["world.sdf", "trace.jsonl", "replay", "result.json"] {
        let dir = tempfile::tempdir()?;
        if leaf == "replay" {
            std::fs::write(dir.path().join(leaf), b"existing replay")?;
        } else {
            std::fs::create_dir(dir.path().join(leaf))?;
        }
        assert!(run(&a, dir.path()).is_err(), "{leaf}");
    }
    #[cfg(target_os = "linux")]
    for ticks in [2, 50] {
        let dir = tempfile::tempdir()?;
        std::os::unix::fs::symlink("/dev/full", dir.path().join("trace.jsonl"))?;
        a.ticks = ticks;
        assert!(run(&a, dir.path()).is_err());
        assert!(!dir.path().join("result.json").exists());
    }
    Ok(())
}

#[test]
fn unrelated_load_on_the_floor_does_not_score_as_a_fallen_robot() -> Result<()> {
    use gz_physics::{BodySpec, Shape};
    let mut sim = load(&course(&args())?)?;
    let robot = Robot::bind(&sim, true)?;
    let floor = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::floor::ground")
        })
        .unwrap()
        .get::<BodyHandle>()
        .unwrap()
        .id();
    let boxes = [0.05, 0.15].map(|z| {
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .spawn_link(
                BodySpec {
                    position: [-1., 0., z],
                    velocity: [0.; 3],
                    mass: Some(1.),
                    shape: Shape::Box {
                        half_extents: [0.05; 3],
                    },
                },
                Default::default(),
                None,
            )
            .unwrap()
    });
    sim.step_exact(80)?;
    let native = sim
        .world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<MultiFidelityBackend>()
        .unwrap();
    assert!(native.normal_reaction_on(boxes[0], floor)?.unwrap().impulse[2] > 0.015);
    assert!(
        native
            .normal_reaction_on(boxes[1], boxes[0])?
            .unwrap()
            .impulse[2]
            > 0.005
    );
    for refined in [false, true] {
        let sample = robot.observe(&sim, 80, refined)?;
        assert_eq!(sample.other_support_impulse_ns, 0.);
        assert!(sample.floor_impulse_ns.iter().all(|j| *j > 0.01));
    }
    Ok(())
}

#[test]
fn renamed_measurement_links_cannot_be_confused_with_the_expected_body() -> Result<()> {
    let xml = course(&args())?;
    for name in ["pelvis", "chest", "left_foot", "right_foot"] {
        let mut sim = load(&xml)?;
        let full = format!("default::humanoid::{name}");
        let entity = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == full))
            .unwrap()
            .id();
        sim.world_mut()
            .entity_mut(entity)
            .insert(Name(format!("{full}_retired")));
        let err = Robot::bind(&sim, true).err().unwrap();
        assert!(err.to_string().contains(&full), "{err}");
    }
    Ok(())
}

#[test]
fn fractional_height_reaches_course_and_report_without_rounding_whole_heights() -> Result<()> {
    for bad in [
        "", ".", "-1", "80.001", "0.0001", "10mm", "NaN", "1e-5", "1.2.3",
    ] {
        assert!(Args::try_parse_from(["walk", "out", "--height-mm", bad]).is_err());
    }
    for (input, expected) in [
        ("0", "0"),
        ("+05", "5"),
        ("5.000", "5"),
        ("5.25", "5.25"),
        ("79.999", "79.999"),
        ("80", "80"),
    ] {
        let args = Args::try_parse_from(["walk", "out", "--height-mm", input])?;
        let report = ResultData {
            height_mm: args.height_mm,
            ..Default::default()
        };
        assert_eq!(
            serde_json::to_value(report)?["height_mm"].to_string(),
            expected
        );
        let xml = course(&args)?;
        if expected == "0" {
            assert!(!xml.contains("model name=\"sill\""));
        } else {
            let rise = expected.parse::<f64>()? * 0.001;
            assert_eq!(
                xml.matches(&format!("<size>1.2 1 {rise}</size>")).count(),
                2
            );
        }
    }
    Ok(())
}
