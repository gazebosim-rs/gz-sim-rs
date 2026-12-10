// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::joint_posture::PostureMode;
use serde_json::Value;

#[test]
fn idle_pause_and_no_motor_commands_cannot_pass_as_a_walk() -> Result<()> {
    let mut sim = load(BASE)?;
    let robot = Robot::bind(&mut sim)?;
    assert!(robot.sample(&sim, 1).is_err());
    sim.set_paused(true);
    let start = robot.sample(&sim, 0)?;
    sim.tick()?;
    start.verify_repeat(&robot.sample(&sim, 0)?)?;
    sim.step_exact(80)?;
    let standing = robot.sample(&sim, 80)?;
    assert!(standing.loaded.iter().all(|v| *v));
    assert!(start.verify_repeat(&standing).is_err());
    sim.world_mut()
        .resource_mut::<JointPostures>()
        .get_mut(robot.id)
        .unwrap()
        .set_mode(PostureMode::Passive);
    sim.step_exact(1)?;
    assert!(
        robot
            .sample(&sim, 81)
            .unwrap_err()
            .to_string()
            .contains("missing joint efforts")
    );
    Ok(())
}

#[test]
fn fresh_directory_and_biped_required() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    assert!(run(tmp.path()).is_err());
    assert!(Args::try_parse_from(["walking_robot"]).is_err());
    assert!(Report::measure(&[]).is_err());
    let mut empty = load(
        r#"<sdf version="1.12"><world name="default"><physics name="tick" type="ignored"><max_step_size>0.001</max_step_size></physics></world></sdf>"#,
    )?;
    assert!(Robot::bind(&mut empty).is_err());
    Ok(())
}

#[test]
fn three_strides_reset_replay_and_rejection_of_corrupted_measurements() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let output = tmp.path().join("measured walk");
    let args = Args::try_parse_from([Path::new("walking_robot"), output.as_path()])?;
    let (report, mut trace) = run(&args.output)?;
    assert!(report.reset_verified);
    assert_eq!(report.steps, 6);
    assert_eq!(report.frames, 881);
    assert!(report.forward_m > 0.4 && report.peak_tilt_rad < 0.15);
    assert!(report.refined_ticks >= STEPS && report.refined_ticks < TICKS / 10);
    assert_eq!(trace[0].landing_substeps, 0);
    assert!(
        trace[1..]
            .iter()
            .all(|s| matches!(s.landing_substeps, 1 | 4))
    );
    for (i, p) in report.placements.iter().enumerate() {
        assert_eq!(p.foot, ["right", "left"][i % 2]);
        assert!(p.touchdown_tick - p.liftoff_tick > 1500);
        assert!(p.landing_impulse_ns > 0.001 && p.peak_clearance_m > 0.035);
        assert!(p.stance_drift_m < 0.005);
        assert_eq!(p.touchdown_substeps, 4);
    }
    let manifest: Value =
        serde_json::from_reader(File::open(output.join("replay/manifest.json"))?)?;
    assert_eq!(manifest["complete"], true);
    assert_eq!(manifest["frames"], 881);
    let logged = fs::read_to_string(output.join("trace.jsonl"))?;
    assert_eq!(logged.lines().count(), 881);
    for (i, line) in logged.lines().enumerate() {
        let row: Value = serde_json::from_str(line)?;
        assert_eq!(row["time_ns"], i * 50_000_000);
        assert_eq!(row["tick"], i * 50);
    }

    // Mutate recorded physics one fault at a time. Compare to the real
    // placement first, so these checks cannot pass just because of a short log.
    let reject = |t: &mut [Sample], i: usize, corrupt: fn(&mut Sample)| {
        let original = t[i].clone();
        corrupt(&mut t[i]);
        assert!(Report::measure(t).is_err());
        t[i] = original;
    };
    let first = &report.placements[0];
    reject(&mut trace, first.liftoff_tick - 1, |s| {
        s.loaded[1] = false;
        s.floor_impulse_ns = [0., 0.];
    });
    reject(&mut trace, first.touchdown_tick, |s| {
        s.foot_centers_m[1][0] = 0.
    });
    reject(&mut trace, first.liftoff_tick + 100, |s| {
        s.foot_centers_m[0][1] += 0.01
    });
    reject(&mut trace, 20, |s| s.velocity_m_s[1] = f64::NAN);
    reject(&mut trace, 42, |s| s.tilt_rad = 1.);
    reject(&mut trace, 3000, |s| s.foot_roll_rate_rad_s[1] = 15.);
    reject(&mut trace, 300, |s| s.sole_clearance_m[0] = -0.03);
    reject(&mut trace, 1000, |s| s.floor_impulse_ns[1] += 100.);
    reject(&mut trace, 1000, |s| s.landing_substeps = 0);
    reject(&mut trace, TICKS, |s| s.com_m[0] = 0.);
    reject(&mut trace, TICKS, |s| s.floor_impulse_ns[0] = 0.002);
    for s in &mut trace[..CYCLE] {
        s.loaded[1] = true;
        s.floor_impulse_ns[1] = 0.1;
    }
    assert!(Report::measure(&trace).is_err());
    Ok(())
}

#[test]
fn reject_corrupt_sensor_data_before_stride_analysis() -> Result<()> {
    let mut sim = load(&world())?;
    let robot = Robot::bind(&mut sim)?;
    sim.step_exact(1)?;
    let s = robot.sample(&sim, 1)?;
    s.validate(1, s.mass_kg)?;
    let reject = |edit: fn(&mut Sample)| {
        let mut bad = s.clone();
        edit(&mut bad);
        assert!(bad.validate(1, s.mass_kg).is_err());
    };
    reject(|x| x.time_ns += 1);
    reject(|x| x.tick = 0);
    reject(|x| x.mass_kg += 0.1);
    reject(|x| x.peak_effort_nm = f64::NAN);
    reject(|x| x.foot_centers_m[0][2] = f64::NAN);
    reject(|x| x.pelvis_m[0] = f64::INFINITY);
    reject(|x| x.toe_clearance_m[1] = f64::NAN);
    reject(|x| x.heel_clearance_m[0] = f64::NEG_INFINITY);
    reject(|x| x.sole_clearance_m[1] += 0.005);
    reject(|x| x.floor_impulse_ns[1] = -1.);
    reject(|x| x.floor_impulse_ns[0] = f64::NAN);
    reject(|x| x.loaded[0] = true);
    for mass in [0., -1., f64::INFINITY, f64::NAN] {
        let mut bad = s.clone();
        bad.mass_kg = mass;
        assert!(bad.validate(1, mass).is_err());
    }
    Ok(())
}

fn named(sim: &mut Simulation, name: &str) -> bevy_ecs::entity::Entity {
    let world = sim.world_mut();
    world
        .query::<(bevy_ecs::entity::Entity, &Name)>()
        .iter(world)
        .find(|(_, n)| n.0 == name)
        .unwrap()
        .0
}

#[test]
fn incomplete_sensor_bindings_fail_before_any_motion() -> Result<()> {
    let mut sim = load(BASE)?;
    for name in [
        "default::humanoid::pelvis",
        "default::humanoid::chest",
        "default::humanoid::left_foot",
        "default::humanoid::right_foot",
        "default::floor::ground",
    ] {
        let entity = named(&mut sim, name);
        let label = sim.world_mut().entity_mut(entity).take::<Name>().unwrap();
        assert!(
            Robot::bind(&mut sim)
                .err()
                .unwrap()
                .to_string()
                .contains(name)
        );
        sim.world_mut().entity_mut(entity).insert(label);
        let body = sim
            .world_mut()
            .entity_mut(entity)
            .take::<BodyHandle>()
            .unwrap();
        assert_eq!(
            Robot::bind(&mut sim).err().unwrap().to_string(),
            "missing physical body"
        );
        sim.world_mut().entity_mut(entity).insert(body);
    }
    let hand = named(&mut sim, "default::humanoid::left_hand");
    sim.world_mut().entity_mut(hand).remove::<BodyHandle>();
    assert_eq!(
        Robot::bind(&mut sim).err().unwrap().to_string(),
        "missing robot link"
    );
    assert_eq!(sim.elapsed(), Duration::ZERO);
    Ok(())
}

#[test]
fn reject_partial_actuation_and_missing_dynamic_owner() -> Result<()> {
    let without = |marker: &str| {
        BASE.lines()
            .filter(|line| !line.contains(marker))
            .collect::<Vec<_>>()
            .join("\n")
    };
    let mut missing = load(&without(r#"<actuator joint="left_knee_pitch""#))?;
    assert!(
        Robot::bind(&mut missing)
            .err()
            .unwrap()
            .to_string()
            .contains("30 actuators")
    );
    assert!(load(&without("gz-sim-switchable-articulation-system")).is_err());
    assert!(
        walk(&mut missing, 1, |_, _| panic!(
            "partial actuator set recorded"
        ))
        .is_err()
    );
    assert!(load("<sdf>").is_err());
    Ok(())
}

#[test]
fn broken_controller_or_floor_cannot_be_misread_as_zero_load() -> Result<()> {
    let mut sim = load(BASE)?;
    let robot = Robot::bind(&mut sim)?;
    sim.step_exact(60)?;
    let postures = sim.world_mut().remove_resource::<JointPostures>().unwrap();
    sim.world_mut().insert_resource(JointPostures::default());
    assert!(robot.sample(&sim, 60).is_err());
    assert!(Robot::bind(&mut sim).is_err());
    sim.world_mut().insert_resource(postures);
    let floor = named(&mut sim, "default::floor::ground");
    let body = sim.world().get::<BodyHandle>(floor).unwrap().id();
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(body)
    );
    assert!(robot.sample(&sim, 60).is_err());
    assert!(Robot::bind(&mut sim).is_err());
    sim.world_mut()
        .insert_resource(PhysicsBackend::from(MultiFidelityBackend::new([
            0., 0., -9.81,
        ])?));
    assert!(robot.sample(&sim, 60).is_err());
    Ok(())
}

#[test]
fn recorder_failure_stops_at_committed_tick_and_reset_restores_origin() -> Result<()> {
    let mut sim = load(&world())?;
    let failure = walk(&mut sim, 10, |_, s| {
        if s.tick == 3 {
            return Err(std::io::Error::from(std::io::ErrorKind::StorageFull).into());
        }
        Ok(())
    })
    .unwrap_err();
    assert_eq!(
        failure.downcast_ref::<std::io::Error>().unwrap().kind(),
        std::io::ErrorKind::StorageFull
    );
    assert_eq!(sim.elapsed(), Duration::from_millis(3));
    assert!(walk(&mut sim, 1, |_, _| panic!("stale recording")).is_err());
    reset_loaded_world(&mut sim, |_| ())?;
    walk(&mut sim, 1, |_, s| s.validate(s.tick, s.mass_kg))?;
    Ok(())
}

#[test]
fn reject_unmonitored_foot_load_and_disconnected_joint() -> Result<()> {
    let mut sim = load(BASE)?;
    // An incorrectly wired sensor must not silently classify an entire
    // supporting foot as airborne. Swap the two link labels, not the bodies.
    let hand = named(&mut sim, "default::humanoid::left_hand");
    let foot = named(&mut sim, "default::humanoid::left_foot");
    let hand_name = sim.world_mut().entity_mut(hand).take::<Name>().unwrap();
    let foot_name = sim.world_mut().entity_mut(foot).take::<Name>().unwrap();
    sim.world_mut().entity_mut(hand).insert(foot_name);
    sim.world_mut().entity_mut(foot).insert(hand_name);
    let robot = Robot::bind(&mut sim)?;
    sim.step_exact(60)?;
    assert!(
        robot
            .sample(&sim, 60)
            .unwrap_err()
            .to_string()
            .contains("non-foot ground reaction")
    );
    let mut sim = load(BASE)?;
    let robot = Robot::bind(&mut sim)?;
    sim.step_exact(1)?;
    let joint = sim
        .world()
        .resource::<JointPostures>()
        .get(robot.id)
        .unwrap()
        .axes()[0]
        .joint;
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove_joint(joint)
    );
    assert!(robot.sample(&sim, 1).is_err());
    Ok(())
}
