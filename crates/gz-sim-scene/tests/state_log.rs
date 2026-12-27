// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Two runs log the same text for as long as they are the same run, and the
//! comparison names the step and value where they stop being.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    Name, PhysicsEngine, first_state_difference, load_world_with_sdf_step, set_battery_draining,
    set_battery_power_load, set_diff_drive_command, state_hash, write_state,
};
use sdformat::NoResources;

const ROBOT: &str = include_str!("../../../examples/m8_diff_drive.sdf");
const BATTERY: &str = "<plugin name='gz::sim::systems::LinearBatteryPlugin' \
    filename='gz-sim-linearbatteryplugin-system'><battery_name>pack</battery_name>\
    <voltage>12</voltage><open_circuit_voltage_constant_coef>12</open_circuit_voltage_constant_coef>\
    <capacity>1</capacity><power_load>0</power_load><start_draining>false</start_draining></plugin>";

fn load() -> Simulation {
    let (before, after) = ROBOT.rsplit_once("</model>").unwrap();
    let xml = [before, BATTERY, "</model>", after].concat();
    let engine = PhysicsEngine::MultiFidelity;
    load_world_with_sdf_step(&xml, "log.sdf", "default", &NoResources, engine).unwrap()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let entity = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    entity.unwrap().get::<EntityId>().unwrap().get()
}

/// Log 30 steps, with `change` made before the 21st.
fn log(change: impl FnOnce(&mut Simulation, u64)) -> String {
    let mut sim = load();
    let robot = id(&sim, "default::robot");
    set_diff_drive_command(&mut sim, robot, 0.5, 0.2).unwrap();
    let mut change = Some(change);
    let mut log = Vec::new();
    for step in 0..30 {
        if step == 20 {
            change.take().unwrap()(&mut sim, robot);
        }
        sim.step_exact(1).unwrap();
        write_state(&sim, &mut log).unwrap();
    }
    String::from_utf8(log).unwrap()
}

#[test]
fn the_same_inputs_log_the_same_run() {
    let first = log(|_, _| {});
    let second = log(|_, _| {});
    assert_eq!(first, second);
    let difference = first_state_difference(first.as_bytes(), second.as_bytes());
    assert_eq!(difference.unwrap(), None);
    // 30 different states, in their order.
    let steps: Vec<_> = first.lines().filter(|l| l.starts_with("step ")).collect();
    let hashes: std::collections::BTreeSet<_> = steps
        .iter()
        .map(|l| l.rsplit_once(' ').unwrap().1)
        .collect();
    assert_eq!((steps.len(), hashes.len()), (30, 30));
    assert!(steps[29].starts_with("step 0 30000000 "), "{}", steps[29]);
}

#[test]
fn another_input_differs_from_its_own_step_on() {
    let first = log(|_, _| {});
    let second = log(|sim, robot| set_diff_drive_command(sim, robot, 0.5, -0.2).unwrap());
    let found = first_state_difference(first.as_bytes(), second.as_bytes());
    let found = found.unwrap().expect("a difference");
    // Given before the 21st step; the drive moves the wheels on it a step later.
    assert_eq!(found.step, "0 22000000");
    let [a, b] = found.lines.map(Option::unwrap);
    let field = |line: &str| {
        line.split(' ')
            .take(2)
            .map(str::to_owned)
            .collect::<Vec<_>>()
    };
    assert_eq!(field(&a), field(&b));
    assert_ne!(a, b);
}

#[test]
fn a_hash_that_differs_is_told_before_what_follows_it() {
    let first = "step 0 1 aa\nrow\n";
    let second = "step 0 1 ab\nrow\nstep 0 2 ac\n";
    for logs in [[first, second], [second, first]] {
        let found = first_state_difference(logs[0].as_bytes(), logs[1].as_bytes());
        let found = found.unwrap().expect("a difference");
        assert_eq!(found.step, "0 1");
        let heads = logs.map(|log| log.lines().next().map(str::to_owned));
        assert_eq!(found.lines, heads);
    }
}

#[test]
fn a_battery_alone_is_told_apart() {
    let drain = |watts| {
        log(move |sim, robot| {
            set_battery_draining(sim, robot, true).unwrap();
            set_battery_power_load(sim, robot, robot, watts).unwrap();
        })
    };
    let (first, second) = (drain(10.0), drain(11.0));
    let found = first_state_difference(first.as_bytes(), second.as_bytes());
    let found = found.unwrap().expect("a difference");
    for line in found.lines.map(Option::unwrap) {
        assert!(line.contains(" battery_charge "), "{line}");
        assert!(line.ends_with(" default::robot"), "{line}");
    }
}

#[test]
fn every_kind_of_state_is_logged_and_reads_back_exactly() {
    let mut sim = load();
    let robot = id(&sim, "default::robot");
    set_diff_drive_command(&mut sim, robot, 0.5, 0.2).unwrap();
    sim.step_exact(100).unwrap();
    let mut log = Vec::new();
    write_state(&sim, &mut log).unwrap();
    let log = String::from_utf8(log).unwrap();
    let hash = format!("{:016x}", state_hash(&sim));
    assert_eq!(
        log.lines().next().unwrap(),
        format!("step 0 100000000 {hash}")
    );

    let row = |field: &str, name: &str| -> Vec<f64> {
        let entity = id(&sim, name);
        let start = format!("{entity} {field} ");
        let mut rows = log.lines().filter(|l| l.starts_with(&start));
        let row = rows.next().unwrap_or_else(|| panic!("no {start}{name}"));
        assert_eq!(rows.next(), None);
        let values = row
            .strip_prefix(&start)
            .unwrap()
            .strip_suffix(name)
            .unwrap();
        values
            .split_whitespace()
            .map(|v| v.parse().unwrap())
            .collect()
    };
    let base = "default::robot::base_link";
    let entity = gz_sim_core::entity_by_id(sim.world(), id(&sim, base)).unwrap();
    let pose = sim.world().get::<gz_sim_scene::WorldPose>(entity).unwrap();
    let velocity = sim.world().get::<gz_sim_scene::Velocity>(entity).unwrap();
    assert_eq!(row("position", base), pose.translation);
    assert_eq!(row("orientation", base), pose.rotation);
    assert_eq!(row("linear_velocity", base), velocity.linear);
    assert_eq!(row("angular_velocity", base), velocity.angular);
    let (_, joint) = sim
        .world()
        .iter_entities()
        .filter_map(|e| Some((e.get::<gz_sim_scene::JointSample>()?, &e.get::<Name>()?.0)))
        .next()
        .expect("a wheel joint");
    assert_eq!(row("joint_position", joint).len(), 1);
    assert!(row("joint_velocity", joint)[0].abs() > 0.1);
}

#[test]
fn logs_of_other_steps_or_lengths_differ() {
    let whole = "step 0 1 aa\n1 position 0.0 a\nstep 0 2 bb\n1 position 1.0 a\n";
    let find = |other: &str| {
        let found = first_state_difference(whole.as_bytes(), other.as_bytes()).unwrap();
        let found = found.expect("a difference");
        (found.step, found.lines.map(Option::unwrap_or_default))
    };
    // It ended early.
    let short = &whole[..whole.find("step 0 2").unwrap()];
    assert_eq!(
        find(short),
        ("0 1".into(), ["step 0 2 bb".into(), String::new()])
    );
    // It logged another step.
    assert_eq!(
        find(&whole.replace("step 0 2 bb", "step 0 3 bb")),
        ("0 1".into(), ["step 0 2 bb".into(), "step 0 3 bb".into()])
    );
    // Its hash is of something else.
    assert_eq!(
        find(&whole.replace("step 0 1 aa", "step 0 1 ab")),
        ("0 1".into(), ["step 0 1 aa".into(), "step 0 1 ab".into()])
    );
    assert_eq!(
        find(&whole.replace("step 0 2 bb", "step 0 2 bc")),
        ("0 2".into(), ["step 0 2 bb".into(), "step 0 2 bc".into()])
    );
    for other in ["", "not a log\n"] {
        for (a, b) in [(other, other), (whole, other), (other, whole)] {
            let error = first_state_difference(a.as_bytes(), b.as_bytes()).unwrap_err();
            assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
        }
    }
    // It has another entity.
    assert_eq!(
        find(&whole.replace("1 position 1.0 a", "2 position 1.0 b")),
        (
            "0 2".into(),
            ["1 position 1.0 a".into(), "2 position 1.0 b".into()]
        )
    );
}

/// The rows of an example world after some steps, each split at its spaces.
fn example(file: &str, steps: u64) -> (Simulation, Vec<Vec<String>>) {
    let path = format!(
        "{}/../../examples/worlds/{file}",
        env!("CARGO_MANIFEST_DIR")
    );
    let xml = std::fs::read_to_string(path).unwrap();
    let world = xml.split_once("<world name=\"").unwrap().1;
    let world = world.split_once('"').unwrap().0;
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim = load_world_with_sdf_step(&xml, file, world, &NoResources, engine).unwrap();
    sim.step_exact(steps).unwrap();
    let rows = rows(&sim);
    (sim, rows)
}

fn rows(sim: &Simulation) -> Vec<Vec<String>> {
    let mut log = Vec::new();
    write_state(sim, &mut log).unwrap();
    let log = String::from_utf8(log).unwrap();
    let split = |line: &str| line.split(' ').map(str::to_owned).collect();
    log.lines().skip(1).map(split).collect()
}

/// The values of `id`'s row for `field`.
fn values(rows: &[Vec<String>], id: u64, field: &str) -> Vec<f64> {
    let mut found = rows
        .iter()
        .filter(|row| row[0] == id.to_string() && row[1] == field);
    let row = found.next().unwrap_or_else(|| panic!("no {id} {field}"));
    assert!(found.next().is_none());
    row[2..row.len() - 1]
        .iter()
        .map(|value| value.parse().unwrap())
        .collect()
}

#[test]
fn joints_of_several_axes_and_particles_are_logged() {
    use gz_sim_scene::{BallJointSample, UniversalJointSample, deformable};
    let (sim, rows) = example("local_robot_universal_springs.sdf", 100);
    let wrist = id(&sim, "default::robot::wrist");
    let entity = gz_sim_core::entity_by_id(sim.world(), wrist).unwrap();
    let state = &sim
        .world()
        .get::<UniversalJointSample>(entity)
        .unwrap()
        .state;
    assert!(state.velocity.iter().all(|v| *v != 0.0));
    assert_eq!(values(&rows, wrist, "joint_position"), state.position);
    assert_eq!(values(&rows, wrist, "joint_velocity"), state.velocity);

    let (sim, rows) = example("local_robot_joints.sdf", 100);
    let mut balls = sim.world().iter_entities();
    let ball = balls.find(|e| e.contains::<BallJointSample>()).unwrap();
    let state = &ball.get::<BallJointSample>().unwrap().state;
    let ball = ball.get::<EntityId>().unwrap().get();
    assert_eq!(values(&rows, ball, "joint_orientation"), state.orientation);
    assert_eq!(
        values(&rows, ball, "joint_velocity"),
        state.angular_velocity
    );

    let (sim, rows) = example("local_cloth_conveyor.sdf", 100);
    let (_, cloth) = deformable::bodies(&sim).next().unwrap();
    let name = deformable::bodies(&sim).next().unwrap().0;
    let rows: Vec<_> = rows
        .into_iter()
        .filter(|r| r.last().unwrap() == name)
        .collect();
    assert_eq!(rows.len(), 2 * cloth.particles().len());
    for (index, particle) in cloth.particles().iter().enumerate() {
        let index = index as u64;
        assert_eq!(values(&rows, index, "particle_position"), particle.position);
        assert_eq!(values(&rows, index, "particle_velocity"), particle.velocity);
    }
}

#[test]
fn rows_stand_in_order_of_their_ids_and_names_keep_to_their_line() {
    let still = |name: &str, x: u8| {
        format!(
            "<model name='{name}'><static>true</static><pose>{x} 9 0 0 0 0</pose><link name='l&#10;step 0 9 ff'>\
             <collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link></model>"
        )
    };
    let models: String = (0..4).map(|i| still(&format!("m{i}"), 2 * i)).collect();
    let xml = format!(
        "<sdf version='1.12'><world name='default'><physics type='ode'><max_step_size>0.001\
         </max_step_size></physics>{models}</world></sdf>"
    );
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim =
        load_world_with_sdf_step(&xml, "log.sdf", "default", &NoResources, engine).unwrap();
    let first = rows(&sim);
    let ids: Vec<u64> = first.iter().map(|row| row[0].parse().unwrap()).collect();
    assert!(ids.len() >= 8 && ids.is_sorted(), "{ids:?}");
    // The world hands out its entities in another order after this.
    for name in ["default::m2", "default::m0"] {
        let model = id(&sim, name);
        gz_sim_scene::remove_model(&mut sim, model).unwrap();
        sim.step_exact(1).unwrap();
    }
    gz_sim_scene::reset_loaded_world(&mut sim, |_| ()).unwrap();
    let stored: Vec<_> = sim
        .world()
        .iter_entities()
        .filter(|e| e.contains::<gz_sim_scene::WorldPose>())
        .map(|e| e.get::<EntityId>().unwrap().get())
        .collect();
    assert!(!stored.is_sorted(), "{stored:?}");
    assert_eq!(rows(&sim), first);
}

#[test]
fn a_step_that_failed_has_no_state() {
    let mut sim = load();
    sim.step_exact(10).unwrap();
    sim.add_systems(
        gz_sim_core::Phase::PostStep,
        |fault: bevy_ecs::prelude::Res<gz_sim_core::StepFault>| {
            fault.report(std::io::Error::other("no"));
        },
    );
    assert!(sim.step_exact(1).is_err());
    let mut log = Vec::new();
    assert!(write_state(&sim, &mut log).is_err());
    assert!(log.is_empty());
}
