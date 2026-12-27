// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real admitted M8 graphs; no original-System or no-slip trajectory oracle.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
<<<<<<< ours
    DiffDriveCommandError, DiffDriveSample, EntityKind, LoadError, MAX_DIFF_DRIVES, Name,
    PhysicsEngine, SceneResetError, WorldLoadOptions, WorldPose, WorldRuntimeOptions,
    diff_drive_binding_matches, initial_diff_drive_configurations,
    initial_diff_drive_configurations_with_identity, load_world_with_runtime,
    load_world_with_sdf_step, remove_model, reset_loaded_world, set_diff_drive_command,
||||||| base
    DiffDriveCommandError, DiffDriveSample, EntityKind, MAX_DIFF_DRIVES, Name, PhysicsEngine,
    SceneResetError, WorldLoadOptions, WorldPose, WorldRuntimeOptions, diff_drive_binding_matches,
    initial_diff_drive_configurations, initial_diff_drive_configurations_with_identity,
    load_world_with_runtime, load_world_with_sdf_step, remove_model, reset_loaded_world,
    set_diff_drive_command,
=======
    DiffDriveCommandError, DiffDriveSample, EntityKind, MAX_DIFF_DRIVES, Name, PhysicsEngine,
    SceneResetError, WorldPose, diff_drive_binding_matches, initial_diff_drive_configurations,
    initial_diff_drive_configurations_with_identity, load_world_with_sdf_step, remove_model,
    reset_loaded_world, set_diff_drive_command,
>>>>>>> theirs
};
use std::{collections::BTreeMap, time::Duration};
const XML: &str = include_str!("../../../examples/m8_diff_drive.sdf");

fn fleet_xml(count: usize) -> String {
    let begin = XML.find("<model name=\"robot\"").unwrap();
    let end = begin + XML[begin..].find("</model>").unwrap() + "</model>".len();
    let robot = &XML[begin..end];
    let models = (0..count)
        .map(|index| {
            let x = if index.is_multiple_of(2) { -1.25 } else { 1.25 };
            let y = -2.25 + (index / 2) as f64 * 1.5;
            robot
                .replace("name=\"robot\"", &format!("name=\"fleet_{index}\""))
                .replace(
                    "<pose>0 0 0.2 0 0 0</pose>",
                    &format!("<pose>{x} {y} 0.2 0 0 0</pose>"),
                )
                .replace("/model/robot/cmd_vel", &format!("/fleet/{index}/cmd_vel"))
                .replace("/model/robot/odometry", &format!("/fleet/{index}/odom"))
                .replace("robot/odom", &format!("fleet_{index}_odom"))
                .replace("robot/base_link", &format!("fleet_{index}_base"))
        })
        .collect::<Vec<_>>()
        .join("");
    XML.replacen(robot, &models, 1)
}

fn pair_xml() -> String {
    let begin = XML.find("<model name=\"robot\"").unwrap();
    let end = begin + XML[begin..].find("</model>").unwrap() + "</model>".len();
    let robot = &XML[begin..end];
    let owner = |side: &str, y: i32| {
        robot
            .replace("name=\"robot\"", &format!("name=\"robot_{side}\""))
            .replace(
                "<pose>0 0 0.2 0 0 0</pose>",
                &format!("<pose>0 {y} 0.2 0 0 0</pose>"),
            )
            .replace("/model/robot/cmd_vel", &format!("/m59/{side}/cmd_vel"))
            .replace("/model/robot/odometry", &format!("/m59/{side}/odom"))
            .replace("robot/odom", &format!("m59_{side}_odom"))
            .replace("robot/base_link", &format!("m59_{side}_base"))
    };
    XML.replacen(robot, &(owner("left", -2) + &owner("right", 2)), 1)
}
fn load(xml: &str, engine: PhysicsEngine) -> Result<Simulation, LoadError> {
    load_world_with_sdf_step(xml, "drives.sdf", "default", &sdformat::NoResources, engine)
}
fn identities(sim: &Simulation) -> BTreeMap<String, u64> {
    initial_diff_drive_configurations_with_identity(sim)
        .unwrap()
        .map(|row| {
            assert_ne!(row.id, 0);
            assert_eq!(row.kind, EntityKind::Model);
            let entity = entity_by_id(sim.world(), row.id).unwrap();
            assert_eq!(sim.world().get::<EntityId>(entity).unwrap().get(), row.id);
            assert_eq!(sim.world().get::<Name>(entity).unwrap().0, row.name);
            assert!(row.parent.is_some());
            (row.configuration.model_name.clone(), row.id)
        })
        .collect()
}
#[test]
fn two_real_drive_models_receive_independent_commands_and_measured_encoder_motion() {
    assert!(matches!(
        initial_diff_drive_configurations_with_identity(
            &Simulation::new(Duration::from_millis(1)).unwrap()
        ),
        Err(SceneResetError::MissingInitialState)
    ));
    let mut sim = load(&pair_xml(), PhysicsEngine::Rapier).unwrap();
    let ids = identities(&sim);
    assert_eq!(ids.len(), 2);
    assert_eq!(initial_diff_drive_configurations(&sim).unwrap().count(), 2);
    let left = ids["robot_left"];
    let right = ids["robot_right"];
    assert!(diff_drive_binding_matches(&sim, left) && diff_drive_binding_matches(&sim, right));
    set_diff_drive_command(&mut sim, left, 0.4, 0.0).unwrap();
    set_diff_drive_command(&mut sim, right, -0.4, 0.0).unwrap();
    sim.step_exact(1000).unwrap();
    for (id, sign) in [(left, 1.0), (right, -1.0)] {
        let entity = entity_by_id(sim.world(), id).unwrap();
        let sample = sim.world().get::<DiffDriveSample>(entity).unwrap();
        assert_eq!((sample.time, sample.epoch), (Duration::from_secs(1), 0));
        assert!(
            sample
                .pose
                .into_iter()
                .chain(sample.twist)
                .all(f64::is_finite)
        );
        assert!(sample.pose[0] * sign > 0.01);
        assert!(sim.world().get::<WorldPose>(entity).unwrap().translation[0] * sign > 0.01);
    }
    let before = sim.elapsed();
    sim.set_paused(true);
    for id in [left, right] {
        assert!(matches!(
            set_diff_drive_command(&mut sim, id, f64::NAN, 0.0),
            Err(DiffDriveCommandError::InvalidCommand)
        ));
    }
    for _ in 0..3 {
        assert!(sim.tick().unwrap().dt.is_zero());
    }
    assert_eq!(sim.elapsed(), before);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(identities(&sim), ids);
    assert_eq!(sim.epoch(), 1);
    for id in [left, right] {
        let entity = entity_by_id(sim.world(), id).unwrap();
        assert!(diff_drive_binding_matches(&sim, id));
        assert!(sim.world().get::<DiffDriveSample>(entity).is_none());
    }
}

#[test]
fn removing_one_real_drive_retires_only_it_and_loaded_reset_restores_both_original_ids() {
    let mut sim = load(&pair_xml(), PhysicsEngine::Rapier).unwrap();
    let ids = identities(&sim);
    let left = ids["robot_left"];
    let right = ids["robot_right"];
    assert!(remove_model(&mut sim, left).unwrap().contains(&left));
    assert!(entity_by_id(sim.world(), left).is_none());
    assert!(!diff_drive_binding_matches(&sim, left));
    assert!(diff_drive_binding_matches(&sim, right));
    assert!(matches!(
        set_diff_drive_command(&mut sim, left, 0.4, 0.0),
        Err(DiffDriveCommandError::MissingDrive(_))
    ));
    set_diff_drive_command(&mut sim, right, -0.4, 0.0).unwrap();
    sim.step_exact(1000).unwrap();
    let entity = entity_by_id(sim.world(), right).unwrap();
    assert!(sim.world().get::<DiffDriveSample>(entity).unwrap().pose[0] < -0.01);
    assert_eq!(
        initial_diff_drive_configurations_with_identity(&sim)
            .unwrap()
            .count(),
        2
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(identities(&sim), ids);
    assert!(diff_drive_binding_matches(&sim, left) && diff_drive_binding_matches(&sim, right));
}

#[test]
fn fleet_counts_and_overflow_refusal_preserve_loaded_identity_domain() {
    for count in [0, 1, 2, 3, 7, 8, 64, MAX_DIFF_DRIVES] {
        let sim = load_world_with_sdf_step(
            &fleet_xml(count),
            "m61-fleet.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let ids = identities(&sim);
        assert_eq!(ids.len(), count);
        let rows: Vec<_> = initial_diff_drive_configurations(&sim).unwrap().collect();
        assert_eq!(rows.len(), count);
        for index in 0..count {
            let name = format!("fleet_{index}");
            assert!(diff_drive_binding_matches(&sim, ids[&name]));
            let row = rows.iter().find(|row| row.model_name == name).unwrap();
            assert_eq!(row.topic, format!("/fleet/{index}/cmd_vel"));
            assert_eq!(row.odom_topic, format!("/fleet/{index}/odom"));
            assert_eq!(row.frame_id, format!("fleet_{index}_odom"));
            assert_eq!(row.child_frame_id, format!("fleet_{index}_base"));
        }
    }
    assert!(matches!(
        load_world_with_sdf_step(
            &fleet_xml(MAX_DIFF_DRIVES + 1),
            "m61-overflow.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        ),
        Err(LoadError::Unsupported {
            feature: "multiple differential-drive systems",
            ..
        })
    ));
}

#[test]
fn eight_loaded_owners_keep_real_motion_pause_reset_and_retirement_independent() {
    let mut sim = load_world_with_sdf_step(
        &fleet_xml(8),
        "m61-fleet-motion.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let ids = identities(&sim);
    let origins: BTreeMap<_, _> = ids
        .iter()
        .map(|(name, id)| {
            let entity = entity_by_id(sim.world(), *id).unwrap();
            (
                name.clone(),
                sim.world().get::<WorldPose>(entity).unwrap().translation,
            )
        })
        .collect();
    for index in 0_usize..8 {
        let id = ids[&format!("fleet_{index}")];
        let sign = if index.is_multiple_of(2) { -1.0 } else { 1.0 };
        set_diff_drive_command(&mut sim, id, sign * 0.4, 0.0).unwrap();
    }
    sim.step_exact(3000).unwrap();
    for index in 0_usize..8 {
        let name = format!("fleet_{index}");
        let entity = entity_by_id(sim.world(), ids[&name]).unwrap();
        let sign = if index.is_multiple_of(2) { -1.0 } else { 1.0 };
        let sample = sim.world().get::<DiffDriveSample>(entity).unwrap();
        assert_eq!((sample.time, sample.epoch), (Duration::from_secs(3), 0));
        assert!(
            sample
                .pose
                .into_iter()
                .chain(sample.twist)
                .all(f64::is_finite)
        );
        assert!(sample.pose[0] * sign > 0.01);
        let actual = sim.world().get::<WorldPose>(entity).unwrap().translation;
        assert!((actual[0] - origins[&name][0]) * sign > 0.05);
    }
    let elapsed = sim.elapsed();
    sim.set_paused(true);
    for _ in 0..3 {
        assert!(sim.tick().unwrap().dt.is_zero());
    }
    assert_eq!(sim.elapsed(), elapsed);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(identities(&sim), ids);
    for (name, id) in &ids {
        let entity = entity_by_id(sim.world(), *id).unwrap();
        assert!(diff_drive_binding_matches(&sim, *id));
        assert!(sim.world().get::<DiffDriveSample>(entity).is_none());
        let pose = sim.world().get::<WorldPose>(entity).unwrap().translation;
        assert_eq!(pose[0].to_bits(), origins[name][0].to_bits());
        assert_eq!(pose[1].to_bits(), origins[name][1].to_bits());
    }
    let retired = ids["fleet_3"];
    remove_model(&mut sim, retired).unwrap();
    assert!(entity_by_id(sim.world(), retired).is_none());
    assert!(!diff_drive_binding_matches(&sim, retired));
    assert!(matches!(
        set_diff_drive_command(&mut sim, retired, 0.4, 0.0),
        Err(DiffDriveCommandError::MissingDrive(_))
    ));
    for id in ids.values().copied().filter(|id| *id != retired) {
        assert!(diff_drive_binding_matches(&sim, id));
    }
    assert_eq!(
        initial_diff_drive_configurations_with_identity(&sim)
            .unwrap()
            .count(),
        8
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(identities(&sim), ids);
    for id in ids.values() {
        remove_model(&mut sim, *id).unwrap();
    }
    for id in ids.values() {
        assert!(entity_by_id(sim.world(), *id).is_none());
    }
}

<<<<<<< ours
const COURSE: &str = include_str!("../../../examples/wheel_course.sdf");

/// The wheel course robot, with a lift that carries a sprung mast beside its wheels.
fn lifting_robot() -> String {
    let link = |name: &str, z: f64| {
        format!(
            "<link name='{name}'><pose>0 0 {z} 0 0 0</pose><inertial><mass>0.5</mass><inertia>\
             <ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial><collision name='c'>\
             <geometry><box><size>0.1 0.1 0.02</size></box></geometry></collision></link>"
        )
    };
    let joint = |parent: &str, child: &str| {
        format!(
            "<joint name='{child}_joint' type='prismatic'><parent>{parent}</parent>\
             <child>{child}</child><axis><xyz>0 0 1</xyz><limit><lower>-0.02</lower>\
             <upper>0.02</upper></limit><dynamics><damping>20</damping>\
             <spring_stiffness>1000</spring_stiffness></dynamics></axis></joint>"
        )
    };
    let extra = [
        link("lift", 0.3),
        link("mast", 0.5),
        joint("base_link", "lift"),
        joint("lift", "mast"),
    ];
    let plugin = "<plugin filename=\"gz-sim-diff-drive-system\"";
    COURSE.replacen(plugin, &(extra.concat() + plugin), 1)
}

#[test]
fn a_drive_moves_a_robot_that_has_other_joints() {
    let drive = |xml: &str| {
        let mut sim = load(xml, PhysicsEngine::MultiFidelity).unwrap();
        let id = identities(&sim)["robot"];
        set_diff_drive_command(&mut sim, id, 0.4, 0.3).unwrap();
        sim.step_exact(2000).unwrap();
        let entity = entity_by_id(sim.world(), id).unwrap();
        let odometry = sim.world().get::<DiffDriveSample>(entity).unwrap().pose;
        let pose = sim.world().get::<WorldPose>(entity).unwrap();
        let yaw = 2.0 * pose.rotation[2].atan2(pose.rotation[3]);
        [pose.translation[0], pose.translation[1], yaw]
            .into_iter()
            .chain(odometry)
    };
    let plugin = "<plugin filename=\"gz-sim-diff-drive-system\"";
    let hinged = |parent: &str| {
        let mast = format!(
            "<link name='mast'><pose>0 0 0.2 0 0 0</pose><inertial><mass>0.1</mass><inertia>\
             <ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia></inertial>\
             <collision name='c'><geometry><sphere><radius>0.05</radius></sphere></geometry>\
             </collision></link><joint name='mast_joint' type='revolute'>\
             <parent>{parent}</parent><child>mast</child><axis><xyz>0 0 1</xyz></axis></joint>"
        );
        XML.replacen(plugin, &(mast + plugin), 1)
    };
    for (robot, alone) in [(lifting_robot(), COURSE), (hinged("base_link"), XML)] {
        for (value, alone) in drive(&robot).zip(drive(alone)) {
            assert!(
                alone > 0.1 && (value - alone).abs() < 0.05 * alone,
                "{value} {alone}"
            );
        }
    }
    for (world, engine) in [
        (hinged("base_link"), PhysicsEngine::Rapier),
        (hinged("world"), PhysicsEngine::MultiFidelity),
    ] {
        let error = load(&world, engine).err().unwrap().to_string();
        assert!(error.contains("DiffDrive wheel pair"), "{error}");
    }

    let left = "<parent>base_link</parent><child>left_wheel</child>";
    let caster = "<parent>base_link</parent><child>caster</child>";
    for (from, to, feature) in [
        (
            left,
            left.replace("base_link", "lift"),
            "DiffDrive wheel pair",
        ),
        (caster, left.to_owned(), "multiple parent joints"),
        (
            "<link name='lift'>",
            "<link name='loose'/><link name='lift'>".into(),
            "DiffDrive wheel pair",
        ),
    ] {
        let world = lifting_robot().replace(from, &to);
        let error = load(&world, PhysicsEngine::MultiFidelity).err().unwrap();
        assert!(error.to_string().contains(feature), "{error}");
    }
}

||||||| base
=======
const SPHERE: &str = "<sphere><radius>0.1</radius></sphere>";
const CYLINDER: &str = "<cylinder><radius>0.1</radius><length>0.05</length></cylinder>";
const PLANE: &str = "<geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>";
const BOX: &str = "<pose>0 0 -0.5 0 0 0</pose><geometry><box><size>50 50 1</size></box></geometry>";

>>>>>>> theirs
/// A chassis of a mass (kg) on 1 kg wheels, with smooth castors ahead and behind.
fn heavy_robot(mass: f64, height: f64, step: f64, [shape, ground]: [&str; 2]) -> String {
    let wheel = |side: &str, y: f64| {
        format!(
            "<link name='{side}'><pose>0 {y} 0 0 0 0</pose><inertial><mass>1</mass><inertia>\
             <ixx>0.002</ixx><iyy>0.004</iyy><izz>0.002</izz></inertia></inertial>\
             <collision name='c'><pose>0 0 0 1.5707963267948966 0 0</pose><geometry>{shape}\
             </geometry><surface><friction><ode><mu>0.3</mu><mu2>0.3</mu2></ode></friction></surface>\
             </collision></link>\
             <joint name='{side}_joint' type='revolute'><parent>chassis</parent>\
             <child>{side}</child><axis><xyz>0 1 0</xyz></axis></joint>"
        )
    };
    let castor = |x: f64| {
        format!(
            "<collision name='c{x}'><pose>{x} 0 -0.05 0 0 0</pose><geometry><sphere>\
             <radius>0.05</radius></sphere></geometry><surface><friction><ode><mu>0</mu>\
             <mu2>0</mu2></ode></friction></surface></collision>"
        )
    };
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 -9.8</gravity>\
         <physics name='p' type='ignored'><max_step_size>{step}</max_step_size></physics>\
         <model name='ground'><static>true</static><link name='link'><collision name='c'>\
         {ground}\
         </collision></link></model>\
         <model name='robot'><pose>0 0 {height} 0 0 0</pose>\
         <link name='chassis'><inertial><mass>{mass}</mass><inertia><ixx>{}</ixx><iyy>{}</iyy>\
         <izz>{}</izz></inertia></inertial>{}{}</link>{}{}\
         <plugin filename='gz-sim-diff-drive-system' name='gz::sim::systems::DiffDrive'>\
         <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>\
         <wheel_separation>0.5</wheel_separation><wheel_radius>0.1</wheel_radius>\
         <max_linear_acceleration>1</max_linear_acceleration>\
         <min_linear_acceleration>-1</min_linear_acceleration></plugin></model></world></sdf>",
        0.04 * mass,
        0.06 * mass,
        0.08 * mass,
        castor(0.4),
        castor(-0.4),
        wheel("left", 0.25),
        wheel("right", -0.25),
    )
}

#[test]
fn light_wheels_keep_their_grip_under_a_heavy_chassis_on_castors() {
    let mut sim = load_world_with_sdf_step(
        &heavy_robot(100., 0.1, 0.001, [SPHERE, PLANE]),
        "castors.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
    .unwrap();
    let id = identities(&sim)["robot"];
    for _ in 0..2 {
        sim.step_exact(500).unwrap();
        set_diff_drive_command(&mut sim, id, 1., 0.).unwrap();
        sim.step_exact(2000).unwrap();
        let entity = entity_by_id(sim.world(), id).unwrap();
        let odometry = sim.world().get::<DiffDriveSample>(entity).unwrap().pose;
        let traveled = sim.world().get::<WorldPose>(entity).unwrap().translation[0];
        assert!(odometry[0] > 1.4, "{odometry:?}");
        assert!(
            (traveled - odometry[0]).abs() < 0.03,
            "{traveled} {odometry:?}"
        );
        reset_loaded_world(&mut sim, |_| ()).unwrap();
    }
}

#[test]
fn heavy_robots_keep_their_grip_and_height_on_any_wheels_and_steps() {
    for shapes in [
        [SPHERE, PLANE],
        [SPHERE, BOX],
        [CYLINDER, PLANE],
        [CYLINDER, BOX],
    ] {
        for (mass, step, sink) in [
            (100., 0.001, 0.003),
            (100., 0.002, 0.003),
            (500., 0.001, 0.013),
            (500., 0.004, 0.014),
        ] {
            for overlap in [0., 0.01] {
                let robot = heavy_robot(mass, 0.1 - overlap, step, shapes);
                let engine = PhysicsEngine::MultiFidelity;
                let resolver = &sdformat::NoResources;
                let mut sim =
                    load_world_with_sdf_step(&robot, "castors.sdf", "default", resolver, engine)
                        .unwrap();
                let id = identities(&sim)["robot"];
                let entity = entity_by_id(sim.world(), id).unwrap();
                let mut height = 0.;
                for speed in [1., 0.] {
                    for _ in 0..(1.5 / step) as usize {
                        sim.step_exact(1).unwrap();
                        height = sim.world().get::<WorldPose>(entity).unwrap().translation[2];
                        assert!(height < 0.1001, "{shapes:?} {mass} {step} {height}");
                    }
                    set_diff_drive_command(&mut sim, id, speed, 0.).unwrap();
                }
                assert!(height > 0.1 - sink, "{shapes:?} {mass} {step} {height}");
                let odometry = sim.world().get::<DiffDriveSample>(entity).unwrap().pose;
                let traveled = sim.world().get::<WorldPose>(entity).unwrap().translation[0];
                let grip = traveled / odometry[0];
                assert!(grip > 0.75, "{shapes:?} {mass} {step} {grip}");
            }
        }
    }
}
