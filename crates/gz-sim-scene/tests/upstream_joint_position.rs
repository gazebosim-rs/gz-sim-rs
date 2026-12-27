// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::PhysicsBackend;
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    ArticulationTier, FidelityError, JointControllerConfiguration, JointHandle, JointSample, Name,
    PhysicsEngine, held_joint_controller_target, load_local_replay_world, load_world_with_sdf_step,
    queue_joint_effort, reset_loaded_world, set_joint_controller_command, set_joint_force,
    set_model_fidelity,
};
use sdformat::NoResources;

const WORLD: &str = include_str!("../../../examples/worlds/upstream_joint_position.sdf");
const JOINT: &str = "default::joint_position_controller_test::j1";

fn load(xml: &str) -> Simulation {
    load_local_replay_world(xml, "stock.sdf", "default", [0; 32]).unwrap()
}
fn binding(sim: &mut Simulation) -> u64 {
    named(sim, JOINT)
}
fn named(sim: &mut Simulation, name: &str) -> u64 {
    let mut q = sim.world_mut().query::<(&Name, &EntityId)>();
    q.iter(sim.world())
        .find(|(n, _)| n.0 == name)
        .unwrap()
        .1
        .get()
}
fn state(sim: &Simulation, id: u64) -> (f64, f64) {
    let s = sim
        .world()
        .get::<JointSample>(entity_by_id(sim.world(), id).unwrap())
        .unwrap()
        .state;
    (s.position, s.velocity)
}

fn pending_effort(sim: &Simulation, id: u64) -> Option<f64> {
    let handle = sim
        .world()
        .get::<JointHandle>(entity_by_id(sim.world(), id).unwrap())
        .unwrap();
    sim.world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<MultiFidelityBackend>()
        .unwrap()
        .pending_joint_effort(handle.id())
}

#[test]
fn stock_pid_reversal_matches_dart_and_reset_repeats_every_encoder_sample() {
    let mut sim = load(WORLD);
    let id = binding(&mut sim);
    let entity = entity_by_id(sim.world(), id).unwrap();
    assert_eq!(
        sim.world()
            .get::<JointControllerConfiguration>(entity)
            .unwrap()
            .topic,
        "/model/joint_position_controller_test/joint/j1/0/cmd_pos"
    );
    let mut histories = Vec::new();
    for pass in 0..3 {
        if pass != 0 {
            queue_joint_effort(&mut sim, id, 0.125).unwrap();
            assert_eq!(pending_effort(&sim, id), Some(0.125));
        }
        if pass == 1 {
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
        if pass == 2 {
            sim.reset().unwrap();
        }
        assert_eq!(pending_effort(&sim, id), None, "reset pass {pass}");
        assert_eq!(held_joint_controller_target(&sim, id), Some(0.));
        sim.step_exact(50).unwrap();
        let mut trace = Vec::new();
        for (target, first_dart_speed) in [(1., 91.6675), (-0.5, -137.50125), (0.25, 68.75065)] {
            set_joint_controller_command(&mut sim, id, target).unwrap();
            if pass == 1 {
                sim.set_paused(true);
                let before = state(&sim, id);
                for _ in 0..3 {
                    sim.tick().unwrap();
                }
                assert_eq!(state(&sim, id), before);
                sim.set_paused(false);
            }
            for tick in 1..=400 {
                sim.step_exact(1).unwrap();
                let current = state(&sim, id);
                if tick == 1 {
                    assert!((current.1 - first_dart_speed).abs() < 0.01);
                }
                trace.push(current);
            }
            assert!((state(&sim, id).0 - target).abs() < 0.00001);
        }
        histories.push(trace);
    }
    assert_eq!(histories[0], histories[1]);
    assert_eq!(histories[0], histories[2]);
}

#[test]
fn force_pid_respects_output_and_axis_effort_caps_and_rejects_an_overflowing_target() {
    for (parameter, from, to) in [
        (
            "controller clamp",
            "<cmd_max>1000</cmd_max>",
            "<cmd_max>0.012</cmd_max>",
        ),
        (
            "joint effort limit",
            "<xyz>0 0 1</xyz>",
            "<xyz>0 0 1</xyz><limit><effort>0.012</effort></limit>",
        ),
    ] {
        let mut sim = load(&WORLD.replace(from, to));
        let id = binding(&mut sim);
        set_joint_controller_command(&mut sim, id, 1.).unwrap();
        assert!(set_joint_controller_command(&mut sim, id, f64::MAX).is_err());
        assert_eq!(held_joint_controller_target(&sim, id), Some(1.));
        sim.step_exact(1).unwrap();
        assert!(
            (state(&sim, id).1 - 0.1).abs() < 1e-5,
            "{parameter}: {:?}",
            state(&sim, id)
        );
    }
}

#[test]
fn pid_and_broadcaster_configuration_reject_unknown_content_and_invalid_values() {
    let extension = |body: &str| {
        WORLD.replace(
            "<joint_name>j1</joint_name>",
            &format!("<joint_name>j1</joint_name>{body}"),
        )
    };
    for body in [
        "<sub_topic>bad</sub_topic>",
        "<joint_index>1</joint_index>",
        "<use_velocity_commands>true</use_velocity_commands>",
        "<initial_position>NaN</initial_position>",
        "<cmd_offset>inf</cmd_offset>",
    ] {
        assert!(
            load_local_replay_world(&extension(body), "bad", "default", [0; 32]).is_err(),
            "{body}"
        );
    }
    for field in [
        "p_gain", "i_gain", "d_gain", "i_min", "i_max", "cmd_min", "cmd_max",
    ] {
        let mut source = WORLD.to_owned();
        let start = source.find(&format!("<{field}>")).unwrap() + field.len() + 2;
        let end = source.find(&format!("</{field}>")).unwrap();
        source.replace_range(start..end, "NaN");
        let error = load_local_replay_world(&source, "bad", "default", [0; 32])
            .err()
            .unwrap();
        assert!(
            error
                .to_string()
                .contains("force position-controller parameters"),
            "{field}: {error}"
        );
    }
    let plugin = "<plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>";
    for source in [
        WORLD.replace("</world>", &format!("{plugin}</world>")),
        WORLD.replace(
            "systems::SceneBroadcaster\">",
            "systems::SceneBroadcaster\"><unknown/>",
        ),
        WORLD.replace(
            "<xyz>0 0 1</xyz>",
            "<xyz>0 0 1</xyz><limit><velocity>2</velocity></limit>",
        ),
    ] {
        assert!(load_local_replay_world(&source, "bad", "default", [0; 32]).is_err());
    }
}

#[test]
fn authored_pid_fields_and_omitted_defaults_produce_the_expected_first_effort() {
    let start = WORLD.find("<p_gain>").unwrap();
    let end = WORLD.find("</cmd_min>").unwrap() + "</cmd_min>".len();
    let source = |fields: &str| {
        let mut xml = WORLD.to_owned();
        xml.replace_range(start..end, fields);
        xml
    };
    let trajectory = |xml: &str, target: f64| {
        let mut sim = load(xml);
        let id = binding(&mut sim);
        set_joint_controller_command(&mut sim, id, target).unwrap();
        (0..20)
            .map(|_| {
                sim.step_exact(1).unwrap();
                state(&sim, id)
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(trajectory(WORLD, 1.), trajectory(&source(""), 1.));
    let fields = "<p_gain>0.04</p_gain><i_gain>4</i_gain><d_gain>0.00002</d_gain>
        <i_min>-0.0004</i_min><i_max>0.0001</i_max>
        <cmd_min>-0.004</cmd_min><cmd_max>0.025</cmd_max><cmd_offset>-0.001</cmd_offset>
        <initial_position>0.25</initial_position><use_velocity_commands>false</use_velocity_commands>";
    let custom = source(fields);
    // On the first positive step, 0.01 P + 0.0004 clamped I + 0.005 D - 0.001 offset.
    // The negative offset and the independently asymmetric command clamp test the signs.
    for (target, expected_effort) in [(0.25, 0.0144), (-0.25, -0.004)] {
        let first = trajectory(&custom, target)[0];
        assert!((first.1 - expected_effort * 0.001 / 0.00012).abs() < 1e-5);
    }
    let mut sim = load(&custom);
    let id = binding(&mut sim);
    assert_eq!(held_joint_controller_target(&sim, id), Some(0.25));
    sim.step_exact(1).unwrap();
    assert!((state(&sim, id).1 - 0.12).abs() < 1e-5);
}

/// A stand that holds two sprung feet and a plate, each under its own force PID.
fn stand(slider: &str, plugins: &str) -> String {
    let inertial = |mass: f64| {
        format!(
            "<inertial><mass>{mass}</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>\
             <collision name='c'><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision>"
        )
    };
    let part = |name: &str, kind: &str, x: f64, mass: f64, axis: &str| {
        format!(
            "<link name='{name}'><pose>{x} 0 1 0 0 0</pose>{}</link>\
             <joint name='{name}_joint' type='{kind}'><parent>base</parent><child>{name}</child>\
             <axis><xyz>0 0 1</xyz>{axis}</axis></joint>",
            inertial(mass)
        )
    };
    format!(
        "<sdf version='1.12'><world name='default'><model name='stand'>\
         <link name='base'><pose>0 0 1 0 0 0</pose>{}</link>\
         <joint name='mount' type='fixed'><parent>world</parent><child>base</child></joint>\
         {}{}{}{plugins}</model></world></sdf>",
        inertial(10.0),
        part("front", "prismatic", 1.0, 2.0, slider),
        part("rear", "prismatic", -1.0, 4.0, slider),
        part("plate", "revolute", 0.0, 1.0, ""),
    )
}

fn pid(joint: &str, fields: &str) -> String {
    format!(
        "<plugin filename='gz-sim-joint-position-controller-system' \
         name='gz::sim::systems::JointPositionController'><joint_name>{joint}</joint_name>\
         {fields}</plugin>"
    )
}

const SLIDER: &str = "<limit><lower>-0.5</lower><upper>0.5</upper></limit>\
                      <dynamics><damping>20</damping></dynamics>";

#[test]
fn force_pids_hold_every_slider_and_hinge_of_one_model() {
    let gains = "<p_gain>800</p_gain><i_gain>0</i_gain><d_gain>60</d_gain>";
    let plugins = [
        pid("front_joint", &format!("{gains}<topic>front_cmd</topic>")),
        pid(
            "rear_joint",
            &format!("{gains}<initial_position>0.1</initial_position>"),
        ),
        pid(
            "plate_joint",
            "<p_gain>20</p_gain><i_gain>0</i_gain><d_gain>10</d_gain>",
        ),
    ];
    let xml = stand(SLIDER, &plugins.concat());
    let mut sim = load(&xml);
    let ids = ["front", "rear", "plate"]
        .map(|name| named(&mut sim, &format!("default::stand::{name}_joint")));
    let topic = |id| {
        let entity = entity_by_id(sim.world(), id).unwrap();
        let configuration = sim.world().get::<JointControllerConfiguration>(entity);
        configuration.unwrap().topic.clone()
    };
    assert_eq!(
        ids.map(topic),
        [
            "/front_cmd",
            "/model/stand/joint/rear_joint/0/cmd_pos",
            "/model/stand/joint/plate_joint/0/cmd_pos"
        ]
    );
    set_joint_controller_command(&mut sim, ids[0], 0.2).unwrap();
    set_joint_controller_command(&mut sim, ids[2], 1.5).unwrap();
    sim.step_exact(8000).unwrap();
    // With no integral, each slider sags by its weight over its gain.
    let sag = |mass: f64| mass * 9.8 / 800.0;
    for (id, expected) in ids.into_iter().zip([0.2 - sag(2.0), 0.1 - sag(4.0), 1.5]) {
        let (position, velocity) = state(&sim, id);
        assert!((position - expected).abs() < 1e-3, "{position} {expected}");
        assert!(velocity.abs() < 1e-3, "{velocity}");
    }
}

#[test]
fn force_pids_of_one_model_refuse_what_they_would_not_honour() {
    let load = |engine, slider: &str, plugins: &str| {
        let xml = stand(slider, plugins);
        load_world_with_sdf_step(&xml, "stand.sdf", "default", &NoResources, engine)
            .err()
            .map(|error| error.to_string())
            .unwrap_or_default()
    };
    let local = PhysicsEngine::MultiFidelity;
    let one = pid("front_joint", "");
    assert_eq!(load(local, SLIDER, &one), "");
    let velocity = pid(
        "rear_joint",
        "<use_velocity_commands>true</use_velocity_commands><cmd_max>1</cmd_max>",
    );
    let many: String = (0..33).map(|n| pid(&format!("j{n}"), "")).collect();
    for (slider, plugins, feature) in [
        (SLIDER, one.repeat(2), "overlapping joint controllers"),
        (SLIDER, pid("mount", ""), "joint controller mode"),
        (SLIDER, many, "joint controller count"),
        (SLIDER, one.clone() + &velocity, "joint controller chain"),
    ] {
        let error = load(local, slider, &plugins);
        assert!(error.contains(feature), "{feature}: {error}");
    }
    assert!(!load(PhysicsEngine::Rapier, SLIDER, &one).is_empty());
    let hinge = stars(1, 1, "").replace("</axis>", "<limit><velocity>1</velocity></limit></axis>");
    let error = load_local_replay_world(&hinge, "hinge.sdf", "default", [0; 32]).err();
    let error = error.unwrap().to_string();
    assert!(
        error.contains("force position-controller axis limits"),
        "{error}"
    );
}

#[test]
fn a_joint_with_a_velocity_limit_travels_at_it_and_stops_at_its_target() {
    let limited = SLIDER.replace("</limit>", "<velocity>0.05</velocity></limit>");
    let gains = "<p_gain>5000</p_gain><i_gain>0</i_gain><d_gain>200</d_gain>";
    let mut sim = load(&stand(&limited, &pid("front_joint", gains)));
    let [front, rear] =
        ["front", "rear"].map(|name| named(&mut sim, &format!("default::stand::{name}_joint")));
    for target in [0.1, -0.1] {
        set_joint_controller_command(&mut sim, front, target).unwrap();
        let (start, _) = state(&sim, front);
        sim.step_exact(1000).unwrap();
        let (position, velocity) = state(&sim, front);
        let direction = target.signum();
        assert!((velocity - direction * 0.05).abs() < 2e-3, "{velocity}");
        assert!(
            (position - start - direction * 0.05).abs() < 3e-3,
            "{position}"
        );
        // Its weight pulls the other one down, no faster than the limit.
        let (_, falling) = state(&sim, rear);
        assert!(falling > -0.052, "{falling}");
        sim.step_exact(5000).unwrap();
        let (position, _) = state(&sim, front);
        // A controller without an integral sags by weight over gain.
        let sag = 2. * 9.8 / 5000.;
        assert!((position - target + sag).abs() < 1e-4, "{position}");
    }
}

/// Free heavy hubs in zero gravity, each with `hinges` parts under their own force PID.
fn stars(models: usize, hinges: usize, plugin: &str) -> String {
    let link = |name: &str, x: f64, mass: f64| {
        format!(
            "<link name='{name}'><pose>{x} 0 0 0 0 0</pose><inertial><mass>{mass}</mass><inertia><ixx>{mass}</ixx><iyy>{mass}</iyy>\
             <izz>{mass}</izz></inertia></inertial><collision name='c'><geometry>\
             <sphere><radius>0.1</radius></sphere></geometry></collision></link>"
        )
    };
    let hinge = |n: usize| {
        format!(
            "{}<joint name='j{n}' type='revolute'><parent>base</parent><child>p{n}</child>\
             <axis><xyz>0 0 1</xyz></axis></joint>\
             <plugin filename='gz-sim-joint-position-controller-system' \
             name='gz::sim::systems::JointPositionController'><joint_name>j{n}</joint_name>\
             <p_gain>400</p_gain><i_gain>0</i_gain><d_gain>40</d_gain></plugin>",
            link(&format!("p{n}"), 0.5 * (n + 1) as f64, 1.0)
        )
    };
    let hinges: String = (0..hinges).map(hinge).collect();
    let models: String = (0..models)
        .map(|n| {
            format!(
                "<model name='m{n}'><pose>0 {} 0 0 0 0</pose>{}{hinges}{plugin}</model>",
                10 * n,
                link("base", 0.0, 1000.0)
            )
        })
        .collect();
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>{models}</world></sdf>"
    )
}

#[test]
fn a_world_takes_thirty_two_force_pids_on_each_of_two_models_and_no_more() {
    let mut sim = load(&stars(2, 32, ""));
    let ids: Vec<_> = (0..2)
        .flat_map(|model| (0..32).map(move |hinge| format!("default::m{model}::j{hinge}")))
        .map(|name| named(&mut sim, &name))
        .collect();
    for (n, &id) in ids.iter().enumerate() {
        set_joint_controller_command(&mut sim, id, 0.01 * n as f64).unwrap();
    }
    sim.step_exact(600).unwrap();
    for (n, &id) in ids.iter().enumerate() {
        let (position, _) = state(&sim, id);
        assert!((position - 0.01 * n as f64).abs() < 1e-3, "{n}: {position}");
    }
    for (models, hinges) in [(1, 33), (3, 22), (9, 1)] {
        let error = load_world_with_sdf_step(
            &stars(models, hinges, ""),
            "stars.sdf",
            "default",
            &NoResources,
            PhysicsEngine::MultiFidelity,
        );
        assert!(error.is_err(), "{models} {hinges}");
    }
}

#[test]
fn a_model_with_force_pids_refuses_the_prescribed_tier() {
    let marker = "<plugin name='gz::sim::systems::SwitchableArticulation' \
                  filename='gz-sim-switchable-articulation-system'/>";
    let mut sim = load(&stars(1, 2, marker));
    let model = named(&mut sim, "default::m0");
    sim.step_exact(10).unwrap();
    assert!(matches!(
        set_model_fidelity(&mut sim, model, ArticulationTier::Prescribed),
        Err(FidelityError::PendingCommand)
    ));
    sim.step_exact(10).unwrap();
}

#[test]
fn an_effort_limit_bounds_all_loads_on_a_joint_together() {
    let limited = "<limit><effort>30</effort></limit>";
    let gains = "<p_gain>5000</p_gain><i_gain>0</i_gain><d_gain>0</d_gain>";
    // Each part hangs on a joint of its own. The front one weighs 2 kg, the rear one 4 kg.
    let speeds = |plugins: &str, front_force: f64, rear_force: f64| {
        let mut sim = load(&stand(limited, plugins).replace("0 0 1</xyz>", "1 0 0</xyz>"));
        let mut id = |name: &str| named(&mut sim, &format!("default::stand::{name}_joint"));
        let [front, rear] = [id("front"), id("rear")];
        set_joint_force(&mut sim, front, front_force).unwrap();
        set_joint_force(&mut sim, rear, rear_force).unwrap();
        queue_joint_effort(&mut sim, rear, 20.).unwrap();
        sim.step_exact(1).unwrap();
        [front, rear].map(|joint| state(&sim, joint).1)
    };
    let near = |found: [f64; 2], front: f64, rear: f64| {
        let expected = [front / 2. * 0.001, rear / 4. * 0.001];
        let error = found.iter().zip(expected).map(|(a, b)| (a - b).abs());
        assert!(error.fold(0., f64::max) < 1e-5, "{found:?} {expected:?}");
    };
    near(speeds("", 10., 5.), 10., 25.);
    near(speeds("", 31., 20.), 30., 30.);
    near(speeds("", -1e9, -1e9), -30., -30.);
    // A controller shares the limit with other loads on its joint.
    let pid = pid("front_joint", gains);
    near(speeds(&pid, 1e3, 0.), 30., 20.);
}
