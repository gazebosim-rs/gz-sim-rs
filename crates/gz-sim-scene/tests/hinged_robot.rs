// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Robots whose moving joints are all hinges, with the dynamics and limits that a
//! converted URDF states.
use gz_physics::PhysicsBackend;
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    BodyHandle, JointSample, Name, PhysicsEngine, load_world_with_sdf_step, queue_joint_effort,
    queue_link_world_wrench, reset_loaded_world, set_joint_controller_command, set_joint_force,
};
use sdformat::NoResources;
use std::f64::consts::FRAC_PI_2;

/// An arm of three hinges on the world, each with `axis` elements, perhaps with a tool
/// fixed to its last link.
fn arm(gravity: f64, axis: &str, tool: bool, plugins: &str) -> String {
    let link = |name: &str, at: &str| {
        format!(
            "<link name='{name}'><pose>{at} 0 0 0</pose><inertial><mass>1</mass><inertia>\
             <ixx>0.05</ixx><iyy>0.05</iyy><izz>0.05</izz></inertia></inertial>\
             <collision name='c'><geometry><box><size>0.05 0.05 0.05</size></box></geometry>\
             </collision></link>"
        )
    };
    let hinge = |name: &str, parent: &str, child: &str, xyz: &str| {
        format!(
            "<joint name='{name}' type='revolute'><parent>{parent}</parent><child>{child}\
             </child><axis><xyz>{xyz}</xyz>{axis}</axis></joint>"
        )
    };
    let tool = if tool {
        link("tool", "0 0 1.2")
            + "<joint name='mount' type='fixed'><parent>fore</parent><child>tool</child></joint>"
    } else {
        String::new()
    };
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 {gravity}</gravity>\
         <physics name='p' type='ignored'><max_step_size>0.001</max_step_size></physics>\
         <model name='arm'>{}{}{}{}{}{}{tool}{plugins}</model></world></sdf>",
        link("base", "0 0 0.5"),
        link("upper", "0 0 0.8"),
        link("fore", "0 0 1.1"),
        hinge("turn", "world", "base", "0 0 1"),
        hinge("lift", "base", "upper", "0 1 0"),
        hinge("bend", "upper", "fore", "0 1 0"),
    )
}

fn load(xml: &str) -> Simulation {
    let engine = PhysicsEngine::MultiFidelity;
    load_world_with_sdf_step(xml, "arm.sdf", "default", &NoResources, engine).unwrap()
}

fn joint(sim: &Simulation, name: &str) -> u64 {
    let name = format!("default::arm::{name}");
    let mut entities = sim.world().iter_entities();
    let joint = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    joint.unwrap().get::<EntityId>().unwrap().get()
}

fn state(sim: &Simulation, id: u64) -> (f64, f64) {
    let entity = entity_by_id(sim.world(), id).unwrap();
    let state = sim.world().get::<JointSample>(entity).unwrap().state;
    (state.position, state.velocity)
}

#[test]
fn an_arm_of_hinges_reaches_its_targets_within_its_speed_limits() {
    let pid = |name| {
        format!(
            "<plugin filename='gz-sim-joint-position-controller-system' \
             name='gz::sim::systems::JointPositionController'><joint_name>{name}</joint_name>\
             <p_gain>200</p_gain><i_gain>0</i_gain><d_gain>20</d_gain></plugin>"
        )
    };
    let names = ["turn", "lift", "bend"];
    let pids = names.map(pid).concat();
    let limits = "<limit><lower>-3</lower><upper>3</upper><effort>200</effort>\
                  <velocity>1.5</velocity></limit>";
    for tool in [true, false] {
        let xml = arm(-9.8, limits, tool, &pids);
        let mut sim = load(&xml);
        let joints = names.map(|name| joint(&sim, name));
        let targets = [2.0, 0.7, -0.9];
        for (id, target) in joints.into_iter().zip(targets) {
            set_joint_controller_command(&mut sim, id, target).unwrap();
        }
        let mut fastest = 0_f64;
        for _ in 0..4000 {
            sim.step_exact(1).unwrap();
            fastest = joints
                .iter()
                .fold(fastest, |fastest, &id| fastest.max(state(&sim, id).1.abs()));
        }
        assert!((1.4..1.6).contains(&fastest), "{fastest}");
        for (id, target) in joints.into_iter().zip(targets) {
            let (position, velocity) = state(&sim, id);
            // Without an integral, the arm's weight over the gain remains.
            assert!((position - target).abs() < 0.04, "{position} {target}");
            assert!(velocity.abs() < 1e-3, "{velocity}");
        }
    }
}

#[test]
fn a_hinge_has_its_damping_friction_and_effort_limit() {
    let dynamics = |damping: f64, friction: f64, effort: f64| {
        arm(
            0.,
            &format!(
                "<limit><effort>{effort}</effort></limit><dynamics><damping>{damping}</damping>\
                 <friction>{friction}</friction></dynamics>"
            ),
            true,
            "",
        )
    };
    // The vertical first joint carries no weight.
    let turned = |xml: &str, effort: f64| {
        let mut sim = load(xml);
        let id = joint(&sim, "turn");
        set_joint_force(&mut sim, id, effort).unwrap();
        sim.step_exact(3000).unwrap();
        state(&sim, id).1
    };
    let speed = turned(&dynamics(0.5, 0.0, 100.0), 1.0);
    assert!((speed - 2.0).abs() < 0.01, "{speed}");
    let speed = turned(&dynamics(0.5, 0.0, 1.0), 40.0);
    assert!((speed - 2.0).abs() < 0.01, "{speed}");
    let speed = turned(&dynamics(0.5, 0.4, 100.0), 1.0);
    assert!((speed - 1.2).abs() < 0.01, "{speed}");
    let speed = turned(&dynamics(0.5, 0.4, 100.0), 0.3);
    assert!(speed.abs() < 1e-4, "{speed}");
}

#[test]
fn a_fixed_joint_holds_a_tool_that_loads_the_arm() {
    let mut sim = load(&arm(0., "", true, ""));
    let [lift, bend] = ["lift", "bend"].map(|name| joint(&sim, name));
    queue_joint_effort(&mut sim, bend, 1.0).unwrap();
    // The mount gives a little at first.
    sim.step_exact(100).unwrap();
    // The mass matrix of the upright arm is [[0.40, 0.14], [0.14, 0.11]], of which the
    // tool is [[0.21, 0.09], [0.09, 0.06]]. Its determinant is 0.0244.
    for (id, expected) in [(lift, -0.14 / 0.0244), (bend, 0.40 / 0.0244)] {
        let acceleration = state(&sim, id).1 / 0.001;
        assert!(
            (acceleration / expected - 1.0).abs() < 1e-3,
            "{acceleration} {expected}"
        );
    }
}

fn is_robot(sim: &Simulation) -> bool {
    let backend = sim.world().resource::<PhysicsBackend>();
    let engine = backend.downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>();
    let engine = engine.unwrap();
    let mut entities = sim.world().iter_entities();
    entities.any(|entity| {
        let body = entity.get::<BodyHandle>();
        body.is_some_and(|body| engine.is_robot_link(body.id()))
    })
}

#[test]
fn hinges_become_a_robot_only_for_what_needs_one() {
    for (axis, robot) in [
        ("", false),
        ("<limit><lower>-1</lower><upper>1</upper></limit>", false),
        ("<limit><effort>5</effort></limit>", true),
        ("<limit><velocity>5</velocity></limit>", true),
        ("<dynamics><damping>1</damping></dynamics>", true),
        ("<dynamics><friction>1</friction></dynamics>", true),
        (
            "<limit><lower>-1</lower><upper>1</upper></limit>\
             <dynamics><spring_stiffness>5</spring_stiffness></dynamics>",
            true,
        ),
    ] {
        let sim = load(&arm(-9.8, axis, false, ""));
        assert_eq!(is_robot(&sim), robot, "{axis}");
    }
    // Its drive keeps the limits of the wheels.
    let driven = include_str!("../../../examples/m8_diff_drive.sdf");
    assert!(!is_robot(&load(driven)));
    let axis = "<dynamics><spring_stiffness>5</spring_stiffness></dynamics>";
    let endless = arm(-9.8, axis, false, "");
    let engine = PhysicsEngine::MultiFidelity;
    let error = load_world_with_sdf_step(&endless, "arm.sdf", "default", &NoResources, engine);
    let error = error.err().unwrap().to_string();
    assert!(error.contains("default::arm::turn"), "{error}");
    assert!(error.contains("spring needs stops"), "{error}");
}

#[test]
fn heavily_damped_hinges_turn_as_slowly_as_their_damping_allows() {
    let axis = "<dynamics><damping>100</damping></dynamics>";
    let xml = arm(0., axis, false, "")
        .replace("<gravity>0 0 0<", "<gravity>-9.8 0 0<")
        .replace("0.05</i", "0.005</i");
    let mut sim = load(&xml);
    sim.step_exact(1000).unwrap();
    // The weight of the last link turns the second hinge, on an arm of 0.3 m.
    let expected = [("lift", -9.8 * 0.3 / 100.), ("bend", 0.)];
    for (name, expected) in expected {
        let angle = state(&sim, joint(&sim, name)).0;
        assert!(
            (angle - expected).abs() < 0.005,
            "{name} {angle} {expected}"
        );
    }
}

#[test]
fn a_wrench_acts_on_a_link_of_a_damped_arm() {
    let axis = "<dynamics><damping>0.5</damping></dynamics>";
    let mut sim = load(&arm(0., axis, false, ""));
    let base = joint(&sim, "base");
    queue_link_world_wrench(&mut sim, base, [0.; 3], [0., 0., 1.]).unwrap();
    sim.step_exact(1).unwrap();
    assert!(state(&sim, joint(&sim, "turn")).1 > 1e-3);
}

fn controller(name: &str, fields: &str) -> String {
    let file = match name {
        "JointController" => "gz-sim-joint-controller-system",
        _ => "gz-sim-joint-position-controller-system",
    };
    format!("<plugin filename='{file}' name='gz::sim::systems::{name}'>{fields}</plugin>")
}

/// `use_velocity_commands` moves a joint at up to `cmd_max` and stops on the target.
#[test]
fn velocity_commands_move_an_arm_to_its_targets_under_its_own_weight() {
    let limits = "<limit><lower>-3</lower><upper>3</upper><effort>200</effort>\
                  <velocity>2</velocity></limit>";
    let plugins: String = ["turn", "lift", "bend"]
        .map(|name| {
            controller(
                "JointPositionController",
                &format!(
                    "<joint_name>{name}</joint_name><cmd_max>1</cmd_max>\
                     <use_velocity_commands>true</use_velocity_commands>"
                ),
            )
        })
        .concat();
    let mut sim = load(&arm(-9.8, limits, true, &plugins));
    let targets = [("turn", -0.4), ("lift", 0.9), ("bend", 0.6)];
    for _ in 0..2 {
        for (name, target) in targets {
            let id = joint(&sim, name);
            set_joint_controller_command(&mut sim, id, target).unwrap();
        }
        sim.step_exact(200).unwrap();
        for (name, target) in targets {
            let moved = state(&sim, joint(&sim, name)).0;
            assert!(
                (moved - 0.2_f64.copysign(target)).abs() < 2e-3,
                "{name} {moved}"
            );
        }
        sim.step_exact(1000).unwrap();
        for (name, target) in targets {
            let state = state(&sim, joint(&sim, name));
            assert!((state.0 - target).abs() < 1e-3, "{name} {state:?}");
            assert!(state.1.abs() < 5e-3, "{name} {state:?}");
        }
        reset_loaded_world(&mut sim, |_| ()).unwrap();
    }
}

/// Each joint moves the rest of the arm, driven or fixed, so the solver needs more
/// passes for a longer one.
#[test]
fn velocity_commands_hold_a_long_heavy_arm_level() {
    for (links, driven) in [(6, 6), (12, 2)] {
        let (mut parts, mut parent) = (String::new(), "world".to_owned());
        for i in 0..links {
            parts += &format!(
                "<link name='l{i}'><pose>{} 0 1 0 0 0</pose><inertial><pose>0.15 0 0 0 0 0</pose>\
                 <mass>6</mass><inertia><ixx>0.01</ixx><iyy>0.045</iyy><izz>0.045</izz></inertia>\
                 </inertial><collision name='c'><geometry><box><size>0.05 0.05 0.05</size></box>\
                 </geometry></collision></link>",
                0.3 * f64::from(i)
            );
            let (kind, axis) = if i < driven {
                parts += &controller(
                    "JointPositionController",
                    &format!(
                        "<joint_name>j{i}</joint_name><cmd_max>1</cmd_max>\
                         <use_velocity_commands>true</use_velocity_commands>"
                    ),
                );
                (
                    "revolute",
                    "<axis><xyz>0 1 0</xyz><limit><effort>9000</effort><velocity>2</velocity>\
                     </limit></axis>",
                )
            } else {
                ("fixed", "")
            };
            parts += &format!(
                "<joint name='j{i}' type='{kind}'><parent>{parent}</parent><child>l{i}</child>\
                 {axis}</joint>"
            );
            parent = format!("l{i}");
        }
        let mut sim = load(&format!(
            "<sdf version='1.12'><world name='default'>\
             <physics name='p' type='ignored'><max_step_size>0.01</max_step_size></physics>\
             <model name='arm'>{parts}</model></world></sdf>"
        ));
        sim.step_exact(400).unwrap();
        for i in 0..driven {
            let (position, _) = state(&sim, joint(&sim, &format!("j{i}")));
            assert!(
                position.abs() < 15e-3,
                "{driven} of {links}: j{i} {position}"
            );
        }
    }
}

#[test]
fn a_velocity_command_lifts_a_slider_on_a_hinge() {
    let limits = "<limit><effort>200</effort><velocity>2</velocity></limit>";
    let command = |name| {
        controller(
            "JointPositionController",
            &format!(
                "<joint_name>{name}</joint_name><cmd_max>1</cmd_max>\
                 <use_velocity_commands>true</use_velocity_commands>"
            ),
        )
    };
    let xml = arm(
        -9.8,
        limits,
        false,
        &["turn", "lift", "bend"].map(command).concat(),
    )
    .replace(
        "name='bend' type='revolute'><parent>upper</parent><child>fore</child><axis><xyz>0 1 0",
        "name='bend' type='prismatic'><parent>upper</parent><child>fore</child><axis><xyz>0 0 1",
    );
    assert!(xml.contains("prismatic"));
    let mut sim = load(&xml);
    let slider = joint(&sim, "bend");
    set_joint_controller_command(&mut sim, slider, 0.3).unwrap();
    sim.step_exact(200).unwrap();
    let moved = state(&sim, slider).0;
    assert!((moved - 0.2).abs() < 5e-3, "{moved}");
    sim.step_exact(500).unwrap();
    let held = state(&sim, slider).0;
    assert!((held - 0.3).abs() < 1e-3, "{held}");
}

/// One joint each under a velocity, a position by velocity and a position by force.
#[test]
fn joints_of_one_arm_take_controllers_of_different_modes() {
    let limits = "<limit><effort>200</effort><velocity>2</velocity></limit>";
    let plugins = [
        controller("JointController", "<joint_name>turn</joint_name>"),
        controller(
            "JointPositionController",
            "<joint_name>lift</joint_name><cmd_max>1</cmd_max>\
             <use_velocity_commands>true</use_velocity_commands>",
        ),
        controller(
            "JointPositionController",
            "<joint_name>bend</joint_name><p_gain>2000</p_gain><d_gain>100</d_gain>",
        ),
    ];
    let mut sim = load(&arm(-9.8, limits, false, &plugins.concat()));
    for (name, target) in [("turn", 0.5), ("lift", 0.6), ("bend", -0.4)] {
        let id = joint(&sim, name);
        set_joint_controller_command(&mut sim, id, target).unwrap();
    }
    sim.step_exact(2000).unwrap();
    let [turn, lift, bend] = ["turn", "lift", "bend"].map(|name| state(&sim, joint(&sim, name)));
    assert!((turn.1 - 0.5).abs() < 5e-3, "{turn:?}");
    assert!((lift.0 - 0.6).abs() < 1e-3, "{lift:?}");
    assert!((bend.0 + 0.4).abs() < 1e-3, "{bend:?}");
}

/// A motor holds no more than the joint's effort.
#[test]
fn a_velocity_command_is_no_stronger_than_the_effort_limit() {
    // Level, the tool needs 1 kg * 9.8 m/s^2 * 0.1 m = 0.98 N m.
    let held = |effort: f64| {
        let limits = format!("<limit><effort>{effort}</effort><velocity>2</velocity></limit>");
        let command = |name, target| {
            controller(
                "JointPositionController",
                &format!(
                    "<joint_name>{name}</joint_name><cmd_max>2</cmd_max>\
                     <use_velocity_commands>true</use_velocity_commands>\
                     <initial_position>{target}</initial_position>"
                ),
            )
        };
        let plugins = command("lift", 0.) + &command("bend", FRAC_PI_2);
        let mut sim = load(&arm(-9.8, &limits, true, &plugins));
        sim.step_exact(3000).unwrap();
        state(&sim, joint(&sim, "bend")).0
    };
    let strong = held(4.);
    assert!((strong - FRAC_PI_2).abs() < 1e-3, "{strong}");
    let weak = held(0.8);
    assert!((weak - FRAC_PI_2).abs() > 0.1, "{weak}");
}
