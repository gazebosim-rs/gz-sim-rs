// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Robots whose moving joints are all hinges, with the dynamics and limits that a
//! converted URDF states.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    JointSample, Name, PhysicsEngine, load_world_with_sdf_step, queue_joint_effort,
    set_joint_controller_command, set_joint_force,
};
use sdformat::NoResources;

/// An arm of three hinges on the world, each with `axis` elements, and a tool on `mount`.
fn arm(axis: &str, mount: &str, plugins: &str) -> String {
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
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 -9.8</gravity>\
         <physics name='p' type='ignored'><max_step_size>0.001</max_step_size></physics>\
         <model name='arm'>{}{}{}{}{}{}{}{mount}{plugins}</model></world></sdf>",
        link("base", "0 0 0.5"),
        link("upper", "0 0 0.8"),
        link("fore", "0 0 1.1"),
        link("tool", "0 0 1.2"),
        hinge("turn", "world", "base", "0 0 1"),
        hinge("lift", "base", "upper", "0 1 0"),
        hinge("bend", "upper", "fore", "0 1 0"),
    )
}

const MOUNT: &str =
    "<joint name='mount' type='fixed'><parent>fore</parent><child>tool</child></joint>";

fn load(xml: &str) -> Simulation {
    let engine = PhysicsEngine::MultiFidelity;
    load_world_with_sdf_step(xml, "arm.sdf", "default", &NoResources, engine).unwrap()
}

fn weightless(xml: &str) -> String {
    xml.replace("<gravity>0 0 -9.8", "<gravity>0 0 0")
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
    // The tool is part of the last link in the second arm.
    let lumped = arm(limits, MOUNT, &pids);
    let start = lumped.find("<link name='tool'>").unwrap();
    let end = start + lumped[start..].find("</link>").unwrap() + "</link>".len();
    let lumped = format!("{}{}", &lumped[..start], &lumped[end..]).replace(MOUNT, "");
    for xml in [arm(limits, MOUNT, &pids), lumped] {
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
            &format!(
                "<limit><effort>{effort}</effort></limit><dynamics><damping>{damping}</damping>\
                 <friction>{friction}</friction></dynamics>"
            ),
            MOUNT,
            "",
        )
    };
    // The vertical first joint carries no weight.
    let turned = |xml: &str, effort: f64| {
        let mut sim = load(&weightless(xml));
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
    let mut sim = load(&weightless(&arm("", MOUNT, "")));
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
