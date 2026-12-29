// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links are welded together while a world runs, as a gripper takes hold of a box.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    ArticulationTier, Name, PhysicsEngine, Velocity, WeldError, WorldPose, attach_payload,
    links_welded, load_world_with_sdf_step, model_fidelity, queue_link_world_velocity,
    release_weld, remove_model, set_joint_force, set_model_fidelity, touching_links, weld_links,
};
use sdformat::NoResources;

const WORLD: &str = "<sdf version='1.12'><world name='default'><gravity>0 0 -10</gravity>\
    <physics name='p' type='ignored'><max_step_size>0.001</max_step_size></physics>\
    <model name='floor'><static>true</static><pose>0 0 -0.5 0 0 0</pose><link name='link'>\
    <collision name='c'><geometry><box><size>9 9 1</size></box></geometry></collision>\
    </link></model>\
    <model name='box'><pose>0 0 0.1 0 0 0</pose><link name='link'><inertial><mass>2</mass>\
    <inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.02</izz></inertia></inertial>\
    <collision name='c'><geometry><box><size>0.2 0.2 0.2</size></box></geometry></collision>\
    </link></model>\
    <model name='gripper'><pose>0 0 0.25 0 0 0</pose><link name='cup'><inertial><mass>1</mass>\
    <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>\
    <collision name='c'><geometry><cylinder><radius>0.03</radius><length>0.04</length></cylinder>\
    </geometry></collision></link><joint name='slide' type='prismatic'><parent>world</parent>\
    <child>cup</child><axis><xyz>0 0 1</xyz><limit><lower>-1</lower><upper>1</upper></limit>\
    </axis></joint></model></world></sdf>";

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let found = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    found.unwrap().get::<EntityId>().unwrap().get()
}

fn height(sim: &Simulation, link: u64) -> f64 {
    let entity = entity_by_id(sim.world(), link).unwrap();
    sim.world().get::<WorldPose>(entity).unwrap().translation[2]
}

#[test]
fn a_cup_lifts_the_weight_of_the_box_it_touches_and_lets_go() {
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim =
        load_world_with_sdf_step(WORLD, "weld.sdf", "default", &NoResources, engine).unwrap();
    let [cup, held, floor] = ["gripper::cup", "box::link", "floor::link"]
        .map(|name| id(&sim, &format!("default::{name}")));
    let slide = id(&sim, "default::gripper::slide");
    for _ in 0..2 {
        assert!(touching_links(&sim, cup).unwrap().is_empty());
        sim.step_exact(400).unwrap();
        assert_eq!(touching_links(&sim, cup).unwrap(), [held]);
        weld_links(&mut sim, cup, held).unwrap();
        assert!(links_welded(&sim, cup, held));
        for (parent, child) in [(cup, held), (held, cup)] {
            let again = weld_links(&mut sim, parent, child);
            assert!(matches!(again, Err(WeldError::AlreadyWelded)));
        }

        // One newton for each kilogram beyond the weight of both.
        let from = [cup, held].map(|link| height(&sim, link));
        set_joint_force(&mut sim, slide, 33.).unwrap();
        sim.step_exact(500).unwrap();
        for (link, from) in [cup, held].into_iter().zip(from) {
            let risen = height(&sim, link) - from;
            assert!((risen - 0.125).abs() < 2e-3, "{risen}");
        }

        release_weld(&mut sim, held, cup).unwrap();
        let released = release_weld(&mut sim, cup, held);
        assert!(matches!(released, Err(WeldError::NotWelded)));
        set_joint_force(&mut sim, slide, 10.).unwrap();
        sim.step_exact(1000).unwrap();
        assert!((height(&sim, held) - 0.1).abs() < 2e-3);
        assert_eq!(touching_links(&sim, held).unwrap(), [floor]);

        weld_links(&mut sim, cup, held).unwrap();
        sim.reset().unwrap();
        assert!(!links_welded(&sim, cup, held));
    }
    assert!(matches!(
        weld_links(&mut sim, cup, floor),
        Err(WeldError::Physics(_))
    ));
    assert!(matches!(
        weld_links(&mut sim, slide, held),
        Err(WeldError::NotLink(_))
    ));
}

#[test]
fn a_robot_stays_dynamic_while_it_holds_a_box_and_can_park_after() {
    let arm = include_str!("../../../examples/local_manipulation_arm.sdf");
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim =
        load_world_with_sdf_step(arm, "arm.sdf", "default", &NoResources, engine).unwrap();
    let [arm, palm, held] =
        ["arm", "arm::palm", "parcel::box"].map(|name| id(&sim, &format!("default::{name}")));
    sim.step_exact(100).unwrap();
    let before = model_fidelity(&sim, arm).unwrap();
    weld_links(&mut sim, palm, held).unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(model_fidelity(&sim, arm).unwrap(), before);
    let parked = set_model_fidelity(&mut sim, arm, ArticulationTier::Prescribed);
    let refused = parked.unwrap_err().to_string();
    assert!(refused.contains("external or duplicate joint"), "{refused}");
    release_weld(&mut sim, palm, held).unwrap();
    assert_eq!(model_fidelity(&sim, arm).unwrap(), before);

    // It cannot park under a box that still rests on it.
    let parcel = id(&sim, "default::parcel");
    remove_model(&mut sim, parcel).unwrap();
    sim.step_exact(1).unwrap();
    set_model_fidelity(&mut sim, arm, ArticulationTier::Prescribed).unwrap();
}

#[test]
fn a_weld_waits_for_queued_input_and_refuses_a_carried_link() {
    let body = |name: &str, x: f64| {
        format!(
            "<model name='{name}'><pose>{x} 0 0 0 0 0</pose><link name='link'><inertial>\
             <mass>1</mass></inertial><collision name='c'><geometry><sphere><radius>0.1</radius>\
             </sphere></geometry></collision><visual name='v'><geometry><sphere><radius>0.1\
             </radius></sphere></geometry></visual></link></model>"
        )
    };
    // The fixed joint in the air has a solver of its own, which must not pass over welds.
    let world = format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>{}{}{}\
         <model name='pair'><pose>0 5 0 0 0 0</pose>\
         <link name='a'><collision name='c'><geometry><sphere><radius>0.1</radius></sphere>\
         </geometry></collision></link><link name='b'><pose>0.5 0 0 0 0 0</pose>\
         <collision name='c'><geometry><sphere><radius>0.1</radius></sphere></geometry>\
         </collision></link><joint name='j' type='fixed'><parent>a</parent><child>b</child>\
         </joint></model></world></sdf>",
        body("a", 0.),
        body("b", 1.),
        body("c", 2.),
    );
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim =
        load_world_with_sdf_step(&world, "pair.sdf", "default", &NoResources, engine).unwrap();
    let [a, b, c] = ["a", "b", "c"].map(|name| id(&sim, &format!("default::{name}::link")));
    let speed = |sim: &Simulation, link| {
        let entity = entity_by_id(sim.world(), link).unwrap();
        sim.world().get::<Velocity>(entity).unwrap().linear[0]
    };
    queue_link_world_velocity(&mut sim, a, [1., 0., 0.], [0.; 3]).unwrap();
    for (parent, child) in [(a, b), (b, a)] {
        let refused = weld_links(&mut sim, parent, child);
        assert!(matches!(refused, Err(WeldError::PendingInput)));
    }
    sim.step_exact(1).unwrap();
    assert_eq!([a, b].map(|link| speed(&sim, link)), [1., 0.]);
    weld_links(&mut sim, a, b).unwrap();
    sim.step_exact(10).unwrap();
    for link in [a, b] {
        assert!((speed(&sim, link) - 0.5).abs() < 1e-6);
    }

    let payload = id(&sim, "default::c");
    attach_payload(&mut sim, a, payload, None).unwrap();
    let refused = weld_links(&mut sim, b, c);
    assert!(matches!(refused, Err(WeldError::Carried)));
}
