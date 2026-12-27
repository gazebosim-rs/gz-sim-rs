// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A cup on a slide takes hold of the box it touches, lifts its weight and lets go.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    Name, PhysicsEngine, WeldError, WorldPose, links_welded, load_world_with_sdf_step,
    release_weld, set_joint_force, touching_links, weld_links,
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
    let load =
        |engine| load_world_with_sdf_step(WORLD, "weld.sdf", "default", &NoResources, engine);
    let mut sim = load(PhysicsEngine::MultiFidelity).unwrap();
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

        release_weld(&mut sim, cup, held).unwrap();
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
