// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links of static models that only show something, such as a floor marking.

use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    BodyHandle, LoadError, Name, PhysicsEngine, WorldPose, load_world_with_sdf_step, remove_model,
    reset_loaded_world,
};
use sdformat::NoResources;

const ENGINES: [PhysicsEngine; 2] = [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity];
const MARKING: &str = "<model name='marking'><static>true</static><pose>0 0 1 0 0 0</pose>\
    <link name='link'><visual name='v'><geometry><box><size>4 4 0.04</size></box></geometry>\
    </visual></link></model>";

fn load(models: &str, engine: PhysicsEngine) -> Result<Simulation, LoadError> {
    let world = format!(
        "<sdf version='1.12'><world name='default'>{models}\
         <model name='floor'><static>true</static><pose>0 0 -0.5 0 0 0</pose><link name='link'>\
         <collision name='c'><geometry><box><size>20 20 1</size></box></geometry></collision>\
         </link></model>\
         <model name='ball'><pose>0 0 2 0 0 0</pose><link name='link'>\
         <inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia>\
         </inertial><collision name='c'><geometry><sphere><radius>0.5</radius></sphere></geometry>\
         </collision></link></model></world></sdf>"
    );
    load_world_with_sdf_step(&world, "marking.sdf", "default", &NoResources, engine)
}

fn id(sim: &mut Simulation, name: &str) -> Option<u64> {
    let mut names = sim.world_mut().query::<(&EntityId, &Name)>();
    let found = names.iter(sim.world()).find(|(_, n)| n.0 == name);
    found.map(|(id, _)| id.get())
}

fn height(sim: &mut Simulation, name: &str) -> f64 {
    let id = id(sim, name).unwrap();
    let entity = entity_by_id(sim.world(), id).unwrap();
    sim.world().get::<WorldPose>(entity).unwrap().translation[2]
}

#[test]
fn a_marking_shows_and_nothing_touches_it() {
    for engine in ENGINES {
        let mut sim = load(MARKING, engine).unwrap();
        for epoch in 0..2 {
            assert_eq!(sim.epoch(), epoch);
            // The ball falls through the marking, 1 m up, and rests on the floor.
            sim.step_exact(3000).unwrap();
            let ball = height(&mut sim, "default::ball::link");
            assert!((ball - 0.5).abs() < 0.02, "{engine:?}: {ball}");
            assert_eq!(height(&mut sim, "default::marking::link"), 1.0);
            let link = id(&mut sim, "default::marking::link").unwrap();
            let link = entity_by_id(sim.world(), link).unwrap();
            assert!(sim.world().get::<BodyHandle>(link).is_none());
            assert!(id(&mut sim, "default::marking::link::v").is_some());
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
        let marking = id(&mut sim, "default::marking").unwrap();
        remove_model(&mut sim, marking).unwrap();
        sim.step_exact(1).unwrap();
        assert_eq!(id(&mut sim, "default::marking::link"), None);
    }
}

#[test]
fn a_link_that_needs_a_body_still_needs_a_collision() {
    let falls = MARKING.replace("<static>true</static>", "");
    let senses = MARKING.replace("<visual", "<sensor name='s' type='imu'/><visual");
    let jointed = MARKING.replace(
        "</model>",
        "<joint name='j' type='fixed'><parent>world</parent><child>link</child></joint></model>",
    );
    for engine in ENGINES {
        for models in [&falls, &senses, &jointed] {
            let error = load(models, engine).err();
            assert!(
                matches!(error, Some(LoadError::Unsupported { .. })),
                "{engine:?} {models}: {error:?}"
            );
        }
    }
}

#[test]
fn a_marking_needs_an_engine_that_allows_links_without_a_body() {
    let error = load(MARKING, PhysicsEngine::Tpe).err();
    assert!(
        matches!(&error, Some(LoadError::Unsupported { feature, .. }) if feature.contains("collision count")),
        "{error:?}"
    );
}
