// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Static links that only show something, and collisions that touch nothing.

use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    BodyHandle, LidarSample, LoadError, Name, PhysicsEngine, WorldPose, load_world_with_sdf_step,
    remove_model, reset_loaded_world,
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

/// A collision 1 m up with these masks, on a slab whose top is at 0.2 m.
fn ghost(masks: &str) -> String {
    format!(
        "<model name='dock'><static>true</static><pose>0 0 0.1 0 0 0</pose><link name='link'>\
         <collision name='ghost'><pose>0 0 0.9 0 0 0</pose><laser_retro>5</laser_retro><geometry>\
         <box><size>4 4 0.04</size></box></geometry><surface><contact>{masks}</contact></surface>\
         </collision><collision name='slab'><laser_retro>7</laser_retro><geometry><box>\
         <size>4 4 0.2</size></box></geometry></collision></link></model>\
         <model name='scanner'><static>true</static><pose>1.5 0 1.5 0 1.5707963267948966 0</pose>\
         <link name='link'><sensor name='lidar' type='lidar'><update_rate>10</update_rate>\
         <topic>/scan</topic><lidar><scan><horizontal><samples>2</samples><resolution>1</resolution>\
         <min_angle>0</min_angle><max_angle>0.1</max_angle></horizontal></scan><range><min>0.05</min>\
         <max>10</max></range></lidar></sensor><collision name='c'><geometry><box>\
         <size>0.02 0.02 0.02</size></box></geometry></collision></link></model>"
    )
}

#[test]
fn a_collision_without_mask_bits_touches_nothing() {
    for engine in ENGINES {
        let mut sim = load(&ghost("<collide_bitmask>0x00</collide_bitmask>"), engine).unwrap();
        let lidar = id(&mut sim, "default::scanner::link::lidar").unwrap();
        let lidar = entity_by_id(sim.world(), lidar).unwrap();
        sim.step_exact(3000).unwrap();
        // The ball and the scanner's ray both pass the ghost and meet the slab.
        let ball = height(&mut sim, "default::ball::link");
        assert!((ball - 0.7).abs() < 0.02, "{engine:?}: {ball}");
        let scan = sim.world().get::<LidarSample>(lidar).unwrap();
        assert!((scan.ranges[0] - 1.3).abs() < 1e-6, "{engine:?}: {scan:?}");
        assert_eq!(scan.intensities, [7.0, 7.0], "{engine:?}");
    }
}

#[test]
fn a_collision_with_any_mask_bits_is_still_refused() {
    for masks in [
        "<collide_bitmask>0x01</collide_bitmask>",
        "<collide_bitmask>0x00</collide_bitmask><category_bitmask>0x01</category_bitmask>",
    ] {
        for engine in ENGINES {
            let error = load(&ghost(masks), engine).err();
            let refused = matches!(error, Some(LoadError::Unsupported { .. }));
            assert!(refused, "{engine:?} {masks}: {error:?}");
        }
    }
}
