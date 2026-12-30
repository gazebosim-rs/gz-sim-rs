// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Static links that only show something, and collisions that touch nothing.

use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    BodyHandle, LidarSample, LoadError, MapSlice, Name, PhysicsEngine, WorldEditError, WorldPose,
    load_world_with_sdf_step, model_state, occupancy_map, remove_model, reset_loaded_world,
    set_model_state,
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
    let hinge = |plugin: &str| {
        let ball = |name: &str, x: f64| {
            format!(
                "<link name='{name}'><pose>{x} 0 1 0 0 0</pose><collision name='c'><geometry>\
                 <sphere><radius>0.1</radius></sphere></geometry></collision></link>"
            )
        };
        format!(
            "<model name='arm'>{}{}<joint name='j' type='revolute'><parent>a</parent>\
             <child>b</child><axis><xyz>0 0 1</xyz></axis></joint>{plugin}</model>",
            ball("a", 0.),
            ball("b", 1.)
        )
    };
    let plain = hinge("");
    load(&plain, PhysicsEngine::MultiFidelity).unwrap();
    let loose = plain.replace("</model>", "<link name='loose'/></model>");
    let switchable = hinge(
        "<plugin filename='gz-sim-switchable-articulation-system' \
         name='gz::sim::systems::SwitchableArticulation'/>",
    );
    load(&switchable, PhysicsEngine::MultiFidelity).unwrap();
    let last = |models: &str, from: &str, to: &str| {
        let at = models.rfind(from).unwrap();
        format!("{}{to}{}", &models[..at], &models[at + from.len()..])
    };
    let masked = format!("</geometry>{NO_MASK}</collision>");
    let switchable = last(&switchable, "</geometry></collision>", &masked);
    let bounces = hinge(
        "<plugin filename='gz-sim-contact-material-system' \
         name='gz::sim::systems::ContactMaterial'><restitution link='b'>0.5</restitution></plugin>",
    );
    load(&bounces, PhysicsEngine::MultiFidelity).unwrap();
    let bounces = last(&bounces, "</geometry></collision>", &masked);
    for (engine, models) in [
        (PhysicsEngine::Rapier, &falls),
        (PhysicsEngine::MultiFidelity, &falls),
        (PhysicsEngine::Rapier, &senses),
        (PhysicsEngine::MultiFidelity, &senses),
        (PhysicsEngine::Rapier, &jointed),
        (PhysicsEngine::MultiFidelity, &loose),
        (PhysicsEngine::MultiFidelity, &switchable),
        (PhysicsEngine::MultiFidelity, &bounces),
    ] {
        let error = load(models, engine).err();
        assert!(
            matches!(error, Some(LoadError::Unsupported { .. })),
            "{engine:?} {models}: {error:?}"
        );
    }
}

#[test]
fn a_jointed_link_without_collisions_moves_and_weighs_but_touches_nothing() {
    // A platform on a sprung lift, 1 m up, that the ball falls through onto the post.
    let lift = "<model name='lift'><link name='post'><pose>0 0 0.1 0 0 0</pose><inertial>\
        <mass>50</mass></inertial><collision name='c'><geometry><box><size>1 1 0.2</size></box>\
        </geometry></collision></link>\
        <link name='platform'><pose>0 0 1 0 0 0</pose><inertial><mass>2</mass></inertial>\
        <visual name='v'><geometry><box><size>1 1 0.04</size></box></geometry></visual>GHOST</link>\
        <joint name='slide' type='prismatic'><parent>post</parent><child>platform</child><axis>\
        <xyz>0 0 1</xyz><dynamics><damping>40</damping><spring_reference>0</spring_reference>\
        <spring_stiffness>200</spring_stiffness></dynamics></axis></joint></model>\
        <model name='scanner'><static>true</static><pose>0.4 0.4 1.5 0 1.5707963267948966 0</pose>\
        <link name='link'><sensor name='lidar' type='lidar'><update_rate>10</update_rate>\
        <topic>/scan</topic><lidar><scan><horizontal><samples>2</samples><resolution>1</resolution>\
        <min_angle>0</min_angle><max_angle>0.01</max_angle></horizontal></scan><range><min>0.05</min>\
        <max>10</max></range></lidar></sensor><collision name='c'><geometry><box>\
        <size>0.02 0.02 0.02</size></box></geometry></collision></link></model>";
    let ghost = format!(
        "<collision name='g'><geometry><box><size>1 1 0.04</size></box></geometry>{NO_MASK}\
         </collision>"
    );
    for ghost in ["", ghost.as_str()] {
        let models = lift.replace("GHOST", ghost);
        let mut sim = load(&models, PhysicsEngine::MultiFidelity).unwrap();
        for _ in 0..2 {
            sim.step_exact(2000).unwrap();
            // The spring gives by weight over stiffness.
            let platform = height(&mut sim, "default::lift::platform");
            assert!((platform - 1. + 2. * 9.8 / 200.).abs() < 2e-3, "{platform}");
            let ball = height(&mut sim, "default::ball::link");
            assert!((ball - 0.7).abs() < 0.02, "{ball}");
            let lidar = id(&mut sim, "default::scanner::link::lidar").unwrap();
            let lidar = entity_by_id(sim.world(), lidar).unwrap();
            let scan = sim.world().get::<LidarSample>(lidar).unwrap();
            assert!((scan.ranges[0] - 1.3).abs() < 2e-3, "{scan:?}");
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
        let lift = id(&mut sim, "default::lift").unwrap();
        remove_model(&mut sim, lift).unwrap();
        sim.step_exact(1000).unwrap();
        let ball = height(&mut sim, "default::ball::link");
        assert!((ball - 0.5).abs() < 0.02, "{ball}");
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

const NO_MASK: &str = "<surface><contact><collide_bitmask>0</collide_bitmask></contact></surface>";

/// A static model that shows a box and collides with nothing.
fn only_a_ghost(name: &str) -> String {
    let shape = "<geometry><box><size>1 1 1</size></box></geometry>";
    format!(
        "<model name='{name}'><static>true</static><pose>5 0 1 0 0 0</pose><link name='link'>\
         <collision name='c'>{shape}{NO_MASK}</collision><visual name='v'>{shape}</visual>\
         </link></model>"
    )
}

#[test]
fn a_link_of_only_such_collisions_has_no_body_and_admits_no_edits() {
    for engine in ENGINES {
        let mut sim = load(&only_a_ghost("ghost"), engine).unwrap();
        for _ in 0..2 {
            let link = id(&mut sim, "default::ghost::link").unwrap();
            let link = entity_by_id(sim.world(), link).unwrap();
            assert!(sim.world().get::<BodyHandle>(link).is_none());
            let ghost = id(&mut sim, "default::ghost").unwrap();
            let refused = |error| matches!(error, Some(WorldEditError::UnsupportedModel));
            assert!(refused(model_state(&sim, ghost).err()), "{engine:?}");
            let ball = id(&mut sim, "default::ball").unwrap();
            if let Ok(state) = model_state(&sim, ball) {
                assert!(refused(set_model_state(&mut sim, ghost, state).err()));
            }
            remove_model(&mut sim, ghost).unwrap();
            assert!(id(&mut sim, "default::ghost::link::c").is_none());
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
    }
}

#[test]
fn a_map_shows_only_what_can_be_touched() {
    // One link with a post, and a wide shape around it that nothing meets.
    let post = |shape: &str| {
        format!(
            "<model name='post'><static>true</static><pose>5 5 0 0 0 0</pose><link name='link'>\
             <collision name='post'><geometry><box><size>1 1 2</size></box></geometry></collision>\
             <collision name='wide'><geometry>{shape}</geometry>{NO_MASK}</collision></link></model>"
        )
    };
    let slice = MapSlice {
        height: 0.5,
        half_thickness: 0.1,
        resolution: 0.5,
        padding: 0.5,
    };
    for engine in ENGINES {
        for shape in [
            "<box><size>3 3 2</size></box>",
            "<mesh><uri>file:///missing.obj</uri></mesh>",
            "<ellipsoid><radii>2 2 2</radii></ellipsoid>",
        ] {
            let mut sim = load(&post(shape), engine).unwrap();
            for _ in 0..2 {
                let map = occupancy_map(&sim, &slice).unwrap();
                assert_eq!((map.width, map.height), (4, 4), "{engine:?} {shape}");
                reset_loaded_world(&mut sim, |_| ()).unwrap();
            }
        }
    }
}

#[test]
fn a_world_with_contact_sensors_refuses_every_mask() {
    let sensed = "<model name='pad'><static>true</static><pose>9 0 0.5 0 0 0</pose>\
        <link name='link'><collision name='c'><geometry><box><size>1 1 1</size></box></geometry>\
        </collision><sensor name='touch' type='contact'><topic>/touch</topic>\
        <contact><collision>c</collision></contact></sensor></link></model>";
    let engine = PhysicsEngine::Rapier;
    load(sensed, engine).unwrap();
    let error = load(&format!("{sensed}{}", only_a_ghost("ghost")), engine).err();
    let refused = matches!(error, Some(LoadError::Unsupported { .. }));
    assert!(refused, "{error:?}");
}
