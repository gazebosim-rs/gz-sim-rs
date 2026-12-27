// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A kinematic cart follows waypoints in simulation time.
use glam::{DQuat, DVec3};
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    ActorError, ActorScript, LidarSample, Name, PhysicsEngine, Waypoint, WorldPose, actor_waypoint,
    clear_actor_script, load_world_with_sdf_step, queue_link_world_velocity, remove_model,
    reset_loaded_world, set_actor_script,
};
use sdformat::NoResources;
use std::{f64::consts::FRAC_PI_2, time::Duration};

/// It leans, so its heading is not all of its orientation.
const CART: &str = "<model name='cart'><pose>1 0 0 0.1 0 0</pose><link name='body'>\
    <kinematic>true</kinematic><inertial><mass>5</mass>\
    <inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>\
    <collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>\
    </link></model>";

fn load(models: &str) -> Simulation {
    load_stepped("0.01", models)
}

fn load_stepped(step: &str, models: &str) -> Simulation {
    let xml = format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>\
         <physics type='ode'><max_step_size>{step}</max_step_size></physics>{models}</world></sdf>"
    );
    let engine = PhysicsEngine::MultiFidelity;
    load_world_with_sdf_step(&xml, "actor.sdf", "default", &NoResources, engine).unwrap()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let named = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    named.unwrap().get::<EntityId>().unwrap().get()
}

fn pose(sim: &Simulation, name: &str) -> (DVec3, DQuat) {
    let entity = entity_by_id(sim.world(), id(sim, name)).unwrap();
    let pose = sim.world().get::<WorldPose>(entity).unwrap();
    (pose.translation.into(), DQuat::from_array(pose.rotation))
}

#[track_caller]
fn assert_at(sim: &Simulation, position: [f64; 3], yaw: f64) {
    let (at, orientation) = pose(sim, "default::cart");
    let distance = at.distance(position.into());
    assert!(distance < 1e-9, "{at} is not {position:?}");
    let wanted = DQuat::from_rotation_z(yaw) * DQuat::from_rotation_x(0.1);
    // The engine's rotation in a step is of third order, and corrected in the next.
    let angle = orientation.angle_between(wanted);
    assert!(angle < 1e-5, "{angle} rad off yaw {yaw}");
}

fn at(millis: u64, position: [f64; 3], yaw: f64) -> Waypoint {
    Waypoint {
        time: Duration::from_millis(millis),
        position,
        yaw,
    }
}

/// Drive 2 m, wait half a second, turn left on the spot.
fn drive() -> ActorScript {
    ActorScript {
        waypoints: vec![
            at(1000, [3.0, 0.0, 0.0], 0.0),
            at(1500, [3.0, 0.0, 0.0], 0.0),
            at(2000, [3.0, 0.0, 0.0], FRAC_PI_2),
        ],
        repeat: false,
    }
}

#[test]
fn an_actor_is_where_its_script_says_on_whole_steps() {
    let mut sim = load(CART);
    let cart = id(&sim, "default::cart");
    // It stands still until it has a script.
    sim.step_exact(50).unwrap();
    assert_at(&sim, [1.0, 0.0, 0.0], 0.0);
    set_actor_script(&mut sim, cart, &drive()).unwrap();
    for (steps, x, yaw, waypoint) in [
        (25, 1.5, 0.0, Some(0)),
        (75, 3.0, 0.0, Some(1)),
        (30, 3.0, 0.0, Some(1)),
        (45, 3.0, FRAC_PI_2 / 2.0, Some(2)),
        (25, 3.0, FRAC_PI_2, None),
        (100, 3.0, FRAC_PI_2, None),
    ] {
        sim.step_exact(steps).unwrap();
        assert_at(&sim, [x, 0.0, 0.0], yaw);
        assert_eq!(actor_waypoint(&sim, cart), waypoint);
    }
    // Paused time is no time.
    sim.set_paused(true);
    set_actor_script(&mut sim, cart, &moved_by([0.0, 1.0, 0.0])).unwrap();
    for _ in 0..20 {
        sim.tick().unwrap();
    }
    assert_at(&sim, [3.0, 0.0, 0.0], FRAC_PI_2);
}

/// To a place in a second, facing left.
fn moved_by(position: [f64; 3]) -> ActorScript {
    ActorScript {
        waypoints: vec![at(1000, position, FRAC_PI_2)],
        repeat: false,
    }
}

#[test]
fn a_repeating_script_goes_round_and_a_reset_starts_it_again() {
    let mut sim = load(CART);
    let cart = id(&sim, "default::cart");
    let mut round = ActorScript {
        waypoints: vec![
            at(1000, [1.0, 2.0, 0.5], std::f64::consts::PI),
            at(3000, [1.0, 0.0, 0.0], std::f64::consts::TAU),
        ],
        repeat: true,
    };
    set_actor_script(&mut sim, cart, &round).unwrap();
    for _ in 0..2 {
        sim.step_exact(50).unwrap();
        assert_at(&sim, [1.0, 1.0, 0.25], FRAC_PI_2);
        assert_eq!(actor_waypoint(&sim, cart), Some(0));
        sim.step_exact(150).unwrap();
        assert_at(&sim, [1.0, 1.0, 0.25], 3.0 * FRAC_PI_2);
        assert_eq!(actor_waypoint(&sim, cart), Some(1));
        sim.step_exact(100).unwrap();
        assert_at(&sim, [1.0, 0.0, 0.0], 0.0);
    }
    sim.step_exact(70).unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_at(&sim, [1.0, 0.0, 0.0], 0.0);
    sim.step_exact(50).unwrap();
    assert_at(&sim, [1.0, 1.0, 0.25], FRAC_PI_2);

    // A script from the middle of a run starts where the actor was then.
    round.waypoints[1].position = [1.0, 1.0, 0.25];
    round.waypoints[1].yaw = FRAC_PI_2;
    set_actor_script(&mut sim, cart, &round).unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    sim.step_exact(50).unwrap();
    assert_at(&sim, [1.0, 0.0, 0.0], 0.0);
    assert_eq!(actor_waypoint(&sim, cart), None);
}

#[test]
fn an_actor_pushes_what_is_in_its_way_and_goes_on() {
    let cube = "<model name='cube'><pose>2.5 0 0 0 0 0</pose><link name='body'><inertial><mass>50</mass>\
        <inertia><ixx>8</ixx><iyy>8</iyy><izz>8</izz></inertia></inertial><collision name='c'>\
        <geometry><box><size>1 1 1</size></box></geometry></collision></link></model>";
    let mut sim = load(&format!(
        "{}{cube}",
        CART.replace("0.1 0 0</pose>", "0 0 0</pose>")
    ));
    let cart = id(&sim, "default::cart");
    set_actor_script(&mut sim, cart, &drive()).unwrap();
    sim.step_exact(100).unwrap();
    let (cart_at, _) = pose(&sim, "default::cart");
    let (cube_at, _) = pose(&sim, "default::cube");
    assert!(
        cart_at.distance(DVec3::new(3.0, 0.0, 0.0)) < 1e-9,
        "{cart_at}"
    );
    assert!(cube_at.x > 3.95, "{cube_at}");
}

#[test]
fn a_lidar_sees_an_actor_where_it_is() {
    let world = include_str!("fixtures/planar_lidar.sdf");
    let scanner = world.find("<model name=\"scanner\">").unwrap();
    let scanner = &world[scanner..world.find("<model name=\"target\">").unwrap()];
    let mut sim = load(&format!(
        "{}{scanner}",
        CART.replace(">1 0 0 0.1", ">4 0 0 0")
    ));
    let cart = id(&sim, "default::cart");
    set_actor_script(&mut sim, cart, &moved_by([6.0, 0.0, 0.0])).unwrap();
    let ahead = |sim: &Simulation| {
        let laser = entity_by_id(sim.world(), id(sim, "default::scanner::body::laser")).unwrap();
        sim.world().get::<LidarSample>(laser).unwrap().ranges[1]
    };
    sim.step_exact(1).unwrap();
    // The scan is of the poses the step starts from or ends at.
    assert!((ahead(&sim) - 3.51).abs() < 0.03, "{}", ahead(&sim));
    sim.step_exact(110).unwrap();
    assert!((ahead(&sim) - 5.5).abs() < 1e-3, "{}", ahead(&sim));
}

#[test]
fn scripts_and_models_that_cannot_act_are_refused() {
    let still = "<model name='wall'><static>true</static><pose>0 9 0 0 0 0</pose><link name='body'>\
        <collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link></model>";
    let mut sim = load(&format!("{CART}{still}"));
    let cart = id(&sim, "default::cart");
    let end = [1.0, 0.0, 0.0];
    let script = |waypoints: &[Waypoint], repeat| ActorScript {
        waypoints: waypoints.to_vec(),
        repeat,
    };
    for (script, error) in [
        (script(&[], false), ActorError::InvalidWaypoints),
        (
            script(&[at(0, end, 0.0)], false),
            ActorError::InvalidWaypoints,
        ),
        (
            script(&[at(9, end, 0.0), at(9, end, 0.0)], false),
            ActorError::InvalidWaypoints,
        ),
        (
            script(&[at(9, [f64::NAN, 0.0, 0.0], 0.0)], false),
            ActorError::InvalidWaypoints,
        ),
        (
            script(&[at(100, end, 0.0), at(200, [99.0, 0.0, 0.0], 0.0)], false),
            ActorError::TooFast(1),
        ),
        // Half a turn within a step.
        (
            script(&[at(1, end, std::f64::consts::PI)], false),
            ActorError::TooFast(0),
        ),
        (
            script(&[at(100, [1.1, 0.0, 0.0], 0.0)], true),
            ActorError::OpenLoop,
        ),
        (script(&[at(100, end, 0.1)], true), ActorError::OpenLoop),
    ] {
        assert_eq!(set_actor_script(&mut sim, cart, &script), Err(error));
    }
    let wall = id(&sim, "default::wall");
    let body = id(&sim, "default::cart::body");
    for other in [wall, body, 9999] {
        let refused = set_actor_script(&mut sim, other, &drive());
        assert_eq!(refused, Err(ActorError::UnsupportedModel));
    }
    assert_eq!(
        clear_actor_script(&mut sim, cart),
        Err(ActorError::NoScript)
    );

    set_actor_script(&mut sim, cart, &drive()).unwrap();
    sim.step_exact(50).unwrap();
    clear_actor_script(&mut sim, cart).unwrap();
    sim.step_exact(50).unwrap();
    assert_at(&sim, [2.0, 0.0, 0.0], 0.0);

    set_actor_script(&mut sim, cart, &drive()).unwrap();
    remove_model(&mut sim, cart).unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(actor_waypoint(&sim, cart), None);
    assert_eq!(
        clear_actor_script(&mut sim, cart),
        Err(ActorError::NoScript)
    );
}

#[test]
fn a_script_that_is_admitted_never_faults() {
    let degrees = std::f64::consts::PI / 180.0;
    let mut admitted = [0; 2];
    // Up to and over 400 m/s and 45 degrees a step.
    for percent in 90..=102 {
        let share = f64::from(percent) / 100.0;
        for (kind, x, yaw) in [(0, 400.0 * share, 0.0), (1, 0.0, 4500.0 * degrees * share)] {
            let mut sim = load(CART);
            let cart = id(&sim, "default::cart");
            let script = ActorScript {
                waypoints: vec![
                    at(10, [1.0, 0.0, 0.0], 0.0),
                    at(1010, [1.0 + x, 0.0, 0.0], yaw),
                ],
                repeat: false,
            };
            match set_actor_script(&mut sim, cart, &script) {
                Ok(()) => admitted[kind] += 1,
                Err(error) => {
                    assert_eq!(error, ActorError::TooFast(1));
                    continue;
                }
            }
            sim.step_exact(110)
                .unwrap_or_else(|error| panic!("{percent} % of limit {kind}: {error}"));
            assert_at(&sim, [1.0 + x, 0.0, 0.0], yaw);
        }
    }
    assert_eq!(admitted, [9, 9]);
    // Many waypoints within one step, each slow enough for a step of its own.
    let mut sim = load(CART);
    let cart = id(&sim, "default::cart");
    let script = ActorScript {
        waypoints: (1..10)
            .map(|i| at(i, [1.0 + 0.5 * i as f64, 0.0, 0.0], 0.0))
            .collect(),
        repeat: false,
    };
    let refused = set_actor_script(&mut sim, cart, &script);
    assert_eq!(refused, Err(ActorError::TooFast(0)));
}

#[test]
fn a_reset_brings_back_a_removed_actor_and_its_script() {
    let mut sim = load(CART);
    let cart = id(&sim, "default::cart");
    set_actor_script(&mut sim, cart, &drive()).unwrap();
    sim.step_exact(10).unwrap();
    remove_model(&mut sim, cart).unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(actor_waypoint(&sim, cart), None);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    sim.step_exact(100).unwrap();
    assert_at(&sim, [3.0, 0.0, 0.0], 0.0);
}

#[test]
fn a_deck_that_cannot_turn_refuses_to() {
    let world = include_str!("../../../examples/worlds/local_cloth_conveyor.sdf");
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim =
        load_world_with_sdf_step(world, "deck.sdf", "default", &NoResources, engine).unwrap();
    let deck = id(&sim, "default::conveyor");
    let (position, _) = pose(&sim, "default::conveyor");
    let mut script = ActorScript {
        waypoints: vec![at(1000, (position + DVec3::X * 0.1).to_array(), 0.1)],
        repeat: false,
    };
    let refused = set_actor_script(&mut sim, deck, &script);
    assert_eq!(refused, Err(ActorError::CannotTurn));
    script.waypoints[0].yaw = 0.0;
    set_actor_script(&mut sim, deck, &script).unwrap();
    sim.step_exact(10).unwrap();

    // At headings that read back with a rounding error.
    let (before, model) = world.split_once("<model name=\"conveyor\">").unwrap();
    for yaw in [0.1, 0.3, 0.7] {
        let turned = format!("<model name=\"conveyor\"><pose>0 0 0 0 0 {yaw}</pose>");
        let world = [before, &turned, model].concat();
        let mut sim =
            load_world_with_sdf_step(&world, "deck.sdf", "default", &NoResources, engine).unwrap();
        let deck = id(&sim, "default::conveyor");
        script.waypoints[0].yaw = yaw;
        set_actor_script(&mut sim, deck, &script).unwrap();
        sim.step_exact(10).unwrap();
    }
}

#[test]
fn an_actor_stops_at_the_origin_at_any_step_length() {
    for step in ["0.006666667", "0.011111111", "0.013", "0.022222222"] {
        for start in 1..30 {
            let x = 0.1 * f64::from(start) + 0.046;
            let cart = CART.replace(">1 0 0 0.1", &format!(">{x} {} 0 0", -x / 3.0));
            let mut sim = load_stepped(step, &cart);
            let cart = id(&sim, "default::cart");
            let script = ActorScript {
                waypoints: vec![at(300 + start as u64 * 7, [0.0; 3], 0.0)],
                repeat: false,
            };
            set_actor_script(&mut sim, cart, &script).unwrap();
            sim.step_exact(150)
                .unwrap_or_else(|error| panic!("{step} s from {x}: {error}"));
            assert!(pose(&sim, "default::cart").0.length() < 1e-9);
        }
    }
}

#[test]
fn an_actor_keeps_its_heading_across_the_half_turn() {
    for (yaw, wanted) in [("3.1416", 3.1416), ("-3.1416", 3.1416), ("0", 6.3)] {
        let mut sim = load(&CART.replace("0.1 0 0</pose>", &format!("0.1 0 {yaw}</pose>")));
        let cart = id(&sim, "default::cart");
        let script = ActorScript {
            waypoints: vec![at(1000, [0.0; 3], wanted)],
            repeat: false,
        };
        set_actor_script(&mut sim, cart, &script).unwrap();
        for _ in 0..10 {
            sim.step_exact(10).unwrap();
            let forward = pose(&sim, "default::cart").1 * DVec3::X;
            let off = forward.distance(DQuat::from_rotation_z(wanted) * DVec3::X);
            assert!(off < 0.02, "{yaw} to {wanted}: {off}");
        }
    }
}

#[test]
fn an_actor_returns_to_its_script_after_another_command() {
    // Without a turn of its own, and faster than one step makes up for.
    for (turn, nudge) in [(0.0, 10.0), (40.0, -70.0)] {
        let mut sim = load(CART);
        let cart = id(&sim, "default::cart");
        let script = ActorScript {
            waypoints: vec![
                at(10, [1.0, 0.0, 0.0], 0.0),
                at(1010, [3.0, 0.0, 0.0], turn),
            ],
            repeat: false,
        };
        set_actor_script(&mut sim, cart, &script).unwrap();
        sim.step_exact(11).unwrap();
        let link = id(&sim, "default::cart::body");
        queue_link_world_velocity(&mut sim, link, [0.0; 3], [0.0, 0.0, nudge]).unwrap();
        sim.step_exact(1).unwrap();
        let nudged = pose(&sim, "default::cart").1;
        let scripted = DQuat::from_rotation_z(turn * 0.11) * DQuat::from_rotation_x(0.1);
        assert!(nudged.angle_between(scripted) > 0.05);
        sim.step_exact(100).unwrap();
        assert_at(&sim, [3.0, 0.0, 0.0], turn);
    }
}
