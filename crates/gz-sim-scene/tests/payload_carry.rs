// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A DiffDrive robot lifts a crate, carries it, sets it down, and reset restores both.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    CarryError, Name, PhysicsEngine, WorldEditError, WorldPose, attach_payload, detach_payload,
    load_world_with_sdf_step, model_state, model_visual_pose, payload_carrier, remove_model,
    set_diff_drive_command,
};
use sdformat::NoResources;

const ROBOT: &str = include_str!("../../../examples/m8_diff_drive.sdf");
const CRATE: &str = "<model name='crate'><pose>1.5 0 0.15 0 0 0</pose><link name='body'>\
    <inertial><mass>2</mass><inertia><ixx>0.03</ixx><iyy>0.03</iyy><izz>0.03</izz></inertia></inertial>\
    <collision name='c'><geometry><box><size>0.3 0.3 0.3</size></box></geometry></collision>\
    <visual name='v'><geometry><box><size>0.3 0.3 0.3</size></box></geometry></visual></link></model>";
/// Ahead of the chassis and clear of the floor however the base pitches, as a raised fork holds it.
const LIFTED: WorldPose = WorldPose {
    translation: [0.7, 0.0, 0.3],
    rotation: [0.0, 0.0, 0.0, 1.0],
};

fn load(crates: &[&str]) -> Simulation {
    load_on(PhysicsEngine::Rapier, crates)
}

fn load_on(engine: PhysicsEngine, crates: &[&str]) -> Simulation {
    let models: String = crates.concat();
    let xml = ROBOT.replacen("</world>", &format!("{models}</world>"), 1);
    load_world_with_sdf_step(&xml, "carry.sdf", "default", &NoResources, engine).unwrap()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let entity = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap_or_else(|| panic!("no {name}"));
    entity.get::<EntityId>().unwrap().get()
}

fn link_pose(sim: &Simulation, id: u64) -> WorldPose {
    let entity = gz_sim_core::entity_by_id(sim.world(), id).unwrap();
    *sim.world().get::<WorldPose>(entity).unwrap()
}

fn translation(sim: &Simulation, model: u64) -> [f64; 3] {
    model_state(sim, model).unwrap().translation
}

/// The crate's pose equals the base link's pose composed with the lift offset.
fn assert_rides(sim: &Simulation, base: u64, payload: u64) {
    let base = link_pose(sim, base);
    let rotation = glam::DQuat::from_array(base.rotation);
    let expected = glam::DVec3::from_array(base.translation)
        + rotation * glam::DVec3::from_array(LIFTED.translation);
    let state = model_state(sim, payload).unwrap();
    let actual = glam::DVec3::from_array(state.translation);
    assert!(
        actual.distance(expected) < 1e-9,
        "crate at {actual}, carrier offset puts it at {expected}"
    );
    assert!(
        (rotation.inverse() * glam::DQuat::from_array(state.rotation))
            .xyz()
            .length()
            < 1e-12,
        "crate turned away from its carrier"
    );
}

#[test]
fn a_robot_lifts_carries_and_sets_down_a_crate_and_reset_restores_both() {
    let mut sim = load(&[CRATE]);
    let robot = id(&sim, "default::robot");
    let base = id(&sim, "default::robot::base_link");
    let payload = id(&sim, "default::crate");
    sim.step_exact(200).unwrap();

    attach_payload(&mut sim, base, payload, Some(LIFTED)).unwrap();
    assert_eq!(payload_carrier(&sim, payload), Some(base));
    assert_rides(&sim, base, payload);
    let lifted = translation(&sim, payload);

    set_diff_drive_command(&mut sim, robot, 0.5, 0.3).unwrap();
    sim.step_exact(2000).unwrap();
    assert_rides(&sim, base, payload);
    let carried = translation(&sim, payload);
    assert!(
        (carried[0] - lifted[0]).hypot(carried[1] - lifted[1]) > 0.5,
        "crate stayed near {lifted:?}: {carried:?}"
    );

    set_diff_drive_command(&mut sim, robot, 0.0, 0.0).unwrap();
    sim.step_exact(500).unwrap();
    let released = translation(&sim, payload);
    detach_payload(&mut sim, payload).unwrap();
    assert_eq!(payload_carrier(&sim, payload), None);
    sim.step_exact(1000).unwrap();
    // Released, the crate drops to the floor below where it was let go and settles flat.
    let set_down = translation(&sim, payload);
    assert!(
        (set_down[2] - 0.15).abs() < 0.005,
        "crate rests at {set_down:?}"
    );
    assert!(
        (set_down[0] - released[0]).hypot(set_down[1] - released[1]) < 0.1,
        "crate moved from {released:?} to {set_down:?}"
    );

    attach_payload(&mut sim, base, payload, None).unwrap();
    sim.reset().unwrap();
    assert_eq!(payload_carrier(&sim, payload), None);
    let initial = translation(&sim, payload);
    set_diff_drive_command(&mut sim, robot, 0.5, 0.0).unwrap();
    sim.step_exact(1000).unwrap();
    let after = translation(&sim, payload);
    assert!(
        (0..3).all(|axis| (after[axis] - initial[axis]).abs() < 0.01),
        "reset crate moved from {initial:?} to {after:?}"
    );
}

#[test]
fn carries_refuse_unsupported_payloads_carriers_and_chains() {
    let other = CRATE
        .replace("name='crate'", "name='other'")
        .replace("1.5 0 0.15", "-1.5 0 0.15");
    let fixed = CRATE
        .replace("name='crate'", "name='fixed'")
        .replace("1.5 0 0.15", "0 1.5 0.15")
        .replace("<link", "<static>true</static><link");
    let sensing = CRATE
        .replace("name='crate'", "name='sensing'")
        .replace("1.5 0 0.15", "0 -1.5 0.15")
        .replace("</link>", "<sensor name='imu' type='imu'><always_on>true</always_on><update_rate>100</update_rate></sensor></link>");
    let mut sim = load(&[CRATE, &other, &fixed, &sensing]);
    let robot = id(&sim, "default::robot");
    let base = id(&sim, "default::robot::base_link");
    let payload = id(&sim, "default::crate");
    let payload_link = id(&sim, "default::crate::body");
    // A fixed model cannot follow a moving carrier.
    let fixed = id(&sim, "default::fixed");
    assert!(matches!(
        attach_payload(&mut sim, base, fixed, None),
        Err(CarryError::FixedPayload)
    ));
    let second = id(&sim, "default::other");
    let second_link = id(&sim, "default::other::body");

    // Neither a jointed robot nor a model with sensors, which may be moved, is a payload.
    let sensing = id(&sim, "default::sensing");
    model_state(&sim, sensing).unwrap();
    for model in [robot, sensing] {
        assert!(matches!(
            attach_payload(&mut sim, payload_link, model, None),
            Err(CarryError::Edit(WorldEditError::UnsupportedModel))
        ));
    }
    // A carrier must be a link, and not the payload's own.
    assert!(matches!(
        attach_payload(&mut sim, robot, payload, None),
        Err(CarryError::InvalidCarrier)
    ));
    assert!(matches!(
        attach_payload(&mut sim, payload_link, payload, None),
        Err(CarryError::InvalidCarrier)
    ));
    let bad = WorldPose {
        rotation: [0.0, 0.0, 0.0, 2.0],
        ..LIFTED
    };
    assert!(matches!(
        attach_payload(&mut sim, base, payload, Some(bad)),
        Err(CarryError::InvalidOffset)
    ));
    assert!(matches!(
        detach_payload(&mut sim, payload),
        Err(CarryError::NotCarried)
    ));

    attach_payload(&mut sim, base, payload, None).unwrap();
    assert!(matches!(
        attach_payload(&mut sim, base, payload, None),
        Err(CarryError::AlreadyCarried)
    ));
    // Carries do not chain: a carried payload carries nothing, and a carrier is not carried.
    assert!(matches!(
        attach_payload(&mut sim, payload_link, second, None),
        Err(CarryError::InvalidCarrier)
    ));
    detach_payload(&mut sim, payload).unwrap();
    attach_payload(&mut sim, second_link, payload, None).unwrap();
    assert!(matches!(
        attach_payload(&mut sim, base, second, None),
        Err(CarryError::CarriesPayload)
    ));
    assert_eq!(payload_carrier(&sim, second), None);
}

#[test]
fn removing_a_carrier_or_a_payload_ends_its_carry() {
    let other = CRATE
        .replace("name='crate'", "name='other'")
        .replace("1.5 0 0.15", "-1.5 0 0.15");
    let mut sim = load(&[CRATE, &other]);
    let robot = id(&sim, "default::robot");
    let base = id(&sim, "default::robot::base_link");
    let payload = id(&sim, "default::crate");
    let second = id(&sim, "default::other");
    let second_link = id(&sim, "default::other::body");

    attach_payload(&mut sim, base, payload, None).unwrap();
    attach_payload(&mut sim, base, second, None).unwrap();
    remove_model(&mut sim, second).unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(payload_carrier(&sim, second), None);
    assert_eq!(payload_carrier(&sim, payload), Some(base));

    remove_model(&mut sim, robot).unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(payload_carrier(&sim, payload), None);
    assert!(matches!(
        attach_payload(&mut sim, second_link, payload, None),
        Err(CarryError::InvalidCarrier)
    ));
}

#[test]
fn a_table_with_several_collisions_and_visuals_is_carried() {
    let leg = |name: &str, x: f64, y: f64| {
        format!(
            "<collision name='{name}'><pose>{x} {y} 0.15 0 0 0</pose><geometry><box><size>0.06 0.06 0.3</size></box></geometry></collision>\
             <visual name='{name}_v'><pose>{x} {y} 0.15 0 0 0</pose><geometry><box><size>0.06 0.06 0.3</size></box></geometry></visual>"
        )
    };
    let table = format!(
        "<model name='table'><pose>-1.5 0 0 0 0 0</pose><link name='body'>\
         <inertial><pose>0 0 0.2 0 0 0</pose><mass>10</mass><inertia><ixx>0.5</ixx><iyy>0.5</iyy><izz>0.8</izz></inertia></inertial>\
         {}{}{}{}<visual name='deck'><pose>0 0 0.315 0 0 0</pose><geometry><box><size>0.8 0.8 0.03</size></box></geometry></visual>\
         </link></model>",
        leg("leg0", 0.3, 0.3),
        leg("leg1", -0.3, 0.3),
        leg("leg2", 0.3, -0.3),
        leg("leg3", -0.3, -0.3),
    );
    // Links with several collisions load on the multi-fidelity engine.
    let mut sim = load_on(PhysicsEngine::MultiFidelity, &[&table]);
    let robot = id(&sim, "default::robot");
    let base = id(&sim, "default::robot::base_link");
    let payload = id(&sim, "default::table");
    // Templates and visual projection still take one collision and one visual.
    assert!(matches!(
        model_visual_pose(&sim, payload, LIFTED),
        Err(WorldEditError::UnsupportedModel)
    ));

    attach_payload(&mut sim, base, payload, Some(LIFTED)).unwrap();
    set_diff_drive_command(&mut sim, robot, 0.5, 0.0).unwrap();
    sim.step_exact(1000).unwrap();
    assert_rides(&sim, base, payload);
}

#[test]
fn public_pose_transforms_preserve_measured_payload_offsets() {
    let parent = WorldPose {
        translation: [1.0, 2.0, 3.0],
        rotation: [
            0.0,
            0.0,
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
        ],
    };
    let local = WorldPose {
        translation: [4.0, 0.0, 1.0],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    let world = parent.compose(local);
    // A quarter turn around Z maps the child's +X offset to world +Y.
    for (actual, expected) in world.translation.into_iter().zip([1.0, 6.0, 4.0]) {
        assert!((actual - expected).abs() < 1e-12);
    }
    let recovered = parent.inverse().compose(world);
    for (actual, expected) in recovered.translation.into_iter().zip(local.translation) {
        assert!((actual - expected).abs() < 1e-12);
    }
    for (actual, expected) in recovered.rotation.into_iter().zip(local.rotation) {
        assert!((actual - expected).abs() < 1e-12);
    }
    let identity = parent.compose(parent.inverse());
    assert!(
        identity
            .translation
            .into_iter()
            .all(|value| value.abs() < 1e-12)
    );
    for (actual, expected) in identity.rotation.into_iter().zip([0.0, 0.0, 0.0, 1.0]) {
        assert!((actual - expected).abs() < 1e-12);
    }
}
