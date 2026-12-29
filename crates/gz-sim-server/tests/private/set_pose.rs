// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::tests::isolated_server;
use crate::{Error, ServerOptions};
use gz_sim_proto::msgs::{Boolean, Quaternion, Vector3d};
use gz_sim_scene::model_state;
use std::{
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;

/// Two boxes that slide in a world without gravity.
fn server(partition: &str) -> Server {
    let model = |name: &str, y: u8| {
        format!(
            "<model name='{name}'><pose>0 {y} 0 0 0 0</pose><link name='body'>\
             <inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>\
             <collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>\
             <visual name='v'><geometry><box><size>1 1 1</size></box></geometry></visual>\
             </link></model>"
        )
    };
    let xml = format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>{}{}</world></sdf>",
        model("a", 0),
        model("b", 5)
    );
    let step = Duration::from_millis(1);
    let resolver = &sdformat::NoResources;
    let mut sim =
        gz_sim_scene::load_world(&xml, "set_pose.sdf", "default", step, resolver).unwrap();
    for name in ["a", "b"] {
        let id = id(&sim, name);
        let state = ModelState {
            linear_velocity: [1.0, 0.0, 0.0],
            ..model_state(&sim, id).unwrap()
        };
        gz_sim_scene::set_model_state(&mut sim, id, state).unwrap();
    }
    let options = ServerOptions {
        partition: partition.into(),
        ..Default::default()
    };
    isolated_server(sim, "default", options, NonZeroUsize::new(4).unwrap()).unwrap()
}

fn named(name: &str) -> Pose {
    Pose {
        name: name.into(),
        ..Default::default()
    }
}

fn id(sim: &Simulation, name: &str) -> u64 {
    targets(sim, &[named(name)])[0].unwrap()
}

/// Ask `service` and tick until it replies.
fn ask(server: &mut Server, service: &str, payload: Vec<u8>) -> bool {
    let key = server
        .options()
        .topic_key(&format!("/world/default/{service}"))
        .unwrap();
    let session = server.zenoh_session();
    let replies = session.get(key).payload(payload).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(Instant::now() < deadline, "no reply from {service}");
        server.poll_set_pose().unwrap();
        if let Ok(Some(reply)) = replies.recv_timeout(Duration::from_millis(2)) {
            let sample = reply.into_result().unwrap();
            let bytes = sample.payload().to_bytes();
            return Boolean::decode(bytes.as_ref()).unwrap().data;
        }
    }
}

fn at(name: &str, x: f64) -> Pose {
    Pose {
        position: Some(Vector3d {
            x,
            y: 20.0,
            ..Default::default()
        }),
        ..named(name)
    }
}

#[test]
fn a_model_is_set_at_a_pose_and_keeps_moving() {
    let mut server = server("set-pose");
    let a = id(server.simulation(), "a");
    // A quarter turn, longer than a unit quaternion.
    let turned = Pose {
        orientation: Some(Quaternion {
            z: 2.0,
            w: 2.0,
            ..Default::default()
        }),
        ..at("a", 3.0)
    };
    assert!(ask(&mut server, "set_pose", turned.encode_to_vec()));
    let state = model_state(server.simulation(), a).unwrap();
    assert_eq!(state.translation, [3.0, 20.0, 0.0]);
    let half = std::f64::consts::FRAC_1_SQRT_2;
    for (value, expected) in state.rotation.into_iter().zip([0.0, 0.0, half, half]) {
        assert!((value - expected).abs() < 1e-12, "{:?}", state.rotation);
    }
    assert_eq!(state.linear_velocity, [1.0, 0.0, 0.0]);

    // Without an orientation it stands level; an id wins over a name.
    let level = Pose {
        id: u32::try_from(a).unwrap(),
        ..at("b", 4.0)
    };
    assert!(ask(&mut server, "set_pose", level.encode_to_vec()));
    let state = model_state(server.simulation(), a).unwrap();
    assert_eq!(state.translation, [4.0, 20.0, 0.0]);
    assert_eq!(state.rotation, [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(server.counters().poses_set, 2);

    server.simulation.set_paused(false);
    server.update().unwrap();
    let moved = model_state(server.simulation(), a).unwrap().translation[0];
    assert!((moved - 4.001).abs() < 1e-9, "{moved}");
}

#[test]
fn a_vector_of_poses_is_set_up_to_the_first_that_cannot_be() {
    let mut server = server("set-pose-vector");
    let [a, b] = ["a", "b"].map(|name| id(server.simulation(), name));
    let x = |server: &Server, id| model_state(server.simulation(), id).unwrap().translation[0];
    let poses = |poses: Vec<Pose>| {
        PoseV {
            pose: poses,
            ..Default::default()
        }
        .encode_to_vec()
    };
    let both = poses(vec![at("a", 1.0), at("b", 9.0)]);
    assert!(ask(&mut server, "set_pose_vector", both));
    assert_eq!((x(&server, a), x(&server, b)), (1.0, 9.0));
    let broken = poses(vec![at("a", 2.0), at("missing", 3.0), at("b", 4.0)]);
    assert!(!ask(&mut server, "set_pose_vector", broken));
    assert_eq!((x(&server, a), x(&server, b)), (2.0, 9.0));
}

#[test]
fn what_cannot_be_set_is_refused_and_changes_nothing() {
    let mut server = server("set-pose-refused");
    let a = id(server.simulation(), "a");
    let before = model_state(server.simulation(), a).unwrap();
    let no_rotation = Pose {
        orientation: Some(Quaternion::default()),
        ..at("a", 1.0)
    };
    for payload in [
        at("missing", 1.0).encode_to_vec(),
        // A link's name is no model's.
        at("body", 1.0).encode_to_vec(),
        at("a", f64::NAN).encode_to_vec(),
        no_rotation.encode_to_vec(),
        vec![0xff],
    ] {
        assert!(!ask(&mut server, "set_pose", payload));
    }
    // The reset to come would undo it.
    server.pending_reset = true;
    assert!(!ask(&mut server, "set_pose", at("a", 1.0).encode_to_vec()));
    server.pending_reset = false;
    assert_eq!(model_state(server.simulation(), a).unwrap(), before);
    assert_eq!(server.counters().pose_requests_rejected, 6);
    assert_eq!(server.counters().poses_set, 0);
    server.shutdown();
    assert!(matches!(server.update(), Err(Error::WorldClosed)));
}

#[test]
fn requests_of_both_services_are_answered_in_the_order_they_came() {
    let mut server = server("set-pose-order");
    let a = id(server.simulation(), "a");
    let session = server.zenoh_session();
    let send = |service: &str, payload: Vec<u8>| {
        let topic = format!("/world/default/{service}");
        let key = server.options().topic_key(&topic).unwrap();
        session.get(key).payload(payload).wait().unwrap()
    };
    let vector = PoseV {
        pose: vec![at("a", 1.0)],
        ..Default::default()
    };
    let replies = [
        send("set_pose_vector", vector.encode_to_vec()),
        send("set_pose", at("a", 2.0).encode_to_vec()),
    ];
    // Both wait before the first is read.
    std::thread::sleep(Duration::from_millis(200));
    server.poll_set_pose().unwrap();
    for reply in replies {
        let reply = reply.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
        let bytes = reply
            .into_result()
            .unwrap()
            .payload()
            .to_bytes()
            .into_owned();
        assert!(Boolean::decode(bytes.as_slice()).unwrap().data);
    }
    let state = model_state(server.simulation(), a).unwrap();
    assert_eq!(state.translation[0], 2.0);
}

#[test]
fn a_carried_model_is_not_set() {
    let mut server = server("set-pose-carried");
    let b = id(server.simulation(), "b");
    let carrier = crate::tests::public_id(&server, "default::a::body");
    let offset = gz_sim_scene::WorldPose {
        translation: [0.0, 5.0, 0.0],
        rotation: [0.0, 0.0, 0.0, 1.0],
    };
    gz_sim_scene::attach_payload(&mut server.simulation, carrier, b, Some(offset)).unwrap();
    assert!(!ask(&mut server, "set_pose", at("b", 1.0).encode_to_vec()));
    gz_sim_scene::detach_payload(&mut server.simulation, b).unwrap();
    assert!(ask(&mut server, "set_pose", at("b", 1.0).encode_to_vec()));
}
