// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_proto::{
    msgs::{WorldControl, WorldReset},
    prost::Name as _,
};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, remove_model};
const XML: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r15_force_torque.sdf");
const FIXED_XML: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r16_force_torque.sdf");
fn metadata() -> ForceTorquePublication {
    ForceTorquePublication {
        entity_name: "rig::hinge::load".into(),
        topic: "/r15/wrench".into(),
        frame_id: "default".into(),
    }
}
fn sample() -> ForceTorqueSample {
    ForceTorqueSample {
        time: Duration::new(2, 123),
        epoch: 0,
        force: [1., -2., 3.],
        torque: [4., 5., -6.],
    }
}
#[test]
fn canonical_wrench_preserves_joint_origin_frame_direction_values_and_stamp() {
    let packet = packet(&metadata(), &sample(), 9).unwrap();
    assert_eq!(Wrench::full_name(), "gz.msgs.Wrench");
    assert_eq!(packet.force, Some(vector3([1., -2., 3.])));
    assert_eq!(packet.torque, Some(vector3([4., 5., -6.])));
    assert!(packet.force_offset.is_none());
    let header = packet.header.as_ref().unwrap();
    assert_eq!(
        header.stamp,
        Some(gz_sim_proto::msgs::Time { sec: 2, nsec: 123 })
    );
    assert_eq!(
        header.data,
        vec![
            Map {
                key: "frame_id".into(),
                value: vec!["default".into()]
            },
            Map {
                key: "seq".into(),
                value: vec!["9".into()]
            }
        ]
    );
    assert_eq!(
        Wrench::decode(packet.encode_to_vec().as_slice()).unwrap(),
        packet
    );
}
#[test]
fn nonfinite_components_and_invalid_metadata_never_emit_partial_wrenches() {
    for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for axis in 0..6 {
            let mut reading = sample();
            if axis < 3 {
                reading.force[axis] = value;
            } else {
                reading.torque[axis - 3] = value;
            }
            assert!(packet(&metadata(), &reading, 0).is_none());
        }
    }
    for case in 0..9 {
        let mut m = metadata();
        match case {
            0 => m.entity_name.clear(),
            1 => m.frame_id.clear(),
            2 => m.frame_id = "bad\nframe".into(),
            3 => m.topic = "relative".into(),
            4 => m.topic = "/".into(),
            5 => m.topic = "/bad topic".into(),
            6 => m.topic = "/bad//topic".into(),
            7 => m.topic = "/bad@topic".into(),
            _ => m.topic = "x".repeat(65536),
        }
        assert!(packet(&m, &sample(), 0).is_none(), "case {case}");
    }
}
fn config(endpoint: Option<&str>) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\"".to_owned()),
        (
            "listen/endpoints",
            if endpoint.is_none() {
                "[\"tcp/127.0.0.1:0\"]".into()
            } else {
                "[]".into()
            },
        ),
        (
            "connect/endpoints",
            endpoint.map_or_else(|| "[]".into(), |e| format!("[\"{e}\"]")),
        ),
        ("scouting/multicast/enabled", "false".into()),
        ("scouting/gossip/enabled", "false".into()),
    ] {
        config.insert_json5(key, &value).unwrap();
    }
    config
}
fn server(xml: &str) -> (Server, zenoh::Session, String) {
    let peer = zenoh::open(config(None)).wait().unwrap();
    let locators: Vec<_> = peer
        .info()
        .locators()
        .wait()
        .into_iter()
        .map(|l| l.to_string())
        .collect();
    assert_eq!(locators.len(), 1);
    let sim = load_world_with_sdf_step(
        xml,
        "r15-wire",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let options = ServerOptions {
        partition: format!("r15-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    };
    let topic = gz_sim_scene::initial_force_torque_publications(&sim)
        .unwrap()
        .next()
        .map(|publication| publication.topic.clone())
        .unwrap_or_else(|| "/r15/wrench".to_owned());
    let key = options.topic_key(&topic).unwrap();
    (
        Server::with_zenoh_config(
            sim,
            "default",
            options,
            config(Some(&locators[0])),
            NonZeroUsize::new(4).unwrap(),
        )
        .unwrap(),
        peer,
        key,
    )
}
#[test]
fn signed_protobuf_time_boundary_is_exact_and_overflow_never_wraps() {
    let mut sample = sample();
    let last_second = i64::MAX as u64;
    sample.time = Duration::new(last_second, 999_999_999);
    let encoded = packet(&metadata(), &sample, 0).unwrap();
    let decoded = Wrench::decode(encoded.encode_to_vec().as_slice()).unwrap();
    let expected = Some(gz_sim_proto::msgs::Time {
        sec: i64::MAX,
        nsec: 999_999_999,
    });
    assert_eq!(decoded.header.as_ref().unwrap().stamp, expected);

    sample.time = Duration::from_secs(last_second + 1);
    assert!(packet(&metadata(), &sample, 0).is_none());
    sample.time = Duration::MAX;
    assert!(packet(&metadata(), &sample, 0).is_none());
}

#[derive(Debug, PartialEq)]
struct Boundary {
    time: Duration,
    epoch: u64,
    nodes: usize,
    leases: Vec<usize>,
    failures: Vec<u64>,
}
fn refusal_boundary_snapshot(server: &Server) -> Boundary {
    Boundary {
        time: server.simulation.elapsed(),
        epoch: server.simulation.epoch(),
        nodes: server.simulation.world().iter_entities().count(),
        leases: server
            .force_torques
            .iter()
            .map(|s| Arc::as_ptr(&s.publisher) as usize)
            .collect(),
        failures: server
            .world_io
            .publication_failures
            .iter()
            .map(|v| v.load(std::sync::atomic::Ordering::Relaxed))
            .collect(),
    }
}
#[test]
fn stream_identity_and_prepared_reset_fences_refuse_before_lease_or_scene_mutation() {
    for case in 0..4 {
        let (mut server, _observer, key) = server(XML);
        let entity = server.force_torques[0].entity;
        let original = Arc::clone(&server.force_torques[0].publisher);
        let mut prepared = if case >= 2 {
            Some(prepare_reset(&server, &BTreeSet::new()).expect("original reset transaction"))
        } else {
            None
        };
        match case {
            0 => {
                // A second public metadata owner must be refused before either
                // candidate can trigger a declaration, even without an assigned ID.
                server.simulation.world_mut().spawn(metadata());
            }
            1 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(entity)
                    .remove::<EntityId>();
            }
            2 => {
                prepared
                    .as_mut()
                    .expect("prepared transaction")
                    .remove(&key)
                    .expect("configured endpoint removed from transaction");
            }
            _ => {
                let entry = prepared
                    .as_ref()
                    .expect("prepared transaction")
                    .get(&key)
                    .expect("configured endpoint")
                    .clone();
                let stale = server
                    .network_config
                    .topic_key("/m13/stale_reset_endpoint")
                    .expect("concrete stale endpoint");
                assert!(
                    prepared
                        .as_mut()
                        .expect("prepared transaction")
                        .insert(stale, entry)
                        .is_none()
                );
            }
        }
        let before = refusal_boundary_snapshot(&server);
        let result = streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::new(),
            prepared.as_ref(),
        );
        if case < 2 {
            assert!(
                matches!(result, Err(Error::ForceTorqueIdentity)),
                "ownership case {case}"
            );
        } else {
            assert!(
                matches!(result, Err(Error::ResetForceTorques)),
                "reset case {case}"
            );
        }
        assert_eq!(refusal_boundary_snapshot(&server), before, "case {case}");
        assert!(Arc::ptr_eq(&original, &server.force_torques[0].publisher));
        assert_eq!(server.force_torques.len(), 1);
        drop(prepared);
        drop(original);
        server.shutdown();
    }
}

#[test]
fn metadata_drift_occupied_endpoints_stale_samples_and_size_failures_remain_distinct() {
    let (mut server, _peer, key) = server(XML);
    let entity = server.force_torques[0].entity;
    assert!(matches!(
        streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::from([key]),
            None
        ),
        Err(Error::ForceTorqueIdentity)
    ));
    let prepared = prepare_reset(&server, &BTreeSet::new()).unwrap();
    server
        .simulation
        .world_mut()
        .get_mut::<ForceTorquePublication>(entity)
        .unwrap()
        .frame_id = "drift".into();
    assert!(matches!(
        streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::new(),
            Some(&prepared)
        ),
        Err(Error::ResetForceTorques)
    ));
    let original = server.force_torques[0].metadata.clone();
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(original);
    server.simulation.step_exact(20).unwrap();
    for (epoch, time) in [
        (1, Duration::from_millis(20)),
        (0, Duration::from_millis(21)),
    ] {
        server
            .simulation
            .world_mut()
            .entity_mut(entity)
            .insert(ForceTorqueSample {
                epoch,
                time,
                ..sample()
            });
        server.publish_force_torques();
        server.publish_force_torques();
    }
    assert_eq!(server.counters().invalid_force_torque_samples, 2);
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(ForceTorqueSample {
            epoch: 0,
            time: Duration::from_millis(18),
            force: [f64::NAN, 0., 0.],
            ..sample()
        });
    server.publish_force_torques();
    server.publish_force_torques();
    assert_eq!(server.counters().invalid_force_torque_samples, 3);
    assert_eq!(
        server.force_torques[0].sequence, 0,
        "rejected samples do not consume wire sequence numbers"
    );
    assert_eq!(server.counters().force_torques_queued, 0);
    assert_eq!(server.counters().force_torque_failures, 0);
    server.world_io.max_message_bytes = 1;
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(ForceTorqueSample {
            epoch: 0,
            time: Duration::from_millis(19),
            ..sample()
        });
    server.publish_force_torques();
    assert_eq!(server.counters().force_torque_failures, 1);
    assert_eq!(server.force_torques[0].sequence, 1);
    server.publish_force_torques();
    assert_eq!(
        server.counters().force_torque_failures,
        1,
        "a failed enqueue does not replay the same sample"
    );
    assert_eq!(server.force_torques[0].sequence, 1);
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(EntityKind::Visual);
    server.retire_force_torques();
    assert!(server.force_torques.is_empty());
    server.shutdown();
}

#[test]
fn damaged_world_and_sensor_owners_and_reset_tuples_refuse_without_new_leases() {
    let (mut server, _peer, key) = server(XML);
    let entity = server.force_torques[0].entity;
    let name = server
        .simulation
        .world()
        .get::<Name>(entity)
        .unwrap()
        .0
        .clone();
    let world = server
        .simulation
        .world()
        .iter_entities()
        .find(|e| e.get::<EntityKind>() == Some(&EntityKind::World))
        .unwrap()
        .id();
    let world_name = server
        .simulation
        .world()
        .get::<Name>(world)
        .unwrap()
        .0
        .clone();
    for case in 0..8 {
        let mut extra = None;
        match case {
            0 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(entity)
                    .remove::<Name>();
            }
            1 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(entity)
                    .remove::<EntityKind>();
            }
            2 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(entity)
                    .insert(EntityKind::Visual);
            }
            3 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(entity)
                    .insert(Name("foreign::rig::hinge::load".into()));
            }
            4 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(world)
                    .remove::<EntityKind>();
            }
            5 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(world)
                    .remove::<Name>();
            }
            6 => {
                server
                    .simulation
                    .world_mut()
                    .entity_mut(world)
                    .insert(Name(String::new()));
            }
            _ => {
                extra = Some(
                    server
                        .simulation
                        .world_mut()
                        .spawn((EntityKind::World, Name("other".into())))
                        .id(),
                );
            }
        }
        let before = refusal_boundary_snapshot(&server);
        assert!(
            matches!(
                streams(
                    &server.simulation,
                    &server.world_io,
                    &server.network_config,
                    &BTreeSet::new(),
                    None
                ),
                Err(Error::ForceTorqueIdentity)
            ),
            "owner case {case}"
        );
        assert_eq!(refusal_boundary_snapshot(&server), before);
        if let Some(extra) = extra {
            assert!(server.simulation.world_mut().despawn(extra));
        }
        server
            .simulation
            .world_mut()
            .entity_mut(entity)
            .insert((EntityKind::Sensor, Name(name.clone())));
        server
            .simulation
            .world_mut()
            .entity_mut(world)
            .insert((EntityKind::World, Name(world_name.clone())));
    }
    for case in 0..3 {
        let mut prepared = prepare_reset(&server, &BTreeSet::new()).unwrap();
        let entry = prepared.get_mut(&key).unwrap();
        match case {
            0 => entry.0 += 1,
            1 => entry.1 = "default::rig::hinge::foreign".into(),
            _ => entry.2.frame_id = "foreign_frame".into(),
        }
        let before = refusal_boundary_snapshot(&server);
        assert!(
            matches!(
                streams(
                    &server.simulation,
                    &server.world_io,
                    &server.network_config,
                    &BTreeSet::new(),
                    Some(&prepared)
                ),
                Err(Error::ResetForceTorques)
            ),
            "reset case {case}"
        );
        assert_eq!(refusal_boundary_snapshot(&server), before);
    }
    assert!(matches!(
        prepare_reset(&server, &BTreeSet::from([key])),
        Err(Error::ForceTorqueIdentity)
    ));
    server.shutdown();
}
#[test]
fn closed_io_invalidates_interest_and_refuses_new_force_torque_leases() {
    let (mut server, _peer, _) = server(XML);
    server.world_io.session.close().wait().unwrap();
    server.refresh_force_torque_interest();
    assert_eq!(server.counters().interest_failures, 1);
    assert!(
        server
            .world_io
            .force_torque_output("/closed".into())
            .is_err()
    );
    server.world_io.max_message_bytes = 1;
    assert!(
        server
            .world_io
            .publish_force_torque(&server.force_torques[0].publisher, vec![1, 2])
            .is_err()
    );
    server.shutdown();
}

#[test]
fn measured_joint_wrench_crosses_real_wire_and_reacquires_after_pause_reset_and_removal() {
    wire_lifetime(XML, [0., 0., 20., 0., -20., 0.]);
}
#[test]
fn fixed_joint_wrench_crosses_real_wire_and_preserves_the_complete_stream_lifetime() {
    wire_lifetime(FIXED_XML, [-4., 6., 20., 14.5, -17., 8.]);
}
fn wire_lifetime(xml: &str, expected_wrench: [f64; 6]) {
    let (mut server, peer, key) = server(xml);
    assert!(
        server
            .simulation
            .world()
            .iter_entities()
            .all(|e| !e.contains::<ForceTorqueSample>())
    );
    let subscriber = peer.declare_subscriber(key.clone()).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while !server.force_torques[0].publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    let owner = server.force_torques[0].identity;
    let metadata = server.force_torques[0].metadata.clone();
    assert_eq!(metadata.frame_id, "default");
    server.set_paused(false);
    server.update().unwrap();
    let received = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        received.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Wrench"
    );
    let frame = Wrench::decode(received.payload().to_bytes().as_ref()).unwrap();
    let force = frame.force.as_ref().unwrap();
    let torque = frame.torque.as_ref().unwrap();
    // This first-step fixture retains Rapier's joint regularization. At four
    // 250us substeps, 1MHz softness gives cfm ~= 4.05e-7 and a first-step
    // 20N residual scale ~= 2.03e-6N. Allow 1e-5 N / N m here, matching Scene;
    // this fixture-specific margin is not a universal solver error bound.
    for (actual, expected) in [force.x, force.y, force.z, torque.x, torque.y, torque.z]
        .into_iter()
        .zip(expected_wrench)
    {
        assert!((actual - expected).abs() < 1e-5, "{actual} vs {expected}");
    }
    assert!(frame.force_offset.is_none());
    assert_eq!(
        frame.header.as_ref().unwrap().data,
        vec![
            Map {
                key: "frame_id".into(),
                value: vec!["default".into()]
            },
            Map {
                key: "seq".into(),
                value: vec!["0".into()]
            },
        ]
    );
    assert_eq!(
        frame.header.as_ref().unwrap().stamp,
        Some(gz_sim_proto::msgs::Time {
            sec: 0,
            nsec: 1_000_000
        })
    );
    server.set_paused(true);
    for _ in 0..3 {
        server.update().unwrap();
    }
    assert!(subscriber.try_recv().unwrap().is_none());
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    let info = server.update().unwrap();
    assert_eq!((info.epoch, info.sim_time), (1, Duration::ZERO));
    assert_eq!(server.force_torques[0].identity, owner);
    server.set_paused(false);
    server.update().unwrap();
    let next = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        Wrench::decode(next.payload().to_bytes().as_ref()).unwrap(),
        frame
    );
    drop(subscriber);
    let deadline = Instant::now() + Duration::from_secs(5);
    while server.force_torques[0].publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    server.update().unwrap();
    let sensor = entity_by_id(server.simulation.world(), owner).unwrap();
    assert!(
        server
            .simulation
            .world()
            .get::<ForceTorqueSample>(sensor)
            .is_none()
    );
    let rig = server
        .simulation
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::rig"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    let weak = Arc::downgrade(&server.force_torques[0].publisher);
    remove_model(&mut server.simulation, rig).unwrap();
    server.update().unwrap();
    assert!(server.force_torques.is_empty() && server.force_torques.capacity() == 0);
    assert!(weak.upgrade().is_none());
    let subscriber = peer.declare_subscriber(key.clone()).wait().unwrap();
    let info = server.reset_scene().unwrap();
    assert_eq!((info.epoch, info.sim_time), (2, Duration::ZERO));
    assert_eq!(server.force_torques[0].identity, owner);
    assert_eq!(server.force_torques[0].metadata, metadata);
    assert!(!weak.ptr_eq(&Arc::downgrade(&server.force_torques[0].publisher)));
    let deadline = Instant::now() + Duration::from_secs(5);
    while !server.force_torques[0].publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    server.set_paused(false);
    server.update().unwrap();
    let next = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        Wrench::decode(next.payload().to_bytes().as_ref()).unwrap(),
        frame
    );
    server.shutdown();
    assert!(server.force_torques.is_empty());
}

#[test]
fn all_metadata_fields_are_bound_and_world_endpoint_aliases_refuse_before_reset() {
    for field in 0..3 {
        let (mut server, _peer, _) = server(XML);
        let entity = server.force_torques[0].entity;
        {
            let mut m = server
                .simulation
                .world_mut()
                .get_mut::<ForceTorquePublication>(entity)
                .unwrap();
            match field {
                0 => m.entity_name = "rig::hinge::other".into(),
                1 => m.frame_id = "rig::body".into(),
                _ => m.topic = "/other/wrench".into(),
            }
        }
        let before = refusal_boundary_snapshot(&server);
        assert!(matches!(
            streams(
                &server.simulation,
                &server.world_io,
                &server.network_config,
                &BTreeSet::new(),
                None
            ),
            Err(Error::ForceTorqueIdentity)
        ));
        assert_eq!(refusal_boundary_snapshot(&server), before);
        server.shutdown();
    }
    let (mut server, _peer, _) = server(XML);
    let original = server.force_torques[0].metadata.clone();
    let entity = server.force_torques[0].entity;
    server
        .simulation
        .world_mut()
        .get_mut::<ForceTorquePublication>(entity)
        .unwrap()
        .topic = "/clock".into();
    assert!(
        validate_new_system_topics(&server.simulation, &server.world_io, &server.network_config)
            .is_err()
    );
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(original);
    server.force_torques[0].identity += 1;
    assert!(matches!(
        prepare_reset(&server, &BTreeSet::new()),
        Err(Error::ResetForceTorques)
    ));
    server.shutdown();
}

#[test]
fn subscriber_policy_keeps_acquisition_lazy_and_always_override_retires_cleanly() {
    let (mut server, _peer, _) = server(XML);
    let entity = server.force_torques[0].entity;
    assert_eq!(server.force_torques[0].publisher.matching(), Ok(false));
    server.set_paused(false);
    for _ in 0..3 {
        server.update().unwrap();
        assert!(
            server
                .simulation
                .world()
                .get::<ForceTorqueSample>(entity)
                .is_none()
        );
    }
    assert_eq!(server.counters().force_torques_queued, 0);
    assert_eq!(server.counters().force_torque_failures, 0);

    server.set_interest_policy(InterestPolicy::Always);
    server.update().unwrap();
    let sample = server
        .simulation
        .world()
        .get::<ForceTorqueSample>(entity)
        .unwrap();
    assert_eq!(sample.time, server.simulation.elapsed());
    assert_eq!(sample.epoch, server.simulation.epoch());
    let attempts = server.counters().force_torques_queued + server.counters().force_torque_failures;
    assert_eq!(
        attempts, 1,
        "explicit local acquisition attempts one complete publication"
    );

    server.set_interest_policy(InterestPolicy::Subscribers);
    server.update().unwrap();
    assert!(
        server
            .simulation
            .world()
            .get::<ForceTorqueSample>(entity)
            .is_none()
    );
    assert_eq!(
        server.counters().force_torques_queued + server.counters().force_torque_failures,
        attempts
    );
    server.shutdown();
}

#[test]
fn force_torque_failure_slot_preserves_existing_counter_meanings_and_empty_world_is_lazy() {
    use std::sync::atomic::Ordering;
    let (mut server, _peer, _) = server(XML);
    assert_eq!(server.world_io.publication_failures.len(), 19);
    assert_eq!(world_io::FORCE_TORQUE_FAILURE_INDEX, 18);
    let before = server.counters();
    server.world_io.publication_failures[world_io::FORCE_TORQUE_FAILURE_INDEX]
        .fetch_add(3, Ordering::Relaxed);
    let after = server.counters();
    assert_eq!(
        after.force_torque_failures,
        before.force_torque_failures + 3
    );
    assert_eq!(after.contact_failures, before.contact_failures);
    assert_eq!(after.clock_failures, before.clock_failures);
    assert_eq!(after.pose_failures, before.pose_failures);
    server.shutdown();
    let (mut server, _peer, _) = self::server("<sdf version='1.12'><world name='default'/></sdf>");
    assert!(server.force_torques.is_empty() && server.force_torques.capacity() == 0);
    assert!(prepare_reset(&server, &BTreeSet::new()).unwrap().is_empty());
    assert!(
        streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::new(),
            Some(&BTreeMap::new())
        )
        .unwrap()
        .is_empty()
    );
    server.shutdown();
}
