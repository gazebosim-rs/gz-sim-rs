// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_proto::{
    msgs::{WorldControl, WorldReset},
    prost::Name as _,
};
use gz_sim_scene::{
    ContactIdentity, ContactReading, PhysicsEngine, load_world_with_sdf_step, remove_model,
};
const XML: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r2_contact.sdf");
fn metadata() -> ContactPublication {
    ContactPublication {
        entity_name: "rig::body::touch".into(),
        topic: "/r2/contacts".into(),
        world: ContactIdentity {
            id: 1,
            name: "default".into(),
        },
        collision: ContactIdentity {
            id: 4,
            name: "rig::body::shape".into(),
        },
    }
}
fn sample() -> ContactSample {
    ContactSample {
        time: Duration::new(2, 123),
        epoch: 0,
        reading: vec![ContactReading {
            other: ContactIdentity {
                id: 8,
                name: "support::body::floor".into(),
            },
            position: [0., 0., 0.475],
            normal: [0., 0., 1.],
            depth: 0.05,
        }],
    }
}
#[test]
fn canonical_contacts_preserve_real_fields_acquisition_stamp_and_omit_unmeasured_wrenches() {
    let packet = packet(&metadata(), &sample(), 9).unwrap();
    assert_eq!(Contacts::full_name(), "gz.msgs.Contacts");
    assert_eq!(packet.contact.len(), 1);
    let point = &packet.contact[0];
    assert_eq!(point.collision1.as_ref().unwrap().id, 4);
    assert_eq!(point.collision2.as_ref().unwrap().id, 8);
    assert_eq!(point.world.as_ref().unwrap().id, 1);
    assert_eq!(point.position[0].z, 0.475);
    assert_eq!(point.normal[0].z, 1.);
    assert_eq!(point.depth, [0.05]);
    assert!(point.wrench.is_empty());
    assert_eq!(point.header, packet.header);
    let header = packet.header.as_ref().unwrap();
    assert_eq!(
        header.stamp,
        Some(gz_sim_proto::msgs::Time { sec: 2, nsec: 123 })
    );
    assert!(header.data.is_empty());
    assert_eq!(
        Contacts::decode(packet.encode_to_vec().as_slice()).unwrap(),
        packet
    );
}

#[test]
fn canonical_grouping_requires_one_name_per_counterpart_identity() {
    let mut sample = sample();
    let mut second = sample.reading[0].clone();
    second.position[0] = 0.125;
    second.depth = 0.025;
    sample.reading.push(second);
    let grouped = packet(&metadata(), &sample, 0).unwrap();
    assert_eq!(grouped.contact.len(), 1);
    let contact = &grouped.contact[0];
    assert_eq!(contact.collision2.as_ref().unwrap().id, 8);
    assert_eq!(
        contact.position.iter().map(|p| p.x).collect::<Vec<_>>(),
        [0., 0.125]
    );
    assert_eq!(contact.depth, [0.05, 0.025]);
    assert_eq!(contact.normal.len(), 2);
    assert!(contact.wrench.is_empty());

    // Each point is individually valid, but a single opaque ID cannot name
    // two counterparts in the same canonical contact group.
    sample.reading[1].other.name = "other_support::body::floor".into();
    let unchanged = sample.reading.clone();
    assert!(packet(&metadata(), &sample, 0).is_none());
    assert_eq!(sample.reading, unchanged);

    sample.reading[1].other.id = 9;
    let distinct = packet(&metadata(), &sample, 0).unwrap();
    assert_eq!(
        distinct
            .contact
            .iter()
            .map(|c| c.collision2.as_ref().unwrap().id)
            .collect::<Vec<_>>(),
        [8, 9]
    );
    assert_eq!(
        distinct.contact[0].collision2.as_ref().unwrap().name,
        "support::body::floor"
    );
    assert_eq!(
        distinct.contact[1].collision2.as_ref().unwrap().name,
        "other_support::body::floor"
    );
    assert_eq!(distinct.contact[0].depth, [0.05]);
    assert_eq!(distinct.contact[1].depth, [0.025]);
    assert_eq!(
        Contacts::decode(distinct.encode_to_vec().as_slice()).unwrap(),
        distinct
    );
}

#[test]
fn signed_protobuf_time_boundary_is_exact_and_overflow_never_wraps() {
    let mut sample = sample();
    let last_second = i64::MAX as u64;
    sample.time = Duration::new(last_second, 999_999_999);
    let encoded = packet(&metadata(), &sample, 0).unwrap();
    let decoded = Contacts::decode(encoded.encode_to_vec().as_slice()).unwrap();
    let expected = Some(gz_sim_proto::msgs::Time {
        sec: i64::MAX,
        nsec: 999_999_999,
    });
    assert_eq!(decoded.header.as_ref().unwrap().stamp, expected);
    assert_eq!(decoded.contact[0].header, decoded.header);

    sample.time = Duration::from_secs(last_second + 1);
    assert!(packet(&metadata(), &sample, 0).is_none());
    sample.time = Duration::MAX;
    assert!(packet(&metadata(), &sample, 0).is_none());
}

#[test]
fn malformed_geometry_identities_and_point_overflow_cannot_be_encoded_or_silently_truncated() {
    for index in 0..8 {
        let mut sample = sample();
        match index {
            0 => sample.reading[0].other.id = 0,
            1 => sample.reading[0].other.name.clear(),
            2 => sample.reading[0].position[0] = f64::NAN,
            3 => sample.reading[0].normal[2] = 0.,
            4 => sample.reading[0].depth = -0.1,
            5 => sample.reading[0].depth = f64::INFINITY,
            6 => sample.reading[0].other.id = 4,
            _ => sample.reading.resize(
                gz_sim_scene::MAX_CONTACT_POINTS + 1,
                sample.reading[0].clone(),
            ),
        }
        assert!(packet(&metadata(), &sample, 0).is_none());
    }
    let mut empty = sample();
    empty.reading.clear();
    assert!(packet(&metadata(), &empty, 0).unwrap().contact.is_empty());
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
        "r2-wire",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let options = ServerOptions {
        partition: format!("r2-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    };
    let key = options.topic_key("/r2/contacts").unwrap();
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
fn real_wire_selected_collision_geometry_pause_reset_demand_and_retirement() {
    let (mut server, peer, key) = server(XML);
    let subscriber = peer.declare_subscriber(key.clone()).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while !server.contacts[0].publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    let metadata = server.contacts[0].metadata.clone();
    let owner = server.contacts[0].identity;
    server.set_paused(false);
    server.update().unwrap();
    let received = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        received.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Contacts"
    );
    let frame = Contacts::decode(received.payload().to_bytes().as_ref()).unwrap();
    assert_eq!(
        frame.header.as_ref().unwrap().stamp,
        Some(gz_sim_proto::msgs::Time {
            sec: 0,
            nsec: 1_000_000
        })
    );
    assert_eq!(frame.contact.len(), 1);
    let contact = &frame.contact[0];
    assert_eq!(
        contact.collision1.as_ref().unwrap().id,
        metadata.collision.id
    );
    assert_eq!(
        contact.collision2.as_ref().unwrap().name,
        "support::body::floor"
    );
    assert!((contact.depth[0] - 0.05).abs() < 1e-12);
    assert!(contact.normal[0].z > 0.999999);
    assert!(contact.wrench.is_empty());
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
    assert_eq!(server.contacts[0].identity, owner);
    server.set_paused(false);
    server.update().unwrap();
    let next = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    let next = Contacts::decode(next.payload().to_bytes().as_ref()).unwrap();
    assert_eq!(next, frame);
    drop(subscriber);
    let deadline = Instant::now() + Duration::from_secs(5);
    while server.contacts[0].publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    server.update().unwrap();
    let sensor = entity_by_id(server.simulation.world(), owner).unwrap();
    assert!(
        server
            .simulation
            .world()
            .get::<ContactSample>(sensor)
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
    let weak = Arc::downgrade(&server.contacts[0].publisher);
    remove_model(&mut server.simulation, rig).unwrap();
    server.update().unwrap();
    assert!(server.contacts.is_empty() && server.contacts.capacity() == 0);
    assert!(weak.upgrade().is_none());

    // Keep an observer on the original topic while reset restores its removed owner.
    let subscriber = peer.declare_subscriber(key.as_str()).wait().unwrap();
    let info = server.reset_scene().unwrap();
    assert_eq!((info.epoch, info.sim_time), (2, Duration::ZERO));
    assert_eq!(server.contacts.len(), 1);
    let restored = &server.contacts[0];
    assert_eq!(restored.identity, owner);
    assert_eq!(restored.endpoint, key);
    assert_eq!(restored.metadata, metadata);
    assert!(!weak.ptr_eq(&Arc::downgrade(&restored.publisher)));
    let deadline = Instant::now() + Duration::from_secs(5);
    while !restored.publisher.matching().unwrap() {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    server.set_paused(false);
    server.update().unwrap();
    let received = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        received.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Contacts"
    );
    assert_eq!(
        Contacts::decode(received.payload().to_bytes().as_ref()).unwrap(),
        frame
    );

    // A closed session cannot restore the missing publisher. Refuse before rewinding.
    remove_model(&mut server.simulation, rig).unwrap();
    server.update().unwrap();
    assert!(server.contacts.is_empty());
    // A declaration receipt on the same FIFO confirms the preceding tick's
    // publications finished while the session was open. Their failure counters
    // must be settled before we isolate the effects of the refused reset.
    let probe = server
        .world_io
        .contact_output(format!("{key}/probe"))
        .unwrap();
    drop(probe);
    server.world_io.session.close().wait().unwrap();
    let before = refusal_boundary_snapshot(&server);
    assert!(
        matches!(server.reset_scene(), Err(Error::WorldNetwork(ref why)) if why.contains("world session is closed"))
    );
    assert_eq!(refusal_boundary_snapshot(&server), before);
    assert!(entity_by_id(server.simulation.world(), owner).is_none());
    server.shutdown();
    peer.close().wait().unwrap();
}
#[test]
fn empty_contacts_do_not_publish_and_world_or_peer_topic_aliases_fail_admission() {
    let (mut server, peer, key) = server(&XML.replace("0 0 0.95", "0 0 3"));
    let subscriber = peer.declare_subscriber(key).wait().unwrap();
    server.set_interest_policy(InterestPolicy::Always);
    server.set_paused(false);
    server.update().unwrap();
    assert_eq!(server.counters().contacts_queued, 0);
    assert!(subscriber.try_recv().unwrap().is_none());
    server.shutdown();
    peer.close().wait().unwrap();
    let sim = load_world_with_sdf_step(
        &XML.replace("/r2/contacts", "/world/default/clock"),
        "r2-alias",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let options = ServerOptions {
        partition: format!("r2-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    };
    assert!(matches!(
        Server::with_zenoh_config(
            sim,
            "default",
            options,
            config(None),
            NonZeroUsize::new(4).unwrap()
        ),
        Err(Error::ContactIdentity)
    ));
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
            .contacts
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
        let entity = server.contacts[0].entity;
        let original = Arc::clone(&server.contacts[0].publisher);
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
                matches!(result, Err(Error::ContactIdentity)),
                "ownership case {case}"
            );
        } else {
            assert!(
                matches!(result, Err(Error::ResetContacts)),
                "reset case {case}"
            );
        }
        assert_eq!(refusal_boundary_snapshot(&server), before, "case {case}");
        assert!(Arc::ptr_eq(&original, &server.contacts[0].publisher));
        assert_eq!(server.contacts.len(), 1);
        drop(prepared);
        drop(original);
        server.shutdown();
    }
}

#[test]
fn metadata_drift_occupied_endpoints_stale_samples_and_size_failures_remain_distinct() {
    let (mut server, _peer, key) = server(XML);
    let entity = server.contacts[0].entity;
    assert!(matches!(
        streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::from([key]),
            None
        ),
        Err(Error::ContactIdentity)
    ));
    let prepared = prepare_reset(&server, &BTreeSet::new()).unwrap();
    server
        .simulation
        .world_mut()
        .get_mut::<ContactPublication>(entity)
        .unwrap()
        .collision
        .name = "drift".into();
    assert!(matches!(
        streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &BTreeSet::new(),
            Some(&prepared)
        ),
        Err(Error::ResetContacts)
    ));
    let original = server.contacts[0].metadata.clone();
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
            .insert(ContactSample {
                epoch,
                time,
                ..sample()
            });
        server.publish_contacts();
        server.publish_contacts();
    }
    assert_eq!(server.counters().invalid_contact_samples, 2);
    server.world_io.max_message_bytes = 1;
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(ContactSample {
            epoch: 0,
            time: Duration::from_millis(19),
            ..sample()
        });
    server.publish_contacts();
    assert_eq!(server.counters().contact_failures, 1);
    server
        .simulation
        .world_mut()
        .entity_mut(entity)
        .insert(EntityKind::Visual);
    server.retire_contacts();
    assert!(server.contacts.is_empty());
    server.shutdown();
}
#[test]
fn closed_io_invalidates_interest_and_refuses_new_contact_leases() {
    let (mut server, _peer, _) = server(XML);
    server.world_io.session.close().wait().unwrap();
    server.refresh_contact_interest();
    assert_eq!(server.counters().interest_failures, 1);
    assert!(server.world_io.contact_output("/closed".into()).is_err());
    server.world_io.max_message_bytes = 1;
    assert!(
        server
            .world_io
            .publish_contact(&server.contacts[0].publisher, vec![1, 2])
            .is_err()
    );
    server.shutdown();
}

#[test]
fn ordinary_construction_binds_full_immutable_collision_world_and_topic_metadata() {
    for case in 0..5 {
        let (mut server, _peer, _) = server(XML);
        let entity = server.contacts[0].entity;
        // A valid retained reading must never be rebound to a different identity,
        // even while paused, when the acquisition validator has not run again.
        server
            .simulation
            .world_mut()
            .entity_mut(entity)
            .insert(sample());
        {
            let mut publication = server
                .simulation
                .world_mut()
                .get_mut::<ContactPublication>(entity)
                .unwrap();
            match case {
                0 => publication.collision.id += 1,
                1 => publication.collision.name = "other::shape".into(),
                2 => publication.world.id += 1,
                3 => publication.world.name = "other".into(),
                _ => publication.topic = "/r2/changed".into(),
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
            Err(Error::ContactIdentity)
        ));
        assert_eq!(before, refusal_boundary_snapshot(&server));
        server.shutdown();
    }
}

const PEER: &str = "<model name='peer'><pose>5 0 1 0 0 0</pose><link name='body'><collision name='shape'><geometry><sphere><radius>0.25</radius></sphere></geometry></collision><sensor name='imu' type='imu'><topic>/r2/peer</topic><imu/></sensor></link></model>";
fn peer_xml() -> String {
    XML.replace("</world>", &format!("{PEER}</world>"))
}
#[test]
fn real_peer_alias_and_remap_are_refused_by_the_maintained_constructor() {
    for remap in [false, true] {
        let xml = if remap {
            peer_xml()
        } else {
            peer_xml().replace("/r2/contacts", "/r2/peer")
        };
        let simulation = load_world_with_sdf_step(
            &xml,
            "r2-peer-alias",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let mut options = ServerOptions {
            partition: format!("r2-alias-{}", uuid::Uuid::new_v4()),
            ..Default::default()
        };
        if remap {
            options.add_topic_remap("/r2/contacts", "/r2/peer").unwrap();
        }
        assert!(matches!(
            Server::with_zenoh_config(
                simulation,
                "default",
                options,
                config(None),
                NonZeroUsize::new(4).unwrap()
            ),
            Err(Error::ContactIdentity)
        ));
    }
}
#[test]
fn removed_loaded_peer_still_reserves_its_endpoint_before_reset_scene_mutation() {
    let (mut server, _peer, _) = server(&peer_xml());
    let peer = server
        .simulation
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::peer"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut server.simulation, peer).unwrap();
    server.update().unwrap();
    assert!(entity_by_id(server.simulation.world(), peer).is_none());
    assert!(server.imus.is_empty());
    server
        .network_config
        .add_topic_remap("/r2/contacts", "/r2/peer")
        .unwrap();
    let before = refusal_boundary_snapshot(&server);
    assert!(matches!(server.reset_scene(), Err(Error::ContactIdentity)));
    assert_eq!(refusal_boundary_snapshot(&server), before);
    assert!(entity_by_id(server.simulation.world(), peer).is_none());
    server.shutdown();
}

#[test]
fn appended_contact_failure_slot_does_not_relabel_any_retained_family() {
    use std::sync::atomic::Ordering;
    let (mut server, peer, _) = server(XML);
    let legacy = |c: Counters| {
        [
            c.clock_failures,
            c.pose_failures,
            c.imu_failures,
            c.root_clock_failures,
            c.lidar_failures,
            c.odometry_failures,
            c.altimeter_failures,
            c.air_pressure_failures,
            c.magnetometer_failures,
            c.joint_state_failures,
            c.air_speed_failures,
            c.pose_publisher_failures,
            c.logical_camera_image_failures,
            c.logical_camera_frustum_failures,
            c.ground_truth_odometry_failures,
        ]
    };
    assert_eq!(server.world_io.publication_failures.len(), 19);
    assert_eq!(world_io::CONTACT_FAILURE_INDEX, 17);
    server.world_io.publication_failures[17].store(37, Ordering::Relaxed);
    assert_eq!(server.counters().contact_failures, 37);
    assert_eq!(legacy(server.counters()), [0; 15]);
    // Distinct values detect a shifted/aliased slot or a lost odometry channel.
    for (index, counter) in server.world_io.publication_failures[..17]
        .iter()
        .enumerate()
    {
        counter.store(index as u64 + 1, Ordering::Relaxed);
    }
    assert_eq!(
        legacy(server.counters()),
        [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 + 16 + 17]
    );
    assert_eq!(server.counters().contact_failures, 37);
    assert_eq!(server.counters().response_failures, 0);
    server.shutdown();
    peer.close().wait().unwrap();
}

#[path = "contact_compound.rs"]
mod compound;
