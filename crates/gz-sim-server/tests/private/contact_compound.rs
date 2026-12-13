// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

const COMPOUND_XML: &str = include_str!("../../../gz-sim-scene/tests/fixtures/r10_contact.sdf");

fn selected(server: &Server, child: &str) -> usize {
    server
        .contacts
        .iter()
        .position(|stream| stream.metadata.collision.name == format!("rig::body::{child}"))
        .expect("explicit compound child stream")
}

fn wait_interest(server: &Server, left: bool, right: bool) {
    wait_interest_until(server, left, right, Instant::now() + Duration::from_secs(5));
}

fn wait_interest_until(server: &Server, left: bool, right: bool, deadline: Instant) {
    loop {
        assert!(Instant::now() < deadline, "compound interest deadline");
        let actual = ["left", "right"].map(|child| {
            server.contacts[selected(server, child)]
                .publisher
                .matching()
                .unwrap()
        });
        if actual == [left, right] {
            return;
        }
        assert!(Instant::now() < deadline, "compound interest: {actual:?}");
        std::thread::sleep(
            Duration::from_millis(1).min(deadline.saturating_duration_since(Instant::now())),
        );
    }
}

fn receive(
    subscriber: &zenoh::pubsub::Subscriber<
        zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>,
    >,
) -> Contacts {
    let received = subscriber
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(
        received.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Contacts"
    );
    Contacts::decode(received.payload().to_bytes().as_ref()).unwrap()
}

fn collision_id(server: &Server, name: &str) -> u64 {
    let scoped = format!("default::{name}");
    server
        .simulation
        .world()
        .iter_entities()
        .find(|entity| {
            entity.get::<EntityKind>() == Some(&EntityKind::Collision)
                && entity.get::<Name>().is_some_and(|name| name.0 == scoped)
        })
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}

fn body_pose(server: &Server, name: &str) -> gz_sim_scene::WorldPose {
    *server
        .simulation
        .world()
        .iter_entities()
        .find(|entity| {
            entity.get::<EntityKind>() == Some(&EntityKind::Link)
                && entity.get::<Name>().is_some_and(|value| value.0 == name)
        })
        .unwrap()
        .get::<gz_sim_scene::WorldPose>()
        .unwrap()
}

fn anchor(pose: gz_sim_scene::WorldPose, local: [f64; 3]) -> [f64; 3] {
    // Independent quaternion-vector rotation of the authored surface anchor,
    // not a second call into the contact query under test.
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let q = [pose.rotation[0], pose.rotation[1], pose.rotation[2]];
    let first = cross(q, local);
    let second = cross(q, first);
    std::array::from_fn(|i| {
        pose.translation[i] + local[i] + 2. * (pose.rotation[3] * first[i] + second[i])
    })
}

fn assert_geometry(
    server: &Server,
    frame: &Contacts,
    metadata: &ContactPublication,
    other: u64,
    left: bool,
) {
    assert_eq!(
        frame.header.as_ref().unwrap().stamp,
        Some(gz_sim_proto::msgs::Time {
            sec: 0,
            nsec: 1_000_000
        })
    );
    assert_eq!(
        frame.contact.len(),
        1,
        "a sensor must not acquire its other compound child"
    );
    let contact = &frame.contact[0];
    assert_eq!(contact.header, frame.header);
    let first = contact.collision1.as_ref().unwrap();
    let second = contact.collision2.as_ref().unwrap();
    assert_eq!(
        (first.id, first.name.as_str(), first.r#type),
        (metadata.collision.id, metadata.collision.name.as_str(), 5)
    );
    assert_eq!(
        (second.id, second.name.as_str(), second.r#type),
        (
            other,
            if left {
                "support::body::left_floor"
            } else {
                "support::body::right_floor"
            },
            5
        )
    );
    let world = contact.world.as_ref().unwrap();
    assert_eq!(
        (world.id, world.name.as_str(), world.r#type),
        (metadata.world.id, "default", 9)
    );
    assert!(!contact.position.is_empty());
    assert_eq!(contact.position.len(), contact.normal.len());
    assert_eq!(contact.position.len(), contact.depth.len());
    assert!(contact.position.len() <= gz_sim_scene::MAX_CONTACT_POINTS);
    // Native acquisition precedes integration: local sphere/box surface
    // anchors and depth are from the initial cut, while published positions
    // transform those anchors through the current post-step body poses.
    let rig_anchor = anchor(
        body_pose(server, "default::rig::body"),
        if left { [-1., 0., 0.5] } else { [1., 0., -0.5] },
    );
    let support_anchor = anchor(
        body_pose(server, "default::support::body"),
        if left {
            [-1., 0., 0.45]
        } else {
            [1., 0., -0.45]
        },
    );
    let expected: [f64; 3] = std::array::from_fn(|i| (rig_anchor[i] + support_anchor[i]) * 0.5);
    for ((position, normal), depth) in contact
        .position
        .iter()
        .zip(&contact.normal)
        .zip(&contact.depth)
    {
        assert!(
            [
                position.x, position.y, position.z, normal.x, normal.y, normal.z, *depth
            ]
            .into_iter()
            .all(f64::is_finite)
        );
        for (actual, expected) in [position.x, position.y, position.z]
            .into_iter()
            .zip(expected)
        {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert!(normal.x.abs() < 1e-12 && normal.y.abs() < 1e-12);
        assert!((normal.z - if left { -1. } else { 1. }).abs() < 1e-12);
        assert!((*depth - 0.05).abs() < 1e-12);
    }
    assert!(
        contact.wrench.is_empty(),
        "native geometry is not a measured force"
    );
}

fn acquired(
    server: &Server,
    child: &str,
    subscriber: &zenoh::pubsub::Subscriber<
        zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>,
    >,
    time: Duration,
) -> u64 {
    let stream = &server.contacts[selected(server, child)];
    let sample = server
        .simulation
        .world()
        .get::<ContactSample>(stream.entity)
        .unwrap();
    assert_eq!(sample.time, time);
    assert_eq!(sample.epoch, server.simulation.epoch());
    if sample.reading.is_empty() {
        assert!(
            subscriber.try_recv().unwrap().is_none(),
            "empty acquisition must not publish"
        );
        0
    } else {
        let frame = receive(subscriber);
        assert_eq!(
            frame.header.as_ref().unwrap().stamp,
            Some(gz_sim_proto::msgs::Time {
                sec: time.as_secs() as i64,
                nsec: time.subsec_nanos() as i32
            })
        );
        assert!(!frame.contact.is_empty());
        assert!(frame.contact.iter().all(|contact| {
            contact.collision1.as_ref().unwrap().id == stream.metadata.collision.id
                && contact.wrench.is_empty()
        }));
        1
    }
}

#[test]
fn two_real_wire_streams_attribute_compound_children_with_independent_cadence_and_reset() {
    let (mut server, peer, _) = server(COMPOUND_XML);
    assert_eq!(server.contacts.len(), 2);
    let left = selected(&server, "left");
    let right = selected(&server, "right");
    let left_meta = server.contacts[left].metadata.clone();
    let right_meta = server.contacts[right].metadata.clone();
    let left_other = collision_id(&server, "support::body::left_floor");
    let right_other = collision_id(&server, "support::body::right_floor");
    assert_ne!(left_meta.collision.id, right_meta.collision.id);
    assert_ne!(left_other, right_other);
    // The support's native child order is reversed relative to the rig. Merely
    // assigning each body its first collision must fail these exact ID checks.
    let left_subscriber = peer
        .declare_subscriber(server.contacts[left].endpoint.clone())
        .wait()
        .unwrap();
    let right_subscriber = peer
        .declare_subscriber(server.contacts[right].endpoint.clone())
        .wait()
        .unwrap();
    // Data matching is not a liveliness receipt. Share the existing five-second
    // setup budget between both protocols before the original bounded snapshot.
    let setup_deadline = Instant::now() + Duration::from_secs(5);
    let discovery = peer
        .liveliness()
        .declare_subscriber("@gz/**")
        .history(true)
        .wait()
        .unwrap();
    wait_interest_until(&server, true, true, setup_deadline);
    let mut discovery_keys = std::collections::BTreeSet::new();
    let topics = ["%r10%left", "%r10%right"];
    while !topics.iter().all(|topic| {
        discovery_keys
            .iter()
            .any(|key: &String| key.contains(&format!("/{topic}/gz.msgs.Contacts/")))
    }) {
        let remaining = setup_deadline.saturating_duration_since(Instant::now());
        assert!(
            !remaining.is_zero(),
            "compound discovery deadline: {discovery_keys:?}"
        );
        let sample = discovery
            .recv_timeout(remaining)
            .unwrap()
            .unwrap_or_else(|| panic!("compound discovery receipt deadline: {discovery_keys:?}"));
        assert!(
            Instant::now() < setup_deadline,
            "late compound discovery receipt: {discovery_keys:?}"
        );
        let key = sample.key_expr().as_str();
        if key.contains("/MP/%/%/%/") && key.contains("/gz.msgs.Contacts/") {
            assert_eq!(sample.kind(), zenoh::sample::SampleKind::Put, "{key}");
            discovery_keys.insert(key.to_owned());
            assert!(
                discovery_keys.len() <= 2,
                "extra compound discovery: {discovery_keys:?}"
            );
        }
    }
    drop(discovery);
    let contact_presence: Vec<_> = peer
        .liveliness()
        .get("@gz/**")
        .timeout(Duration::from_secs(1))
        .wait()
        .unwrap()
        .into_iter()
        .map(|reply| reply.into_result().unwrap().key_expr().as_str().to_owned())
        .filter(|key| key.contains("/MP/%/%/%/") && key.contains("/gz.msgs.Contacts/"))
        .collect();
    assert_eq!(contact_presence.len(), 2);
    for topic in ["%r10%left", "%r10%right"] {
        assert_eq!(
            contact_presence
                .iter()
                .filter(|key| key.contains(&format!("/{topic}/gz.msgs.Contacts/")))
                .count(),
            1
        );
    }
    let originals: BTreeMap<_, _> = server
        .contacts
        .iter()
        .map(|stream| {
            (
                stream.metadata.topic.clone(),
                (
                    stream.identity,
                    stream.metadata.clone(),
                    Arc::as_ptr(&stream.publisher),
                ),
            )
        })
        .collect();
    server.set_paused(false);
    server.update().unwrap();
    let left_first = receive(&left_subscriber);
    let right_first = receive(&right_subscriber);
    assert_geometry(&server, &left_first, &left_meta, left_other, true);
    assert_geometry(&server, &right_first, &right_meta, right_other, false);
    assert_eq!(server.counters().contacts_queued, 2);
    for _ in 1..9 {
        server.update().unwrap();
    }
    assert_eq!(server.simulation.elapsed(), Duration::from_millis(9));
    assert_eq!(server.counters().contacts_queued, 2);
    for stream in &server.contacts {
        assert_eq!(
            server
                .simulation
                .world()
                .get::<ContactSample>(stream.entity)
                .unwrap()
                .time,
            Duration::from_millis(1)
        );
    }
    server.update().unwrap();
    let mut queued = 2 + acquired(&server, "left", &left_subscriber, Duration::from_millis(10));
    assert_eq!(
        server
            .simulation
            .world()
            .get::<ContactSample>(server.contacts[right].entity)
            .unwrap()
            .time,
        Duration::from_millis(1)
    );
    assert_eq!(server.counters().contacts_queued, queued);
    assert!(right_subscriber.try_recv().unwrap().is_none());
    for _ in 10..20 {
        server.update().unwrap();
    }
    queued += acquired(&server, "left", &left_subscriber, Duration::from_millis(20));
    queued += acquired(
        &server,
        "right",
        &right_subscriber,
        Duration::from_millis(20),
    );
    assert_eq!(server.counters().contacts_queued, queued);
    server.set_paused(true);
    for _ in 0..3 {
        server.update().unwrap();
    }
    assert_eq!(server.simulation.elapsed(), Duration::from_millis(20));
    assert_eq!(server.counters().contacts_queued, queued);
    for stream in &server.contacts {
        assert_eq!(
            server
                .simulation
                .world()
                .get::<ContactSample>(stream.entity)
                .unwrap()
                .time,
            Duration::from_millis(20)
        );
    }
    assert!(left_subscriber.try_recv().unwrap().is_none());
    assert!(right_subscriber.try_recv().unwrap().is_none());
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
    let restored: BTreeMap<_, _> = server
        .contacts
        .iter()
        .map(|stream| {
            (
                stream.metadata.topic.clone(),
                (
                    stream.identity,
                    stream.metadata.clone(),
                    Arc::as_ptr(&stream.publisher),
                ),
            )
        })
        .collect();
    assert_eq!(
        restored, originals,
        "reset must preserve both exact identities and CPU leases"
    );
    server.set_paused(false);
    server.update().unwrap();
    assert_eq!(receive(&left_subscriber), left_first);
    assert_eq!(receive(&right_subscriber), right_first);
    let reset_queued = server.counters().contacts_queued;

    drop(left_subscriber);
    wait_interest(&server, false, true);
    server.update().unwrap();
    let left_owner = server.contacts[selected(&server, "left")].entity;
    let right_owner = server.contacts[selected(&server, "right")].entity;
    assert!(
        server
            .simulation
            .world()
            .get::<ContactSample>(left_owner)
            .is_none()
    );
    assert!(
        server
            .simulation
            .world()
            .get::<ContactSample>(right_owner)
            .is_some()
    );
    for _ in 2..20 {
        server.update().unwrap();
    }
    let right_only = acquired(
        &server,
        "right",
        &right_subscriber,
        Duration::from_millis(20),
    );
    assert_eq!(server.counters().contacts_queued, reset_queued + right_only);
    assert!(
        server
            .simulation
            .world()
            .get::<ContactSample>(left_owner)
            .is_none()
    );
    let weak: Vec<_> = server
        .contacts
        .iter()
        .map(|stream| Arc::downgrade(&stream.publisher))
        .collect();
    let rig = server
        .simulation
        .world()
        .iter_entities()
        .find(|entity| {
            entity
                .get::<Name>()
                .is_some_and(|name| name.0 == "default::rig")
        })
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut server.simulation, rig).unwrap();
    server.update().unwrap();
    assert!(server.contacts.is_empty() && server.contacts.capacity() == 0);
    assert!(weak.iter().all(|lease| lease.upgrade().is_none()));
    assert!(right_subscriber.try_recv().unwrap().is_none());
    server.shutdown();
    drop(right_subscriber);
    peer.close().wait().unwrap();
}

#[test]
fn bounded_two_stream_set_refuses_third_owner_metadata_drift_and_second_endpoint_before_mutation() {
    for case in 0..6 {
        let (mut server, peer, _) = server(COMPOUND_XML);
        let second = selected(&server, "right");
        let endpoint = server.contacts[second].endpoint.clone();
        let entity = server.contacts[second].entity;
        let mut occupied = BTreeSet::new();
        let mut prepared = None;
        match case {
            0 => {
                server.simulation.world_mut().spawn(metadata());
            }
            1 => {
                server
                    .simulation
                    .world_mut()
                    .get_mut::<ContactPublication>(entity)
                    .unwrap()
                    .collision
                    .id += 1;
            }
            2 => {
                occupied.insert(endpoint.clone());
            }
            3 => {
                let mut value = prepare_reset(&server, &BTreeSet::new()).unwrap();
                value.remove(&endpoint).unwrap();
                prepared = Some(value);
            }
            4 => {
                prepared = Some(prepare_reset(&server, &BTreeSet::new()).unwrap());
                server
                    .simulation
                    .world_mut()
                    .get_mut::<ContactPublication>(entity)
                    .unwrap()
                    .collision
                    .name = "drift::child".into();
            }
            _ => {
                server
                    .simulation
                    .world_mut()
                    .get_mut::<ContactPublication>(entity)
                    .unwrap()
                    .topic = "/r10/invalid topic".into();
            }
        }
        let before = refusal_boundary_snapshot(&server);
        let result = streams(
            &server.simulation,
            &server.world_io,
            &server.network_config,
            &occupied,
            prepared.as_ref(),
        );
        if case == 3 || case == 4 {
            assert!(
                matches!(result, Err(Error::ResetContacts)),
                "reset case {case}"
            );
        } else {
            assert!(
                matches!(result, Err(Error::ContactIdentity)),
                "ownership case {case}"
            );
        }
        assert_eq!(refusal_boundary_snapshot(&server), before, "case {case}");
        assert_eq!(server.contacts.len(), 2);
        if case == 2 {
            assert!(matches!(
                prepare_reset(&server, &occupied),
                Err(Error::ContactIdentity)
            ));
            assert_eq!(refusal_boundary_snapshot(&server), before);
        }
        drop(prepared);
        server.shutdown();
        peer.close().wait().unwrap();
    }
}

#[test]
fn two_unobserved_contact_streams_do_not_acquire_or_queue_geometry() {
    let separated = COMPOUND_XML.replace("0.95", "3");
    let (mut server, peer, _) = server(&separated);
    assert_eq!(server.contacts.len(), 2);
    wait_interest(&server, false, false);
    server.set_paused(false);
    for _ in 0..20 {
        server.update().unwrap();
    }
    assert_eq!(server.simulation.elapsed(), Duration::from_millis(20));
    assert_eq!(server.counters().contacts_queued, 0);
    for stream in &server.contacts {
        assert!(
            server
                .simulation
                .world()
                .get::<ContactSample>(stream.entity)
                .is_none()
        );
        assert_eq!(Arc::strong_count(&stream.publisher), 1);
    }
    let left_subscriber = peer
        .declare_subscriber(server.contacts[selected(&server, "left")].endpoint.clone())
        .wait()
        .unwrap();
    let right_subscriber = peer
        .declare_subscriber(server.contacts[selected(&server, "right")].endpoint.clone())
        .wait()
        .unwrap();
    wait_interest(&server, true, true);
    server.update().unwrap();
    for stream in &server.contacts {
        let sample = server
            .simulation
            .world()
            .get::<ContactSample>(stream.entity)
            .unwrap();
        assert_eq!(sample.time, Duration::from_millis(21));
        assert!(
            sample.reading.is_empty(),
            "observed separated bodies still acquire an empty cut"
        );
    }
    assert_eq!(server.counters().contacts_queued, 0);
    assert!(left_subscriber.try_recv().unwrap().is_none());
    assert!(right_subscriber.try_recv().unwrap().is_none());
    drop(left_subscriber);
    drop(right_subscriber);
    wait_interest(&server, false, false);
    server.update().unwrap();
    assert!(server.contacts.iter().all(|stream| {
        server
            .simulation
            .world()
            .get::<ContactSample>(stream.entity)
            .is_none()
    }));
    server.shutdown();
    peer.close().wait().unwrap();
}

#[test]
fn constructor_refuses_two_contact_topics_that_alias_directly_or_after_remapping() {
    for case in 0..4 {
        let peer_alias = case >= 2;
        let remap = case % 2 == 1;
        let destination = if peer_alias { "/r2/peer" } else { "/r10/left" };
        let xml = if peer_alias {
            COMPOUND_XML.replace("</world>", &format!("{PEER}</world>"))
        } else {
            COMPOUND_XML.to_owned()
        };
        let xml = if remap {
            xml
        } else {
            xml.replace("/r10/right", destination)
        };
        let sim = load_world_with_sdf_step(
            &xml,
            "r10-topic-alias",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let mut options = ServerOptions {
            partition: format!("r10-{}", uuid::Uuid::new_v4()),
            ..Default::default()
        };
        if remap {
            options.add_topic_remap("/r10/right", destination).unwrap();
        }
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
}
