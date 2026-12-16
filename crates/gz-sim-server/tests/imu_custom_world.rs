// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Effective CUSTOM/world IMU references with complete actual wire and lifecycle.
use gz_sensors::ImuReading;
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_proto::{
    msgs::{
        Boolean, Entity as EntityRequest, FloatV, Header, Imu, Quaternion, Time, Vector3d,
        WorldControl, WorldReset, entity::Type as EntityType, header::Map,
    },
    prost::Message,
};
use gz_sim_scene::{
    ImuPublication, ImuSample, Name, PhysicsEngine, load_world_seeded, queue_link_world_velocity,
    queue_link_world_wrench,
};
use gz_sim_server::{Error, InterestPolicy, Server, ServerOptions};
use std::{
    num::NonZeroUsize,
    sync::{Arc, Condvar, Mutex},
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/sample_history.rs"]
mod sample_history;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
use wire_peer::{Peer, Route};
const XML: &str = include_str!("../../../examples/m45_imu_custom_world.sdf");
fn load(xml: &str) -> Simulation {
    load_world_seeded(
        xml,
        "m45-server.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [45; 32],
    )
    .unwrap()
}
fn id(sim: &Simulation, name: &str) -> u64 {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}
type Reading = (Duration, u64, ImuReading);
fn sample(server: &Server) -> Option<Reading> {
    server
        .simulation()
        .world()
        .iter_entities()
        .find_map(|e| e.get::<ImuSample>())
        .map(|s| (s.time, s.epoch, *s.reading.as_ref().unwrap()))
}
struct Network {
    observer: zenoh::Session,
    clients: zenoh::Config,
}
impl Network {
    fn new() -> Self {
        let mut cfg = zenoh::Config::default();
        for (k, v) in [
            ("mode", "\"peer\""),
            ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
            ("connect/endpoints", "[]"),
            ("scouting/multicast/enabled", "false"),
            ("scouting/gossip/enabled", "false"),
        ] {
            cfg.insert_json5(k, v).unwrap();
        }
        let observer = zenoh::open(cfg).wait().unwrap();
        let endpoints: Vec<_> = observer
            .info()
            .locators()
            .wait()
            .into_iter()
            .map(|x| x.to_string())
            .collect();
        assert_eq!(endpoints.len(), 1);
        assert_ne!(endpoints[0], "tcp/127.0.0.1:0");
        let config = serde_json::json!({"mode":"client","listen":{"endpoints":[]},"connect":{"endpoints":endpoints,"timeout_ms":2000},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},"transport":{"shared_memory":{"enabled":false}}});
        Self {
            observer,
            clients: zenoh::Config::from_json5(&config.to_string()).unwrap(),
        }
    }
    fn options(&self) -> ServerOptions {
        ServerOptions {
            partition: format!("m45-{}", uuid::Uuid::new_v4()),
            ..Default::default()
        }
    }
    fn server(
        &self,
        sim: Simulation,
        options: ServerOptions,
    ) -> Result<Server, gz_sim_server::Error> {
        Server::with_zenoh_config(
            sim,
            "default",
            options,
            self.clients.clone(),
            NonZeroUsize::new(8).unwrap(),
        )
    }
}
fn packet_line(peer: &mut Peer) -> Vec<u8> {
    peer.packet(0)
}
fn packet_time(bytes: &[u8]) -> Duration {
    let m = Imu::decode(bytes).unwrap();
    let t = m.header.unwrap().stamp.unwrap();
    assert!(t.sec >= 0 && (0..1_000_000_000).contains(&t.nsec));
    Duration::new(t.sec.try_into().unwrap(), t.nsec.try_into().unwrap())
}
fn metadata(server: &Server) -> ImuPublication {
    let values = server
        .simulation()
        .world()
        .iter_entities()
        .filter_map(|e| e.get::<ImuPublication>().cloned())
        .collect::<Vec<_>>();
    assert_eq!(values.len(), 1);
    assert_eq!(
        (
            values[0].entity_name.as_str(),
            values[0].frame_id.as_str(),
            values[0].topic.as_str()
        ),
        ("rig::body::imu", "rig/body/imu", "/m45/imu")
    );
    values.into_iter().next().unwrap()
}
fn check_packet(server: &Server, bytes: &[u8], s: Reading, expected_sequence: Option<u64>) -> u64 {
    let m = Imu::decode(bytes).unwrap();
    let h = m.header.as_ref().unwrap();
    assert_eq!(h.data.len(), 2);
    assert_eq!((&*h.data[1].key, h.data[1].value.len()), ("seq", 1));
    let actual: u64 = h.data[1].value[0].parse().unwrap();
    assert_eq!(h.data[1].value[0], actual.to_string());
    if let Some(expected) = expected_sequence {
        assert_eq!(actual, expected);
    }
    let meta = metadata(server);
    let vector = |value: [f64; 3]| Vector3d {
        x: value[0],
        y: value[1],
        z: value[2],
        ..Default::default()
    };
    let covariance = |d: [f64; 3]| {
        Some(FloatV {
            data: vec![
                d[0] as f32,
                0.0,
                0.0,
                0.0,
                d[1] as f32,
                0.0,
                0.0,
                0.0,
                d[2] as f32,
            ],
            ..Default::default()
        })
    };
    let expected = Imu {
        header: Some(Header {
            stamp: Some(Time {
                sec: s.0.as_secs().try_into().unwrap(),
                nsec: s.0.subsec_nanos().try_into().unwrap(),
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![meta.frame_id],
                },
                Map {
                    key: "seq".into(),
                    value: vec![actual.to_string()],
                },
            ],
        }),
        entity_name: meta.entity_name,
        orientation: meta.enable_orientation.then(|| Quaternion {
            x: s.2.orientation[0],
            y: s.2.orientation[1],
            z: s.2.orientation[2],
            w: s.2.orientation[3],
            ..Default::default()
        }),
        orientation_covariance: covariance([0.0; 3]),
        angular_velocity: Some(vector(s.2.angular_velocity)),
        angular_velocity_covariance: covariance(s.2.angular_velocity_covariance),
        linear_acceleration: Some(vector(s.2.specific_force)),
        linear_acceleration_covariance: covariance(s.2.linear_acceleration_covariance),
    };
    assert_eq!(m.orientation.is_some(), meta.enable_orientation);
    assert_eq!(m, expected);
    assert_eq!(bytes, expected.encode_to_vec());
    actual
}
fn update(
    server: &mut Server,
    peer: &mut Peer,
    sequence: Option<&mut u64>,
    history: &mut Vec<Reading>,
) -> Option<Reading> {
    sample_history::record(history, sample(server));
    let before = sample(server).map(|s| (s.0, s.1));
    let count = server.counters().imus_queued;
    if let Err(error) = server.update() {
        peer.fail(format!("Server update: {error}"));
    }
    let after = sample(server);
    sample_history::record(history, after);
    let acquired = after.is_some_and(|s| before != Some((s.0, s.1)));
    assert_eq!(server.counters().imus_queued - count, u64::from(acquired));
    if acquired {
        let s = after.unwrap();
        assert_eq!(
            (s.0, s.1),
            (server.simulation().elapsed(), server.simulation().epoch())
        );
    }
    if let Some(sequence) = sequence {
        peer.drain(0, usize::from(acquired));
        if acquired {
            check_packet(server, &packet_line(peer), after.unwrap(), Some(*sequence));
            *sequence += 1;
        }
    }
    after
}
fn advance(
    server: &mut Server,
    peer: &mut Peer,
    steps: u32,
    mut sequence: Option<&mut u64>,
    history: &mut Vec<Reading>,
) {
    for _ in 0..steps {
        let t = server.simulation().elapsed();
        assert!(server.apply_local_control(WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        }));
        update(server, peer, sequence.as_deref_mut(), history);
        assert_eq!(server.simulation().elapsed(), t + Duration::from_millis(1));
    }
}
fn start_peer(network: &Network, options: &ServerOptions, _enabled: bool, server: &Server) -> Peer {
    let peer = Peer::new(
        network.clients.clone(),
        vec![Route::message::<Imu>(
            options.topic_key("/m45/imu").unwrap(),
            "gz.msgs.IMU",
            Some(Duration::from_millis(10)),
            8192,
            |m| m.header.as_ref(),
        )],
    );
    peer.ready(&server.zenoh_session());
    peer
}
fn prime_and_arm(
    peer: &mut Peer,
    server: &mut Server,
    phase: &'static str,
    history: &mut Vec<Reading>,
) -> u64 {
    let entry_epoch = server.simulation().epoch();
    let entry_elapsed = server.simulation().elapsed();
    // The same lifecycle history also witnesses packets queued before reconnect.
    sample_history::record(history, sample(server));
    peer.ready(&server.zenoh_session());
    peer.prime_any(0);
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut first = None;
    for attempt in 0..256 {
        advance(server, peer, 1, None, history);
        if let Some(bytes) = peer.try_prime_packet(0, Duration::from_millis(20)) {
            first = Some(bytes);
            break;
        }
        if attempt == 255 || Instant::now() >= deadline {
            peer.fail("actual first positive IMU receipt deadline");
        }
    }
    let first = first.unwrap();
    let at = packet_time(&first);
    let actual = sample_history::at(history, at, entry_epoch).unwrap_or_else(|| {
        let packet_sequence = Imu::decode(first.as_slice())
            .ok()
            .and_then(|message| message.header)
            .and_then(|header| header.data.into_iter().find(|row| row.key == "seq"))
            .and_then(|row| row.value.first().and_then(|value| value.parse::<u64>().ok()));
        let history_range = history.first().zip(history.last()).map(|(first, last)| {
            ((first.1, first.0.as_nanos()), (last.1, last.0.as_nanos()))
        });
        peer.fail(format_args!(
            "actual sample at first demand time: phase={phase} entry_epoch={entry_epoch} entry_elapsed_ns={} current_epoch={} current_elapsed_ns={} packet_stamp_ns={} packet_seq={packet_sequence:?} history_count={} history_epoch_stamp_range={history_range:?}",
            entry_elapsed.as_nanos(), server.simulation().epoch(), server.simulation().elapsed().as_nanos(),
            at.as_nanos(), history.len()
        ));
    });
    check_packet(server, &first, actual, None);
    // Discovery/first delivery is not a barrier. A later unique same-topic due
    // frame is an explicit cutoff before exact FIFO recording begins.
    let now = server.simulation().elapsed().as_nanos();
    let due = (now / 10_000_000 + 1) * 10_000_000;
    peer.prime(0, Duration::from_nanos(due.try_into().unwrap()));
    advance(
        server,
        peer,
        ((due - now) / 1_000_000).try_into().unwrap(),
        None,
        history,
    );
    let current = sample(server).unwrap();
    assert_eq!(current.0.as_nanos(), due);
    peer.cutoff(0);
    let sequence = check_packet(server, &packet_line(peer), current, None);
    peer.arm(0);
    peer.drain(0, 0);
    sequence + 1
}
// Require the fixture-owned receipt and the production listener's actual state.
// The unchanged full-due acquisition/counter window remains the demand oracle.
#[derive(Debug, Default)]
struct MatchingReceipt {
    callbacks: u64,
    last: Option<bool>,
    overflow: bool,
}
impl MatchingReceipt {
    fn observe(&mut self, matching: bool) {
        if self.callbacks == 64 {
            self.overflow = true;
            return;
        }
        self.callbacks += 1;
        self.last = Some(matching);
    }
    fn acknowledges(
        &self,
        expected: bool,
        after: u64,
        snapshot: bool,
        now: Instant,
        deadline: Instant,
    ) -> bool {
        !self.overflow
            && now < deadline
            && self.callbacks > after
            && self.last == Some(expected)
            && snapshot == expected
    }
}
fn drop_feedback_after_matching_callback(
    peer: &mut Peer,
    server: &Server,
    key: &str,
) -> (u64, u64) {
    let deadline = Instant::now() + Duration::from_secs(5);
    let sender = server.zenoh_session();
    let publisher = sender.declare_publisher(key.to_owned()).wait().unwrap();
    let receipt = Arc::new((Mutex::new(MatchingReceipt::default()), Condvar::new()));
    let observed = Arc::clone(&receipt);
    let listener = publisher
        .matching_listener()
        .callback(move |status| {
            let mut state = observed.0.lock().unwrap();
            state.observe(status.matching());
            observed.1.notify_all();
        })
        .wait()
        .unwrap();
    let observer = peer.session().clone();
    let wait = |expected: bool, after: u64| {
        loop {
            let snapshot = publisher.matching_status().wait().unwrap().matching();
            let mut state = receipt.0.lock().unwrap();
            let now = Instant::now();
            assert!(
                !sender.is_closed() && !observer.is_closed() && !state.overflow && now < deadline,
                "actual IMU demand callback deadline: route={key} expected={expected} snapshot={snapshot} after={after} receipt={state:?} remaining_ns={}",
                deadline.saturating_duration_since(now).as_nanos()
            );
            if state.acknowledges(expected, after, snapshot, now, deadline)
                && server.has_imu_subscriber().unwrap() == expected
            {
                break state.callbacks;
            }
            if state.callbacks <= after || state.last != Some(expected) {
                state = receipt
                    .1
                    .wait_timeout(state, deadline.saturating_duration_since(now))
                    .unwrap()
                    .0;
                drop(state);
            } else {
                drop(state);
                // A callback already arrived; wait only for its routing snapshot.
                std::thread::yield_now();
            }
        }
    };
    let positive = wait(true, 0);
    // The same handle must acknowledge true before client undeclaration. A
    // negative receipt at or before this generation cannot satisfy retirement.
    peer.unwatch(0);
    let negative = wait(false, positive);
    drop(listener);
    drop(publisher);
    (positive, negative)
}
fn drop_feedback(peer: &mut Peer) {
    peer.unwatch(0);
}
fn watch_feedback(peer: &mut Peer) {
    peer.watch(0);
}
fn remove_through_canonical_service(
    server: &mut Server,
    network: &Network,
    options: &ServerOptions,
    model: u64,
    history: &mut Vec<Reading>,
) {
    let time = server.simulation().elapsed();
    let epoch = server.simulation().epoch();
    let pending = server.pending_steps();
    let before_counters = format!("{:?}", server.counters());
    let before_sample = format!("{:?}", sample(server));
    let identities = |sim: &Simulation| {
        sim.world()
            .iter_entities()
            .map(|entity| {
                (
                    entity.id(),
                    entity.get::<EntityId>().map(|id| id.get()),
                    entity
                        .get::<gz_sim_scene::WorldPose>()
                        .map(|pose| (pose.translation, pose.rotation)),
                )
            })
            .collect::<Vec<_>>()
    };
    let before_entities = identities(server.simulation());
    assert!(matches!(
        server.remove_editable_model(model),
        Err(Error::WorldEdit(
            gz_sim_scene::WorldEditError::UnsupportedModel
        ))
    ));
    assert_eq!(identities(server.simulation()), before_entities);
    assert_eq!(format!("{:?}", sample(server)), before_sample);
    assert_eq!(format!("{:?}", server.counters()), before_counters);
    assert_eq!(
        (
            server.simulation().elapsed(),
            server.simulation().epoch(),
            server.pending_steps()
        ),
        (time, epoch, pending)
    );
    assert_eq!(pending, 0);
    assert!(server.simulation().is_paused());

    // This existing service admits sensor/joint-bearing top-level models. The
    // narrower direct world-edit API above must continue refusing them.
    let counters = server.counters();
    let deadline = Instant::now() + Duration::from_secs(5);
    let key = options.topic_key("/world/default/remove/blocking").unwrap();
    let querier = network
        .observer
        .declare_querier(key)
        .timeout(Duration::from_secs(5))
        .wait()
        .unwrap();
    let mut matched = false;
    for _ in 0..256 {
        assert!(
            Instant::now() < deadline,
            "removal Queryable matching deadline"
        );
        if querier.matching_status().wait().unwrap().matching() {
            matched = true;
            break;
        }
        sample_history::record(history, sample(server));
        server.update().unwrap();
        sample_history::record(history, sample(server));
        assert_eq!(
            (server.simulation().elapsed(), server.simulation().epoch()),
            (time, epoch)
        );
        // Host pacing is not a readiness proof: actual matching is required.
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(matched, "actual removal Queryable did not match");
    let replies = querier
        .get()
        .payload(
            EntityRequest {
                id: model,
                r#type: EntityType::Model as i32,
                ..Default::default()
            }
            .encode_to_vec(),
        )
        .wait()
        .unwrap();
    let mut actual_reply = None;
    for _ in 0..256 {
        assert!(
            Instant::now() < deadline,
            "actual blocking removal reply deadline"
        );
        sample_history::record(history, sample(server));
        server.update().unwrap();
        sample_history::record(history, sample(server));
        assert_eq!(
            (
                server.simulation().elapsed(),
                server.simulation().epoch(),
                server.pending_steps()
            ),
            (time, epoch, 0)
        );
        if let Some(reply) = replies.recv_timeout(Duration::from_millis(20)).unwrap() {
            assert!(Instant::now() < deadline, "late blocking removal reply");
            actual_reply = Some(reply);
            break;
        }
    }
    let reply = actual_reply.expect("one actual blocking removal reply required");
    let response = reply.result().expect("canonical removal service error");
    assert!(response.payload().len() <= 64);
    let bytes = response.payload().to_bytes();
    assert_eq!(
        bytes.as_ref(),
        Boolean {
            data: true,
            ..Default::default()
        }
        .encode_to_vec()
    );
    assert!(Boolean::decode(bytes.as_ref()).unwrap().data);
    let after = server.counters();
    assert_eq!(after.removals_queued, counters.removals_queued + 1);
    assert_eq!(after.removals_completed, counters.removals_completed + 1);
    assert_eq!(after.removals_failed, counters.removals_failed);
    assert_eq!(after.removals_rejected, counters.removals_rejected);
    assert_eq!(after.response_failures, counters.response_failures);
    assert!(entity_by_id(server.simulation().world(), model).is_none());
}

fn reset_loaded(server: &mut Server) {
    let e = server.simulation().epoch();
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    server.update().unwrap();
    assert_eq!(
        (server.simulation().elapsed(), server.simulation().epoch()),
        (Duration::ZERO, e + 1)
    );
    assert!(sample(server).is_none());
}
fn world_xml(angles: &str, omitted: bool, enabled: bool, noisy: bool) -> String {
    const ORIGINAL: &str = "<orientation_reference_frame><localization>CUSTOM</localization><custom_rpy parent_frame=\"world\">0.3 -0.4 0.5</custom_rpy></orientation_reference_frame>";
    assert_eq!(XML.matches(ORIGINAL).count(), 1);
    let localization = if omitted {
        ""
    } else {
        "<localization>CUSTOM</localization>"
    };
    let reference = format!(
        "<orientation_reference_frame>{localization}<custom_rpy parent_frame='world'>{angles}</custom_rpy></orientation_reference_frame>"
    );
    let mut xml = XML.replace(ORIGINAL, &reference);
    if !enabled {
        assert_eq!(xml.matches("<imu>").count(), 1);
        xml = xml.replace(
            "<imu>",
            "<imu><enable_orientation>false</enable_orientation>",
        );
    }
    if noisy {
        xml = xml.replace("</imu>", "<angular_velocity><z><noise type='gaussian'><mean>-0.2</mean><stddev>0.03</stddev></noise></z></angular_velocity><linear_acceleration><x><noise type='gaussian'><mean>0.1</mean><stddev>0.02</stddev></noise></x></linear_acceleration></imu>");
    }
    xml
}
fn legacy_xml(enabled: bool, noisy: bool) -> String {
    let xml = world_xml("0 0 0", false, enabled, noisy);
    let start = xml.find("<orientation_reference_frame>").unwrap();
    let end = xml.find("</orientation_reference_frame>").unwrap()
        + "</orientation_reference_frame>".len();
    let mut legacy = xml.clone();
    legacy.replace_range(start..end, "");
    legacy
}
fn covariances(reading: ImuReading, noisy: bool) {
    assert_eq!(
        reading.angular_velocity_covariance,
        [0.0, 0.0, if noisy { 0.0009f32 as f64 } else { 0.0 }]
    );
    assert_eq!(
        reading.linear_acceleration_covariance,
        [if noisy { 0.0004f32 as f64 } else { 0.0 }, 0.0, 0.0]
    );
}
#[test]
fn real_wire_custom_world_packets_keep_motion_noise_demand_pause_reset_and_removal() {
    for (angles, omitted, noisy) in [
        ("0 0 0", false, false),
        ("0 0 0", true, false),
        ("0.3 -0.4 0.5", false, false),
        ("0.3 -0.4 0.5", true, false),
        ("-0 0 -0", false, false),
        ("0.3 -0.4 0.5", false, true),
    ] {
        for enabled in [false, true] {
            let network = Network::new();
            let options = network.options();
            let mut sim = load(&world_xml(angles, omitted, enabled, noisy));
            let sensor = id(&sim, "default::rig::body::imu");
            let body = id(&sim, "default::rig::body");
            let owner = id(&sim, "default::rig");
            queue_link_world_velocity(&mut sim, body, [1.5, -0.5, 0.25], [0.4, -0.2, 0.7]).unwrap();
            queue_link_world_wrench(&mut sim, body, [8.0, -4.0, 2.0], [0.0; 3]).unwrap();
            let mut server = network.server(sim, options.clone()).unwrap();
            assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
            let mut history = Vec::new();
            assert_eq!(metadata(&server).enable_orientation, enabled);
            // No subscriber means no acquisition/deadline or noise draw, while
            // the existing physical velocity history still advances.
            for _ in 0..10 {
                assert!(server.apply_local_control(WorldControl {
                    pause: true,
                    multi_step: 1,
                    ..Default::default()
                }));
                sample_history::record(&mut history, sample(&server));
                server.update().unwrap();
                sample_history::record(&mut history, sample(&server));
                assert!(sample(&server).is_none());
            }
            assert_eq!(server.counters().imus_queued, 0);
            let mut peer = start_peer(&network, &options, enabled, &server);
            let mut sequence = prime_and_arm(&mut peer, &mut server, "initial", &mut history);
            let mut orientations = vec![sample(&server).unwrap().2.orientation.map(f64::to_bits)];
            for _ in 0..3 {
                advance(
                    &mut server,
                    &mut peer,
                    10,
                    Some(&mut sequence),
                    &mut history,
                );
                let reading = sample(&server).unwrap().2;
                covariances(reading, noisy);
                assert!(
                    reading
                        .angular_velocity
                        .iter()
                        .any(|value| value.abs() > 1e-9)
                );
                orientations.push(reading.orientation.map(f64::to_bits));
            }
            assert!(
                orientations.windows(2).any(|pair| pair[0] != pair[1]),
                "actual angular motion changes measured orientation"
            );
            let held = sample(&server);
            for _ in 0..3 {
                update(&mut server, &mut peer, Some(&mut sequence), &mut history);
                assert_eq!(
                    sample(&server),
                    held,
                    "paused IMU holds the acquired sample"
                );
            }
            drop_feedback_after_matching_callback(
                &mut peer,
                &server,
                &options.topic_key("/m45/imu").unwrap(),
            );
            let mut no_demand = None;
            for _ in 0..16 {
                let before = sample(&server);
                let count = server.counters().imus_queued;
                advance(&mut server, &mut peer, 10, None, &mut history);
                if sample(&server) == before && server.counters().imus_queued == count {
                    no_demand = before;
                    break;
                }
            }
            let no_demand =
                no_demand.expect("an actual full due interval without acquisition is required");
            let queued = server.counters().imus_queued;
            advance(&mut server, &mut peer, 20, None, &mut history);
            assert_eq!(
                sample(&server),
                Some(no_demand),
                "IMU demand absence holds, rather than clears, its prior sample"
            );
            assert_eq!(server.counters().imus_queued, queued);
            watch_feedback(&mut peer);
            sequence = prime_and_arm(&mut peer, &mut server, "reconnect", &mut history);
            advance(
                &mut server,
                &mut peer,
                10,
                Some(&mut sequence),
                &mut history,
            );
            drop_feedback(&mut peer);
            sample_history::record(&mut history, sample(&server));
            reset_loaded(&mut server);
            sample_history::record(&mut history, sample(&server));
            let fresh = entity_by_id(server.simulation().world(), sensor).unwrap();
            assert!(
                server
                    .simulation()
                    .world()
                    .get::<ImuPublication>(fresh)
                    .is_some()
            );
            assert!(
                server
                    .simulation()
                    .world()
                    .get::<ImuSample>(fresh)
                    .is_none()
            );
            assert_eq!(id(server.simulation(), "default::rig::body::imu"), sensor);
            assert_eq!(metadata(&server).enable_orientation, enabled);
            watch_feedback(&mut peer);
            sequence = prime_and_arm(&mut peer, &mut server, "loaded-reset", &mut history);
            let reset = sample(&server).unwrap();
            assert_eq!(reset.1, 1);
            covariances(reset.2, noisy);
            if !noisy {
                assert_eq!(reset.2.angular_velocity, [0.0; 3]);
                assert_eq!(reset.2.specific_force, [0.0; 3]);
            }
            advance(
                &mut server,
                &mut peer,
                10,
                Some(&mut sequence),
                &mut history,
            );
            let after = sample(&server).unwrap().2;
            covariances(after, noisy);
            assert_eq!(
                after.orientation.map(f64::to_bits),
                reset.2.orientation.map(f64::to_bits)
            );
            if !noisy {
                assert_eq!(after, reset.2);
            }
            drop_feedback(&mut peer);
            remove_through_canonical_service(&mut server, &network, &options, owner, &mut history);
            assert!(entity_by_id(server.simulation().world(), sensor).is_none());
            assert!(sample(&server).is_none());
            sample_history::record(&mut history, sample(&server));
            server.update().unwrap();
            sample_history::record(&mut history, sample(&server));
            peer.assert_retired(0);
            sample_history::record(&mut history, sample(&server));
            reset_loaded(&mut server);
            sample_history::record(&mut history, sample(&server));
            assert_eq!(id(server.simulation(), "default::rig::body::imu"), sensor);
            watch_feedback(&mut peer);
            sequence = prime_and_arm(&mut peer, &mut server, "removal-reset", &mut history);
            let after = sample(&server).unwrap().2;
            covariances(after, noisy);
            assert_eq!(
                after.orientation.map(f64::to_bits),
                reset.2.orientation.map(f64::to_bits)
            );
            if !noisy {
                assert_eq!(after, reset.2);
            }
            advance(
                &mut server,
                &mut peer,
                10,
                Some(&mut sequence),
                &mut history,
            );
            drop_feedback(&mut peer);
            peer.finish();
            assert_eq!(server.counters().imu_failures, 0);
            assert_eq!(server.counters().invalid_imu_samples, 0);
            server.shutdown();
            assert!(matches!(server.update(), Err(Error::WorldClosed)));
        }
    }
}
fn bits(values: [f64; 3]) -> [u64; 3] {
    values.map(f64::to_bits)
}
fn physical_bits(server: &Server) -> ([u64; 3], [u64; 4], [u64; 3], [u64; 3]) {
    let body = entity_by_id(
        server.simulation().world(),
        id(server.simulation(), "default::rig::body"),
    )
    .unwrap();
    let pose = server
        .simulation()
        .world()
        .get::<gz_sim_scene::WorldPose>(body)
        .unwrap();
    let velocity = server
        .simulation()
        .world()
        .get::<gz_sim_scene::Velocity>(body)
        .unwrap();
    (
        pose.translation.map(f64::to_bits),
        pose.rotation.map(f64::to_bits),
        bits(velocity.linear),
        bits(velocity.angular),
    )
}

#[test]
fn custom_world_reference_keeps_same_seed_physics_motion_noise_and_healthy_reset() {
    for enabled in [false, true] {
        for noisy in [false, true] {
            let network = Network::new();
            let configurations = [
                legacy_xml(enabled, noisy),
                world_xml("0 0 0", false, enabled, noisy),
                world_xml("0 0 0", true, enabled, noisy),
                world_xml("0.3 -0.4 0.5", false, enabled, noisy),
                world_xml("0.3 -0.4 0.5", true, enabled, noisy),
                world_xml("-0 0 -0", false, enabled, noisy),
            ];
            let mut servers = configurations
                .iter()
                .map(|xml| {
                    let mut sim = load(xml);
                    let body = id(&sim, "default::rig::body");
                    queue_link_world_velocity(&mut sim, body, [1.5, -0.5, 0.25], [0.4, -0.2, 0.7])
                        .unwrap();
                    // Velocity replacement rebases history. The actual force makes
                    // the first due sample measure integrated acceleration.
                    queue_link_world_wrench(&mut sim, body, [8.0, -4.0, 2.0], [0.0; 3]).unwrap();
                    let mut server = network.server(sim, network.options()).unwrap();
                    server.set_interest_policy(InterestPolicy::Always);
                    server
                })
                .collect::<Vec<_>>();
            let mut previous = None;
            for millisecond in 1..=30 {
                for server in &mut servers {
                    assert!(server.apply_local_control(WorldControl {
                        pause: true,
                        multi_step: 1,
                        ..Default::default()
                    }));
                    server.update().unwrap();
                }
                let readings = servers
                    .iter()
                    .map(|s| sample(s).unwrap())
                    .collect::<Vec<_>>();
                let first = readings[0];
                for (explicit, omitted) in [(1, 2), (3, 4)] {
                    assert_eq!(
                        readings[explicit], readings[omitted],
                        "omitted localization has effective CUSTOM behavior"
                    );
                    assert_eq!(
                        readings[explicit].2.orientation.map(f64::to_bits),
                        readings[omitted].2.orientation.map(f64::to_bits)
                    );
                }
                let physical = physical_bits(&servers[0]);
                for (server, actual) in servers.iter().zip(&readings) {
                    assert_eq!((actual.0, actual.1), (first.0, first.1));
                    assert_eq!(metadata(server).enable_orientation, enabled);
                    assert_eq!(
                        physical_bits(server),
                        physical,
                        "reference selection cannot alter physics"
                    );
                    assert_eq!(
                        bits(actual.2.angular_velocity),
                        bits(first.2.angular_velocity)
                    );
                    assert_eq!(bits(actual.2.specific_force), bits(first.2.specific_force));
                    covariances(actual.2, noisy);
                }
                if millisecond == 1 {
                    assert!(
                        first.2.specific_force.iter().any(|v| v.abs() > 1.0),
                        "physical impulse produces actual measured acceleration"
                    );
                    assert_ne!(
                        readings[0].2.orientation, readings[1].2.orientation,
                        "WORLD zero is distinct from legacy initial-relative tilt"
                    );
                    assert_ne!(
                        readings[1].2.orientation, readings[3].2.orientation,
                        "nonzero world RPY changes reference"
                    );
                }
                if let Some(old) = previous {
                    assert_eq!(
                        servers[0].counters().imus_queued,
                        old + u64::from(
                            millisecond == 10 || millisecond == 20 || millisecond == 30
                        )
                    );
                }
                previous = Some(servers[0].counters().imus_queued);
                assert_eq!(
                    first.0,
                    Duration::from_millis(if millisecond < 10 {
                        1
                    } else {
                        millisecond / 10 * 10
                    })
                );
            }
            let identities = servers
                .iter()
                .map(|s| id(s.simulation(), "default::rig::body::imu"))
                .collect::<Vec<_>>();
            for server in &mut servers {
                reset_loaded(server);
            }
            for (index, (server, public)) in servers.iter_mut().zip(identities).enumerate() {
                assert_eq!(id(server.simulation(), "default::rig::body::imu"), public);
                let fresh_handle = entity_by_id(server.simulation().world(), public).unwrap();
                assert!(
                    server
                        .simulation()
                        .world()
                        .get::<ImuSample>(fresh_handle)
                        .is_none()
                );
                assert!(server.apply_local_control(WorldControl {
                    pause: true,
                    multi_step: 1,
                    ..Default::default()
                }));
                server.update().unwrap();
                let reset = sample(server).unwrap();
                assert_eq!(reset.1, 1);
                let mut fresh = network
                    .server(load(&configurations[index]), network.options())
                    .unwrap();
                fresh.set_interest_policy(InterestPolicy::Always);
                assert!(fresh.apply_local_control(WorldControl {
                    pause: true,
                    multi_step: 1,
                    ..Default::default()
                }));
                fresh.update().unwrap();
                let expected = sample(&fresh).unwrap();
                assert_eq!(reset.0, expected.0);
                assert_eq!(
                    reset.2.orientation.map(f64::to_bits),
                    expected.2.orientation.map(f64::to_bits)
                );
                assert_eq!(
                    bits(reset.2.angular_velocity),
                    bits(expected.2.angular_velocity)
                );
                assert_eq!(
                    bits(reset.2.specific_force),
                    bits(expected.2.specific_force)
                );
                assert_eq!(
                    reset.2.angular_velocity_covariance,
                    expected.2.angular_velocity_covariance
                );
                assert_eq!(
                    reset.2.linear_acceleration_covariance,
                    expected.2.linear_acceleration_covariance
                );
                covariances(reset.2, noisy);
                fresh.shutdown();
                assert!(matches!(fresh.update(), Err(Error::WorldClosed)));
                assert!(server.simulation().fault().is_none());
                server.shutdown();
                assert!(matches!(server.update(), Err(Error::WorldClosed)));
            }
        }
    }
}

#[test]
fn imu_retirement_receipt_requires_fresh_callback_snapshot_and_deadline() {
    let now = Instant::now();
    let deadline = now + Duration::from_secs(1);
    let mut receipt = MatchingReceipt::default();
    assert!(!receipt.acknowledges(false, 0, false, now, deadline));
    receipt.observe(false);
    assert!(!receipt.acknowledges(true, 0, true, now, deadline));
    receipt.observe(true);
    assert!(!receipt.acknowledges(true, 0, false, now, deadline));
    assert!(receipt.acknowledges(true, 0, true, now, deadline));
    let armed = receipt.callbacks;
    assert!(!receipt.acknowledges(false, armed, false, now, deadline));
    receipt.observe(false);
    assert!(!receipt.acknowledges(false, receipt.callbacks, false, now, deadline));
    assert!(!receipt.acknowledges(false, armed, true, now, deadline));
    assert!(!receipt.acknowledges(false, armed, false, deadline, deadline));
    assert!(receipt.acknowledges(false, armed, false, now, deadline));
    receipt.observe(true);
    assert!(!receipt.acknowledges(false, armed, false, now, deadline));
    for _ in receipt.callbacks..=64 {
        receipt.observe(false);
    }
    assert!(receipt.overflow);
    assert!(!receipt.acknowledges(false, armed, false, now, deadline));
}

#[test]
fn imu_retirement_callback_handshake_sends_no_payload_and_does_not_advance() {
    let network = Network::new();
    let options = network.options();
    let mut server = network.server(load(XML), options.clone()).unwrap();
    assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
    let mut peer = start_peer(&network, &options, true, &server);
    let before = (
        server.simulation().elapsed(),
        server.simulation().epoch(),
        sample(&server),
        server.counters().imus_queued,
    );
    let (positive, negative) = drop_feedback_after_matching_callback(
        &mut peer,
        &server,
        &options.topic_key("/m45/imu").unwrap(),
    );
    assert!(positive > 0 && negative > positive);
    assert!(!server.has_imu_subscriber().unwrap());
    assert_eq!(
        (
            server.simulation().elapsed(),
            server.simulation().epoch(),
            sample(&server),
            server.counters().imus_queued,
        ),
        before,
        "no-data demand handshake must not advance or acquire"
    );
    assert_eq!(before.2, None);
    assert_eq!(before.3, 0);
    peer.assert_unwatched(0);
    assert!(!server.zenoh_session().is_closed());
    assert!(!peer.session().is_closed());
    assert!(!network.observer.is_closed());
}
