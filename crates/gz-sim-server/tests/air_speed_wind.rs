// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real canonical wind-relative AirSpeed, with unchanged demand and lifecycle.
use gz_sensors::air_speed::AirSpeedReading;
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_proto::{
    msgs::{
        AirSpeed, Boolean, Entity as EntityRequest, Header, Time, WorldControl, WorldReset,
        entity::Type as EntityType, header::Map,
    },
    prost::Message,
};
use gz_sim_scene::{
    AirSpeedSample, AirSpeedSampleError, Name, PhysicsEngine, load_world_with_sdf_step,
    queue_link_world_velocity,
};
use gz_sim_server::{Error, InterestPolicy, Server, ServerOptions};
use std::{
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/sample_history.rs"]
mod sample_history;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
use wire_peer::{Peer, Route};
const XML: &str = include_str!("../../../examples/m41_air_speed_wind.sdf");
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m41-server.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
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
type Reading = (Duration, u64, AirSpeedReading);
fn sample(server: &Server) -> Option<Reading> {
    server
        .simulation()
        .world()
        .iter_entities()
        .find_map(|e| e.get::<AirSpeedSample>())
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
            partition: format!("m41-{}", uuid::Uuid::new_v4()),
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
    let m = AirSpeed::decode(bytes).unwrap();
    let t = m.header.unwrap().stamp.unwrap();
    assert!(t.sec >= 0 && (0..1_000_000_000).contains(&t.nsec));
    Duration::new(t.sec.try_into().unwrap(), t.nsec.try_into().unwrap())
}
fn check_packet(bytes: &[u8], s: Reading, expected_sequence: Option<u64>) -> u64 {
    let m = AirSpeed::decode(bytes).unwrap();
    let h = m.header.as_ref().unwrap();
    assert_eq!(h.data.len(), 2);
    assert_eq!((&*h.data[1].key, h.data[1].value.len()), ("seq", 1));
    let actual: u64 = h.data[1].value[0].parse().unwrap();
    assert_eq!(h.data[1].value[0], actual.to_string());
    if let Some(expected) = expected_sequence {
        assert_eq!(actual, expected);
    }
    let expected = AirSpeed {
        header: Some(Header {
            stamp: Some(Time {
                sec: s.0.as_secs().try_into().unwrap(),
                nsec: s.0.subsec_nanos().try_into().unwrap(),
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec!["rig/body/air_speed".into()],
                },
                Map {
                    key: "seq".into(),
                    value: vec![actual.to_string()],
                },
            ],
        }),
        diff_pressure: s.2.diff_pressure,
        temperature: s.2.temperature,
    };
    assert_eq!(m.diff_pressure.to_bits(), s.2.diff_pressure.to_bits());
    assert_eq!(m.temperature.to_bits(), s.2.temperature.to_bits());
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
    let count = server.counters().air_speeds_queued;
    if let Err(error) = server.update() {
        peer.fail(format!("Server update: {error}"));
    }
    let after = sample(server);
    sample_history::record(history, after);
    let acquired = after.is_some_and(|s| before != Some((s.0, s.1)));
    assert_eq!(
        server.counters().air_speeds_queued - count,
        u64::from(acquired)
    );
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
            check_packet(&packet_line(peer), after.unwrap(), Some(*sequence));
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
fn start_peer(network: &Network, options: &ServerOptions, server: &Server) -> Peer {
    let peer = Peer::new(
        network.clients.clone(),
        vec![Route::message::<AirSpeed>(
            options.topic_key("/m41/air_speed").unwrap(),
            "gz.msgs.AirSpeed",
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
            peer.fail("actual first positive AirSpeed receipt deadline");
        }
    }
    let first = first.unwrap();
    let at = packet_time(&first);
    let actual = sample_history::at(history, at, entry_epoch).unwrap_or_else(|| {
        let packet_sequence = AirSpeed::decode(first.as_slice())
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
    check_packet(&first, actual, None);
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
    let sequence = check_packet(&packet_line(peer), current, None);
    peer.arm(0);
    peer.drain(0, 0);
    sequence + 1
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
#[test]
fn real_wire_wind_relative_air_speed_packets_survive_rotation_demand_pause_reset_and_removal() {
    for noisy in [false, true] {
        let xml = if noisy {
            XML.replace("<air_speed/>","<air_speed><pressure><noise type='gaussian'><mean>0.1</mean><stddev>0</stddev></noise></pressure></air_speed>")
        } else {
            XML.into()
        };
        let network = Network::new();
        assert!(!network.observer.is_closed());
        let options = network.options();
        let mut sim = load(&xml);
        let sensor = id(&sim, "default::rig::body::air_speed");
        let body = id(&sim, "default::rig::body");
        let owner = id(&sim, "default::rig");
        queue_link_world_velocity(&mut sim, body, [3.0, -1.0, 0.5], [0.4, -0.2, 2.0]).unwrap();
        let mut server = network.server(sim, options.clone()).unwrap();
        assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
        let mut history = Vec::new();
        // With no consumer, no new sample or sensor deadline is consumed.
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
        assert_eq!(server.counters().air_speeds_queued, 0);
        let mut peer = start_peer(&network, &options, &server);
        let mut seq = prime_and_arm(&mut peer, &mut server, "initial", &mut history);
        let first = sample(&server).unwrap();
        let mut pressures = vec![first.2.diff_pressure.to_bits()];
        for _ in 0..3 {
            advance(&mut server, &mut peer, 10, Some(&mut seq), &mut history);
            pressures.push(sample(&server).unwrap().2.diff_pressure.to_bits());
        }
        assert!(
            pressures.windows(2).any(|p| p[0] != p[1]),
            "rotating offset produces changing valid pressure"
        );
        let held = sample(&server);
        for _ in 0..3 {
            update(&mut server, &mut peer, Some(&mut seq), &mut history);
            assert_eq!(sample(&server), held);
        }
        drop_feedback(&mut peer);
        let deadline = Instant::now() + Duration::from_secs(5);
        while sample(&server).is_some() {
            sample_history::record(&mut history, sample(&server));
            server.update().unwrap();
            sample_history::record(&mut history, sample(&server));
            assert!(Instant::now() < deadline, "actual demand retirement");
            std::thread::sleep(Duration::from_millis(1));
        }
        let count = server.counters().air_speeds_queued;
        advance(&mut server, &mut peer, 20, None, &mut history);
        assert!(sample(&server).is_none());
        assert_eq!(server.counters().air_speeds_queued, count);
        watch_feedback(&mut peer);
        seq = prime_and_arm(&mut peer, &mut server, "reconnect", &mut history);
        advance(&mut server, &mut peer, 10, Some(&mut seq), &mut history);
        drop_feedback(&mut peer);
        sample_history::record(&mut history, sample(&server));
        reset_loaded(&mut server);
        sample_history::record(&mut history, sample(&server));
        assert_eq!(
            id(server.simulation(), "default::rig::body::air_speed"),
            sensor
        );
        let fresh = entity_by_id(server.simulation().world(), sensor).unwrap();
        assert!(
            server
                .simulation()
                .world()
                .get::<AirSpeedSample>(fresh)
                .is_none()
        );
        watch_feedback(&mut peer);
        seq = prime_and_arm(&mut peer, &mut server, "loaded-reset", &mut history);
        let reset = sample(&server).unwrap();
        assert_eq!(reset.1, 1);
        advance(&mut server, &mut peer, 10, Some(&mut seq), &mut history);
        assert_eq!(
            sample(&server).unwrap().2,
            reset.2,
            "reset clears motion and preserves immutable wind/noise"
        );
        drop_feedback(&mut peer);
        remove_through_canonical_service(&mut server, &network, &options, owner, &mut history);
        assert!(entity_by_id(server.simulation().world(), sensor).is_none());
        sample_history::record(&mut history, sample(&server));
        server.update().unwrap();
        sample_history::record(&mut history, sample(&server));
        peer.assert_retired(0);
        sample_history::record(&mut history, sample(&server));
        reset_loaded(&mut server);
        sample_history::record(&mut history, sample(&server));
        assert_eq!(
            id(server.simulation(), "default::rig::body::air_speed"),
            sensor
        );
        watch_feedback(&mut peer);
        seq = prime_and_arm(&mut peer, &mut server, "removal-reset", &mut history);
        assert_eq!(sample(&server).unwrap().2, reset.2);
        advance(&mut server, &mut peer, 10, Some(&mut seq), &mut history);
        drop_feedback(&mut peer);
        peer.finish();
        assert_eq!(server.counters().air_speed_failures, 0);
        assert_eq!(server.counters().invalid_air_speed_samples, 0);
        server.shutdown();
        assert!(matches!(server.update(), Err(Error::WorldClosed)));
    }
}

#[test]
fn finite_wind_overflow_is_a_held_ideal_sample_error_without_canonical_output_or_clock_fault() {
    let xml = XML.replace(
        "<linear_velocity>1 -2 0.5</linear_velocity>",
        "<linear_velocity>1e308 0 0</linear_velocity>",
    );
    let network = Network::new();
    let mut server = network.server(load(&xml), network.options()).unwrap();
    server.set_interest_policy(InterestPolicy::Always);
    for tick in 1..=10 {
        assert!(server.apply_local_control(WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        }));
        server.update().unwrap();
        let s = server
            .simulation()
            .world()
            .iter_entities()
            .find_map(|e| e.get::<AirSpeedSample>())
            .unwrap();
        assert!(matches!(s.reading, Err(AirSpeedSampleError::Ideal(_))));
        assert_eq!(
            s.time,
            Duration::from_millis(if tick < 10 { 1 } else { 10 })
        );
        assert_eq!(
            server.counters().invalid_air_speed_samples,
            if tick < 10 { 1 } else { 2 }
        );
        assert_eq!(server.counters().air_speeds_queued, 0);
        assert!(server.simulation().fault().is_none());
    }
    reset_loaded(&mut server);
    assert!(server.simulation().fault().is_none());
    assert_eq!(server.simulation().epoch(), 1);
    server.shutdown();
}
