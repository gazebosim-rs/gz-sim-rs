// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent loaded air-pressure sensors: actual per-topic canonical and ownership proof.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_proto::{
    msgs::{
        Boolean, Entity as EntityRequest, FluidPressure, Header, Time, WorldControl, WorldReset,
        entity::Type as EntityType, header::Map,
    },
    prost::Message,
};
use gz_sim_scene::{
    AirPressurePublication, AirPressureSample, Name, PhysicsEngine, load_world_seeded,
    queue_link_world_velocity, queue_link_world_wrench,
};
use gz_sim_server::{Error, InterestPolicy, Server, ServerOptions};
use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
use wire_peer::{Peer, Route};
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
            partition: format!("m50-{}", uuid::Uuid::new_v4()),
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
fn start_peer(network: &Network, options: &ServerOptions, count: usize, server: &Server) -> Peer {
    assert!((1..=8).contains(&count));
    let routes = (0..count)
        .map(|index| {
            Route::message::<FluidPressure>(
                options
                    .topic_key(&format!("/m50/air_pressure{index}"))
                    .unwrap(),
                "gz.msgs.FluidPressure",
                Some(Duration::from_millis([10, 20, 40][index % 3])),
                8192,
                |message| message.header.as_ref(),
            )
        })
        .collect();
    let peer = Peer::new(network.clients.clone(), routes);
    peer.ready(&server.zenoh_session());
    peer
}
fn remove_through_canonical_service(
    server: &mut Server,
    network: &Network,
    options: &ServerOptions,
    model: u64,
) {
    let time = server.simulation().elapsed();
    let epoch = server.simulation().epoch();
    let pending = server.pending_steps();
    let before_counters = format!("{:?}", server.counters());
    let before_sample = format!("{:?}", readings(server));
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
    assert_eq!(format!("{:?}", readings(server)), before_sample);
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
        server.update().unwrap();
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
        server.update().unwrap();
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

const PERIODS: [u64; 8] = [10, 20, 40, 10, 20, 40, 10, 20];
fn xml(count: usize, noisy: bool) -> String {
    let mut text = String::from(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity><physics name='step' type='ode'><max_step_size>0.001</max_step_size></physics>",
    );
    for index in 0..count {
        let rate = 1000 / PERIODS[index % 8];
        let noise = if noisy {
            "<air_pressure><pressure><noise type='gaussian'><mean>.25</mean><stddev>.03</stddev></noise></pressure></air_pressure>"
        } else {
            "<air_pressure/>"
        };
        text.push_str(&format!("<model name='rig{index}'><pose>{} 0 {} 0 0 0</pose><link name='body'><inertial><mass>2</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='shape'><geometry><box><size>.2 .2 .2</size></box></geometry></collision><sensor name='air_pressure' type='air_pressure'><pose>1 0 {} 0 1.5707963267948966 0</pose><update_rate>{rate}</update_rate><topic>/m50/air_pressure{index}</topic><frame_id>rig{index}/body/air_pressure</frame_id>{noise}</sensor></link></model>", index*3, 3.0+index as f64, 0.5+0.25*index as f64));
    }
    text.push_str("</world></sdf>");
    text
}
fn load(text: &str) -> Simulation {
    load_world_seeded(
        text,
        "m50-server.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [50; 32],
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
#[derive(Clone, Copy, Debug, PartialEq)]
struct Reading {
    time: Duration,
    epoch: u64,
    pressure: f64,
    variance: f64,
}
fn readings(server: &Server) -> BTreeMap<usize, Reading> {
    server
        .simulation()
        .world()
        .iter_entities()
        .filter_map(|e| {
            let metadata = e.get::<AirPressurePublication>()?;
            let index = metadata
                .topic
                .strip_prefix("/m50/air_pressure")?
                .parse()
                .unwrap();
            let s = e.get::<AirPressureSample>()?;
            let r = s.reading.as_ref().unwrap();
            Some((
                index,
                Reading {
                    time: s.time,
                    epoch: s.epoch,
                    pressure: r.pressure,
                    variance: r.variance,
                },
            ))
        })
        .collect()
}
fn canonical(index: usize, reading: Reading, sequence: u64) -> FluidPressure {
    FluidPressure {
        header: Some(Header {
            stamp: Some(Time {
                sec: reading.time.as_secs().try_into().unwrap(),
                nsec: reading.time.subsec_nanos() as i32,
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![format!("rig{index}/body/air_pressure")],
                },
                Map {
                    key: "seq".into(),
                    value: vec![sequence.to_string()],
                },
            ],
        }),
        pressure: reading.pressure,
        variance: reading.variance,
    }
}
fn receive(peer: &mut Peer, index: usize, reading: Reading) -> u64 {
    let bytes = peer.packet(index);
    let message = FluidPressure::decode(bytes.as_slice()).unwrap();
    let header = message.header.as_ref().unwrap();
    assert_eq!(header.data.len(), 2);
    let sequence: u64 = header.data[1].value[0].parse().unwrap();
    let expected = canonical(index, reading, sequence);
    assert_eq!(message, expected);
    assert_eq!(bytes, expected.encode_to_vec());
    assert_eq!(
        [message.pressure, message.variance].map(f64::to_bits),
        [reading.pressure, reading.variance].map(f64::to_bits)
    );
    assert_eq!(
        header.encode_to_vec(),
        expected.header.unwrap().encode_to_vec()
    );
    sequence
}
fn step(server: &mut Server, peer: &mut Peer, recording: &[bool], sequences: &mut [u64]) {
    let before = readings(server);
    let counter = server.counters().air_pressures_queued;
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        multi_step: 1,
        ..Default::default()
    }));
    server.update().unwrap();
    let after = readings(server);
    let mut changed = 0;
    for (&index, &r) in &after {
        let acquired = before
            .get(&index)
            .is_none_or(|old| (old.epoch, old.time) != (r.epoch, r.time));
        changed += u64::from(acquired);
        if recording[index] {
            peer.drain(index, usize::from(acquired));
            if acquired {
                assert_eq!(receive(peer, index, r), sequences[index]);
                sequences[index] += 1;
            }
        }
    }
    assert_eq!(server.counters().air_pressures_queued - counter, changed);
}
fn prime_at_common_tick(
    server: &mut Server,
    peer: &mut Peer,
    indices: &[usize],
    recording: &[bool],
    sequences: &mut [u64],
) {
    // Native discovery and each Rust publisher's demand callback arrive independently.
    // Wait for a new sample from each requested owner before choosing the common packet.
    const COMMON_PERIOD_MS: u64 = 40;
    const MAX_PEER_STAMP_MS: u64 = 4000;
    let start = server.simulation().elapsed();
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let samples = readings(server);
        if indices.iter().all(|index| {
            samples
                .get(index)
                .is_some_and(|r| r.epoch == server.simulation().epoch() && r.time > start)
        }) {
            break;
        }
        assert!(
            Instant::now() < deadline
                && server.simulation().elapsed()
                    < Duration::from_millis(MAX_PEER_STAMP_MS - COMMON_PERIOD_MS),
            "pressure acquisition deadline for topics {indices:?}, sampled {:?}",
            samples.keys().collect::<Vec<_>>()
        );
        step(server, peer, recording, sequences);
        std::thread::yield_now();
    }
    let now = server.simulation().elapsed().as_millis() as u64;
    let target = (now / COMMON_PERIOD_MS + 1) * COMMON_PERIOD_MS;
    for &index in indices {
        peer.prime(index, Duration::from_millis(target));
    }
    for _ in now..target {
        step(server, peer, recording, sequences);
    }
    for &index in indices {
        peer.cutoff(index);
        let r = readings(server)[&index];
        assert_eq!(r.time, Duration::from_millis(target));
        sequences[index] = receive(peer, index, r) + 1;
    }
}
fn cutoff(
    server: &mut Server,
    peer: &mut Peer,
    indices: &[usize],
    recording: &mut [bool],
    sequences: &mut [u64],
) {
    prime_at_common_tick(server, peer, indices, recording, sequences);
    for &index in indices {
        peer.arm(index);
        recording[index] = true;
    }
}
fn geometry_at_actual_acquisition(server: &Server, noisy: bool, expected: usize) {
    let mut seen = 0;
    for owner in server.simulation().world().iter_entities() {
        let Some(sample) = owner.get::<AirPressureSample>() else {
            continue;
        };
        if sample.time != server.simulation().elapsed() {
            continue;
        }
        seen += 1;
        let actual = sample.reading.as_ref().unwrap();
        let pose = owner.get::<gz_sim_scene::WorldPose>().unwrap();
        let ideal =
            gz_sensors::air_pressure::air_pressure(gz_sensors::air_pressure::AirPressureInput {
                world_z: pose.translation[2],
            })
            .unwrap();
        assert!(actual.pressure.is_finite() && actual.pressure > 0.0);
        assert_eq!(
            actual.variance.to_bits(),
            (if noisy { 0.03_f64.sqrt() } else { 0.0 }).to_bits()
        );
        if !noisy {
            assert!((actual.pressure - ideal.pressure).abs() < 1e-9);
        }
    }
    assert_eq!(
        seen, expected,
        "all owners acquired at the common due stamp"
    );
}
fn reset_pressure_world(server: &mut Server) {
    let epoch = server.simulation().epoch();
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
        (server.simulation().epoch(), server.simulation().elapsed()),
        (epoch + 1, Duration::ZERO)
    );
    assert!(readings(server).is_empty());
}
#[test]
fn real_wire_pair_and_eight_keep_independent_packets_demand_noise_reset_and_retirement() {
    for (count, noisy) in [(2, false), (2, true), (8, false)] {
        let network = Network::new();
        let options = network.options();
        let text = xml(count, noisy);
        let mut simulation = load(&text);
        let initial_body_poses = (0..count)
            .map(|index| {
                let body = id(&simulation, &format!("default::rig{index}::body"));
                *simulation
                    .world()
                    .get::<gz_sim_scene::WorldPose>(entity_by_id(simulation.world(), body).unwrap())
                    .unwrap()
            })
            .collect::<Vec<_>>();
        for index in 0..count {
            let body = id(&simulation, &format!("default::rig{index}::body"));
            queue_link_world_velocity(
                &mut simulation,
                body,
                [0.0, 0.0, -1.0 - index as f64 / 4.0],
                [0.0, 0.2, 0.0],
            )
            .unwrap();
            queue_link_world_wrench(&mut simulation, body, [0.0, 0.0, 8.0], [0.0, 1.0, 0.0])
                .unwrap();
        }
        let mut server = network.server(simulation, options.clone()).unwrap();
        let identities = (0..count)
            .map(|i| {
                id(
                    server.simulation(),
                    &format!("default::rig{i}::body::air_pressure"),
                )
            })
            .collect::<Vec<_>>();
        let mut peer = start_peer(&network, &options, count, &server);
        let mut recording = vec![false; count];
        let mut sequences = vec![0; count];
        cutoff(
            &mut server,
            &mut peer,
            &(0..count).collect::<Vec<_>>(),
            &mut recording,
            &mut sequences,
        );
        for _ in 0..40 {
            step(&mut server, &mut peer, &recording, &mut sequences);
        }
        geometry_at_actual_acquisition(&server, noisy, count);
        for (index, initial) in initial_body_poses.iter().enumerate() {
            let body = id(server.simulation(), &format!("default::rig{index}::body"));
            let pose = server
                .simulation()
                .world()
                .get::<gz_sim_scene::WorldPose>(
                    entity_by_id(server.simulation().world(), body).unwrap(),
                )
                .unwrap();
            assert_ne!(
                pose.translation.map(f64::to_bits),
                initial.translation.map(f64::to_bits)
            );
            assert_ne!(
                pose.rotation.map(f64::to_bits),
                initial.rotation.map(f64::to_bits)
            );
        }
        let held = readings(&server);
        let count_before = server.counters().air_pressures_queued;
        for _ in 0..3 {
            assert!(server.update().unwrap().dt.is_zero());
            assert_eq!(readings(&server), held);
        }
        assert_eq!(server.counters().air_pressures_queued, count_before);
        peer.unwatch(0);
        recording[0] = false;
        let deadline = Instant::now() + Duration::from_secs(5);
        while readings(&server).contains_key(&0) {
            assert!(Instant::now() < deadline);
            server.update().unwrap();
            std::thread::yield_now();
        }
        let peer_before = readings(&server)[&1];
        for _ in 0..40 {
            step(&mut server, &mut peer, &recording, &mut sequences);
            assert!(!readings(&server).contains_key(&0));
        }
        assert!(readings(&server)[&1].time > peer_before.time);
        peer.watch(0);
        peer.ready(&server.zenoh_session());
        cutoff(&mut server, &mut peer, &[0], &mut recording, &mut sequences);
        for (index, active) in recording.iter_mut().enumerate() {
            peer.unwatch(index);
            *active = false;
        }
        reset_pressure_world(&mut server);
        for (index, identity) in identities.iter().enumerate() {
            assert_eq!(
                id(
                    server.simulation(),
                    &format!("default::rig{index}::body::air_pressure")
                ),
                *identity
            );
            peer.watch(index);
            peer.ready(&server.zenoh_session());
        }
        let all: Vec<_> = (0..count).collect();
        // Drain a real packet per resubscribed topic, leaving the native callbacks
        // frozen. A reset with these same leases then matches the fresh world's
        // demand from the first tick, including every seeded noise draw.
        prime_at_common_tick(&mut server, &mut peer, &all, &recording, &mut sequences);
        reset_pressure_world(&mut server);
        cutoff(&mut server, &mut peer, &all, &mut recording, &mut sequences);
        assert_eq!(server.simulation().elapsed(), Duration::from_millis(40));
        let reset = readings(&server);
        let mut fresh = network.server(load(&text), network.options()).unwrap();
        fresh.set_interest_policy(InterestPolicy::Always);
        for _ in 0..40 {
            assert!(fresh.apply_local_control(WorldControl {
                pause: true,
                multi_step: 1,
                ..Default::default()
            }));
            fresh.update().unwrap();
        }
        let expected = readings(&fresh);
        for index in 0..count {
            let a = reset[&index];
            let b = expected[&index];
            assert_eq!(a.time, b.time);
            assert_eq!(
                [a.pressure, a.variance].map(f64::to_bits),
                [b.pressure, b.variance].map(f64::to_bits)
            );
        }
        fresh.shutdown();
        peer.unwatch(0);
        recording[0] = false;
        let model = id(server.simulation(), "default::rig0");
        remove_through_canonical_service(&mut server, &network, &options, model);
        peer.assert_retired(0);
        let before = readings(&server)[&1];
        for _ in 0..40 {
            step(&mut server, &mut peer, &recording, &mut sequences);
        }
        assert!(readings(&server)[&1].time > before.time);
        assert!(entity_by_id(server.simulation().world(), identities[0]).is_none());
        for index in 1..count {
            peer.unwatch(index);
        }
        server.shutdown();
        assert!(matches!(server.update(), Err(Error::WorldClosed)));
        for index in 1..count {
            peer.assert_retired(index);
        }
        peer.finish();
    }
}
#[test]
fn resolved_aliases_ninth_sensor_and_terminal_reset_refuse_without_state_mutation() {
    let network = Network::new();
    let text = xml(2, false);
    let mut options = network.options();
    options
        .add_topic_remap("/m50/air_pressure1", "/m50/air_pressure0")
        .unwrap();
    assert!(matches!(
        network.server(load(&text), options),
        Err(Error::AirPressureIdentity)
    ));
    assert!(matches!(
        load_world_seeded(
            &xml(9, false),
            "ninth.sdf",
            "default",
            Some(Duration::from_millis(1)),
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
            [50; 32]
        ),
        Err(gz_sim_scene::LoadError::Unsupported {
            feature: "multiple air_pressures",
            ..
        })
    ));
    let mut server = network.server(load(&text), network.options()).unwrap();
    server.set_interest_policy(InterestPolicy::Always);
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        multi_step: 20,
        ..Default::default()
    }));
    for _ in 0..20 {
        server.update().unwrap();
    }
    let before = readings(&server);
    let clock = (server.simulation().epoch(), server.simulation().elapsed());
    let count = server.counters().air_pressures_queued;
    server
        .simulation()
        .world()
        .resource::<gz_sim_core::StepFault>()
        .report(std::io::Error::other(
            "multiple air_pressure terminal reset fence",
        ));
    assert!(!server.apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    assert!(matches!(
        server.update(),
        Err(Error::Step(gz_sim_core::StepError::Faulted))
    ));
    assert_eq!(readings(&server), before);
    assert_eq!(
        (server.simulation().epoch(), server.simulation().elapsed()),
        clock
    );
    assert_eq!(server.counters().air_pressures_queued, count);
    server.shutdown();
}
