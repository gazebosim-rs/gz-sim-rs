// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent loaded magnetometer sensors: actual per-topic canonical and ownership proof.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_proto::{
    msgs::{
        Boolean, Entity as EntityRequest, Header, Magnetometer, Time, Vector3d, WorldControl,
        WorldReset, entity::Type as EntityType, header::Map,
    },
    prost::Message,
};
use gz_sim_scene::{
    MagnetometerPublication, MagnetometerSample, Name, PhysicsEngine, load_world_seeded,
    queue_link_world_wrench,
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
            partition: format!("m52-{}", uuid::Uuid::new_v4()),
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
            Route::message::<Magnetometer>(
                options
                    .topic_key(&format!("/m52/magnetometer{index}"))
                    .unwrap(),
                "gz.msgs.Magnetometer",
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
fn xml(count: usize, noise: u8) -> String {
    let mut text = String::from(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity><magnetic_field>0.00002 -0.00003 0.00004</magnetic_field><physics name='step' type='ode'><max_step_size>0.001</max_step_size></physics>",
    );
    for index in 0..count {
        let rate = 1000 / PERIODS[index % 8];
        let sensor = match noise {
            0 => "<magnetometer/>".to_owned(),
            1 | 2 => {
                let mut text = String::from("<magnetometer>");
                for (axis, mean, stddev) in [
                    ("x", 0.000001, 0.0000002),
                    ("y", -0.000002, 0.0000003),
                    ("z", 0.000003, 0.0000004),
                ] {
                    let deviation = if noise == 1 { 0.0 } else { stddev };
                    text.push_str(&format!("<{axis}><noise type='gaussian'><mean>{mean}</mean><stddev>{deviation}</stddev></noise></{axis}>"));
                }
                text.push_str("</magnetometer>");
                text
            }
            _ => unreachable!("closed noise mode"),
        };
        let yaw = if index % 2 == 0 {
            std::f64::consts::FRAC_PI_4
        } else {
            -1.0471975511965976
        };
        text.push_str(&format!("<model name='rig{index}'><pose>{} 0 {} .2 -.3 .4</pose><link name='body'><inertial><mass>2</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='shape'><geometry><box><size>.2 .2 .2</size></box></geometry></collision><sensor name='magnetometer' type='magnetometer'><pose>1 .5 {} .1 -.2 {yaw}</pose><update_rate>{rate}</update_rate><topic>/m52/magnetometer{index}</topic><frame_id>rig{index}/body/magnetometer</frame_id>{sensor}</sensor></link></model>", index*3, 3.0+index as f64, 0.5+0.25*index as f64));
    }
    text.push_str("</world></sdf>");
    text
}
fn load(text: &str) -> Simulation {
    load_world_seeded(
        text,
        "m52-server.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [52; 32],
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
    field_tesla: [f64; 3],
}
fn readings(server: &Server) -> BTreeMap<usize, Reading> {
    readings_from_simulation(server.simulation())
}
// Poll only the real owned registration state. No simulation or sensor work
// is admitted while the bounded readiness phase waits for asynchronous demand.
fn wait_for_actual_demand(server: &Server, expected: &[(u64, bool)]) {
    assert!(!expected.is_empty() && expected.len() <= 8);
    assert!(server.simulation().is_paused());
    let clock = (
        server.simulation().elapsed(),
        server.simulation().epoch(),
        server.pending_steps(),
    );
    assert_eq!(clock.2, 0);
    let before = readings(server);
    let queued = server.counters().magnetometers_queued;
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            Instant::now() < deadline,
            "actual magnetometer demand deadline"
        );
        let matched = expected.iter().all(|&(identity, active)| {
            server.has_magnetometer_subscriber(identity).unwrap() == active
        });
        assert_eq!(
            (
                server.simulation().elapsed(),
                server.simulation().epoch(),
                server.pending_steps(),
            ),
            clock
        );
        assert_eq!(readings(server), before);
        assert_eq!(server.counters().magnetometers_queued, queued);
        assert!(Instant::now() < deadline, "late actual magnetometer demand");
        if matched {
            break;
        }
        std::thread::yield_now();
    }
}
fn readings_from_simulation(simulation: &Simulation) -> BTreeMap<usize, Reading> {
    simulation
        .world()
        .iter_entities()
        .filter_map(|e| {
            let metadata = e.get::<MagnetometerPublication>()?;
            let index = metadata
                .topic
                .strip_prefix("/m52/magnetometer")?
                .parse()
                .unwrap();
            let s = e.get::<MagnetometerSample>()?;
            let r = s.reading.as_ref().unwrap();
            Some((
                index,
                Reading {
                    time: s.time,
                    epoch: s.epoch,
                    field_tesla: r.field_tesla,
                },
            ))
        })
        .collect()
}
fn canonical(index: usize, reading: Reading, sequence: u64) -> Magnetometer {
    Magnetometer {
        header: Some(Header {
            stamp: Some(Time {
                sec: reading.time.as_secs().try_into().unwrap(),
                nsec: reading.time.subsec_nanos() as i32,
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![format!("rig{index}/body/magnetometer")],
                },
                Map {
                    key: "seq".into(),
                    value: vec![sequence.to_string()],
                },
            ],
        }),
        field_tesla: Some(Vector3d {
            header: None,
            x: reading.field_tesla[0],
            y: reading.field_tesla[1],
            z: reading.field_tesla[2],
        }),
    }
}
fn receive(peer: &mut Peer, index: usize, reading: Reading) -> u64 {
    let bytes = peer.packet(index);
    let message = Magnetometer::decode(bytes.as_slice()).unwrap();
    let header = message.header.as_ref().unwrap();
    assert_eq!(header.data.len(), 2);
    let sequence: u64 = header.data[1].value[0].parse().unwrap();
    let expected = canonical(index, reading, sequence);
    assert_eq!(message, expected);
    assert_eq!(bytes, expected.encode_to_vec());
    let vector = message.field_tesla.as_ref().unwrap();
    assert_eq!(
        [vector.x, vector.y, vector.z].map(f64::to_bits),
        reading.field_tesla.map(f64::to_bits)
    );
    assert_eq!(
        header.encode_to_vec(),
        expected.header.unwrap().encode_to_vec()
    );
    sequence
}
fn step(server: &mut Server, peer: &mut Peer, recording: &[bool], sequences: &mut [u64]) {
    let before = readings(server);
    let counter = server.counters().magnetometers_queued;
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
    assert_eq!(server.counters().magnetometers_queued - counter, changed);
}
// Demand matching is asynchronous. Count the observed active prefix exactly;
// no sample or noise draw is required before the first actual acquisition.
fn acquisition_count(first: Option<Duration>, target: Duration, period_ms: u64) -> u64 {
    let first = first.expect("actual acquisition required by fixed cutoff");
    assert!(!first.is_zero() && first <= target);
    let first_ms = u64::try_from(first.as_millis()).unwrap();
    let target_ms = u64::try_from(target.as_millis()).unwrap();
    assert_eq!(first, Duration::from_millis(first_ms));
    assert_eq!(target, Duration::from_millis(target_ms));
    1 + target_ms / period_ms - first_ms / period_ms
}
fn reference_at_observed_activation(
    text: &str,
    activation: &BTreeMap<usize, Duration>,
) -> BTreeMap<usize, Reading> {
    assert!(!activation.is_empty());
    let mut fresh = load(text);
    let sensors = activation
        .keys()
        .map(|&index| {
            let identity = id(&fresh, &format!("default::rig{index}::body::magnetometer"));
            (index, entity_by_id(fresh.world(), identity).unwrap())
        })
        .collect::<Vec<_>>();
    // Only the observed activation time crosses into this independent loaded
    // simulation. Physics, geometry, cadence, seeded noise and values are fresh.
    // Keep the original forty 1ms steps, including the inactive prefix.
    for millis in 1..=40 {
        let at = Duration::from_millis(millis);
        gz_sim_scene::set_magnetometer_interest(
            &mut fresh,
            sensors
                .iter()
                .filter(|(index, _)| activation[index] <= at)
                .map(|(_, entity)| *entity),
        );
        fresh.step_exact(1).unwrap();
    }
    assert_eq!(fresh.elapsed(), Duration::from_millis(40));
    readings_from_simulation(&fresh)
}
#[test]
fn delayed_activation_keeps_the_exact_native_cadence_prefix_count() {
    for period in [10, 20, 40] {
        for first in [1, 10, 11, 19, 20, 21, 40] {
            let mut schedule = gz_sim_scene::SensorSchedule::new(1000.0 / period as f64).unwrap();
            let acquired = (first..=40)
                .filter(|&millis| {
                    schedule
                        .take_sample(Duration::from_millis(millis), false)
                        .unwrap()
                })
                .collect::<Vec<_>>();
            assert_eq!(acquired[0], first);
            assert_eq!(acquired.last(), Some(&40));
            assert_eq!(
                acquired.len() as u64,
                acquisition_count(
                    Some(Duration::from_millis(first)),
                    Duration::from_millis(40),
                    period
                )
            );
            if period == 10 && first == 20 {
                assert_eq!(acquired, vec![20, 30, 40]);
            }
        }
    }
}

#[test]
#[should_panic(expected = "actual acquisition required by fixed cutoff")]
fn inactive_topic_cannot_satisfy_the_fixed_cutoff() {
    acquisition_count(None, Duration::from_millis(40), 10);
}

fn cutoff(
    server: &mut Server,
    peer: &mut Peer,
    indices: &[usize],
    recording: &mut [bool],
    sequences: &mut [u64],
) -> BTreeMap<usize, Duration> {
    let demanded = indices
        .iter()
        .map(|&index| {
            (
                id(
                    server.simulation(),
                    &format!("default::rig{index}::body::magnetometer"),
                ),
                true,
            )
        })
        .collect::<Vec<_>>();
    wait_for_actual_demand(server, &demanded);
    let now = server.simulation().elapsed().as_millis() as u64;
    let target = (now / 40 + 1) * 40;
    let mut received = vec![0_u64; recording.len()];
    let mut activation = BTreeMap::new();
    for &index in indices {
        assert!(!recording[index]);
        peer.prime_any(index);
    }
    for _ in now..target {
        let before = readings(server);
        // Observe each actual acquisition before another simulation step,
        // rather than burst past unobserved packets on a Drop publisher.
        step(server, peer, recording, sequences);
        let after = readings(server);
        for &index in indices {
            let Some(&r) = after.get(&index) else {
                continue;
            };
            if before
                .get(&index)
                .is_some_and(|old| (old.epoch, old.time) == (r.epoch, r.time))
            {
                continue;
            }
            assert_eq!(r.epoch, server.simulation().epoch());
            if !recording[index] {
                // The first positive sample can precede the aligned cadence.
                // Prime preserves that sample; all later packets use the
                // unchanged strict cadence and contiguous sequence checks.
                assert!(r.time > Duration::from_millis(now));
                assert!(activation.insert(index, r.time).is_none());
                peer.cutoff(index);
                sequences[index] = receive(peer, index, r) + 1;
                peer.arm(index);
                recording[index] = true;
            }
            received[index] += 1;
        }
    }
    for &index in indices {
        let expected = acquisition_count(
            activation.get(&index).copied(),
            Duration::from_millis(target),
            PERIODS[index],
        );
        let r = readings(server)[&index];
        assert_eq!(r.time, Duration::from_millis(target));
        assert_eq!(received[index], expected);
        assert!(recording[index]);
    }
    activation
}
fn geometry_at_actual_acquisition(server: &Server, noise: u8, expected: usize) {
    let mut seen = 0;
    for owner in server.simulation().world().iter_entities() {
        let Some(sample) = owner.get::<MagnetometerSample>() else {
            continue;
        };
        if sample.time != server.simulation().elapsed() {
            continue;
        }
        seen += 1;
        let pose = owner.get::<gz_sim_scene::WorldPose>().unwrap();
        let ideal =
            gz_sensors::magnetometer::magnetometer(gz_sensors::magnetometer::MagnetometerInput {
                world_orientation: pose.rotation,
                field_world: [2e-5, -3e-5, 4e-5],
            })
            .unwrap();
        let actual = sample.reading.as_ref().unwrap();
        assert!(actual.field_tesla.into_iter().all(f64::is_finite));
        // Geometry/deterministic means retain the existing Tesla bound;
        // stochastic readings instead retain exact full canonical bytes.
        if noise != 2 {
            let means = if noise == 1 {
                [1e-6, -2e-6, 3e-6]
            } else {
                [0.0; 3]
            };
            for (index, (observed, base)) in
                actual.field_tesla.iter().zip(ideal.field_tesla).enumerate()
            {
                assert!((observed - base - means[index]).abs() < 1e-18);
            }
        }
    }
    assert_eq!(
        seen, expected,
        "all owners acquired at the common due stamp"
    );
}
#[test]
fn real_wire_pair_and_eight_keep_independent_packets_demand_noise_reset_and_retirement() {
    for (count, noise) in [(2, 0), (2, 1), (2, 2), (8, 0)] {
        let network = Network::new();
        let options = network.options();
        let text = xml(count, noise);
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
            queue_link_world_wrench(&mut simulation, body, [8.0, -4.0, 2.0], [2.0, -3.0, 4.0])
                .unwrap();
        }
        let mut server = network.server(simulation, options.clone()).unwrap();
        let identities = (0..count)
            .map(|i| {
                id(
                    server.simulation(),
                    &format!("default::rig{i}::body::magnetometer"),
                )
            })
            .collect::<Vec<_>>();
        wait_for_actual_demand(
            &server,
            &identities
                .iter()
                .map(|&identity| (identity, false))
                .collect::<Vec<_>>(),
        );
        assert!(matches!(
            server.has_magnetometer_subscriber(0),
            Err(Error::MagnetometerIdentity)
        ));
        let mut peer = start_peer(&network, &options, count, &server);
        let mut recording = vec![false; count];
        let mut sequences = vec![0; count];
        let _ = cutoff(
            &mut server,
            &mut peer,
            &(0..count).collect::<Vec<_>>(),
            &mut recording,
            &mut sequences,
        );
        for _ in 0..40 {
            step(&mut server, &mut peer, &recording, &mut sequences);
        }
        geometry_at_actual_acquisition(&server, noise, count);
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
        let count_before = server.counters().magnetometers_queued;
        for _ in 0..3 {
            assert!(server.update().unwrap().dt.is_zero());
            assert_eq!(readings(&server), held);
        }
        assert_eq!(server.counters().magnetometers_queued, count_before);
        peer.unwatch(0);
        recording[0] = false;
        wait_for_actual_demand(&server, &[(identities[0], false), (identities[1], true)]);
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
        let _ = cutoff(&mut server, &mut peer, &[0], &mut recording, &mut sequences);
        for (index, active) in recording.iter_mut().enumerate() {
            peer.unwatch(index);
            *active = false;
        }
        wait_for_actual_demand(
            &server,
            &identities
                .iter()
                .map(|&identity| (identity, false))
                .collect::<Vec<_>>(),
        );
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
        assert!(readings(&server).is_empty());
        for (index, identity) in identities.iter().enumerate() {
            assert_eq!(
                id(
                    server.simulation(),
                    &format!("default::rig{index}::body::magnetometer")
                ),
                *identity
            );
            peer.watch(index);
            peer.ready(&server.zenoh_session());
        }
        let activation = cutoff(
            &mut server,
            &mut peer,
            &(0..count).collect::<Vec<_>>(),
            &mut recording,
            &mut sequences,
        );
        let reset = readings(&server);
        let expected = reference_at_observed_activation(&text, &activation);
        for index in 0..count {
            let a = reset[&index];
            let b = expected[&index];
            assert_eq!(a.time, b.time);
            assert_eq!(
                a.field_tesla.map(f64::to_bits),
                b.field_tesla.map(f64::to_bits)
            );
        }
        peer.unwatch(0);
        recording[0] = false;
        let model = id(server.simulation(), "default::rig0");
        remove_through_canonical_service(&mut server, &network, &options, model);
        assert!(matches!(
            server.has_magnetometer_subscriber(identities[0]),
            Err(Error::MagnetometerIdentity)
        ));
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
        assert!(matches!(
            server.has_magnetometer_subscriber(identities[1]),
            Err(Error::WorldClosed)
        ));
        for index in 1..count {
            peer.assert_retired(index);
        }
        peer.finish();
    }
}
#[test]
fn resolved_aliases_ninth_sensor_and_terminal_reset_refuse_without_state_mutation() {
    let network = Network::new();
    let text = xml(2, 0);
    let mut options = network.options();
    options
        .add_topic_remap("/m52/magnetometer1", "/m52/magnetometer0")
        .unwrap();
    assert!(matches!(
        network.server(load(&text), options),
        Err(Error::MagnetometerIdentity)
    ));
    assert!(matches!(
        load_world_seeded(
            &xml(9, 0),
            "ninth.sdf",
            "default",
            Some(Duration::from_millis(1)),
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
            [52; 32]
        ),
        Err(gz_sim_scene::LoadError::Unsupported {
            feature: "multiple magnetometers",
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
    let count = server.counters().magnetometers_queued;
    server
        .simulation()
        .world()
        .resource::<gz_sim_core::StepFault>()
        .report(std::io::Error::other(
            "multiple magnetometer terminal reset fence",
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
    assert_eq!(server.counters().magnetometers_queued, count);
    server.shutdown();
}

#[test]
fn rust_wire_readiness_requires_every_real_topic_route() {
    let network = Network::new();
    let options = network.options();
    let mut server = network.server(load(&xml(2, 0)), options.clone()).unwrap();
    let sender = server.zenoh_session();
    let identities = [0, 1].map(|index| {
        id(
            server.simulation(),
            &format!("default::rig{index}::body::magnetometer"),
        )
    });
    wait_for_actual_demand(&server, &[(identities[0], false), (identities[1], false)]);
    assert_eq!(
        (
            server.simulation().elapsed(),
            server.simulation().epoch(),
            server.pending_steps()
        ),
        (Duration::ZERO, 0, 0)
    );
    assert!(readings(&server).is_empty());
    assert_eq!(server.counters().magnetometers_queued, 0);
    assert!(matches!(
        server.has_magnetometer_subscriber(0),
        Err(Error::MagnetometerIdentity)
    ));
    server.set_interest_policy(InterestPolicy::Always);
    assert!(!server.has_magnetometer_subscriber(identities[0]).unwrap());
    server.set_interest_policy(InterestPolicy::Subscribers);
    let routes = (0..2)
        .map(|index| {
            Route::message::<Magnetometer>(
                options
                    .topic_key(&format!("/m52/magnetometer{index}"))
                    .unwrap(),
                "gz.msgs.Magnetometer",
                None,
                8192,
                |message| message.header.as_ref(),
            )
        })
        .collect();
    let mut peer = Peer::new_unwatched(network.clients.clone(), routes);
    assert_eq!(peer.matching(&sender), [false, false]);
    let wait_for = |peer: &Peer, expected: [bool; 2]| {
        let deadline = Instant::now() + Duration::from_secs(5);
        while peer.matching(&sender) != expected {
            assert!(
                Instant::now() < deadline,
                "actual route matching transition"
            );
            std::thread::yield_now();
        }
    };
    peer.watch(0);
    wait_for(&peer, [true, false]);
    wait_for_actual_demand(&server, &[(identities[0], true), (identities[1], false)]);
    peer.watch(1);
    wait_for(&peer, [true, true]);
    wait_for_actual_demand(&server, &[(identities[0], true), (identities[1], true)]);
    peer.ready(&sender);
    peer.unwatch(0);
    wait_for(&peer, [false, true]);
    wait_for_actual_demand(&server, &[(identities[0], false), (identities[1], true)]);
    peer.unwatch(1);
    wait_for(&peer, [false, false]);
    wait_for_actual_demand(&server, &[(identities[0], false), (identities[1], false)]);
    sender.close().wait().unwrap();
    assert!(matches!(
        server.has_magnetometer_subscriber(identities[0]),
        Err(Error::WorldClosed)
    ));
    server.shutdown();
    assert!(matches!(
        server.has_magnetometer_subscriber(identities[1]),
        Err(Error::WorldClosed)
    ));
    peer.assert_all_retired();
    peer.finish();
}
