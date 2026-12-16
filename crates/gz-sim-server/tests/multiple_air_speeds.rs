// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent loaded air-speed sensors: actual per-topic canonical and ownership proof.
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_proto::{
    msgs::{
        AirSpeed, Boolean, Entity as EntityRequest, Header, Time, WorldControl, WorldReset,
        entity::Type as EntityType, header::Map,
    },
    prost::Message,
};
use gz_sim_scene::{
    AirSpeedPublication, AirSpeedSample, Name, PhysicsEngine, load_world_seeded,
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
            partition: format!("m51-{}", uuid::Uuid::new_v4()),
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
            Route::message::<AirSpeed>(
                options
                    .topic_key(&format!("/m51/air_speed{index}"))
                    .unwrap(),
                "gz.msgs.AirSpeed",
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
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity><wind><linear_velocity>1 -2 .5</linear_velocity></wind><physics name='step' type='ode'><max_step_size>0.001</max_step_size></physics>",
    );
    for index in 0..count {
        let rate = 1000 / PERIODS[index % 8];
        let noise = if noisy {
            "<air_speed><pressure><noise type='gaussian'><mean>.1</mean><stddev>.03</stddev></noise></pressure></air_speed>"
        } else {
            "<air_speed/>"
        };
        let yaw = if index % 2 == 0 {
            std::f64::consts::FRAC_PI_4
        } else {
            -1.0471975511965976
        };
        text.push_str(&format!("<model name='rig{index}'><pose>{} 0 {} 0 0 0</pose><link name='body'><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='shape'><geometry><box><size>.2 .2 .2</size></box></geometry></collision><sensor name='air_speed' type='air_speed'><pose>1 .5 {} .1 -.2 {yaw}</pose><update_rate>{rate}</update_rate><topic>/m51/air_speed{index}</topic><frame_id>rig{index}/body/air_speed</frame_id>{noise}</sensor></link></model>", index*3, 3.0+index as f64, 0.5+0.25*index as f64));
    }
    text.push_str("</world></sdf>");
    text
}
fn load(text: &str) -> Simulation {
    load_world_seeded(
        text,
        "m51-server.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [51; 32],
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
    diff_pressure: f64,
    temperature: f64,
}
// Poll the actual output registration while paused; never simulate readiness.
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
    let counters = format!("{:?}", server.counters());
    let queued = server.counters().air_speeds_queued;
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            Instant::now() < deadline,
            "actual air_speed demand deadline"
        );
        let matched = expected.iter().all(|&(identity, active)| {
            server.has_air_speed_subscriber(identity).unwrap() == active
        });
        assert_eq!(
            (
                server.simulation().elapsed(),
                server.simulation().epoch(),
                server.pending_steps()
            ),
            clock
        );
        assert_eq!(readings(server), before);
        assert_eq!(format!("{:?}", server.counters()), counters);
        assert_eq!(server.counters().air_speeds_queued, queued);
        assert!(Instant::now() < deadline, "late actual air_speed demand");
        if matched {
            break;
        }
        std::thread::yield_now();
    }
}
fn readings(server: &Server) -> BTreeMap<usize, Reading> {
    server
        .simulation()
        .world()
        .iter_entities()
        .filter_map(|e| {
            let metadata = e.get::<AirSpeedPublication>()?;
            let index = metadata
                .topic
                .strip_prefix("/m51/air_speed")?
                .parse()
                .unwrap();
            let s = e.get::<AirSpeedSample>()?;
            let r = s.reading.as_ref().unwrap();
            Some((
                index,
                Reading {
                    time: s.time,
                    epoch: s.epoch,
                    diff_pressure: r.diff_pressure,
                    temperature: r.temperature,
                },
            ))
        })
        .collect()
}
fn canonical(index: usize, reading: Reading, sequence: u64) -> AirSpeed {
    AirSpeed {
        header: Some(Header {
            stamp: Some(Time {
                sec: reading.time.as_secs().try_into().unwrap(),
                nsec: reading.time.subsec_nanos() as i32,
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![format!("rig{index}/body/air_speed")],
                },
                Map {
                    key: "seq".into(),
                    value: vec![sequence.to_string()],
                },
            ],
        }),
        diff_pressure: reading.diff_pressure,
        temperature: reading.temperature,
    }
}
fn receive(peer: &mut Peer, index: usize, reading: Reading) -> u64 {
    let bytes = peer.packet(index);
    let message = AirSpeed::decode(bytes.as_slice()).unwrap();
    let header = message.header.as_ref().unwrap();
    assert_eq!(header.data.len(), 2);
    let sequence: u64 = header.data[1].value[0].parse().unwrap();
    let expected = canonical(index, reading, sequence);
    assert_eq!(message, expected);
    assert_eq!(bytes, expected.encode_to_vec());
    assert_eq!(
        [message.diff_pressure, message.temperature].map(f64::to_bits),
        [reading.diff_pressure, reading.temperature].map(f64::to_bits)
    );
    assert_eq!(
        header.encode_to_vec(),
        expected.header.unwrap().encode_to_vec()
    );
    sequence
}
fn step(server: &mut Server, peer: &mut Peer, recording: &[bool], sequences: &mut [u64]) {
    let before = readings(server);
    let counter = server.counters().air_speeds_queued;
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
    assert_eq!(server.counters().air_speeds_queued - counter, changed);
}
fn cutoff(
    server: &mut Server,
    peer: &mut Peer,
    indices: &[usize],
    recording: &mut [bool],
    sequences: &mut [u64],
) {
    let expected: Vec<_> = indices
        .iter()
        .map(|&index| {
            (
                id(
                    server.simulation(),
                    &format!("default::rig{index}::body::air_speed"),
                ),
                true,
            )
        })
        .collect();
    wait_for_actual_demand(server, &expected);
    let now = server.simulation().elapsed().as_millis() as u64;
    let target = (now / 40 + 1) * 40;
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
        peer.arm(index);
        recording[index] = true;
    }
}
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let axis = [q[0], q[1], q[2]];
    let first = cross(axis, v);
    let second = cross(axis, first);
    std::array::from_fn(|i| v[i] + 2.0 * (q[3] * first[i] + second[i]))
}
fn geometry_at_actual_acquisition(server: &Server, noisy: bool, expected: usize) {
    let mut seen = 0;
    for owner in server.simulation().world().iter_entities() {
        let Some(sample) = owner.get::<AirSpeedSample>() else {
            continue;
        };
        if sample.time != server.simulation().elapsed() {
            continue;
        }
        seen += 1;
        let metadata = owner.get::<AirSpeedPublication>().unwrap();
        let index: usize = metadata
            .topic
            .strip_prefix("/m51/air_speed")
            .unwrap()
            .parse()
            .unwrap();
        let body = id(server.simulation(), &format!("default::rig{index}::body"));
        let body = server
            .simulation()
            .world()
            .entity(entity_by_id(server.simulation().world(), body).unwrap());
        let body_pose = body.get::<gz_sim_scene::WorldPose>().unwrap();
        let velocity = body.get::<gz_sim_scene::Velocity>().unwrap();
        let offset = rotate(body_pose.rotation, [1.0, 0.5, 0.5 + 0.25 * index as f64]);
        let angular = cross(velocity.angular, offset);
        let wind = [1.0, -2.0, 0.5];
        let relative_world = std::array::from_fn(|i| velocity.linear[i] + angular[i] - wind[i]);
        let pose = owner.get::<gz_sim_scene::WorldPose>().unwrap();
        let [x, y, z, w] = pose.rotation;
        let relative = rotate([-x, -y, -z, w], relative_world);
        let ideal = gz_sensors::air_speed::air_speed(gz_sensors::air_speed::AirSpeedInput {
            world_z: pose.translation[2],
            velocity_sensor: relative,
        })
        .unwrap();
        let actual = sample.reading.as_ref().unwrap();
        assert!(
            actual.diff_pressure.is_finite()
                && actual.temperature.is_finite()
                && actual.temperature > 0.0
        );
        assert_eq!(actual.temperature.to_bits(), ideal.temperature.to_bits());
        // Independent WORLD point-minus-wind geometry uses the existing live
        // 1e-6 bound. Component/native and full-wire comparisons remain exact.
        if !noisy {
            assert!((actual.diff_pressure - ideal.diff_pressure).abs() < 1e-6);
        }
    }
    assert_eq!(
        seen, expected,
        "all owners acquired at the common due stamp"
    );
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
            queue_link_world_wrench(&mut simulation, body, [8.0, -4.0, 2.0], [2.0, -3.0, 4.0])
                .unwrap();
        }
        let mut server = network.server(simulation, options.clone()).unwrap();
        let identities = (0..count)
            .map(|i| {
                id(
                    server.simulation(),
                    &format!("default::rig{i}::body::air_speed"),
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
        if !noisy {
            let signed = readings(&server);
            assert!(signed[&0].diff_pressure > 0.0);
            assert!(signed[&1].diff_pressure < 0.0);
        }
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
        let count_before = server.counters().air_speeds_queued;
        for _ in 0..3 {
            assert!(server.update().unwrap().dt.is_zero());
            assert_eq!(readings(&server), held);
        }
        assert_eq!(server.counters().air_speeds_queued, count_before);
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
        cutoff(&mut server, &mut peer, &[0], &mut recording, &mut sequences);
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
                    &format!("default::rig{index}::body::air_speed")
                ),
                *identity
            );
            peer.watch(index);
            peer.ready(&server.zenoh_session());
        }
        cutoff(
            &mut server,
            &mut peer,
            &(0..count).collect::<Vec<_>>(),
            &mut recording,
            &mut sequences,
        );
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
                [a.diff_pressure, a.temperature].map(f64::to_bits),
                [b.diff_pressure, b.temperature].map(f64::to_bits)
            );
        }
        fresh.shutdown();
        peer.unwatch(0);
        recording[0] = false;
        let model = id(server.simulation(), "default::rig0");
        remove_through_canonical_service(&mut server, &network, &options, model);
        peer.assert_retired(0);
        assert!(matches!(
            server.has_air_speed_subscriber(identities[0]),
            Err(Error::AirSpeedIdentity)
        ));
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
        .add_topic_remap("/m51/air_speed1", "/m51/air_speed0")
        .unwrap();
    assert!(matches!(
        network.server(load(&text), options),
        Err(Error::AirSpeedIdentity)
    ));
    assert!(matches!(
        load_world_seeded(
            &xml(9, false),
            "ninth.sdf",
            "default",
            Some(Duration::from_millis(1)),
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
            [51; 32]
        ),
        Err(gz_sim_scene::LoadError::Unsupported {
            feature: "multiple air_speeds",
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
    let count = server.counters().air_speeds_queued;
    server
        .simulation()
        .world()
        .resource::<gz_sim_core::StepFault>()
        .report(std::io::Error::other(
            "multiple air_speed terminal reset fence",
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
    assert_eq!(server.counters().air_speeds_queued, count);
    server.shutdown();
}

#[test]
fn actual_publisher_matching_is_per_id_read_only_and_lifecycle_bound() {
    let network = Network::new();
    let options = network.options();
    let mut server = network
        .server(load(&xml(2, false)), options.clone())
        .unwrap();
    let sender = server.zenoh_session();
    let identities = [0, 1].map(|index| {
        id(
            server.simulation(),
            &format!("default::rig{index}::body::air_speed"),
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
    assert!(matches!(
        server.has_air_speed_subscriber(u64::MAX),
        Err(Error::AirSpeedIdentity)
    ));
    server.set_interest_policy(InterestPolicy::Always);
    assert!(!server.has_air_speed_subscriber(identities[0]).unwrap());
    server.set_interest_policy(InterestPolicy::Subscribers);
    let routes = (0..2)
        .map(|index| {
            Route::message::<AirSpeed>(
                options
                    .topic_key(&format!("/m51/air_speed{index}"))
                    .unwrap(),
                "gz.msgs.AirSpeed",
                None,
                8192,
                |message| message.header.as_ref(),
            )
        })
        .collect();
    let mut peer = Peer::new_unwatched(network.clients.clone(), routes);
    peer.watch(0);
    wait_for_actual_demand(&server, &[(identities[0], true), (identities[1], false)]);
    peer.watch(1);
    wait_for_actual_demand(&server, &[(identities[0], true), (identities[1], true)]);
    peer.ready(&sender);
    peer.unwatch(0);
    wait_for_actual_demand(&server, &[(identities[0], false), (identities[1], true)]);
    let owner = id(server.simulation(), "default::rig0");
    remove_through_canonical_service(&mut server, &network, &options, owner);
    assert!(matches!(
        server.has_air_speed_subscriber(identities[0]),
        Err(Error::AirSpeedIdentity)
    ));
    peer.assert_retired(0);
    wait_for_actual_demand(&server, &[(identities[1], true)]);
    peer.unwatch(1);
    wait_for_actual_demand(&server, &[(identities[1], false)]);
    assert_eq!(
        (
            server.simulation().elapsed(),
            server.simulation().epoch(),
            server.pending_steps()
        ),
        (Duration::ZERO, 0, 0)
    );
    sender.close().wait().unwrap();
    assert!(matches!(
        server.has_air_speed_subscriber(identities[1]),
        Err(Error::WorldClosed)
    ));
    server.shutdown();
    assert!(matches!(
        server.has_air_speed_subscriber(identities[1]),
        Err(Error::WorldClosed)
    ));
    peer.assert_all_retired();
    peer.finish();
}
