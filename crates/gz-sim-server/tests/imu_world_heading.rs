// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Effective world-heading IMU references with complete actual wire and lifecycle.
use gz_sensors::ImuReading;
use gz_sim_core::{EntityId, Simulation, StepError, StepFault, entity_by_id};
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
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/sample_history.rs"]
mod sample_history;
#[path = "../../../tests/support/subscription_routes.rs"]
mod subscription_routes;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
use wire_peer::{Peer, Route};
const XML: &str = include_str!("../../../examples/m48_imu_world_heading.sdf");
fn load(xml: &str) -> Simulation {
    load_world_seeded(
        xml,
        "m48-server.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [48; 32],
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
            partition: format!("m48-{}", uuid::Uuid::new_v4()),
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
        ("rig::body::imu", "rig/body/imu", "/m48/imu")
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
            options.topic_key("/m48/imu").unwrap(),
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
fn world_xml(
    reference: &str,
    heading: Option<&str>,
    omitted: bool,
    enabled: bool,
    noisy: bool,
) -> String {
    const ORIGINAL: &str = "<orientation_reference_frame><localization>NED</localization></orientation_reference_frame>";
    assert_eq!(XML.matches(ORIGINAL).count(), 1);
    assert!(!omitted || reference == "CUSTOM");
    let element = if reference == "LEGACY" {
        String::new()
    } else {
        let localization = if omitted {
            String::new()
        } else {
            format!("<localization>{reference}</localization>")
        };
        let custom = if reference == "CUSTOM" {
            "<custom_rpy parent_frame='world'>0.35 -0.25 0.7</custom_rpy>"
        } else {
            ""
        };
        format!("<orientation_reference_frame>{localization}{custom}</orientation_reference_frame>")
    };
    let mut xml = XML.replace(ORIGINAL, &element);
    let begin = xml.find("<spherical_coordinates>").unwrap();
    let end = xml.find("</spherical_coordinates>").unwrap() + "</spherical_coordinates>".len();
    let spherical = heading.map_or_else(String::new, |h| format!("<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>0</latitude_deg><longitude_deg>0</longitude_deg><elevation>0</elevation><heading_deg>{h}</heading_deg></spherical_coordinates>"));
    xml.replace_range(begin..end, &spherical);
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
fn real_wire_heading_packets_keep_motion_noise_demand_pause_reset_and_removal() {
    let mut cases = Vec::new();
    for reference in ["ENU", "NED", "NWU", "CUSTOM"] {
        for heading in ["0", "-0", "45", "-60", "180", "-180"] {
            cases.push((reference, heading, false, true, false));
        }
        cases.push((reference, "45", false, false, false));
        cases.push((reference, "45", false, true, true));
    }
    cases.push(("CUSTOM", "45", true, true, false));
    cases.push(("CUSTOM", "-180", true, true, false));
    cases.push(("LEGACY", "45", false, true, false));
    assert_eq!(cases.len(), 35);
    for (reference, heading, omitted, enabled, noisy) in cases {
        let network = Network::new();
        let options = network.options();
        let mut sim = load(&world_xml(
            reference,
            Some(heading),
            omitted,
            enabled,
            noisy,
        ));
        let sensor = id(&sim, "default::rig::body::imu");
        let body = id(&sim, "default::rig::body");
        let owner = id(&sim, "default::rig");
        queue_link_world_velocity(&mut sim, body, [1.5, -0.5, 0.25], [0.4, -0.2, 0.7]).unwrap();
        queue_link_world_wrench(&mut sim, body, [8.0, -4.0, 2.0], [2.0, -1.0, 3.0]).unwrap();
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
        let route = subscription_routes::SubscriptionRoutes::new(
            &network.observer,
            [options.topic_key("/m48/imu").unwrap()],
        );
        let mut peer = start_peer(&network, &options, enabled, &server);
        route.wait(true);
        let mut sequence = prime_and_arm(&mut peer, &mut server, "initial", &mut history);
        assert_ne!(
            physical_bits(&server).3,
            bits([0.4, -0.2, 0.7]),
            "the actual torque changes backend angular velocity"
        );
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
        drop_feedback(&mut peer);
        route.wait(false);
        // The server owns an independent asynchronous matching listener. Prove
        // that its actual acquisition stopped for a complete due interval.
        let deadline = Instant::now() + Duration::from_secs(5);
        let no_demand = loop {
            let before = sample(&server).unwrap();
            let count = server.counters().imus_queued;
            advance(&mut server, &mut peer, 10, None, &mut history);
            if sample(&server) == Some(before) && server.counters().imus_queued == count {
                break before;
            }
            assert!(
                Instant::now() < deadline,
                "IMU kept acquiring after native unsubscribe"
            );
            std::thread::yield_now();
        };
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
fn heading_keeps_same_seed_physics_vectors_noise_and_healthy_reset() {
    for reference in ["ENU", "NED", "NWU", "CUSTOM"] {
        for enabled in [false, true] {
            for noisy in [false, true] {
                let network = Network::new();
                let mut configurations = vec![world_xml(reference, None, false, enabled, noisy)];
                for heading in ["0", "-0", "45", "-60", "180", "-180"] {
                    configurations.push(world_xml(reference, Some(heading), false, enabled, noisy));
                }
                configurations.push(world_xml("LEGACY", Some("45"), false, enabled, noisy));
                if reference == "CUSTOM" {
                    configurations.push(world_xml(reference, Some("45"), true, enabled, noisy));
                    configurations.push(world_xml(reference, Some("-180"), true, enabled, noisy));
                }
                let mut servers = configurations
                    .iter()
                    .map(|xml| {
                        let mut sim = load(xml);
                        let body = id(&sim, "default::rig::body");
                        queue_link_world_velocity(
                            &mut sim,
                            body,
                            [1.5, -0.5, 0.25],
                            [0.4, -0.2, 0.7],
                        )
                        .unwrap();
                        // Velocity replacement rebases history. The actual force makes
                        // the first due sample measure integrated acceleration.
                        queue_link_world_wrench(&mut sim, body, [8.0, -4.0, 2.0], [2.0, -1.0, 3.0])
                            .unwrap();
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
                    // The old no-spherical reference and explicit zero-heading
                    // path agree componentwise without folding quaternion signs.
                    for zero in [1, 2] {
                        for (a, b) in readings[zero]
                            .2
                            .orientation
                            .into_iter()
                            .zip(first.2.orientation)
                        {
                            assert!((a - b).abs() < 1e-9);
                        }
                    }
                    if reference == "CUSTOM" {
                        for (explicit, omitted) in [(3, 8), (6, 9)] {
                            assert_eq!(readings[explicit], readings[omitted]);
                            assert_eq!(
                                readings[explicit].2.orientation.map(f64::to_bits),
                                readings[omitted].2.orientation.map(f64::to_bits)
                            );
                        }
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
                            readings[0].2.orientation, readings[3].2.orientation,
                            "positive heading changes reference without changing motion"
                        );
                        assert_ne!(
                            readings[3].2.orientation, readings[4].2.orientation,
                            "positive and negative headings remain distinct"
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
}

#[test]
fn heading_refusals_and_terminal_reset_keep_loaded_state_unchanged() {
    let valid = world_xml("NED", Some("45"), false, true, false);
    for (label, xml) in [
        ("moon surface", valid.replace("EARTH_WGS84", "MOON_SCS")),
        (
            "nonzero latitude",
            valid.replace(
                "<latitude_deg>0</latitude_deg>",
                "<latitude_deg>1</latitude_deg>",
            ),
        ),
        (
            "nonzero longitude",
            valid.replace(
                "<longitude_deg>0</longitude_deg>",
                "<longitude_deg>-1</longitude_deg>",
            ),
        ),
        (
            "nonzero elevation",
            valid.replace("<elevation>0</elevation>", "<elevation>1</elevation>"),
        ),
        (
            "heading beyond pi",
            valid.replace(
                "<heading_deg>45</heading_deg>",
                "<heading_deg>181</heading_deg>",
            ),
        ),
        // The decimal scalar is normal; its degree-to-radian conversion is
        // nonzero subnormal, so it reaches the Scene's heading admission.
        (
            "normal degrees producing subnormal radians",
            valid.replace(
                "<heading_deg>45</heading_deg>",
                "<heading_deg>1e-306</heading_deg>",
            ),
        ),
    ] {
        let error = match load_world_seeded(
            &xml,
            "refused-heading.sdf",
            "default",
            Some(Duration::from_millis(1)),
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
            [48; 32],
        ) {
            Err(error) => error,
            Ok(_) => panic!("{label}: expected typed Scene heading refusal"),
        };
        assert!(
            matches!(
                &error,
                gz_sim_scene::LoadError::Unsupported {
                    feature: "IMU orientation configuration",
                    ..
                }
            ),
            "{label}: {error}"
        );
    }
    // Keep the original decimal-subnormal input. The pinned C-locale scalar
    // parser rejects it with ERANGE before Scene heading admission is reached.
    let parser_label = "decimal subnormal rejected by scalar parser";
    let parser_xml = valid.replace(
        "<heading_deg>45</heading_deg>",
        "<heading_deg>1e-310</heading_deg>",
    );
    match load_world_seeded(
        &parser_xml,
        "refused-heading.sdf",
        "default",
        Some(Duration::from_millis(1)),
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
        [48; 32],
    ) {
        Err(gz_sim_scene::LoadError::Sdf(diagnostic)) => {
            assert_eq!(
                diagnostic.code,
                sdformat::ErrorCode::InvalidValue,
                "{parser_label}: {diagnostic}"
            );
            assert_eq!(
                diagnostic.message, "scalar floating-point conversion failed",
                "{parser_label}: {diagnostic}"
            );
            assert_eq!(
                diagnostic.source.uri, "refused-heading.sdf",
                "{parser_label}: {diagnostic}"
            );
        }
        Err(error) => panic!("{parser_label}: expected typed SDF InvalidValue, got {error}"),
        Ok(_) => panic!("{parser_label}: expected typed SDF InvalidValue"),
    }
    // Earlier legacy metadata admission is preserved even beyond the new domain.
    let legacy = world_xml("LEGACY", Some("181"), false, true, false).replace(
        "<latitude_deg>0</latitude_deg>",
        "<latitude_deg>1</latitude_deg>",
    );
    let network = Network::new();
    let mut server = network.server(load(&legacy), network.options()).unwrap();
    server.set_interest_policy(InterestPolicy::Always);
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        multi_step: 20,
        ..Default::default()
    }));
    for _ in 0..20 {
        server.update().unwrap();
    }
    assert!(sample(&server).is_some());
    server.shutdown();

    let mut server = network.server(load(&valid), network.options()).unwrap();
    server.set_interest_policy(InterestPolicy::Always);
    for _ in 0..20 {
        assert!(server.apply_local_control(WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        }));
        server.update().unwrap();
    }
    let clock = (server.simulation().epoch(), server.simulation().elapsed());
    let held = sample(&server);
    let physical = physical_bits(&server);
    let before = server.counters().imus_queued;
    server
        .simulation()
        .world()
        .resource::<StepFault>()
        .report(std::io::Error::other(
            "heading reset retains terminal clock fault",
        ));
    // Existing Server admission refuses both stepping and reset before mutation
    // once the terminal clock fault is present. A tick reports the typed fault.
    assert!(!server.apply_local_control(WorldControl {
        pause: true,
        multi_step: 1,
        ..Default::default()
    }));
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
        Err(Error::Step(StepError::Faulted))
    ));
    assert_eq!(
        (server.simulation().epoch(), server.simulation().elapsed()),
        clock
    );
    assert_eq!(sample(&server), held);
    assert_eq!(physical_bits(&server), physical);
    assert_eq!(server.counters().imus_queued, before);
    server.shutdown();
}
