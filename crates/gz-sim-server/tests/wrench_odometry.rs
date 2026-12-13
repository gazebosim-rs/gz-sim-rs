// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real canonical wrench inputs and three ground-truth feedback channels.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Odometry, OdometryWithCovariance, PoseV, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{
    GroundTruthOdometrySample, Name, PhysicsEngine, Velocity, WorldPose, load_world_with_sdf_step,
};
use gz_sim_server::{Counters, Error, Server, ServerOptions};
use std::{
    collections::BTreeMap,
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
use wire_peer::{Peer, Route, WrenchInput};
const XML: &str = include_str!("../../../examples/m36_wrench_odometry.sdf");
fn load() -> Simulation {
    load_world_with_sdf_step(
        XML,
        "m36.sdf",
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
fn sample(server: &Server) -> Option<GroundTruthOdometrySample> {
    server
        .simulation()
        .world()
        .iter_entities()
        .find_map(|e| e.get::<GroundTruthOdometrySample>())
        .copied()
}
fn motion(server: &Server) -> ([f64; 3], [f64; 3]) {
    let e = gz_sim_core::entity_by_id(
        server.simulation().world(),
        id(server.simulation(), "default::rig::body"),
    )
    .unwrap();
    let velocity = server.simulation().world().get::<Velocity>(e).unwrap();
    (velocity.linear, velocity.angular)
}
fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() <= 1e-12, "{actual} != {expected}");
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
            partition: format!("m36-{}", uuid::Uuid::new_v4()),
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
fn check_packets(packets: &BTreeMap<String, Vec<u8>>, expected: GroundTruthOdometrySample) {
    let odom = Odometry::decode(packets["odometry"].as_slice()).unwrap();
    let covariance = OdometryWithCovariance::decode(packets["covariance"].as_slice()).unwrap();
    let transform = PoseV::decode(packets["transform"].as_slice()).unwrap();
    let header = odom.header.as_ref().unwrap();
    let stamp = header.stamp.as_ref().unwrap();
    let sec: i64 = expected.time.as_secs().try_into().unwrap();
    let nsec: i32 = expected.time.subsec_nanos().try_into().unwrap();
    assert_eq!((stamp.sec, stamp.nsec), (sec, nsec));
    assert_eq!(header.data.len(), 2);
    assert_eq!(
        (&*header.data[0].key, header.data[0].value.as_slice()),
        ("frame_id", ["m36/odom".to_owned()].as_slice())
    );
    assert_eq!(
        (&*header.data[1].key, header.data[1].value.as_slice()),
        ("child_frame_id", ["m36/base".to_owned()].as_slice())
    );
    let pose = odom.pose.as_ref().unwrap();
    assert!(pose.header.is_none() && pose.name.is_empty() && pose.id == 0);
    let position = pose.position.as_ref().unwrap();
    let rotation = pose.orientation.as_ref().unwrap();
    assert_eq!(
        [position.x, position.y, position.z],
        expected.pose.translation
    );
    assert_eq!(
        [rotation.x, rotation.y, rotation.z, rotation.w],
        expected.pose.rotation
    );
    assert_eq!(position.z, 0.0);
    let twist = odom.twist.as_ref().unwrap();
    assert!(twist.header.is_none());
    let linear = twist.linear.as_ref().unwrap();
    let angular = twist.angular.as_ref().unwrap();
    assert_eq!([linear.x, linear.y, linear.z], expected.linear);
    assert_eq!([angular.x, angular.y, angular.z], expected.angular);
    assert!(
        expected
            .pose
            .translation
            .into_iter()
            .chain(expected.pose.rotation)
            .chain(expected.linear)
            .chain(expected.angular)
            .all(f64::is_finite)
    );
    assert_eq!(covariance.header, odom.header);
    let pose_cov = covariance.pose_with_covariance.unwrap();
    let twist_cov = covariance.twist_with_covariance.unwrap();
    assert_eq!(pose_cov.pose, odom.pose);
    assert_eq!(twist_cov.twist, odom.twist);
    let zeros = gz_sim_proto::msgs::FloatV {
        data: vec![0.0; 36],
        ..Default::default()
    };
    assert_eq!(pose_cov.covariance.unwrap(), zeros);
    assert_eq!(twist_cov.covariance.unwrap(), zeros);
    assert!(transform.header.is_none());
    assert_eq!(transform.pose.len(), 1);
    let mut tf_pose = transform.pose.into_iter().next().unwrap();
    assert_eq!(tf_pose.header.take(), odom.header);
    assert_eq!(Some(tf_pose), odom.pose);
}
fn drain(
    peer: &mut Peer,
    server: &mut Server,
    expected: Option<GroundTruthOdometrySample>,
    deadline: Instant,
) {
    let count = usize::from(expected.is_some());
    let mut packets = BTreeMap::new();
    for (slot, channel) in ["odometry", "covariance", "transform"]
        .into_iter()
        .enumerate()
    {
        let c = server.counters();
        let context = format!(
            "m36 epoch={} sim_ns={} gt_queued={}/{}/{} gt_failures={}",
            server.simulation().epoch(),
            server.simulation().elapsed().as_nanos(),
            c.ground_truth_odometry_queued,
            c.ground_truth_odometry_covariance_queued,
            c.ground_truth_odometry_tf_queued,
            c.ground_truth_odometry_failures
        );
        peer.drain_until(slot, count, deadline, &context);
        if count != 0 {
            assert!(
                packets
                    .insert(channel.to_owned(), peer.packet(slot))
                    .is_none()
            );
        }
    }
    assert_eq!(packets.len(), 3 * count);
    if let Some(expected) = expected {
        check_packets(&packets, expected);
    }
}
fn assert_clock_boundary(peer: &Peer, queued: u64) {
    assert_eq!(
        peer.clock_revision(),
        queued,
        "every prior queued world Clock must already have an actual callback"
    );
}
// This subscriber is installed before the server's first update. Each update
// queues exactly one world Clock; counters remain cumulative across reset.
// Fence every update, including paused equal stamps, so a prior queued callback
// cannot be mistaken for the current frame. This paces the eight-slot owner queue,
// not the delivery of GT data: all three exact callbacks are still mandatory.
fn update_with_clock(server: &mut Server, peer: &Peer, deadline: Instant) {
    assert!(
        Instant::now() < deadline,
        "m36 unchanged five-second phase deadline"
    );
    let before = peer.clock_revision();
    assert_clock_boundary(peer, server.counters().clocks_queued);
    server.update().unwrap();
    let c = server.counters();
    assert_eq!(c.clocks_queued, before.checked_add(1).unwrap());
    assert_eq!(c.clock_failures, 0);
    peer.wait_clock_after_until(server.simulation().elapsed(), before, deadline);
    assert_clock_boundary(peer, c.clocks_queued);
    assert_eq!(
        c.ground_truth_odometry_failures,
        0,
        "m36 frame enqueue failure epoch={} sim_ns={} queued={}/{}/{}",
        server.simulation().epoch(),
        server.simulation().elapsed().as_nanos(),
        c.ground_truth_odometry_queued,
        c.ground_truth_odometry_covariance_queued,
        c.ground_truth_odometry_tf_queued
    );
}
fn advance(server: &mut Server, peer: &mut Peer, steps: u32, observing: bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    for _ in 0..steps {
        let before_time = server.simulation().elapsed();
        let before = sample(server).map(|s| (s.epoch, s.revision));
        assert!(server.apply_local_control(WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        }));
        update_with_clock(server, peer, deadline);
        assert_eq!(
            server.simulation().elapsed(),
            before_time + Duration::from_millis(1)
        );
        let after = sample(server);
        let acquired = after.map(|s| (s.epoch, s.revision)) != before;
        let due = server
            .simulation()
            .elapsed()
            .as_nanos()
            .is_multiple_of(20_000_000);
        assert_eq!(
            acquired, due,
            "exact 50 Hz acquisition, including while disconnected"
        );
        if acquired {
            let current = after.unwrap();
            assert_eq!(
                current.revision,
                before.map_or(1, |(_, revision)| revision + 1)
            );
            assert_eq!(current.time, server.simulation().elapsed());
            assert_eq!(current.epoch, server.simulation().epoch());
            let model = gz_sim_core::entity_by_id(
                server.simulation().world(),
                id(server.simulation(), "default::rig"),
            )
            .unwrap();
            let actual = server.simulation().world().get::<WorldPose>(model).unwrap();
            assert_eq!(
                current.pose.translation,
                [actual.translation[0], actual.translation[1], 0.0]
            );
            assert_eq!(current.pose.rotation, actual.rotation);
            if observing {
                drain(peer, server, Some(current), deadline);
            }
        }
    }
}
fn admission(server: &mut Server, peer: &mut Peer, command: WrenchInput, queued: u64, clears: u64) {
    let before = server.counters();
    let clock = (server.simulation().epoch(), server.simulation().elapsed());
    let velocity = motion(server);
    peer.send_wrench(
        id(server.simulation(), "default::rig::body"),
        command,
        false,
    );
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let c = server.counters();
        let received = c.wrench_messages_received - before.wrench_messages_received;
        let admitted = c.link_wrenches_queued - before.link_wrenches_queued;
        let cleared = c.link_wrench_clears_queued - before.link_wrench_clears_queued;
        assert!(received <= queued + clears && admitted <= queued && cleared <= clears);
        assert_eq!(c.wrench_messages_rejected, before.wrench_messages_rejected);
        assert_eq!(
            (server.simulation().epoch(), server.simulation().elapsed()),
            clock
        );
        assert_eq!(motion(server), velocity);
        if (received, admitted, cleared) == (queued + clears, queued, clears) {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "actual semantic admission deadline: {command:?}"
        );
        update_with_clock(server, peer, deadline);
        std::thread::yield_now();
    }
}
fn drop_outputs(_server: &mut Server, peer: &mut Peer) {
    for slot in 0..3 {
        peer.unwatch(slot);
    }
}
fn watch_outputs(server: &mut Server, peer: &mut Peer, phase: &'static str) {
    for slot in 0..3 {
        peer.watch(slot);
        peer.start_recording(slot);
    }
    peer.ready_in_phase(&server.zenoh_session(), phase);
    drain(peer, server, None, Instant::now() + Duration::from_secs(5));
}
fn reset_loaded(server: &mut Server, peer: &Peer) {
    let epoch = server.simulation().epoch();
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    update_with_clock(server, peer, Instant::now() + Duration::from_secs(5));
    assert_eq!(
        (server.simulation().epoch(), server.simulation().elapsed()),
        (epoch + 1, Duration::ZERO)
    );
    assert!(sample(server).is_none());
    assert_eq!(motion(server), ([0.0; 3], [0.0; 3]));
}
fn start_peer(network: &Network, server: &Server, _body: u64) -> Peer {
    let options = server.options();
    let routes = vec![
        Route::message::<Odometry>(
            options.topic_key("/m36/odometry").unwrap(),
            "gz.msgs.Odometry",
            None,
            8192,
            |m| m.header.as_ref(),
        ),
        Route::message::<OdometryWithCovariance>(
            options.topic_key("/m36/odometry_covariance").unwrap(),
            "gz.msgs.OdometryWithCovariance",
            None,
            8192,
            |m| m.header.as_ref(),
        ),
        Route::message::<PoseV>(
            options.topic_key("/m36/transform").unwrap(),
            "gz.msgs.Pose_V",
            None,
            8192,
            |m| m.pose.first().and_then(|p| p.header.as_ref()),
        ),
    ];
    let mut peer = Peer::new(network.clients.clone(), routes);
    for slot in 0..3 {
        peer.start_recording(slot);
    }
    peer.observe_clock(options.topic_key("/world/default/clock").unwrap());
    peer.expect_inputs(
        [
            ("/world/default/wrench", "gz.msgs.EntityWrench"),
            ("/world/default/wrench/persistent", "gz.msgs.EntityWrench"),
            ("/world/default/wrench/clear", "gz.msgs.Entity"),
        ]
        .map(|(topic, name)| (options.topic_key(topic).unwrap(), name))
        .to_vec(),
    );
    peer.ready_in_phase(&server.zenoh_session(), "initial");
    peer
}

#[test]
fn actual_wire_commands_drive_one_body_and_all_three_feedback_streams_through_lifecycle() {
    let network = Network::new();
    assert!(!network.observer.is_closed());
    let options = network.options();
    let sim = load();
    let body = id(&sim, "default::rig::body");
    let model = id(&sim, "default::rig");
    let mut server = network.server(sim, options.clone()).unwrap();
    assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
    let mut peer = start_peer(&network, &server, body);
    drain(
        &mut peer,
        &mut server,
        None,
        Instant::now() + Duration::from_secs(5),
    );
    advance(&mut server, &mut peer, 20, true);
    let initial = sample(&server).unwrap();
    assert_eq!(motion(&server), ([0.0; 3], [0.0; 3]));

    admission(&mut server, &mut peer, WrenchInput::OnceForce, 1, 0);
    let paused_sample = sample(&server).unwrap();
    let paused_deadline = Instant::now() + Duration::from_secs(5);
    for _ in 0..3 {
        update_with_clock(&mut server, &peer, paused_deadline);
    }
    assert_eq!(
        (
            sample(&server).unwrap().time,
            sample(&server).unwrap().revision
        ),
        (paused_sample.time, paused_sample.revision)
    );
    advance(&mut server, &mut peer, 1, true);
    close(motion(&server).0[0], 0.002);
    advance(&mut server, &mut peer, 19, true);
    close(motion(&server).0[0], 0.002);
    admission(&mut server, &mut peer, WrenchInput::PersistentForce, 2, 0);
    advance(&mut server, &mut peer, 20, true);
    close(motion(&server).0[0], 0.042);
    admission(&mut server, &mut peer, WrenchInput::OnceForce, 1, 0);
    admission(&mut server, &mut peer, WrenchInput::Clear, 0, 1);
    update_with_clock(&mut server, &peer, Instant::now() + Duration::from_secs(5));
    advance(&mut server, &mut peer, 1, true);
    close(motion(&server).0[0], 0.044);
    advance(&mut server, &mut peer, 19, true);
    close(motion(&server).0[0], 0.044);

    let last_wire = sample(&server).unwrap().time;
    drop_outputs(&mut server, &mut peer);
    advance(&mut server, &mut peer, 20, false);
    let disconnected = sample(&server).unwrap();
    assert!(disconnected.time > last_wire);
    assert_eq!(disconnected.time, Duration::from_millis(100));
    // The same WorldIO worker queues Clock before GT in each frame and waits
    // each put. Its next NONDUE 101 ms Clock follows every 100 ms GT job.
    // Observe it on the same Rust Zenoh session before resubscribing. This fences
    // this queue boundary, not arbitrary cross-publisher callback delivery.
    advance(&mut server, &mut peer, 1, false);
    assert_eq!(server.simulation().elapsed(), Duration::from_millis(101));
    peer.wait_clock(Duration::from_millis(101));
    watch_outputs(&mut server, &mut peer, "reconnect");
    advance(&mut server, &mut peer, 19, true);
    assert!(sample(&server).unwrap().time > disconnected.time);
    close(motion(&server).0[0], 0.044);
    close(motion(&server).0[1], 0.0);
    close(motion(&server).0[2], 0.0);
    assert_eq!(motion(&server).1, [0.0; 3]);

    // Commands are genuinely admitted before reset; neither may reach its epoch.
    admission(&mut server, &mut peer, WrenchInput::OnceForce, 1, 0);
    admission(&mut server, &mut peer, WrenchInput::PersistentForce, 2, 0);
    drop_outputs(&mut server, &mut peer);
    reset_loaded(&mut server, &peer);
    assert_eq!(
        (
            id(server.simulation(), "default::rig::body"),
            id(server.simulation(), "default::rig")
        ),
        (body, model)
    );
    watch_outputs(&mut server, &mut peer, "loaded-reset");
    advance(&mut server, &mut peer, 20, true);
    let replay = sample(&server).unwrap();
    assert_eq!(
        (
            replay.time,
            replay.revision,
            replay.pose.translation,
            replay.pose.rotation,
            replay.linear,
            replay.angular
        ),
        (
            initial.time,
            initial.revision,
            initial.pose.translation,
            initial.pose.rotation,
            initial.linear,
            initial.angular
        )
    );
    assert_eq!(replay.epoch, initial.epoch + 1);
    assert_eq!(motion(&server), ([0.0; 3], [0.0; 3]));

    admission(&mut server, &mut peer, WrenchInput::OnceTorque, 1, 0);
    advance(&mut server, &mut peer, 1, true);
    close(motion(&server).1[2], 0.002);
    advance(&mut server, &mut peer, 19, true);
    close(motion(&server).1[2], 0.002);
    admission(&mut server, &mut peer, WrenchInput::PersistentTorque, 2, 0);
    advance(&mut server, &mut peer, 20, true);
    close(motion(&server).1[2], 0.122);
    admission(&mut server, &mut peer, WrenchInput::Clear, 0, 1);
    update_with_clock(&mut server, &peer, Instant::now() + Duration::from_secs(5));
    advance(&mut server, &mut peer, 20, true);
    close(motion(&server).1[2], 0.122);
    assert_eq!(motion(&server).0, [0.0; 3]);

    admission(&mut server, &mut peer, WrenchInput::OnceTorque, 1, 0);
    admission(&mut server, &mut peer, WrenchInput::PersistentTorque, 2, 0);
    drop_outputs(&mut server, &mut peer);
    server.remove_editable_model(model).unwrap();
    assert!(gz_sim_core::entity_by_id(server.simulation().world(), body).is_none());
    assert!(sample(&server).is_none());
    assert!(!gz_sim_scene::apply_link_wrench_active(server.simulation()));
    peer.assert_all_retired_in_phase("removal");
    reset_loaded(&mut server, &peer);
    assert_eq!(id(server.simulation(), "default::rig::body"), body);
    watch_outputs(&mut server, &mut peer, "removal-reset");
    advance(&mut server, &mut peer, 20, true);
    assert_eq!(motion(&server), ([0.0; 3], [0.0; 3]));
    drop_outputs(&mut server, &mut peer);
    peer.finish();
    let counters: Counters = server.counters();
    assert_eq!(counters.wrench_messages_rejected, 0);
    assert_eq!(counters.ground_truth_odometry_failures, 0);
    assert_eq!(counters.ground_truth_odometry_invalid_samples, 0);
    server.shutdown();
    assert!(matches!(server.update(), Err(Error::WorldClosed)));
}

#[test]
fn invalid_clock_wire_receipt_stays_latched_across_fences_and_completion() {
    use gz_sim_proto::msgs::{Clock, Time};
    use std::panic::{AssertUnwindSafe, catch_unwind};
    let network = Network::new();
    let options = network.options();
    let key = options.topic_key("/wire/clock-guard").unwrap();
    let route = Route::message::<Odometry>(
        options.topic_key("/wire/unused-output").unwrap(),
        "gz.msgs.Odometry",
        None,
        8192,
        |message| message.header.as_ref(),
    );
    let mut peer = Peer::new_unwatched(network.clients.clone(), vec![route]);
    peer.observe_clock(key.clone());
    let publisher = network.observer.declare_publisher(key).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while !publisher.matching_status().wait().unwrap().matching() {
        assert!(
            Instant::now() < deadline,
            "actual Clock guard subscriber matching"
        );
        std::thread::yield_now();
    }
    let clock = |sec, nsec| Clock {
        sim: Some(Time { sec, nsec }),
        real: Some(Time { sec: 0, nsec: 0 }),
        system: Some(Time { sec: 0, nsec: 0 }),
        ..Default::default()
    };
    publisher
        .put(clock(0, 1_000_000).encode_to_vec())
        .attachment("gz.msgs.Clock")
        .wait()
        .unwrap();
    peer.wait_clock(Duration::from_millis(1));
    let cursor = peer.clock_revision();
    assert!(!peer.clock_observed_after(Duration::from_millis(1), cursor));
    assert_clock_boundary(&peer, cursor);
    assert!(
        catch_unwind(AssertUnwindSafe(|| assert_clock_boundary(
            &peer,
            cursor + 1
        )))
        .is_err()
    );
    // Equal paused stamps require a genuinely later callback, not cached time.
    publisher
        .put(clock(0, 1_000_000).encode_to_vec())
        .attachment("gz.msgs.Clock")
        .wait()
        .unwrap();
    peer.wait_clock_after_until(
        Duration::from_millis(1),
        cursor,
        Instant::now() + Duration::from_secs(5),
    );
    assert!(peer.clock_observed_after(Duration::from_millis(1), cursor));
    assert_eq!(peer.clock_revision(), cursor + 1);
    assert_clock_boundary(&peer, cursor + 1);
    let expired = Instant::now()
        .checked_sub(Duration::from_millis(1))
        .unwrap();
    // Even known fresh data cannot satisfy an already expired caller phase.
    assert!(
        catch_unwind(AssertUnwindSafe(|| peer.wait_clock_after_until(
            Duration::from_millis(1),
            cursor,
            expired
        )))
        .is_err()
    );
    assert_eq!(peer.clock_revision(), cursor + 1);
    peer.watch(0);
    peer.start_recording(0);
    assert!(
        catch_unwind(AssertUnwindSafe(|| peer.drain_until(
            0,
            0,
            expired,
            "expired-empty-FIFO-control"
        )))
        .is_err()
    );
    // Deadline refusal leaves both mutexes usable and does not consume data.
    peer.drain(0, 0);
    peer.unwatch(0);
    // A real later callback exceeds the original signed-nanosecond bound.
    publisher
        .put(clock(i64::MAX, 0).encode_to_vec())
        .attachment("gz.msgs.Clock")
        .wait()
        .unwrap();
    assert!(
        catch_unwind(AssertUnwindSafe(
            || peer.wait_clock(Duration::from_millis(2))
        ))
        .is_err()
    );
    // The old valid stamp cannot satisfy another fence after that failure.
    assert!(
        catch_unwind(AssertUnwindSafe(
            || peer.wait_clock(Duration::from_millis(1))
        ))
        .is_err()
    );
    assert!(catch_unwind(AssertUnwindSafe(|| peer.clock_revision())).is_err());
    assert!(
        catch_unwind(AssertUnwindSafe(
            || peer.clock_observed_after(Duration::from_millis(1), cursor)
        ))
        .is_err()
    );
    assert!(
        catch_unwind(AssertUnwindSafe(|| peer.wait_clock_after_until(
            Duration::from_millis(1),
            cursor,
            Instant::now() + Duration::from_secs(5)
        )))
        .is_err()
    );
    assert!(catch_unwind(AssertUnwindSafe(|| peer.finish())).is_err());
}
