// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, UpdateInfo};
use gz_sim_proto::{
    msgs::{Boolean, Double, Imu, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{ImuPublication, PhysicsEngine, imu_rate, load_world_with_engine};
use gz_sim_server::Server;
use gz_sim_server::ServerOptions;
use sdformat::NoResources;
use std::{
    net::TcpListener,
    num::NonZeroUsize,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;

struct Peer {
    node: zenoh::Session,
    _subscriber: zenoh::pubsub::Subscriber<()>,
    frames: Arc<Mutex<(Vec<Imu>, Option<String>)>>,
}
impl Peer {
    fn new(config: zenoh::Config, server: &Server, delayed: bool) -> Self {
        let node = zenoh::open(config).wait().unwrap();
        let frames = Arc::new(Mutex::new((Vec::new(), None)));
        let observed = Arc::clone(&frames);
        let first = AtomicBool::new(true);
        let key = server.options().topic_key("/p2/imu").unwrap();
        let subscriber = node
            .declare_subscriber(key.clone())
            .callback(move |sample: zenoh::sample::Sample| {
                if delayed && first.swap(false, Ordering::AcqRel) {
                    // Retain the original explicit 100-ms slow-consumer control.
                    thread::sleep(Duration::from_millis(100));
                }
                let mut saved = observed.lock().unwrap();
                let result = (|| -> Result<Imu, String> {
                    if saved.0.len() >= 256 || sample.payload().len() > 8192 {
                        return Err("bounded IMU callback exceeded".into());
                    }
                    if sample
                        .attachment()
                        .is_none_or(|value| value.to_bytes().as_ref() != b"gz.msgs.IMU")
                    {
                        return Err("IMU attachment differs".into());
                    }
                    let bytes = sample.payload().to_bytes();
                    let frame = Imu::decode(bytes.as_ref()).map_err(|error| error.to_string())?;
                    if frame.encode_to_vec() != bytes.as_ref() {
                        return Err("noncanonical IMU bytes".into());
                    }
                    Ok(frame)
                })();
                match result {
                    Ok(frame) => saved.0.push(frame),
                    Err(error) => saved.1 = Some(error),
                }
            })
            .wait()
            .unwrap();
        let sender = server.zenoh_session();
        let publisher = sender.declare_publisher(key).wait().unwrap();
        let deadline = Instant::now() + Duration::from_secs(7);
        while !publisher.matching_status().wait().unwrap().matching() {
            assert!(
                Instant::now() < deadline,
                "actual IMU subscriber matching deadline"
            );
            thread::yield_now();
        }
        let peer = Self {
            node,
            _subscriber: subscriber,
            frames,
        };
        peer.metadata(server, deadline);
        peer
    }
    fn metadata(&self, server: &Server, deadline: Instant) {
        wire_peer::expect_discovery_until(
            &self.node,
            &server.options().topic_key("/p2/imu").unwrap(),
            "MP",
            "gz.msgs.IMU",
            true,
            deadline,
        );
        wire_peer::expect_discovery_until(
            &self.node,
            &server.options().topic_key("/p2/imu/set_rate").unwrap(),
            "SS",
            "gz.msgs.Double&gz.msgs.Empty",
            true,
            deadline,
        );
    }
    fn snapshot(&self) -> Vec<Imu> {
        let saved = self.frames.lock().unwrap();
        assert!(saved.1.is_none(), "wire IMU callback: {:?}", saved.1);
        saved.0.clone()
    }
    fn arm(&self, _server: &mut Server) {
        let mut saved = self.frames.lock().unwrap();
        assert!(saved.1.is_none(), "wire IMU callback: {:?}", saved.1);
        saved.0.clear();
    }
    fn samples(&self, server: &mut Server, count: usize) -> Vec<Imu> {
        let deadline = Instant::now() + Duration::from_secs(8);
        loop {
            let frames = self.snapshot();
            assert!(frames.len() <= count, "unexpected extra wire IMU frame");
            if frames.len() == count {
                return frames;
            }
            assert!(Instant::now() < deadline, "wire IMU frames missing");
            server.update().unwrap();
            thread::yield_now();
        }
    }
    fn rate(&self, server: &mut Server, id: u64, value: f64, expected: f64) {
        let counters = server.counters();
        let before =
            counters.imu_rates_applied + counters.imu_rates_ignored + counters.imu_rates_rejected;
        let querier = self
            .node
            .declare_querier(server.options().topic_key("/p2/imu/set_rate").unwrap())
            .timeout(Duration::from_secs(7))
            .wait()
            .unwrap();
        let matching = Instant::now() + Duration::from_secs(7);
        while !querier.matching_status().wait().unwrap().matching() {
            assert!(
                Instant::now() < matching,
                "actual rate Queryable matching deadline"
            );
            thread::yield_now();
        }
        let _request = querier
            .get()
            .payload(
                Double {
                    data: value,
                    ..Default::default()
                }
                .encode_to_vec(),
            )
            .wait()
            .unwrap();
        let deadline = Instant::now() + Duration::from_secs(8);
        loop {
            let c = server.counters();
            if c.imu_rates_applied + c.imu_rates_ignored + c.imu_rates_rejected > before {
                break;
            }
            assert!(Instant::now() < deadline, "wire rate request not consumed");
            server.update().unwrap();
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(imu_rate(server.simulation(), id).unwrap().rate_hz, expected);
    }
}

fn control(
    server: &mut Server,
    node: &Arc<zenoh::Session>,
    partition: &str,
    message: WorldControl,
) {
    let epoch = server.simulation().world().resource::<UpdateInfo>().epoch;
    let resetting = message.reset.is_some();
    let client = Arc::clone(node);
    let partition = partition.to_owned();
    let request = thread::spawn(move || -> Result<(Vec<u8>, bool), String> {
        let key = format!("@/{}@/world/default/control", partition);
        // Native419 ReqHandler retains Querier interest across cold starts.
        // Establish actual matching before the single request, never retry it.
        let ready_by = Instant::now() + Duration::from_secs(7);
        let querier = client
            .declare_querier(key)
            .timeout(Duration::from_secs(7))
            .wait()
            .map_err(|error| error.to_string())?;
        while !querier
            .matching_status()
            .wait()
            .map_err(|error| error.to_string())?
            .matching()
        {
            if Instant::now() >= ready_by {
                return Err("world control Queryable did not become ready".into());
            }
            thread::yield_now();
        }
        let replies = querier
            .get()
            .payload(message.encode_to_vec())
            .wait()
            .map_err(|error| error.to_string())?;
        let reply = replies.recv().map_err(|error| error.to_string())?;
        match reply.result() {
            Ok(sample) => Ok((sample.payload().to_bytes().into_owned(), true)),
            Err(_) => Ok((Vec::new(), false)),
        }
    });
    let deadline = Instant::now() + Duration::from_secs(8);
    while !request.is_finished()
        || server.pending_steps() > 0
        || (resetting && server.simulation().world().resource::<UpdateInfo>().epoch == epoch)
    {
        assert!(Instant::now() < deadline, "rate test control timed out");
        server.update().unwrap();
        // Pacing stays outside simulation work; it does not establish delivery.
        thread::sleep(Duration::from_millis(1));
    }
    let (bytes, success) = request.join().unwrap().unwrap();
    assert!(success && Boolean::decode(bytes.as_slice()).unwrap().data);
    assert!(server.simulation().is_paused());
}
fn step(server: &mut Server, node: &Arc<zenoh::Session>, partition: &str, count: u32) {
    let before = server.simulation().elapsed();
    control(
        server,
        node,
        partition,
        WorldControl {
            pause: true,
            multi_step: count,
            ..Default::default()
        },
    );
    assert_eq!(
        server.simulation().elapsed(),
        before + Duration::from_millis(u64::from(count))
    );
}
fn reset(server: &mut Server, node: &Arc<zenoh::Session>, partition: &str, all: bool) {
    control(
        server,
        node,
        partition,
        WorldControl {
            pause: true,
            reset: Some(WorldReset {
                all,
                time_only: !all,
                ..Default::default()
            }),
            ..Default::default()
        },
    );
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
}
fn check_frames(frames: &[Imu], times: &serde_json::Value, sequence: usize, engine: PhysicsEngine) {
    let times: Vec<_> = times
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_u64().unwrap())
        .collect();
    assert_eq!(frames.len(), times.len());
    for (index, (frame, stamp)) in frames.iter().zip(times).enumerate() {
        let header = frame.header.as_ref().unwrap();
        let time = header.stamp.as_ref().unwrap();
        assert_eq!(time.sec as u64 * 1_000_000_000 + time.nsec as u64, stamp);
        assert_eq!(
            header
                .data
                .iter()
                .find(|item| item.key == "seq")
                .unwrap()
                .value,
            [(sequence + index).to_string()]
        );
        let rotation = frame.orientation.as_ref().unwrap();
        assert_eq!(
            [rotation.x, rotation.y, rotation.z, rotation.w],
            [0.0, 0.0, 0.0, 1.0]
        );
        let angular = frame.angular_velocity.as_ref().unwrap();
        assert_eq!([angular.x, angular.y, angular.z], [0.0; 3]);
        let linear = frame.linear_acceleration.as_ref().unwrap();
        let expected = if engine == PhysicsEngine::Tpe {
            9.81
        } else {
            0.0
        };
        assert!(
            linear.x.abs() < 1e-9 && linear.y.abs() < 1e-9 && (linear.z - expected).abs() < 1e-9
        );
        for covariance in [
            &frame.orientation_covariance,
            &frame.angular_velocity_covariance,
            &frame.linear_acceleration_covariance,
        ] {
            assert_eq!(covariance.as_ref().unwrap().data, [0.0; 9]);
        }
    }
}

#[test]
fn actual_wire_outputless_rate_controls_preserve_phase_and_both_reset_cadences() {
    let reference: serde_json::Value =
        serde_json::from_str(include_str!("fixtures/runtime_imu_rate_reset.json")).unwrap();
    for (engine, delayed) in [
        (PhysicsEngine::Tpe, false),
        (PhysicsEngine::Rapier, false),
        (PhysicsEngine::Tpe, true),
    ] {
        let config = ServerOptions {
            partition: format!("wire-rate-{}-{engine:?}-{delayed}", std::process::id()),
            ..ServerOptions::default()
        };
        let simulation = load_world_with_engine(
            include_str!("../../gz-sim-scene/tests/fixtures/headless_imu.sdf"),
            "rate.sdf",
            "default",
            Duration::from_millis(1),
            &NoResources,
            engine,
        )
        .unwrap();
        let id = simulation
            .world()
            .iter_entities()
            .find(|e| e.contains::<ImuPublication>())
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        let directory = tempfile::tempdir().unwrap();
        let reservation = TcpListener::bind("127.0.0.1:0").unwrap();
        let endpoint = format!("tcp/{}", reservation.local_addr().unwrap());
        let scouting =
            serde_json::json!({"multicast":{"enabled":false},"gossip":{"enabled":false}});
        let server_value = serde_json::json!({"mode":"peer","listen":{"endpoints":[endpoint]},"connect":{"endpoints":[]},"scouting":scouting});
        let client_value = serde_json::json!({"mode":"peer","listen":{"endpoints":[]},"connect":{"endpoints":[endpoint],"timeout_ms":2000},"scouting":scouting,"transport":{"shared_memory":{"enabled":false}}});
        let native_config = directory.path().join("native.json");
        std::fs::write(&native_config, serde_json::to_vec(&client_value).unwrap()).unwrap();
        let server_config_path = directory.path().join("server.json");
        std::fs::write(
            &server_config_path,
            serde_json::to_vec(&server_value).unwrap(),
        )
        .unwrap();
        let server_config = zenoh::Config::from_file(&server_config_path).unwrap();
        let client_config = zenoh::Config::from_file(&native_config).unwrap();
        drop(reservation);
        let mut server = Server::with_zenoh_config(
            simulation,
            "default",
            config.clone(),
            server_config,
            NonZeroUsize::new(4).unwrap(),
        )
        .unwrap();
        let peer = Peer::new(client_config.clone(), &server, delayed);
        let node = Arc::new(zenoh::open(client_config).wait().unwrap());
        // Prove actual IMU delivery before resetting the still-live publication lease.
        let mut connected = false;
        for _ in 0..100 {
            peer.arm(&mut server);
            step(&mut server, &node, &config.partition, 1);
            let latest = peer
                .snapshot()
                .into_iter()
                .map(|frame| {
                    let stamp = frame.header.unwrap().stamp.unwrap();
                    stamp.sec as u64 * 1_000_000_000 + stamp.nsec as u64
                })
                .max();
            if latest == Some(server.simulation().elapsed().as_nanos() as u64) {
                connected = true;
                break;
            }
        }
        assert!(connected, "native IMU connection not established");
        for case in reference["observations"].as_array().unwrap() {
            reset(&mut server, &node, &config.partition, true);
            peer.metadata(&server, Instant::now() + Duration::from_secs(7));
            peer.arm(&mut server);
            step(&mut server, &node, &config.partition, 10);
            check_frames(
                &peer.samples(&mut server, 10),
                &case["phases"][0],
                0,
                engine,
            );
            peer.rate(&mut server, id, 200.0, 200.0);
            peer.arm(&mut server);
            step(&mut server, &node, &config.partition, 20);
            check_frames(
                &peer.samples(&mut server, 4),
                &case["phases"][1],
                10,
                engine,
            );
            peer.rate(&mut server, id, 0.0, 200.0);
            reset(&mut server, &node, &config.partition, case["mode"] == "all");
            peer.metadata(&server, Instant::now() + Duration::from_secs(7));
            assert_eq!(imu_rate(server.simulation(), id).unwrap().rate_hz, 1000.0);
            peer.arm(&mut server);
            // Native's chunk30 contains one reset iteration, then29 advancing steps.
            step(&mut server, &node, &config.partition, 29);
            check_frames(
                &peer.samples(&mut server, 29),
                &case["phases"][2],
                0,
                engine,
            );
            peer.rate(&mut server, id, 500.0, 500.0);
            peer.arm(&mut server);
            step(&mut server, &node, &config.partition, 10);
            check_frames(
                &peer.samples(&mut server, 5),
                &case["phases"][3],
                29,
                engine,
            );
        }
        assert_eq!(server.counters().imu_rates_applied, 4);
        assert_eq!(server.counters().imu_rates_ignored, 2);
        assert_eq!(server.counters().imu_rates_rejected, 0);
        server.shutdown();
        let retired_by = Instant::now() + Duration::from_secs(5);
        wire_peer::expect_discovery_until(
            &node,
            &config.topic_key("/p2/imu").unwrap(),
            "MP",
            "gz.msgs.IMU",
            false,
            retired_by,
        );
        wire_peer::expect_discovery_until(
            &node,
            &config.topic_key("/p2/imu/set_rate").unwrap(),
            "SS",
            "gz.msgs.Double&gz.msgs.Empty",
            false,
            retired_by,
        );
        drop(peer);
    }
}
