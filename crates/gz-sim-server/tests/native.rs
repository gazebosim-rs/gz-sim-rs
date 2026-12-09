// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real wire controls and light pose groups; no C++ client or SDK requirement.
use gz_sim_core::{EntityId, entity_by_id};
use gz_sim_proto::{
    msgs::{Boolean, Clock, PoseV, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{EntityKind, LocalName, PhysicsEngine, load_world_with_engine};
use gz_sim_server::{Server, ServerOptions};
use sdformat::NoResources;
use std::{
    collections::{BTreeMap, BTreeSet},
    net::{SocketAddr, TcpListener},
    num::NonZeroUsize,
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;
type Subscriber =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;

struct Network {
    clients: zenoh::Config,
    router: zenoh::Session,
    address: SocketAddr,
}
impl Network {
    fn new() -> Self {
        let scouting =
            serde_json::json!({"multicast":{"enabled":false},"gossip":{"enabled":false}});
        let config = serde_json::json!({"mode":"router","listen":{"endpoints":["tcp/127.0.0.1:0"]},"scouting":scouting});
        let router = zenoh::open(zenoh::Config::from_json5(&config.to_string()).unwrap())
            .wait()
            .unwrap();
        let locators = router.info().locators().wait();
        let [locator] = locators.as_slice() else {
            panic!("expected one loopback TCP listener, got {locators:?}");
        };
        let endpoint = locator.to_string();
        let address: SocketAddr = endpoint.strip_prefix("tcp/").unwrap().parse().unwrap();
        assert!(address.ip().is_loopback() && address.port() != 0);
        let client = serde_json::json!({
            "mode":"client","listen":{"endpoints":[]},
            "connect":{"endpoints":[endpoint],"timeout_ms":2000},"scouting":scouting,
            "transport":{"shared_memory":{"enabled":false}}
        });
        let clients = zenoh::Config::from_json5(&client.to_string()).unwrap();
        Self {
            clients,
            router,
            address,
        }
    }
    fn server(&self, simulation: gz_sim_core::Simulation, config: &ServerOptions) -> Server {
        Server::with_zenoh_config(
            simulation,
            "default",
            config.clone(),
            self.clients.clone(),
            NonZeroUsize::new(4).unwrap(),
        )
        .unwrap()
    }
}

// D28 uses an exclusive loopback TCP listener with multicast discovery disabled.
#[test]
fn the_router_owns_its_bound_tcp_port_until_shutdown() {
    fn listener(address: SocketAddr) -> std::io::Result<TcpListener> {
        let socket = socket2::Socket::new(socket2::Domain::IPV4, socket2::Type::STREAM, None)?;
        // Permit normal TCP TIME_WAIT after close, without SO_REUSEPORT.
        socket.set_reuse_address(true)?;
        socket.bind(&address.into())?;
        socket.listen(128)?;
        Ok(socket.into())
    }
    let occupied = listener("127.0.0.1:0".parse().unwrap()).unwrap();
    let network = Network::new();
    let address = network.address;
    assert_ne!(address, occupied.local_addr().unwrap());
    assert_eq!(
        listener(address).unwrap_err().kind(),
        std::io::ErrorKind::AddrInUse
    );
    let config = ServerOptions {
        partition: format!("reserved-tcp-{}", std::process::id()),
        ..ServerOptions::default()
    };
    let simulation = gz_sim_core::Simulation::new(Duration::from_millis(1)).unwrap();
    let mut server = network.server(simulation, &config);
    server.update().unwrap();
    assert_eq!(
        listener(address).unwrap_err().kind(),
        std::io::ErrorKind::AddrInUse
    );
    server.shutdown();
    drop(server);
    assert_eq!(
        listener(address).unwrap_err().kind(),
        std::io::ErrorKind::AddrInUse
    );
    network.router.close().wait().unwrap();
    drop(network);
    let replacement = listener(address).unwrap();
    assert_eq!(replacement.local_addr().unwrap(), address);
}

fn control(
    server: &mut Server,
    observer: &zenoh::Session,
    options: &ServerOptions,
    value: WorldControl,
) {
    let querier = observer
        .declare_querier(options.topic_key("/world/default/control").unwrap())
        .timeout(Duration::from_secs(7))
        .wait()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(8);
    while !querier.matching_status().wait().unwrap().matching() {
        assert!(
            Instant::now() < deadline,
            "actual control Queryable matching deadline"
        );
        server.update().unwrap();
        thread::sleep(Duration::from_millis(1));
    }
    let replies = querier.get().payload(value.encode_to_vec()).wait().unwrap();
    loop {
        assert!(
            Instant::now() < deadline,
            "actual canonical control reply deadline"
        );
        server.update().unwrap();
        if let Some(reply) = replies.try_recv().unwrap() {
            let sample = reply.into_result().unwrap();
            let bytes = sample.payload().to_bytes();
            assert!(bytes.len() <= 1024);
            let value = Boolean::decode(bytes.as_ref()).unwrap();
            assert_eq!(value.encode_to_vec(), bytes.as_ref());
            assert!(value.data);
            return;
        }
        thread::sleep(Duration::from_millis(1));
    }
}
fn check_light_pose(frame: &PoseV, expected: &BTreeMap<String, u32>, twelve: bool) -> Duration {
    let header = frame.header.as_ref().unwrap();
    assert!(header.data.is_empty());
    let stamp = header.stamp.as_ref().unwrap();
    assert_eq!(stamp.sec, 0);
    assert!([0, 1_000_000].contains(&stamp.nsec));
    assert_eq!(frame.pose.len(), expected.len());
    let mut ids = BTreeSet::new();
    let mut names = BTreeMap::new();
    let mut light_seen = false;
    let reference = [
        3.44025611409198,
        -0.7556191885311716,
        4.483992419371312,
        0.09068129542746878,
        0.018271207596863924,
        0.05842711968717301,
        0.9939966485444552,
    ];
    for pose in &frame.pose {
        let visual = pose.name.ends_with("Visual");
        if visual {
            assert!(!light_seen, "visual group must precede light group");
        } else {
            light_seen = true;
        }
        assert!(pose.id != 0 && ids.insert(pose.id));
        assert!(names.insert(pose.name.clone(), pose.id).is_none());
        assert!(pose.header.is_none());
        let position = pose.position.as_ref().unwrap();
        let rotation = pose.orientation.as_ref().unwrap();
        assert!(position.header.is_none() && rotation.header.is_none());
        for (index, actual) in [
            position.x, position.y, position.z, rotation.x, rotation.y, rotation.z, rotation.w,
        ]
        .into_iter()
        .enumerate()
        {
            let target = if visual || !twelve {
                if index == 6 { 1.0 } else { 0.0 }
            } else {
                reference[index]
            };
            assert!(actual.is_finite());
            if visual || !twelve {
                assert_eq!(actual, target);
            } else {
                assert!(
                    (actual - target).abs() < 1e-12,
                    "actual retained light transform"
                );
            }
        }
    }
    assert_eq!(&names, expected);
    Duration::from_nanos(stamp.nsec.try_into().unwrap())
}
fn light_phase(
    server: &mut Server,
    clocks: &Subscriber,
    poses: &Subscriber,
    expected: &BTreeMap<String, u32>,
    twelve: bool,
    target: Duration,
) {
    let mut saw_clock = false;
    let mut saw_pose = false;
    let deadline = Instant::now() + Duration::from_secs(8);
    while !saw_clock || !saw_pose {
        assert!(
            Instant::now() < deadline,
            "actual clock and complete Light PoseV phase deadline"
        );
        server.update().unwrap();
        while let Some(sample) = clocks.try_recv().unwrap() {
            assert_eq!(
                sample.attachment().unwrap().to_bytes().as_ref(),
                b"gz.msgs.Clock"
            );
            let bytes = sample.payload().to_bytes();
            assert!(bytes.len() <= 1024);
            let value = Clock::decode(bytes.as_ref()).unwrap();
            assert_eq!(value.encode_to_vec(), bytes.as_ref());
            assert!(value.real.is_some() && value.system.is_some());
            let time = value.sim.unwrap();
            assert_eq!(time.sec, 0);
            assert!([0, 1_000_000].contains(&time.nsec));
            saw_clock |= Duration::from_nanos(time.nsec.try_into().unwrap()) == target;
        }
        while let Some(sample) = poses.try_recv().unwrap() {
            assert_eq!(
                sample.attachment().unwrap().to_bytes().as_ref(),
                b"gz.msgs.Pose_V"
            );
            let bytes = sample.payload().to_bytes();
            assert!(bytes.len() <= 1024 * 1024);
            let value = PoseV::decode(bytes.as_ref()).unwrap();
            assert_eq!(value.encode_to_vec(), bytes.as_ref());
            saw_pose |= check_light_pose(&value, expected, twelve) == target;
        }
        thread::sleep(Duration::from_millis(1));
    }
}
fn run_wire_light_poses(xml: &str, case: &str, engine: PhysicsEngine) {
    let network = Network::new();
    let options = ServerOptions {
        partition: format!("wire-light-{}-{engine:?}-{case}", std::process::id()),
        ..Default::default()
    };
    let mut simulation = load_world_with_engine(
        xml,
        "wire-light-poses.sdf",
        "default",
        Duration::from_millis(1),
        &NoResources,
        engine,
    )
    .unwrap();
    simulation.set_paused(true);
    let owned_ids = |simulation: &gz_sim_core::Simulation| {
        simulation
            .world()
            .iter_entities()
            .filter(|entity| {
                matches!(
                    entity.get::<EntityKind>(),
                    Some(EntityKind::Light | EntityKind::LightVisual)
                )
            })
            .map(|entity| {
                let id = entity.get::<EntityId>().unwrap().get();
                assert_eq!(entity_by_id(simulation.world(), id), Some(entity.id()));
                (
                    entity.get::<LocalName>().unwrap().0.clone(),
                    u32::try_from(id).unwrap(),
                )
            })
            .collect::<BTreeMap<_, _>>()
    };
    let expected = owned_ids(&simulation);
    let twelve = case == "twelve";
    let expected_names: BTreeSet<String> = if twelve {
        ["directional", "point", "spot"]
            .into_iter()
            .flat_map(|kind| {
                ["_on_", "_off_"].into_iter().flat_map(move |state| {
                    ["visible", "hidden"].into_iter().flat_map(move |visible| {
                        let name = format!("{kind}{state}{visible}");
                        [name.clone(), format!("{name}Visual")]
                    })
                })
            })
            .collect()
    } else if case == "empty" {
        BTreeSet::new()
    } else {
        ["sun".to_owned(), "sunVisual".to_owned()]
            .into_iter()
            .collect()
    };
    assert_eq!(
        expected.keys().cloned().collect::<BTreeSet<_>>(),
        expected_names
    );
    let mut server = network.server(simulation, &options);
    let observer = zenoh::open(network.clients.clone()).wait().unwrap();
    let clock_key = options.topic_key("/world/default/clock").unwrap();
    let pose_key = options.topic_key("/world/default/pose/info").unwrap();
    let clocks = observer
        .declare_subscriber(clock_key.clone())
        .wait()
        .unwrap();
    let poses = observer
        .declare_subscriber(pose_key.clone())
        .wait()
        .unwrap();
    let sender = server.zenoh_session();
    let clock_publisher = sender.declare_publisher(clock_key).wait().unwrap();
    let pose_publisher = sender.declare_publisher(pose_key).wait().unwrap();
    let deadline = Instant::now() + Duration::from_secs(8);
    while !clock_publisher.matching_status().wait().unwrap().matching()
        || !pose_publisher.matching_status().wait().unwrap().matching()
    {
        assert!(
            Instant::now() < deadline,
            "actual Light publication route matching deadline"
        );
        thread::yield_now();
    }
    drop((clock_publisher, pose_publisher));
    light_phase(
        &mut server,
        &clocks,
        &poses,
        &expected,
        twelve,
        Duration::ZERO,
    );
    control(
        &mut server,
        &observer,
        &options,
        WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        },
    );
    light_phase(
        &mut server,
        &clocks,
        &poses,
        &expected,
        twelve,
        Duration::from_millis(1),
    );
    control(
        &mut server,
        &observer,
        &options,
        WorldControl {
            pause: true,
            reset: Some(WorldReset {
                all: true,
                ..Default::default()
            }),
            ..Default::default()
        },
    );
    light_phase(
        &mut server,
        &clocks,
        &poses,
        &expected,
        twelve,
        Duration::ZERO,
    );
    assert_eq!(owned_ids(server.simulation()), expected);
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
    assert!(server.simulation().is_paused());
    assert_eq!(server.counters().controls_accepted, 2);
    assert!(server.counters().poses_queued >= 3);
    assert_eq!(server.counters().pose_failures, 0);
    assert_eq!(server.counters().invalid_pose_frames, 0);
    drop((clocks, poses));
    server.shutdown();
    observer.close().wait().unwrap();
}
#[test]
fn wire_client_observes_light_pose_groups_owned_ids_and_loaded_reset() {
    let xml = include_str!("../../gz-sim-scene/tests/fixtures/native_light_visuals.sdf");
    for engine in [PhysicsEngine::Tpe, PhysicsEngine::Rapier] {
        run_wire_light_poses(xml, "twelve", engine);
    }
    run_wire_light_poses(
        "<sdf version='1.12'><world name='default'/></sdf>",
        "empty",
        PhysicsEngine::Tpe,
    );
    run_wire_light_poses(
        "<sdf version='1.12'><world name='default'><light name='sun' type='directional'><light_on>false</light_on></light></world></sdf>",
        "sun-off",
        PhysicsEngine::Tpe,
    );
    run_wire_light_poses(
        "<sdf version='1.12'><world name='default'><light name='sun' type='directional'/></world></sdf>",
        "sun-default",
        PhysicsEngine::Tpe,
    );
}
