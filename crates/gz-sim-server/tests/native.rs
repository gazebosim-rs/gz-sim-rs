// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_scene::{Name, PhysicsEngine, WorldPose, load_world_with_engine};
use gz_sim_server::Server;
use gz_sim_server::ServerOptions;
use sdformat::NoResources;
use std::{
    net::{SocketAddr, TcpListener},
    num::NonZeroUsize,
    path::Path,
    process::{Child, Command, Stdio},
    sync::OnceLock,
    thread,
    time::{Duration, Instant},
};

use zenoh::Wait;

#[path = "../../../tests/support/zenoh_peer.rs"]
mod zenoh_peer;

struct Network {
    directory: tempfile::TempDir,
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
        let directory = tempfile::tempdir().unwrap();
        std::fs::write(
            directory.path().join("client.json"),
            serde_json::to_vec(&client).unwrap(),
        )
        .unwrap();
        Self {
            directory,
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
    fn configure_native<'a>(
        &self,
        command: &'a mut Command,
        config: &ServerOptions,
    ) -> &'a mut Command {
        native_peer().configure_runtime(command);
        command
            .env("GZ_PARTITION", &config.partition)
            .env("GZ_IP", "127.0.0.1")
            .env("GZ_TRANSPORT_IMPLEMENTATION", "zenoh")
            .env("GZ_TRANSPORT_TOPIC_STATISTICS", "0")
            .env("ZENOH_CONFIG", self.directory.path().join("client.json"))
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_DISCOVERY_MSG_PORT")
            .env_remove("GZ_DISCOVERY_SRV_PORT")
            .env_remove("GZ_DISCOVERY_MULTICAST_IP")
            .env_remove("GZ_TRANSPORT_USERNAME")
            .env_remove("GZ_TRANSPORT_PASSWORD")
            .env_remove("GZ_RELAY")
            .env_remove("LD_PRELOAD")
            .env_remove("LD_AUDIT")
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
    }
}

fn native_peer() -> &'static zenoh_peer::NativePeer {
    static PEER: OnceLock<zenoh_peer::NativePeer> = OnceLock::new();
    PEER.get_or_init(|| {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        zenoh_peer::NativePeer::build(&root, "clock")
    })
}

struct Peer(Child);
impl Drop for Peer {
    fn drop(&mut self) {
        if self.0.try_wait().unwrap().is_none() {
            let _ = self.0.kill();
            let _ = self.0.wait();
        }
    }
}

fn run_native_root_clock_cases() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        let network = Network::new();
        let config = ServerOptions {
            partition: format!("native-root-{}-{engine:?}", std::process::id()),
            ..ServerOptions::default()
        };
        let simulation = load_world_with_engine(
            include_str!("../../gz-sim-scene/tests/fixtures/fall.sdf"),
            "fall.sdf",
            "default",
            Duration::from_millis(1),
            &NoResources,
            engine,
        )
        .unwrap();
        let mut server = network.server(simulation, &config);
        assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
        let mut command = Command::new(&native_peer().binary);
        command.arg("--root-clock");
        let mut peer = Peer(
            network
                .configure_native(&mut command, &config)
                .spawn()
                .unwrap(),
        );
        let deadline = Instant::now() + Duration::from_secs(45);
        let status = loop {
            if let Some(status) = peer.0.try_wait().unwrap() {
                break status;
            }
            assert!(
                Instant::now() < deadline,
                "native root clock client timed out"
            );
            server.update().unwrap();
            // Pacing is outside stepping; matching messages establish readiness.
            thread::sleep(Duration::from_millis(1));
        };
        use std::io::Read;
        let mut stdout = String::new();
        let mut stderr = String::new();
        peer.0
            .stdout
            .take()
            .unwrap()
            .read_to_string(&mut stdout)
            .unwrap();
        peer.0
            .stderr
            .take()
            .unwrap()
            .read_to_string(&mut stderr)
            .unwrap();
        assert!(
            status.success(),
            "status={status} stdout={stdout} stderr={stderr}"
        );
        assert_eq!(stdout, "PASS native root clock pairs=3 final=2000000\n");
        assert!(stderr.is_empty(), "{stderr}");
        assert_eq!(server.simulation().elapsed(), Duration::from_millis(2));
        assert!(server.simulation().is_paused());
        assert!(server.counters().root_clocks_queued >= 3);
        assert_eq!(server.counters().root_clock_failures, 0);
        assert_eq!(server.counters().clock_failures, 0);
    }
}

#[test]
fn cpp_client_controls_a_real_sdf_world_and_observes_exact_clock_time() {
    {
        let engine = PhysicsEngine::Rapier;
        run_native_world(false, None, false, false, false, engine);
        run_native_world(true, None, false, false, false, engine);
        run_native_world(
            true,
            Some("robot ~imu//@:= sensor"),
            false,
            false,
            false,
            engine,
        );
        run_native_world(false, None, true, false, false, engine);
        run_native_world(true, None, false, true, false, engine);
        run_native_world(true, None, false, false, true, engine);
    }
    run_native_world(true, None, false, false, true, PhysicsEngine::Tpe);
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        for noisy in [false, true] {
            run_native_schedule_world(engine, noisy);
            run_native_schedule_case(engine, noisy, false);
        }
    }
    run_native_root_clock_cases();
}

fn run_native_world(
    with_imu: bool,
    topic: Option<&str>,
    remove: bool,
    shared_imu: bool,
    reset: bool,
    engine: PhysicsEngine,
) {
    let network = Network::new();
    let config = ServerOptions {
        partition: format!("native-sim-{}", std::process::id()),
        namespace: if shared_imu {
            "/robot".into()
        } else {
            String::new()
        },
        ..ServerOptions::default()
    };
    let mut xml = include_str!("../../gz-sim-scene/tests/fixtures/fall.sdf").to_owned();
    if let Some(topic) = topic {
        xml = xml.replace(
            "<always_on>true</always_on>",
            &format!("<topic>{topic}</topic><frame_id>sensor_frame</frame_id><gz_frame_id>ignored</gz_frame_id>"),
        );
    }
    if shared_imu {
        xml = xml
            .replace("<always_on>true</always_on>", "<always_on>true</always_on><topic>shared</topic><frame_id>first</frame_id>")
            .replace("</sensor>", "</sensor><sensor name='imu2' type='imu'><always_on>true</always_on><update_rate>1000</update_rate><topic>/robot/shared</topic><frame_id>second</frame_id></sensor>");
    }
    let simulation = load_world_with_engine(
        &xml,
        "fall.sdf",
        "default",
        Duration::from_millis(1),
        &NoResources,
        engine,
    )
    .unwrap();
    let mut server = network.server(simulation, &config);
    if !with_imu {
        // Preserve the original unobserved-acquisition counter workload.
        server.set_interest_policy(gz_sim_server::InterestPolicy::Always);
    }

    let mut command = Command::new(&native_peer().binary);
    if reset {
        command.arg(if engine == PhysicsEngine::Tpe {
            "--tpe-reset"
        } else {
            "--reset"
        });
    } else if shared_imu {
        command.arg("--shared");
    } else if with_imu {
        command.arg("--imu");
        if let Some(topic) = topic {
            command.arg(topic).arg("sensor_frame");
        }
    } else if remove {
        command.arg("--remove");
    }
    let mut peer = Peer(
        network
            .configure_native(&mut command, &config)
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + Duration::from_secs(20);
    let status = loop {
        if let Some(status) = peer.0.try_wait().unwrap() {
            break status;
        }
        assert!(Instant::now() < deadline, "native client timed out");
        server.prepare_io().unwrap();
        // All IMUs in this case share one endpoint. The peer requires sequence
        // zero on the first step, including after the removed sensor is restored.
        // Wait at time zero for the same registration used by acquisition.
        if with_imu
            && server.simulation().elapsed().is_zero()
            && !server.has_imu_subscriber().unwrap()
        {
            thread::sleep(Duration::from_millis(1));
            continue;
        }
        server.tick().unwrap();
        // Host pacing is outside the physics step and does not establish readiness.
        thread::sleep(Duration::from_millis(1));
    };
    use std::io::Read;
    let mut stdout = String::new();
    let mut stderr = String::new();
    peer.0
        .stdout
        .take()
        .unwrap()
        .read_to_string(&mut stdout)
        .unwrap();
    peer.0
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut stderr)
        .unwrap();
    assert!(
        status.success(),
        "engine={engine:?} imu={with_imu} topic={topic:?} shared={shared_imu} reset={reset} status={status} stdout={stdout} stderr={stderr}"
    );
    assert!(stdout.starts_with("PASS native clock/control"));
    assert!(stdout.contains("poses=4"));
    assert!(server.counters().poses_queued > 0);
    assert_eq!(server.counters().pose_failures, 0);
    assert_eq!(server.counters().invalid_pose_frames, 0);
    assert!(stderr.is_empty(), "{stderr}");
    let final_steps: u64 = stdout
        .split_whitespace()
        .find_map(|word| word.strip_prefix("final="))
        .unwrap()
        .parse()
        .unwrap();
    if reset {
        assert_eq!(final_steps, 1);
    } else if with_imu {
        assert!(final_steps >= 4);
    } else {
        assert_eq!(final_steps, 3);
    }
    assert_eq!(
        server.simulation().elapsed(),
        Duration::from_millis(final_steps)
    );
    assert!(server.simulation().is_paused());
    let body = server.simulation().world().iter_entities().find(|entity| {
        entity
            .get::<Name>()
            .is_some_and(|name| name.0 == "default::ball::body")
    });
    if remove {
        assert!(body.is_none());
        assert!(stdout.contains("removed=1"));
        assert_eq!(server.counters().removals_queued, 3);
        assert_eq!(server.counters().removals_failed, 2);
        assert_eq!(server.counters().removals_completed, 1);
    } else if engine == PhysicsEngine::Tpe {
        assert_eq!(
            body.unwrap().get::<WorldPose>().unwrap().translation[2],
            5.0
        );
    } else {
        assert!(body.unwrap().get::<WorldPose>().unwrap().translation[2] < 5.0);
    }
    let warmup: u64 = stdout
        .split_whitespace()
        .find_map(|word| word.strip_prefix("baseline="))
        .unwrap()
        .parse()
        .unwrap();
    let reconnect: u64 = stdout
        .split_whitespace()
        .find_map(|word| word.strip_prefix("reconnect="))
        .unwrap()
        .parse()
        .unwrap();
    if reset {
        assert!(stdout.contains("reset=1"));
        assert!((1..=100).contains(&reconnect));
        assert_eq!(
            server
                .simulation()
                .world()
                .resource::<gz_sim_core::UpdateInfo>()
                .epoch,
            2
        );
        assert_eq!(server.counters().controls_accepted, warmup + reconnect + 4);
        assert_eq!(server.counters().removals_queued, 3);
        assert_eq!(server.counters().removals_failed, 2);
        assert_eq!(server.counters().removals_completed, 1);
    } else {
        assert_eq!(server.counters().controls_accepted, final_steps - 2);
    }
    assert_eq!(server.counters().controls_rejected, 1);
    assert_eq!(
        server.counters().imus_queued,
        if reset {
            warmup + reconnect + 4
        } else {
            final_steps * if shared_imu { 2 } else { 1 }
        }
    );
    if shared_imu {
        assert!(stdout.contains("shared=1"));
    }
    assert_eq!(server.counters().imu_failures, 0);
    server.shutdown();
}

fn run_native_schedule_world(engine: PhysicsEngine, noisy: bool) {
    run_native_schedule_case(engine, noisy, true);
}

fn run_native_schedule_case(engine: PhysicsEngine, noisy: bool, orientation: bool) {
    let network = Network::new();
    let config = ServerOptions {
        partition: format!("native-schedule-{}", std::process::id()),
        ..ServerOptions::default()
    };
    let mut xml = include_str!("../../gz-sim-scene/tests/fixtures/fall.sdf").replace(
        "<update_rate>1000</update_rate>",
        "<update_rate>10</update_rate>",
    );
    if noisy {
        xml = xml.replace("</sensor>", "<imu><angular_velocity><x><noise type='gaussian'><mean>0.25</mean></noise></x><y><noise type='gaussian_quantized'><mean>-2.25</mean><precision>0.5</precision></noise></y><z><noise type='gaussian'><stddev>0.1</stddev></noise></z></angular_velocity></imu></sensor>");
    }
    if !orientation {
        xml = if noisy {
            xml.replace(
                "</imu>",
                "<enable_orientation>false</enable_orientation></imu>",
            )
        } else {
            xml.replace(
                "</sensor>",
                "<imu><enable_orientation>false</enable_orientation></imu></sensor>",
            )
        };
    }
    let simulation = load_world_with_engine(
        &xml,
        "schedule.sdf",
        "default",
        Duration::from_millis(1),
        &NoResources,
        engine,
    )
    .unwrap();
    let mut server = network.server(simulation, &config);

    let mut command = Command::new(&native_peer().binary);
    command.arg(match (engine == PhysicsEngine::Tpe, noisy, orientation) {
        (true, true, false) => "--tpe-disabled-noisy-schedule",
        (false, true, false) => "--disabled-noisy-schedule",
        (true, false, false) => "--tpe-disabled-schedule",
        (false, false, false) => "--disabled-schedule",
        (true, true, true) => "--tpe-noisy-schedule",
        (false, true, true) => "--noisy-schedule",
        (true, false, true) => "--tpe-schedule",
        (false, false, true) => "--schedule",
    });
    let mut peer = Peer(
        network
            .configure_native(&mut command, &config)
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + Duration::from_secs(20);
    let status = loop {
        if let Some(status) = peer.0.try_wait().unwrap() {
            break status;
        }
        assert!(
            Instant::now() < deadline,
            "native schedule client timed out"
        );
        server.update().unwrap();
        thread::sleep(Duration::from_millis(1));
    };
    use std::io::Read;
    let mut stdout = String::new();
    let mut stderr = String::new();
    peer.0
        .stdout
        .take()
        .unwrap()
        .read_to_string(&mut stdout)
        .unwrap();
    peer.0
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut stderr)
        .unwrap();
    assert!(
        status.success(),
        "{engine:?} status={status} stdout={stdout} stderr={stderr}"
    );
    assert!(stderr.is_empty(), "{stderr}");
    assert!(stdout.starts_with(if noisy {
        "PASS native noisy schedule"
    } else {
        "PASS native schedule"
    }));
    let warmup: u64 = stdout
        .split_whitespace()
        .find_map(|word| word.strip_prefix("warmup="))
        .unwrap()
        .parse()
        .unwrap();
    assert!((1..=20).contains(&warmup));
    assert_eq!(server.simulation().elapsed(), Duration::from_millis(1));
    assert!(server.simulation().is_paused());
    assert_eq!(
        server
            .simulation()
            .world()
            .resource::<gz_sim_core::UpdateInfo>()
            .epoch,
        2
    );
    assert_eq!(server.counters().controls_accepted, warmup + 6);
    assert_eq!(server.counters().controls_rejected, 0);
    assert_eq!(server.counters().imus_queued, warmup + 4);
    assert_eq!(server.counters().imu_failures, 0);
    assert_eq!(server.counters().invalid_imu_samples, 0);
    server.shutdown();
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

fn run_native_light_poses(xml: &str, case: &str, engine: PhysicsEngine) {
    use gz_sim_core::{EntityId, entity_by_id};
    use gz_sim_proto::prost::Message;
    use gz_sim_scene::{EntityKind, LocalName};
    use std::collections::BTreeMap;
    use std::io::Read;
    let network = Network::new();
    let config = ServerOptions {
        partition: format!("native-light-{}-{engine:?}-{case}", std::process::id()),
        ..ServerOptions::default()
    };
    let simulation = load_world_with_engine(
        xml,
        "native-light-poses.sdf",
        "default",
        Duration::from_millis(1),
        &NoResources,
        engine,
    )
    .unwrap();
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
    assert_eq!(
        expected.len(),
        match case {
            "twelve" => 24,
            "empty" => 0,
            _ => 2,
        }
    );
    let output = native_peer()
        .binary
        .parent()
        .unwrap()
        .join("light-pose-peer");
    std::fs::create_dir_all(&output).unwrap();
    let output = tempfile::Builder::new()
        .prefix(&format!("{case}-{engine:?}-"))
        .tempdir_in(output)
        .unwrap()
        .keep();
    std::fs::write(
        output.join("expected-ids.json"),
        serde_json::to_vec_pretty(&expected).unwrap(),
    )
    .unwrap();
    let mut server = network.server(simulation, &config);
    let mut command = Command::new(&native_peer().binary);
    command.args(["--light-poses", case]).arg(&output);
    let mut peer = Peer(
        network
            .configure_native(&mut command, &config)
            .spawn()
            .unwrap(),
    );
    let deadline = Instant::now() + Duration::from_secs(20);
    let status = loop {
        if let Some(status) = peer.0.try_wait().unwrap() {
            break status;
        }
        assert!(
            Instant::now() < deadline,
            "native Light pose client timed out: {}",
            output.display()
        );
        server.update().unwrap();
        thread::sleep(Duration::from_millis(1));
    };
    let mut stdout = String::new();
    let mut stderr = String::new();
    peer.0
        .stdout
        .take()
        .unwrap()
        .read_to_string(&mut stdout)
        .unwrap();
    peer.0
        .stderr
        .take()
        .unwrap()
        .read_to_string(&mut stderr)
        .unwrap();
    std::fs::write(output.join("stdout"), &stdout).unwrap();
    std::fs::write(output.join("stderr"), &stderr).unwrap();
    assert!(
        status.success(),
        "status={status} stdout={stdout} stderr={stderr} output={}",
        output.display()
    );
    assert!(stderr.is_empty(), "{stderr}");
    let summary = format!(
        "PASS native light poses case={case} rows={} first=1000000 reset=0",
        expected.len()
    );
    let mut received = BTreeMap::new();
    for line in stdout.lines() {
        if line == summary {
            continue;
        }
        let words: Vec<_> = line.split_whitespace().collect();
        assert_eq!(words.len(), 3, "{line}");
        assert_eq!(words[0], "ID");
        assert!(
            received
                .insert(words[1].to_owned(), words[2].parse::<u32>().unwrap())
                .is_none()
        );
    }
    assert_eq!(stdout.lines().filter(|line| *line == summary).count(), 1);
    assert_eq!(received, expected);
    for (phase, nanos) in [("initial", 0), ("step", 1_000_000), ("reset", 0)] {
        let bytes = std::fs::read(output.join(format!("{phase}.pose_v.pb"))).unwrap();
        let frame = gz_sim_proto::msgs::PoseV::decode(bytes.as_slice()).unwrap();
        let stamp = frame.header.unwrap().stamp.unwrap();
        assert_eq!((stamp.sec, stamp.nsec), (0, nanos));
        assert_eq!(frame.pose.len(), expected.len());
        assert_eq!(
            frame
                .pose
                .into_iter()
                .map(|pose| (pose.name, pose.id))
                .collect::<BTreeMap<_, _>>(),
            expected
        );
    }
    assert_eq!(owned_ids(server.simulation()), expected);
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
    assert!(server.simulation().is_paused());
    assert!(server.counters().poses_queued >= 3);
    assert_eq!(server.counters().pose_failures, 0);
    assert_eq!(server.counters().invalid_pose_frames, 0);
    println!(
        "verified Light pose peer {case} {engine:?}: {}",
        output.display()
    );
}

#[test]
fn cpp_client_observes_light_pose_groups_owned_ids_and_loaded_reset() {
    let xml = include_str!("../../gz-sim-scene/tests/fixtures/native_light_visuals.sdf");
    for engine in [PhysicsEngine::Tpe, PhysicsEngine::Rapier] {
        run_native_light_poses(xml, "twelve", engine);
    }
    run_native_light_poses(
        "<sdf version='1.12'><world name='default'/></sdf>",
        "empty",
        PhysicsEngine::Tpe,
    );
    run_native_light_poses(
        "<sdf version='1.12'><world name='default'><light name='sun' type='directional'><light_on>false</light_on></light></world></sdf>",
        "sun-off",
        PhysicsEngine::Tpe,
    );
    run_native_light_poses(
        "<sdf version='1.12'><world name='default'><light name='sun' type='directional'/></world></sdf>",
        "sun-default",
        PhysicsEngine::Tpe,
    );
}
