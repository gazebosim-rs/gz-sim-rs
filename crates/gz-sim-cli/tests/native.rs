// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::{
    path::Path,
    process::{Child, Command, Output},
    thread,
    time::{Duration, Instant},
};

mod support;
use support::{Network, Samples};

struct Process(Option<Child>);

impl Process {
    fn wait(&mut self, timeout: Duration) -> Output {
        let deadline = Instant::now() + timeout;
        let child = self.0.as_mut().unwrap();
        while child.try_wait().unwrap().is_none() {
            assert!(Instant::now() < deadline, "child {} timed out", child.id());
            thread::sleep(Duration::from_millis(10));
        }
        self.0.take().unwrap().wait_with_output().unwrap()
    }
}

impl Drop for Process {
    fn drop(&mut self) {
        if let Some(mut child) = self.0.take() {
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

// ZEN-01: preserve paired-clock wire semantics; C++ SDK/process proof is cancelled.
#[test]
fn wire_peer_steps_the_paused_executable_and_signals_shutdown_cleanly() {
    use gz_sim_proto::{
        msgs::{Clock, WorldControl},
        prost::Message,
    };
    use std::{
        collections::VecDeque,
        sync::{Arc, Condvar, Mutex},
    };
    use zenoh::Wait;

    struct ClockPairs {
        frames: [VecDeque<Vec<u8>>; 2],
        target: i32,
        matched: bool,
        invalid: bool,
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for (engine, signal) in [("tpe", "-INT"), ("rapier", "-TERM")] {
        let mut network = Network::new();
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(root.join("crates/gz-sim-scene/tests/fixtures/fall.sdf"))
            .args(["--server", "--physics-engine", engine]);
        command
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH");
        let mut server = Process(Some(network.spawn_server(&mut command)));
        let session = network.session();
        let observed = Arc::new((
            Mutex::new(ClockPairs {
                frames: std::array::from_fn(|_| VecDeque::new()),
                target: 0,
                matched: false,
                invalid: false,
            }),
            Condvar::new(),
        ));
        let subscriptions: Vec<_> = ["/clock", "/world/default/clock"]
            .into_iter()
            .enumerate()
            .map(|(endpoint, topic)| {
                let key = network.key(topic);
                let received = Arc::clone(&observed);
                session
                    .declare_subscriber(key.clone())
                    .callback(move |sample: zenoh::sample::Sample| {
                        let mut state = received.0.lock().unwrap();
                        let decoded = if sample.key_expr().as_str() == key
                            && sample.payload().len() <= 8192
                            && sample.attachment().is_some_and(|attachment| {
                                attachment.to_bytes().as_ref() == b"gz.msgs.Clock"
                            }) {
                            let wire = sample.payload().to_bytes();
                            Clock::decode(wire.as_ref()).ok().filter(|clock| {
                                clock.encode_to_vec() == wire.as_ref()
                                    && clock.real.is_some()
                                    && clock.system.is_some()
                                    && clock.sim.as_ref().is_some_and(|time| {
                                        time.sec == 0 && (0..=2_000_000).contains(&time.nsec)
                                    })
                            })
                        } else {
                            None
                        };
                        if let Some(clock) = decoded {
                            if clock.sim.as_ref().unwrap().nsec == state.target {
                                let bytes = clock.encode_to_vec();
                                // Same bounded recent64 equality search as the original
                                // wire oracle; no lossless-delivery claim is added.
                                let matched = state.frames[1 - endpoint].contains(&bytes);
                                state.matched |= matched;
                                let own = &mut state.frames[endpoint];
                                if own.len() == 64 {
                                    own.pop_front();
                                }
                                own.push_back(bytes);
                            }
                        } else {
                            state.invalid = true;
                        }
                        received.1.notify_all();
                    })
                    .wait()
                    .unwrap()
            })
            .collect();
        let wait_pair = || {
            let state = observed.0.lock().unwrap();
            let (state, _) = observed
                .1
                .wait_timeout_while(state, Duration::from_secs(8), |state| {
                    !state.matched && !state.invalid
                })
                .unwrap();
            assert!(!state.invalid, "invalid actual canonical Clock wire packet");
            assert!(
                state.matched,
                "root/world Clock bytes did not pair at target{}",
                state.target
            );
        };
        // Actual paired zero-time delivery fences readiness without advancing
        // the paused world, rather than emulating an external READY line.
        wait_pair();
        for target in [1_000_000, 2_000_000] {
            {
                let mut state = observed.0.lock().unwrap();
                state.target = target;
                state.matched = false;
                for frames in &mut state.frames {
                    frames.clear();
                }
            }
            network.control(
                &session,
                WorldControl {
                    pause: true,
                    multi_step: 1,
                    ..Default::default()
                }
                .encode_to_vec(),
            );
            wait_pair();
        }
        // These are real Rust subscriptions, not a consumer process/SDK result.
        drop(subscriptions);
        let child = server.0.as_mut().unwrap();
        assert!(
            child.try_wait().unwrap().is_none(),
            "unlimited server exited"
        );
        assert!(
            Command::new("kill")
                .arg(signal)
                .arg(child.id().to_string())
                .status()
                .unwrap()
                .success()
        );
        let stopped = server.wait(Duration::from_secs(5));
        assert!(stopped.status.success(), "{stopped:?}");
        assert!(
            String::from_utf8_lossy(&stopped.stdout)
                .starts_with("simulation_ns=2000000 iterations=2\n")
        );
        assert!(stopped.stderr.is_empty(), "{stopped:?}");
    }
}

#[test]
fn finite_budget_counts_advancing_steps_across_pause_and_reset() {
    use gz_sim_proto::{
        msgs::{Clock, WorldControl, WorldReset},
        prost::Message,
    };
    for engine in ["tpe", "rapier"] {
        let mut network = Network::new();
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(root.join("crates/gz-sim-scene/tests/fixtures/fall.sdf"))
            .args(["--server", "--iterations", "3", "--physics-engine", engine])
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH");
        let mut server = Process(Some(network.spawn_server(&mut command)));
        let session = network.session();
        let clock = Samples::new(&session, network.key("/world/default/clock"));
        let wait = |nanoseconds| {
            let deadline = Instant::now() + Duration::from_secs(8);
            loop {
                let bytes = clock.recv_timeout(deadline.saturating_duration_since(Instant::now()));
                let observed = Clock::decode(bytes.payload().to_bytes().as_ref())
                    .unwrap()
                    .sim
                    .unwrap();
                assert_eq!(observed.sec, 0);
                if observed.nsec == nanoseconds {
                    break;
                }
                assert!(Instant::now() < deadline);
            }
        };
        let control = |request: WorldControl| network.control(&session, request.encode_to_vec());
        wait(0);
        control(WorldControl {
            pause: true,
            multi_step: 2,
            ..Default::default()
        });
        wait(2_000_000);
        control(WorldControl {
            pause: true,
            reset: Some(WorldReset {
                time_only: true,
                ..Default::default()
            }),
            ..Default::default()
        });
        wait(0);
        assert!(server.0.as_mut().unwrap().try_wait().unwrap().is_none());
        control(WorldControl {
            pause: true,
            multi_step: 2,
            ..Default::default()
        });
        let stopped = server.wait(Duration::from_secs(5));
        assert!(stopped.status.success(), "{stopped:?}");
        assert!(
            String::from_utf8_lossy(&stopped.stdout)
                .starts_with("simulation_ns=1000000 iterations=3\n"),
            "{stopped:?}"
        );
        assert!(stopped.stderr.is_empty(), "{stopped:?}");
    }
}

#[test]
fn the_seed_flag_chooses_the_sensor_noise() {
    use gz_sim_proto::{
        msgs::{Altimeter, WorldControl},
        prost::Message,
    };
    use zenoh::Wait;
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let position = |seed: &[&str]| {
        let mut network = Network::new();
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(root.join("examples/m21_altimeter_noise.sdf"))
            .args(["--server", "--iterations", "100"])
            .args(seed)
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH");
        let mut server = Process(Some(network.spawn_server(&mut command)));
        let session = network.session();
        let samples = session
            .declare_subscriber(network.key("/m21/altimeter"))
            .wait()
            .unwrap();
        network.control(
            &session,
            WorldControl {
                pause: true,
                multi_step: 100,
                ..Default::default()
            }
            .encode_to_vec(),
        );
        let sample = samples
            .recv_timeout(Duration::from_secs(8))
            .unwrap()
            .expect("a sample within the timeout");
        let stopped = server.wait(Duration::from_secs(5));
        assert!(stopped.status.success(), "{stopped:?}");
        Altimeter::decode(sample.payload().to_bytes().as_ref())
            .unwrap()
            .vertical_position
    };
    let default = position(&[]);
    let five = position(&["--seed", "5"]);
    assert_eq!(position(&["--seed", "5"]), five);
    assert_ne!(five, default);
}

#[test]
fn second_termination_signal_exits_when_final_output_is_blocked() {
    use gz_sim_proto::{msgs::Clock, prost::Message};
    use std::{
        io::{BufRead, BufReader},
        sync::mpsc,
    };
    let directory = tempfile::TempDir::new().unwrap();
    let world = directory.path().join("large.sdf");
    let links = (0..5000).map(|index| format!("<link name='link{index}'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link>")).collect::<String>();
    std::fs::write(&world, format!("<sdf version='1.12'><world name='default'><model name='large'><static>true</static>{links}</model></world></sdf>")).unwrap();
    let mut network = Network::new();
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    command
        .arg(&world)
        .args(["--server", "--physics-engine", "tpe"])
        .env_remove("SDF_PATH")
        .env_remove("GZ_SIM_RESOURCE_PATH");
    let mut server = Process(Some(network.spawn_server(&mut command)));
    let session = network.session();
    let clock = Samples::new(&session, network.key("/world/default/clock"));
    let bytes = clock.recv_timeout(Duration::from_secs(20));
    let time = Clock::decode(bytes.payload().to_bytes().as_ref())
        .unwrap()
        .sim
        .unwrap();
    assert_eq!((time.sec, time.nsec), (0, 0));
    let child = server.0.as_mut().unwrap();
    assert!(
        Command::new("kill")
            .args(["-TERM", &child.id().to_string()])
            .status()
            .unwrap()
            .success()
    );
    let stdout = child.stdout.take().unwrap();
    let (send, receive) = mpsc::sync_channel(1);
    let reader = thread::spawn(move || {
        let mut input = BufReader::new(stdout);
        let mut line = String::new();
        let result = input.read_line(&mut line);
        let _ = send.send((result, line, input));
    });
    let (read, header, _unread_output) = receive.recv_timeout(Duration::from_secs(10)).unwrap();
    read.unwrap();
    reader.join().unwrap();
    assert_eq!(header, "simulation_ns=0 iterations=0\n");
    let child = server.0.as_mut().unwrap();
    assert!(
        child.try_wait().unwrap().is_none(),
        "large final output must fill the unread pipe"
    );
    assert!(
        Command::new("kill")
            .args(["-TERM", &child.id().to_string()])
            .status()
            .unwrap()
            .success()
    );
    let stopped = server.wait(Duration::from_secs(5));
    assert_eq!(
        stopped.status.code(),
        Some(128 + signal_hook::consts::SIGTERM)
    );
    assert!(stopped.stderr.is_empty(), "{stopped:?}");
}

#[cfg(unix)]
#[path = "private/local_contact_replay.rs"]
mod local_contact_replay;

#[path = "private/local_robot_operator.rs"]
mod local_robot_operator;

#[path = "private/urdf_loading.rs"]
mod urdf_loading;

#[path = "private/web_live_cli.rs"]
mod web_live_cli;

fn candidate_port() -> u16 {
    use std::net::{Ipv4Addr, TcpListener};
    TcpListener::bind((Ipv4Addr::LOCALHOST, 0))
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

fn listen_line(process: &mut Process) -> String {
    use std::io::{BufRead, BufReader};
    let mut err = process.0.as_mut().unwrap().stderr.take().unwrap();
    let (sender, receiver) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut line = String::new();
        // Return stderr at the next line so later readiness messages are still readable.
        let result = BufReader::with_capacity(1, &mut err)
            .read_line(&mut line)
            .map(|_| line);
        let _ = sender.send((result, err));
    });
    let (line, err) = receiver.recv_timeout(Duration::from_secs(12)).unwrap();
    process.0.as_mut().unwrap().stderr = Some(err);
    line.unwrap()
}

#[test]
fn a_running_world_takes_a_new_real_time_factor() {
    use gz_sim_proto::{
        msgs::{Boolean, Physics},
        prost::Message,
    };
    use zenoh::Wait;

    // 200 steps take 20 s at the factor the world declares.
    let directory = tempfile::tempdir().unwrap();
    let world = directory.path().join("slow.sdf");
    std::fs::write(
        &world,
        "<sdf version='1.12'><world name='default'><physics type='ode'>\
         <max_step_size>0.001</max_step_size><real_time_factor>0.01</real_time_factor>\
         </physics></world></sdf>",
    )
    .unwrap();
    let mut network = Network::new();
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    command
        .arg(&world)
        .args(["--server", "--run", "--iterations", "200"]);
    let mut server = Process(Some(network.spawn_server(&mut command)));
    let session = network.session();
    let faster = Physics {
        real_time_factor: 10.0,
        ..Default::default()
    };
    let key = network.key("/world/default/set_physics");
    let deadline = Instant::now() + Duration::from_secs(8);
    let set = loop {
        assert!(Instant::now() < deadline, "no reply from set_physics");
        let replies = session.get(&key).payload(faster.encode_to_vec());
        let replies = replies.timeout(Duration::from_secs(2)).wait().unwrap();
        if let Ok(sample) = replies.recv().map(|reply| reply.into_result().unwrap()) {
            break Boolean::decode(sample.payload().to_bytes().as_ref()).unwrap();
        }
        thread::sleep(Duration::from_millis(20));
    };
    assert!(set.data);
    let output = server.wait(Duration::from_secs(5));
    assert!(output.status.success(), "{output:?}");
    assert_eq!(output.stdout, b"simulation_ns=200000000 iterations=200\n");
}

#[test]
fn a_running_world_creates_what_its_viewer_can_show() {
    use gz_sim_proto::{
        msgs::{Boolean, EntityFactory, entity_factory::From},
        prost::Message,
    };
    use zenoh::Wait;

    let model = |shape: &str| {
        format!(
            "<sdf version='1.12'><model name='a'><link name='l'><collision name='c'><geometry>{shape}\
             </geometry></collision><visual name='v'><geometry>{shape}</geometry></visual></link></model>"
        )
    };
    let cube = model("<box><size>1 1 1</size></box>") + "</sdf>";
    let round = model("<cylinder><radius>1</radius><length>1</length></cylinder>") + "</sdf>";
    let directory = tempfile::tempdir().unwrap();
    let [world, file] = ["world.sdf", "cube.sdf"].map(|name| directory.path().join(name));
    let ground = cube
        .replace("<sdf version='1.12'>", "")
        .replace("</sdf>", "");
    std::fs::write(
        &world,
        format!("<sdf version='1.12'><world name='default'>{ground}</world></sdf>"),
    )
    .unwrap();
    std::fs::write(&file, &cube).unwrap();
    let mut network = Network::new();
    let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
    command.arg(&world).args(["--server", "--web-viewer"]);
    command.arg(candidate_port().to_string());
    let mut server = Process(Some(network.spawn_server(&mut command)));
    let session = network.session();
    let key = network.key("/world/default/create");
    let deadline = Instant::now() + Duration::from_secs(12);
    let create = |name: &str, from: From| loop {
        assert!(Instant::now() < deadline, "no reply from create");
        let request = EntityFactory {
            from: Some(from.clone()),
            name: name.into(),
            ..Default::default()
        };
        let replies = session.get(&key).payload(request.encode_to_vec());
        let replies = replies.timeout(Duration::from_secs(5)).wait().unwrap();
        if let Ok(sample) = replies.recv().map(|reply| reply.into_result().unwrap()) {
            let reply = Boolean::decode(sample.payload().to_bytes().as_ref()).unwrap();
            let why = reply.header.map(|header| header.data[0].value[0].clone());
            break (reply.data, why.unwrap_or_default());
        }
        thread::sleep(Duration::from_millis(20));
    };
    // The refused one also waits until the server is there.
    let (created, why) = create("round", From::Sdf(round));
    assert!(!created && why.contains("cylinder visuals"), "{why}");
    let file = From::SdfFilename(file.to_str().unwrap().into());
    assert_eq!(create("b", file), (true, String::new()));
    let pid = rustix::process::Pid::from_child(server.0.as_ref().unwrap());
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).unwrap();
    let output = server.wait(Duration::from_secs(5));
    assert!(output.status.success(), "{output:?}");
}

#[test]
fn recorded_inputs_are_replayed_on_their_steps() {
    let directory = tempfile::tempdir().unwrap();
    let world = directory.path().join("world.sdf");
    std::fs::write(
        &world,
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity><physics type='ode'>\
         <max_step_size>0.001</max_step_size></physics></world></sdf>",
    )
    .unwrap();
    let given = directory.path().join("given.log");
    let run = |replay: &std::path::Path, record: &std::path::Path| {
        let mut network = Network::new();
        let mut command = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        command
            .arg(&world)
            .args(["--server", "--run", "--iterations", "100"])
            .arg("--replay-inputs")
            .arg(replay)
            .arg("--record-inputs")
            .arg(record);
        Process(Some(network.spawn_server(&mut command))).wait(Duration::from_secs(10))
    };
    // The second is of a model that is not there, and is not recorded.
    let reset = "0 60000000 reset\n";
    std::fs::write(
        &given,
        format!("{reset}0 10000000 remove_model 999\n9 0 reset\n"),
    )
    .unwrap();
    let recorded = directory.path().join("recorded.log");
    let output = run(&given, &recorded);
    assert!(output.status.success(), "{output:?}");
    assert_eq!(output.stdout, b"simulation_ns=40000000 iterations=100\n");
    let message = String::from_utf8(output.stderr).unwrap();
    assert!(
        message.contains("replayed inputs: 1 applied, 1 refused, 1 not reached"),
        "{message}"
    );
    assert_eq!(std::fs::read_to_string(&recorded).unwrap(), reset);

    // A recording is not written over, and a file must hold inputs.
    assert!(!run(&given, &recorded).status.success());
    assert_eq!(std::fs::read_to_string(&recorded).unwrap(), reset);
    std::fs::write(&given, format!("{reset}soon reset\n")).unwrap();
    let output = run(&given, &directory.path().join("other.log"));
    assert!(!output.status.success());
    let message = String::from_utf8(output.stderr).unwrap();
    assert!(message.contains("given.log line 2"), "{message}");
}
