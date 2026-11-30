// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Network, Process, candidate_port};
use gz_sim_scene::{Name, PhysicsEngine, WorldPose, load_world_with_sdf_step};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    net::{Ipv4Addr, TcpStream},
    path::Path,
    process::{Command, Stdio},
    time::Duration,
};
use tungstenite::{Message, WebSocket};

const WORLD: &str = include_str!("../../../../examples/multifidelity_finite_primary.sdf");
const TIMEOUT: Duration = Duration::from_secs(10);

fn record(source: &Path, path: &Path, ticks: u64, step_ns: u64) {
    for _ in 0..4 {
        let port = candidate_port();
        let mut network = Network::new();
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
        cmd.arg(source)
            .args([
                "--server",
                "--run",
                "--iterations",
                &ticks.to_string(),
                "--physics-engine",
                "multifidelity",
                "--web-viewer",
                &port.to_string(),
                "--web-lifecycle",
                "--record-scene",
            ])
            .arg(path);
        let result = Process(Some(network.spawn_server(&mut cmd))).wait(TIMEOUT);
        if !result.status.success()
            && String::from_utf8_lossy(&result.stderr).contains("Address already in use")
        {
            assert!(!path.exists());
            continue;
        }
        assert!(
            result.status.success(),
            "{}",
            String::from_utf8_lossy(&result.stderr)
        );
        assert!(result.stdout.starts_with(
            format!("simulation_ns={} iterations={ticks}\n", ticks * step_ns).as_bytes()
        ));
        return;
    }
    panic!("ephemeral recording ports remained occupied");
}

fn player(path: &Path) -> (Process, WebSocket<TcpStream>) {
    for _ in 0..4 {
        let port = candidate_port();
        let child = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"))
            .arg(path)
            .args(["--server", "--replay", "--web-viewer", &port.to_string()])
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let mut child = Process(Some(child));
        let line = super::listen_line(&mut child);
        if line.contains("Address already in use") {
            assert!(!child.wait(TIMEOUT).status.success());
            continue;
        }
        assert!(
            line.contains(&format!("read-only playback: ws://127.0.0.1:{port}/")),
            "{line}"
        );
        let stream = TcpStream::connect((Ipv4Addr::LOCALHOST, port)).unwrap();
        stream.set_read_timeout(Some(TIMEOUT)).unwrap();
        stream.set_write_timeout(Some(TIMEOUT)).unwrap();
        let (socket, _) = tungstenite::client(
            format!("ws://127.0.0.1:{port}/?replay=1&lifecycle=1&lifecycle_credit=1"),
            stream,
        )
        .unwrap();
        return (child, socket);
    }
    panic!("ephemeral replay ports remained occupied");
}

fn read_tuple(socket: &mut WebSocket<TcpStream>, last: &str) -> [Value; 4] {
    let tuple: [Value; 4] = std::array::from_fn(|_| {
        let Message::Text(msg) = socket.read().unwrap() else {
            panic!("expected text publication")
        };
        serde_json::from_str(&msg).unwrap()
    });
    for (msg, kind) in tuple
        .iter()
        .zip(["scene", "lifecycle_catalog", "replay_status", last])
    {
        assert_eq!(msg["kind"], kind);
    }
    assert_eq!(tuple[0]["sequence"], tuple[1]["scene_sequence"]);
    assert_eq!(tuple[0]["sequence"], tuple[2]["scene_sequence"]);
    tuple
}

#[test]
fn recorded_contact_poses_survive_real_cli_replay_and_rewind() {
    let dir = tempfile::tempdir().unwrap();
    let archive = dir.path().join("rocker");
    let source = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/multifidelity_finite_primary.sdf");
    record(&source, &archive, 1, 500_000);
    let mut reference = load_world_with_sdf_step(
        WORLD,
        "rocker.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
    .unwrap();
    let mut poses = Vec::new();
    for tick in 0..=1 {
        if tick != 0 {
            reference.step_exact(1).unwrap();
        }
        let values: BTreeMap<_, _> = reference
            .world_mut()
            .query::<(&Name, &WorldPose)>()
            .iter(reference.world())
            .map(|(name, pose)| (name.0.clone(), *pose))
            .collect();
        poses.push(values);
    }
    let (mut process, mut socket) = player(&archive);
    let mut frame = read_tuple(&mut socket, "publication_credit");
    let origin = frame[0]["visuals"].clone();
    let mut last_ns = 0;
    for ordinal in 1..=2 {
        let ns = frame[2]["recorded_nanoseconds"].as_u64().unwrap();
        assert!(ns.is_multiple_of(500_000) && ns <= 500_000);
        assert_eq!(frame[0]["nanoseconds"], ns);
        assert_eq!(frame[2]["frame"], ordinal);
        if ordinal > 1 {
            assert!(ns > last_ns);
        } else {
            assert_eq!(ns, 0);
        }
        last_ns = ns;
        let visuals = frame[0]["visuals"].as_array().unwrap();
        assert_eq!(visuals.len(), 3);
        for visual in visuals {
            let pose = &poses[(ns / 500_000) as usize][visual["name"].as_str().unwrap()];
            assert_eq!(visual["translation"], json!(pose.translation));
            assert_eq!(visual["rotation"], json!(pose.rotation));
        }
        if frame[2]["finished"] == true {
            break;
        }
        let token = frame[3]["token"].as_u64().unwrap();
        if ordinal == 1 {
            socket
                .send(Message::text(
                    json!({"version":1,"kind":"control","request_id":1,"action":"resume"})
                        .to_string(),
                ))
                .unwrap();
            assert_eq!(read_tuple(&mut socket, "ack")[3]["ok"], true);
        }
        socket
            .send(Message::text(
                json!({"version":1,"kind":"publication_ready","token":token}).to_string(),
            ))
            .unwrap();
        frame = read_tuple(&mut socket, "publication_credit");
    }
    assert_eq!(last_ns, 500_000);
    assert_eq!(frame[2]["finished"], true);
    socket
        .send(Message::text(
            json!({"version":1,"kind":"control","request_id":2,"action":"reset"}).to_string(),
        ))
        .unwrap();
    let rewind = read_tuple(&mut socket, "ack");
    assert_eq!(rewind[3]["ok"], true);
    assert_eq!(rewind[2]["frame"], 1);
    assert_eq!(rewind[0]["visuals"], origin);
    socket.close(None).unwrap();
    let pid = rustix::process::Pid::from_child(process.0.as_ref().unwrap());
    rustix::process::kill_process(pid, rustix::process::Signal::TERM).unwrap();
    assert!(process.wait(TIMEOUT).status.success());
}

#[path = "local_mesh_payload.rs"]
mod mesh_payload;

#[path = "contact_cohort_operator.rs"]
mod contact_cohort;

#[path = "recorded_parcel_state.rs"]
mod recorded_parcel_state;

#[test]
fn a_mesh_recording_owns_all_referenced_surfaces_and_fails_before_running_on_an_unusable_resource_set()
 {
    use std::fs;
    let root = tempfile::tempdir().unwrap();
    let directory = root.path().join("robot #1");
    let mesh = directory.join("assets/m2");
    fs::create_dir_all(&mesh).unwrap();
    let original = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let sdf = directory.join("robot.sdf");
    fs::copy(original.join("mvp_local_mesh.sdf"), &sdf).unwrap();
    let document = mesh.join("pyramid.gltf");
    let good = fs::read(original.join("assets/m2/pyramid.gltf")).unwrap();
    let run = |name: &str| {
        let path = root.path().join(name);
        for _ in 0..4 {
            let mut network = Network::new();
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_gz-sim-rs"));
            cmd.arg(&sdf)
                .args([
                    "--server",
                    "--run",
                    "--iterations",
                    "2",
                    "--web-lifecycle",
                    "--web-viewer",
                    &candidate_port().to_string(),
                    "--record-scene",
                ])
                .arg(&path);
            let output = Process(Some(network.spawn_server(&mut cmd))).wait(TIMEOUT);
            if !output.status.success()
                && String::from_utf8_lossy(&output.stderr).contains("Address already in use")
            {
                continue;
            }
            return (output, path);
        }
        panic!("could not assign a viewer port")
    };
    let refuse = |name: &str, why: &str| {
        let (output, path) = run(name);
        assert!(
            !output.status.success() && output.stdout.is_empty(),
            "{name}: {output:?}"
        );
        assert!(
            String::from_utf8_lossy(&output.stderr).contains(why),
            "{name}: {output:?}"
        );
        assert!(!path.join("manifest.json").exists());
    };
    // The source document, binary buffer and texture are separate required resources.
    fs::create_dir(&document).unwrap();
    refuse("document-directory", "regular file");
    fs::remove_dir(&document).unwrap();
    fs::write(&document, &good).unwrap();
    refuse("missing-buffer", "pyramid.bin");
    fs::copy(
        original.join("assets/m2/pyramid.bin"),
        mesh.join("pyramid.bin"),
    )
    .unwrap();
    fs::create_dir(mesh.join("pixel.png")).unwrap();
    refuse("texture-directory", "regular file");
    fs::remove_dir(mesh.join("pixel.png")).unwrap();
    fs::copy(original.join("assets/m2/pixel.png"), mesh.join("pixel.png")).unwrap();
    for i in 0..129 {
        fs::write(mesh.join(format!("part-{i}.bin")), [0]).unwrap();
    }
    for count in [128, 129] {
        let buffers = (0..count)
            .map(|i| json!({"uri":format!("part-{i}.bin"),"byteLength":1}))
            .collect::<Vec<_>>();
        let oversized =
            json!({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[]}],"buffers":buffers});
        fs::write(&document, oversized.to_string()).unwrap();
        refuse(&format!("too-many-{count}"), "128 declared resources");
    }
    fs::write(&document, &good).unwrap();
    let (output, archive) = run("intact");
    assert!(output.status.success(), "{output:?}");
    assert!(
        output
            .stdout
            .starts_with(b"simulation_ns=10000000 iterations=2")
    );
    let manifest: Value =
        serde_json::from_slice(&fs::read(archive.join("manifest.json")).unwrap()).unwrap();
    let rows = manifest["assets"].as_array().unwrap();
    for name in ["pyramid.gltf", "pyramid.bin", "pixel.png"] {
        let route = rows
            .iter()
            .filter_map(|r| r["route"].as_str())
            .find(|r| r.ends_with(&format!("/{name}")))
            .unwrap();
        assert_eq!(
            fs::read(archive.join(&route[1..])).unwrap(),
            fs::read(mesh.join(name)).unwrap()
        );
    }
    fs::remove_dir_all(&mesh).unwrap();
    let (mut process, mut socket) = player(&archive);
    let tuple = read_tuple(&mut socket, "publication_credit");
    assert!(tuple[0]["visuals"].as_array().unwrap().iter().any(|v| {
        v["shape"]["uri"]
            .as_str()
            .is_some_and(|s| s.ends_with("/pyramid.gltf"))
    }));
    drop(socket);
    rustix::process::kill_process(
        rustix::process::Pid::from_child(process.0.as_ref().unwrap()),
        rustix::process::Signal::TERM,
    )
    .unwrap();
    assert!(process.wait(TIMEOUT).status.success());
}
