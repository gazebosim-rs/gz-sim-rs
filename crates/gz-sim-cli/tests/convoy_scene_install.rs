// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the public operator supervisor across a rejected Bevy scene reinstall.
#![cfg(all(target_os = "linux", feature = "distributed-physics"))]

use gz_physics::PhysicsBackend;
use gz_sim_cli::live::{ConvoyDeployment, run_recoverable_convoy};
use gz_sim_scene::distributed_hinge::{DistributedMultiSphereBackend, HingeWorkerOptions};
use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
use serde_json::{Value, json};
use std::{
    cell::Cell,
    env,
    error::Error,
    fs::{self, File},
    net::{SocketAddr, TcpListener, TcpStream},
    path::{Path, PathBuf},
    process::{Child, Command},
    thread,
    time::{Duration, Instant},
};
use tungstenite::{Message, WebSocket};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const XML: &str = include_str!("../../../examples/distributed_sphere_pair_island.sdf");
const CHILD: &str = "GZ_CONVOY_SCENE_INSTALL_CHILD";
const TEST: &str = "refused_scene_reinstall_parks_without_reissuing_authority";
const TICK: u64 = 150;

fn supervisor(root: &Path, reopen_attempts: u8) -> Result<()> {
    let worker = PathBuf::from(env::var_os("GZ_MULTI_TEST_WORKER").ok_or("missing worker")?);
    let session = root.join("session");
    let calls = Cell::new(0);
    run_recoverable_convoy(
        ConvoyDeployment {
            xml: XML,
            source: "convoy.sdf",
            world: "default",
            worker: &worker,
            session: &session,
            options: HingeWorkerOptions {
                width: Some(3),
                reopen_attempts,
                ..Default::default()
            },
        },
        env::var("GZ_CONVOY_TEST_PORT")?.parse()?,
        |sim| {
            let call = calls.get() + 1;
            calls.set(call);
            if call == 1 {
                sim.step_exact(TICK)?;
                let backend = sim.world().resource::<PhysicsBackend>();
                let joint = backend
                    .downcast_ref::<DistributedMultiSphereBackend>()
                    .ok_or("missing initial backend")?
                    .pool()
                    .spec()
                    .hinge
                    .joint_id;
                gz_sim_scene::queue_joint_effort(sim, joint, -0.005)?;
            }
            let backend = sim.world().resource::<PhysicsBackend>();
            let pool = backend
                .downcast_ref::<DistributedMultiSphereBackend>()
                .ok_or("missing installed backend")?
                .pool();
            let owner = pool.owners()[0];
            let callback = json!({
                "epoch": sim.epoch(), "elapsed_ms": sim.elapsed().as_millis() as u64,
                "state": pool.observation(), "pending": pool.pending_joint_effort(),
                "owner": owner, "pid": pool.worker_pid(owner).ok_or("owner unavailable")?,
            });
            fs::write(
                root.join(format!("install-{call}.json")),
                serde_json::to_vec(&callback)?,
            )?;
            if call == 1 {
                Ok(())
            } else if root.join("run-during-install").exists() {
                sim.set_paused(false);
                Ok(())
            } else {
                Err("test scene setup refused guarded reinstall".into())
            }
        },
    )?;
    assert_eq!(
        calls.get(),
        if reopen_attempts == 0 && !root.join("archive-changed").exists() {
            2
        } else {
            1
        }
    );
    Ok(())
}

struct Supervisor(Child);
impl Supervisor {
    fn stop(&mut self) -> Result<()> {
        signal(self.0.id(), Signal::TERM)?;
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            if let Some(status) = self.0.try_wait()? {
                assert!(status.success(), "unclean supervisor exit {status}");
                return Ok(());
            }
            thread::sleep(Duration::from_millis(10));
        }
        Err("supervisor did not terminate".into())
    }
}

impl Drop for Supervisor {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn receive(peer: &mut WebSocket<TcpStream>, kind: &str) -> Result<Value> {
    let deadline = Instant::now() + Duration::from_secs(4);
    while Instant::now() < deadline {
        let msg = peer.read()?;
        let frame: Value = serde_json::from_str(msg.to_text()?)?;
        if frame["kind"] == "operator_restored" {
            return Err("scene published a successful handoff despite refusing setup".into());
        }
        if frame["kind"] == kind {
            return Ok(frame);
        }
    }
    Err(format!("missing {kind}").into())
}

fn connect_at(addr: SocketAddr, kind: &str) -> Result<(WebSocket<TcpStream>, Value)> {
    connect_with_query(addr, kind, "operator=1")
}

fn connect_with_query(
    addr: SocketAddr,
    kind: &str,
    query: &str,
) -> Result<(WebSocket<TcpStream>, Value)> {
    let deadline = Instant::now() + Duration::from_secs(20);
    while Instant::now() < deadline {
        if let Ok(stream) = TcpStream::connect_timeout(&addr, Duration::from_secs(1)) {
            stream.set_read_timeout(Some(Duration::from_secs(2)))?;
            stream.set_write_timeout(Some(Duration::from_secs(2)))?;
            if let Ok((mut peer, _)) = tungstenite::client(format!("ws://{addr}/?{query}"), stream)
                && let Ok(frame) = receive(&mut peer, kind)
            {
                return Ok((peer, frame));
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    Err(format!("supervisor did not publish {kind} at {addr}").into())
}

fn send(peer: &mut WebSocket<TcpStream>, value: Value) -> Result<()> {
    Ok(peer.send(Message::Text(value.to_string().into()))?)
}

fn recover(status: &Value, id: u64) -> Value {
    json!({"version":1,"kind":"recover_workers","request_id":id,
        "epoch":status["epoch"],"tick":status["tick"],"token":status["token"]})
}

fn signal(raw_pid: u32, signal: Signal) -> Result<()> {
    let pid = Pid::from_raw(i32::try_from(raw_pid)?).ok_or("invalid pid")?;
    Ok(pidfd_send_signal(
        pidfd_open(pid, PidfdFlags::empty())?,
        signal,
    )?)
}

fn start_supervisor(root: &Path, test: &str) -> Result<(Supervisor, SocketAddr)> {
    let addr = TcpListener::bind("127.0.0.1:0")?.local_addr()?;
    let config = root.join("zenoh.json");
    fs::write(&config, br#"{"mode":"peer","listen":{"endpoints":["tcp/127.0.0.1:0"]},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}}"#)?;
    // Isolate the real supervisor's signal handlers and transport from the test harness.
    let child = Supervisor(
        Command::new(env::current_exe()?)
            .args(["--ignored", "--exact", test, "--nocapture"])
            .env(CHILD, root)
            .env("GZ_CONVOY_TEST_PORT", addr.port().to_string())
            .env("ZENOH_CONFIG", config)
            .env("GZ_PARTITION", format!("scene-install-{}", addr.port()))
            .spawn()?,
    );
    Ok((child, addr))
}

fn hold_failed_worker(session: &Path, installed: &Value) -> Result<File> {
    let owner = installed["owner"].as_u64().unwrap();
    signal(installed["pid"].as_u64().unwrap().try_into()?, Signal::KILL)?;
    let lease = File::open(session.join(format!("worker-{owner}.lock")))?;
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match lease.try_lock() {
            Ok(()) => break,
            Err(fs::TryLockError::WouldBlock) if Instant::now() < deadline => {
                thread::sleep(Duration::from_millis(5))
            }
            Err(e) => return Err(e.into()),
        }
    }
    Ok(lease)
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the stock physics worker"]
fn refused_scene_reinstall_parks_without_reissuing_authority() -> Result<()> {
    if let Some(dir) = env::var_os(CHILD) {
        return supervisor(Path::new(&dir), 0);
    }
    for failure in ["setup-refusal", "run-during-install", "archive-changed"] {
        assert_parked_reinstall(failure)?;
    }
    Ok(())
}

fn assert_parked_reinstall(failure: &str) -> Result<()> {
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    fs::write(root.join(failure), b"")?;
    let session = root.join("session");
    let archive = session.join("barrier.gzmultisphere");
    let (mut child, addr) = start_supervisor(root, TEST)?;
    let (mut live, initial) = connect_at(addr, "scene")?;
    let installed: Value = serde_json::from_slice(&fs::read(root.join("install-1.json"))?)?;
    assert_eq!(initial["paused"], true);
    assert_eq!(installed["pending"], -0.005);
    assert_eq!(installed["elapsed_ms"], TICK);
    assert!(
        installed["state"]["sphere_reaction"]["normal_impulse"]
            .as_f64()
            .unwrap()
            > 0.
    );
    let original = fs::read(&archive)?;
    let lease = hold_failed_worker(&session, &installed)?;
    send(
        &mut live,
        json!({"version":1,"kind":"control","action":"resume","request_id":1}),
    )?;
    // The numerical fault may close the old socket before its resume reply.
    // Only the separately rebound parked endpoint can authorize an operator restore.
    let (mut eligible, offer) = connect_at(addr, "operator_fence")?;
    let fenced_scene = receive(&mut eligible, "scene")?;
    assert_eq!(offer["eligible"], true);
    assert_eq!(offer["tick"], TICK);
    assert_eq!(offer["epoch"], installed["epoch"]);
    assert_eq!(fs::read(&archive)?, original);
    // A fresh installed operator must inspect the offered fence before it sends a command.
    let control = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_gz-sim-control"))
            .args(["--port", &addr.port().to_string()])
            .args(args)
            .output()
    };
    let inspect = control(&["status"])?;
    assert!(inspect.status.success(), "{inspect:?}");
    let snapshot: Value = serde_json::from_slice(&inspect.stdout)?;
    assert_eq!(snapshot["operator_fence"], offer);
    assert_eq!(snapshot["scene"]["visuals"], fenced_scene["visuals"]);
    let epoch = offer["epoch"].as_u64().ok_or("missing epoch")?;
    let token = offer["token"].as_str().ok_or("missing token")?;
    for (e, tick, proof) in [
        (epoch + 1, TICK, token),
        (epoch, TICK + 1, token),
        (epoch, TICK, "stale"),
    ] {
        let output = control(&["recover", &e.to_string(), &tick.to_string(), proof])?;
        assert!(!output.status.success());
        assert!(
            String::from_utf8_lossy(&output.stderr).contains("fence does not authorize"),
            "{output:?}"
        );
        assert!(output.stdout.is_empty());
    }
    let play = control(&["play"])?;
    assert!(!play.status.success());
    assert!(
        String::from_utf8_lossy(&play.stderr).contains("parked workers cannot advance"),
        "{play:?}"
    );
    assert_eq!(fs::read(&archive)?, original);
    // A second lawful owner can still hold the coordinator lease when the
    // click arrives. This admission must preserve the contact and offer a new token.
    let controller = File::open(session.join("controller.lock"))?;
    controller.try_lock()?;
    drop(lease);
    send(&mut eligible, recover(&offer, 1))?;
    assert_eq!(receive(&mut eligible, "operator_reply")?["accepted"], true);
    let (mut retry, retried) = connect_at(addr, "operator_fence")?;
    assert_eq!(retried["eligible"], true);
    assert_ne!(retried["token"], offer["token"]);
    assert!(retried["reason"].as_str().unwrap().contains("retrying"));
    assert_eq!(receive(&mut retry, "scene")?, fenced_scene);
    assert_eq!(fs::read(&archive)?, original);
    assert!(!root.join("install-2.json").exists());
    send(&mut retry, recover(&offer, 1))?;
    assert_eq!(receive(&mut retry, "operator_reply")?["accepted"], false);
    if failure == "archive-changed" {
        // The selected file no longer describes the offered cut when installation takes its lease.
        fs::write(&archive, b"interrupted checkpoint replacement")?;
    }
    drop(controller);
    send(&mut retry, recover(&retried, 2))?;
    assert_eq!(receive(&mut retry, "operator_reply")?["accepted"], true);

    let (mut parked, status) = connect_at(addr, "operator_fence")?;
    let cached = receive(&mut parked, "scene")?;
    if failure == "archive-changed" {
        assert!(!root.join("install-2.json").exists());
        assert!(
            status["reason"]
                .as_str()
                .unwrap()
                .contains("Checkpoint changed")
        );
        // Restoring the good bytes cannot retroactively authorize the retired fence.
        fs::write(&archive, &original)?;
    } else {
        let reinstalled: Value = serde_json::from_slice(&fs::read(root.join("install-2.json"))?)?;
        for key in ["epoch", "elapsed_ms", "state", "pending", "owner"] {
            assert_eq!(installed[key], reinstalled[key], "restored {key}");
        }
        assert_ne!(installed["pid"], reinstalled["pid"]);
        assert!(
            status["reason"]
                .as_str()
                .unwrap()
                .contains("Scene installation failed")
        );
    }
    assert_eq!(cached, fenced_scene);
    assert_eq!(cached["visuals"], initial["visuals"]);
    assert_eq!(status["eligible"], false);
    assert_eq!(status["tick"], TICK);
    assert_eq!(status["epoch"], offer["epoch"]);
    assert_ne!(status["token"], offer["token"]);
    for (id, token) in [(1, &offer), (2, &status)] {
        send(&mut parked, recover(token, id))?;
        let reply = receive(&mut parked, "operator_reply")?;
        assert_eq!(reply["request_id"], id);
        assert_eq!(reply["accepted"], false);
    }
    send(
        &mut parked,
        json!({"version":1,"kind":"operator_step","request_id":3,"epoch":status["epoch"],"tick":TICK}),
    )?;
    let denied = receive(&mut parked, "ack")?;
    assert_eq!(denied["ok"], false);
    assert_eq!(denied["nanoseconds"], TICK * 1_000_000);
    send(
        &mut parked,
        json!({"version":1,"kind":"control","action":"resume","request_id":4}),
    )?;
    let resume = receive(&mut parked, "ack")?;
    assert_eq!(resume["ok"], false);
    assert_eq!(resume["request_id"], 4);
    let (_, observer) = connect_at(addr, "operator_fence")?;
    assert_eq!(observer, status);
    assert_eq!(fs::read(&archive)?, original);
    for name in [
        "controller.lock",
        "worker-0.lock",
        "worker-1.lock",
        "worker-2.lock",
    ] {
        File::open(session.join(name))?.try_lock()?;
    }
    child.stop()?;
    assert!(!root.join("install-3.json").exists());
    assert_eq!(fs::read(&archive)?, original);
    eprintln!(
        "Scene reinstall at tick {TICK} rejected after restoring the loaded contact and pending effort. Original archive, inspection-only port, control denials, released leases and clean SIGTERM verified."
    );
    Ok(())
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER and the real operator supervisor"]
fn pending_pause_survives_viewer_disconnect_and_holds_the_first_recovered_tick() -> Result<()> {
    const NAME: &str =
        "pending_pause_survives_viewer_disconnect_and_holds_the_first_recovered_tick";
    const QUERY: &str = "operator=1&recovery=1";
    if let Some(dir) = env::var_os(CHILD) {
        return supervisor(Path::new(&dir), 8);
    }
    let temp = tempfile::tempdir()?;
    let root = temp.path();
    let (mut child, addr) = start_supervisor(root, NAME)?;
    let (mut live, before) = connect_with_query(addr, "scene", QUERY)?;
    let installed: Value = serde_json::from_slice(&fs::read(root.join("install-1.json"))?)?;
    assert_eq!(before["nanoseconds"], TICK * 1_000_000);
    assert_eq!(before["paused"], true);
    let lease = hold_failed_worker(&root.join("session"), &installed)?;
    send(
        &mut live,
        json!({"version":1,"kind":"control","action":"resume","request_id":1}),
    )?;
    let active = receive(&mut live, "recovery_status")?;
    assert_eq!(active["tick"], TICK);
    assert_eq!(active["epoch"], 0);
    assert_ne!(active["phase"], "fenced");
    drop(live);
    let (mut pending, scene) = connect_with_query(addr, "scene", QUERY)?;
    assert_eq!(scene["visuals"], before["visuals"]);
    assert_eq!(scene["nanoseconds"], before["nanoseconds"]);
    send(
        &mut pending,
        json!({"version":1,"kind":"operator_step","epoch":0,"tick":TICK,"request_id":1}),
    )?;
    let denied = receive(&mut pending, "ack")?;
    assert_eq!(denied["ok"], false);
    assert_eq!(denied["error"], "cannot step during worker recovery");
    send(
        &mut pending,
        json!({"version":1,"kind":"control","action":"reset","request_id":2}),
    )?;
    assert_eq!(
        receive(&mut pending, "ack")?["error"],
        "only Pause can be queued during worker recovery"
    );
    send(
        &mut pending,
        json!({"version":1,"kind":"control","action":"pause","request_id":3}),
    )?;
    let deadline = Instant::now() + Duration::from_secs(4);
    while receive(&mut pending, "recovery_status")?["pause_pending"] != true {
        assert!(
            Instant::now() < deadline,
            "recovery did not record the pause"
        );
    }
    drop(pending);
    let (mut next, _) = connect_with_query(addr, "scene", QUERY)?;
    send(
        &mut next,
        json!({"version":1,"kind":"control","action":"pause","request_id":1}),
    )?;
    assert_eq!(
        receive(&mut next, "ack")?["error"],
        "Pause already queued for the next boundary"
    );
    drop(lease);
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let current = receive(&mut next, "scene")?;
        if current["paused"] == true && current["nanoseconds"] == (TICK + 1) * 1_000_000 {
            break;
        }
        assert!(
            Instant::now() < deadline,
            "parked clock was not published: {current}"
        );
    }
    send(
        &mut next,
        json!({"version":1,"kind":"operator_step","epoch":0,"tick":TICK+1,"request_id":2}),
    )?;
    let advanced = receive(&mut next, "ack")?;
    assert_eq!(advanced["ok"], true);
    assert_eq!(advanced["nanoseconds"], (TICK + 2) * 1_000_000);
    assert_eq!(advanced["paused"], true);
    child.stop()
}
