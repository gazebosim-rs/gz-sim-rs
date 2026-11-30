// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics::PhysicsBackend;
use gz_sim_scene::distributed_hinge::{
    DistributedMultiSphereBackend, HingeWorkerOptions, load_distributed_hinge_world_with_options,
};
use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
use serde_json::{Value, json};
use std::{
    fs,
    net::{SocketAddr, TcpStream},
    path::PathBuf,
};
use tungstenite::{Message, WebSocket};

fn connection(addr: SocketAddr) -> WebSocket<TcpStream> {
    let stream = TcpStream::connect_timeout(&addr, Duration::from_secs(3)).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    stream
        .set_write_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    tungstenite::client(format!("ws://{addr}/?operator=1&recovery=1"), stream)
        .unwrap()
        .0
}
fn read(peer: &mut WebSocket<TcpStream>, kind: &str) -> Value {
    let deadline = Instant::now() + Duration::from_secs(4);
    loop {
        assert!(Instant::now() < deadline, "missing {kind}");
        let frame = peer.read().unwrap();
        if let Message::Text(data) = frame {
            let row: Value = serde_json::from_str(&data).unwrap();
            if row["kind"] == kind {
                return row;
            }
        }
    }
}
fn until(mut done: impl FnMut() -> bool) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while !done() {
        assert!(Instant::now() < deadline);
        thread::sleep(Duration::from_millis(2));
    }
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the stock physics worker"]
fn losing_a_loaded_worker_refuses_an_inflight_reset_and_reconnects_at_the_same_cut() {
    let worker = PathBuf::from(std::env::var_os("GZ_MULTI_TEST_WORKER").unwrap());
    let root = tempfile::tempdir().unwrap();
    let xml = include_str!("../../../../examples/distributed_sphere_pair_island.sdf");
    let mut sim = load_distributed_hinge_world_with_options(
        xml,
        "loaded.sdf",
        "default",
        &worker,
        root.path(),
        HingeWorkerOptions {
            width: Some(3),
            reopen_attempts: 0,
            ..Default::default()
        },
    )
    .unwrap();
    sim.step_exact(150).unwrap();
    sim.set_paused(true);
    let backend = sim.world().resource::<PhysicsBackend>();
    let pool = backend
        .downcast_ref::<DistributedMultiSphereBackend>()
        .unwrap()
        .pool();
    assert!(pool.observation().sphere_reaction.normal_impulse > 0.);
    let owner = pool.owners()[0];
    let pid = Pid::from_raw(i32::try_from(pool.worker_pid(owner).unwrap()).unwrap()).unwrap();
    let handle = pidfd_open(pid, PidfdFlags::empty()).unwrap();
    let archive = root.path().join("barrier.gzmultisphere");
    let before = fs::read(&archive).unwrap();
    let recovery = Recovery::subscribe(&mut sim, true, None).unwrap();
    let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
    let addr = listener.local_addr().unwrap();
    let mut bridge =
        Bridge::with_recording_options(&sim, "default", listener, None, None, Some(recovery))
            .unwrap();
    // A disconnected viewer may leave work in the bounded ingress until the next CPU boundary.
    // Fill it with real requests and use ping/pong as the socket's in-order admission barrier.
    let reset = json!({"version":1,"kind":"control","action":"reset","request_id":1});
    for _ in 0..8 {
        let mut abandoned = connection(addr);
        until(|| bridge.connected.load(Ordering::Acquire) != 0);
        bridge.publish(&sim, "default", vec![]).unwrap();
        read(&mut abandoned, "scene");
        abandoned.send(Message::text(reset.to_string())).unwrap();
        let marker = bytes::Bytes::from_static(&[42]);
        abandoned.send(Message::Ping(marker.clone())).unwrap();
        assert_eq!(abandoned.read().unwrap(), Message::Pong(marker));
        abandoned.close(None).unwrap();
        drop(abandoned);
        until(|| bridge.connected.load(Ordering::Acquire) == 0);
    }
    for command in [
        json!({"version":1,"kind":"operator_step","request_id":1,"epoch":0,"tick":150}),
        json!({"version":1,"kind":"control","action":"pause","request_id":1}),
    ] {
        let mut full = connection(addr);
        until(|| bridge.connected.load(Ordering::Acquire) != 0);
        bridge.publish(&sim, "default", vec![]).unwrap();
        read(&mut full, "scene");
        full.send(Message::text(command.to_string())).unwrap();
        until(|| bridge.connected.load(Ordering::Acquire) == 0);
        assert!(
            full.read().is_err(),
            "overflow acknowledged an unadmitted action"
        );
    }
    assert!(
        !bridge
            .recovery
            .as_ref()
            .unwrap()
            .pause_pending
            .load(Ordering::Acquire)
    );
    let abandoned: Vec<_> = bridge.commands.try_iter().collect();
    assert_eq!(abandoned.len(), 8);
    assert!(
        abandoned
            .iter()
            .all(|command| !command.alive().load(Ordering::Acquire))
    );
    assert_eq!(fs::read(&archive).unwrap(), before);
    let mut peer = connection(addr);
    until(|| bridge.connected.load(Ordering::Acquire) != 0);
    bridge.publish(&sim, "default", vec![]).unwrap();
    let initial = read(&mut peer, "scene");
    peer.send(Message::text(reset.to_string())).unwrap();
    // Hold the actual admitted channel across the solve, before the server can apply the reset.
    let queued = bridge
        .commands
        .recv_timeout(Duration::from_secs(3))
        .unwrap();
    assert!(matches!(&queued,Queued::Control(p) if p.control.request_id==1));
    pidfd_send_signal(handle, Signal::KILL).unwrap();
    let lease = fs::File::open(root.path().join(format!("worker-{owner}.lock"))).unwrap();
    until(|| match lease.try_lock() {
        Ok(()) => true,
        Err(fs::TryLockError::WouldBlock) => false,
        Err(e) => panic!("{e}"),
    });
    assert!(sim.step_exact(1).is_err());
    let ack = read(&mut peer, "ack");
    assert_eq!(ack["request_id"], 1);
    assert_eq!(ack["ok"], false);
    assert_eq!(ack["error"], recovery::FENCED_MESSAGE);
    for k in ["epoch", "seconds", "nanoseconds", "paused"] {
        assert_eq!(ack[k], initial[k], "{k}");
    }
    assert_eq!(fs::read(&archive).unwrap(), before);
    drop(queued);
    peer.close(None).unwrap();
    drop(peer);
    until(|| bridge.connected.load(Ordering::Acquire) == 0);
    // A new observer must see the last actual local poses even though a faulted simulation cannot publish a fresh tick.
    let mut next = connection(addr);
    let held = read(&mut next, "scene");
    assert_eq!(held, initial);
    let status = read(&mut next, "recovery_status");
    assert_eq!(status["phase"], "fenced");
    assert_eq!(status["epoch"], 0);
    assert_eq!(status["tick"], 150);
    next.send(Message::text(reset.to_string())).unwrap();
    assert_eq!(read(&mut next, "ack")["error"], recovery::FENCED_MESSAGE);
    next.send(Message::text(
        json!({"version":1,"kind":"operator_step","epoch":0,"tick":150,"request_id":2}).to_string(),
    ))
    .unwrap();
    let refused = read(&mut next, "ack");
    assert_eq!(refused["error"], "cannot step during worker recovery");
    assert_eq!(refused["nanoseconds"], initial["nanoseconds"]);
    assert_eq!(fs::read(&archive).unwrap(), before);
}
