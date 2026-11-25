// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{CameraOutputConfig, CameraWriterScope};
use gz_sim_proto::{
    msgs::{Boolean, CameraInfo},
    prost::{Message, Name as ProtoName},
};
use gz_sim_scene::{
    CameraSensor, Name, PhysicsEngine, load_world_with_sdf_step, remove_model, reset_loaded_world,
};
use std::{
    num::NonZeroUsize,
    sync::{Arc, atomic::Ordering},
    time::Instant,
};
use zenoh::Wait;

fn xml() -> String {
    include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace(
            "<topic>/explicit-camera</topic>",
            "<update_rate>10</update_rate><topic>/explicit-camera</topic>",
        )
        .replace("<camera>", "<camera><triggered>true</triggered>")
}
fn load() -> Simulation {
    load_world_with_sdf_step(
        &xml(),
        "m116",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn network() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn session() -> Session {
    zenoh::open(network()).wait().unwrap()
}
fn config(suffix: &str, limit: usize) -> CameraOutputConfig {
    CameraOutputConfig {
        origin: [1e9, 0., 0.],
        frame_id: "m116/frame".into(),
        image_key: format!("@/m116@/{suffix}/image"),
        info_key: format!("@/m116@/{suffix}/info"),
        worker_path: "/nonexistent/worker".into(),
        max_message_bytes: NonZeroUsize::new(limit).unwrap(),
    }
}
fn prepare_owner(
    sim: &Simulation,
    session: &Session,
    scope: &CameraWriterScope,
    suffix: &str,
    limit: usize,
) -> ScheduledCameraOutput {
    ScheduledCameraOutput::prepare_triggered_rgb(
        sim,
        session,
        scope,
        config(suffix, limit),
        format!("@/m116@/{suffix}/trigger"),
    )
    .unwrap()
    .unwrap()
}
fn sample(session: &Session, payload: Vec<u8>, attachment: Option<&str>) -> zenoh::sample::Sample {
    let tap = session.declare_subscriber("@/m116@/tap").wait().unwrap();
    let put = session.put("@/m116@/tap", payload);
    if let Some(kind) = attachment {
        put.attachment(kind.to_owned()).wait().unwrap();
    } else {
        put.wait().unwrap();
    }
    tap.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()
}
fn event(
    owner: &ScheduledCameraOutput,
    session: &Session,
    payload: &[u8],
    attachment: Option<&str>,
) {
    owner.output.trigger.as_ref().unwrap().state.receive(sample(
        session,
        payload.to_vec(),
        attachment,
    ));
}
fn valid(owner: &ScheduledCameraOutput, session: &Session, value: bool) {
    event(
        owner,
        session,
        &Boolean {
            data: value,
            ..Default::default()
        }
        .encode_to_vec(),
        Some(&Boolean::full_name()),
    );
}
fn pending(owner: &ScheduledCameraOutput) -> bool {
    owner.output.trigger_pending()
}
fn info(
    session: &Session,
    suffix: &str,
) -> zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>> {
    session
        .declare_subscriber(format!("@/m116@/{suffix}/info"))
        .wait()
        .unwrap()
}
fn stamp(message: CameraInfo) -> Duration {
    let header = message.header.unwrap();
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(header.data[0].value, ["m116/frame"]);
    let t = header.stamp.unwrap();
    Duration::new(t.sec.try_into().unwrap(), t.nsec.try_into().unwrap())
}
fn receive(
    infos: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
) -> Duration {
    stamp(
        CameraInfo::decode(
            infos
                .recv_timeout(Duration::from_secs(5))
                .unwrap()
                .unwrap()
                .payload()
                .to_bytes()
                .as_ref(),
        )
        .unwrap(),
    )
}

#[test]
fn triggered_boolean_trust_boundary_preserves_a_valid_pending_event() {
    let sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let owner = prepare_owner(&sim, &session, &scope, "trust", 64);
    assert!(!pending(&owner));
    assert_eq!(scope.entries.lock().unwrap().len(), 3);
    for bytes in [&[][..], &[0x10, 0][..], &[0x10, 1][..]] {
        event(&owner, &session, bytes, Some("gz.msgs.Boolean"));
        assert!(pending(&owner));
        owner.output.clear_trigger();
        assert!(!pending(&owner));
    }
    // A legal unknown length-delimited field reaches the exact64-byte boundary.
    let mut boundary = vec![0x1a, 62];
    boundary.extend([0; 62]);
    event(&owner, &session, &boundary, Some("gz.msgs.Boolean"));
    assert!(pending(&owner));
    owner.output.clear_trigger();
    let with_header = Boolean {
        header: Some(Default::default()),
        data: false,
    }
    .encode_to_vec();
    event(&owner, &session, &with_header, Some("gz.msgs.Boolean"));
    assert!(pending(&owner));
    for (bytes, kind) in [
        (vec![0x80], Some("gz.msgs.Boolean")),
        (vec![0; 65], Some("gz.msgs.Boolean")),
        (vec![], Some("gz.msgs.Double")),
        (vec![], None),
        (vec![], Some("gz.msgs.Boolean-extra")),
    ] {
        event(&owner, &session, &bytes, kind);
        assert!(pending(&owner), "invalid data cleared an accepted event");
        owner.output.clear_trigger();
        event(&owner, &session, &bytes, kind);
        assert!(!pending(&owner));
        valid(&owner, &session, false);
    }
    assert_eq!(sim.elapsed(), Duration::ZERO);
    assert_eq!(owner.output.next_id, 1);
    assert_eq!(owner.output.sequence, 0);
    assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
    drop(owner);
    assert!(scope.entries.lock().unwrap().is_empty());
}

#[test]
fn forced_triggered_info_uses_committed_time_and_keeps_the_periodic_deadline() {
    let mut sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare_owner(&sim, &session, &scope, "clock", 1024);
    let infos = info(&session, "clock");
    valid(&owner, &session, true);
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(1));
    assert!(
        owner.schedule.is_due(Duration::ZERO),
        "a forced attempt moved the original zero deadline"
    );
    for value in [false, true, false] {
        valid(&owner, &session, value);
    }
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    sim.step_exact(19).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(20));
    assert!(!pending(&owner));
    assert!(owner.schedule.is_due(Duration::ZERO));
    sim.step_exact(300).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(infos.try_recv().unwrap().is_none());
    assert!(owner.output.client.is_none());
    assert_eq!(owner.output.sequence, 0);
    assert_eq!(owner.last_attempt, Some(Duration::from_millis(20)));
}

#[test]
fn paused_inactive_and_busy_owners_keep_only_one_trigger_until_an_eligible_step() {
    let mut sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare_owner(&sim, &session, &scope, "defer", 1024);
    let infos = info(&session, "defer");
    valid(&owner, &session, true);
    sim.set_paused(true);
    sim.tick().unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    owner.set_active(false);
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    owner.set_active(true);
    // A real buffered acquisition represents the async busy boundary; no worker is started.
    owner.output.acquisition = Some(crate::Acquisition {
        stamp: gz_render_protocol::Stamp {
            epoch: sim.epoch(),
            seconds: 0,
            nanoseconds: 1_000_000,
        },
        capture_id: 2,
        depth: false,
        phase: crate::Phase::SnapshotReply,
    });
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::NoDemand);
    assert!(pending(&owner));
    owner.output.acquisition = None;
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(1));
    assert!(!pending(&owner));
    assert!(
        sim.is_paused(),
        "explicit stepping must not change the configured pause flag"
    );
    assert!(owner.output.client.is_none());
}

#[test]
fn no_demand_consumes_once_and_worker_only_retirement_allows_a_fresh_trigger() {
    let mut sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare_owner(&sim, &session, &scope, "lazy", 1024);
    sim.step_exact(1).unwrap();
    valid(&owner, &session, false);
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert!(!pending(&owner));
    assert_eq!(owner.last_attempt, Some(Duration::from_millis(1)));
    assert!(owner.output.client.is_none());
    let infos = info(&session, "lazy");
    valid(&owner, &session, true);
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(pending(&owner));
    owner.retire();
    assert!(!pending(&owner));
    assert!(
        owner
            .output
            .trigger
            .as_ref()
            .unwrap()
            .state
            .active
            .load(Ordering::Acquire)
    );
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    valid(&owner, &session, false);
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(2));
    assert!(owner.output.client.is_none());
}

#[test]
fn direct_triggered_requests_cannot_bypass_clock_latch_or_same_timestamp() {
    let mut sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare_owner(&sim, &session, &scope, "direct", 1024);
    let infos = info(&session, "direct");
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::NoDemand);
    valid(&owner, &session, true);
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::NoDemand);
    assert!(pending(&owner));
    sim.step_exact(1).unwrap();
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::InfoPublished);
    assert_eq!(receive(&infos), Duration::from_millis(1));
    valid(&owner, &session, false);
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::NoDemand);
    assert!(pending(&owner));
    sim.step_exact(1).unwrap();
    assert_eq!(owner.output.request(&sim).unwrap(), Progress::InfoPublished);
    assert_eq!(receive(&infos), Duration::from_millis(2));
    let mut current = sim
        .world()
        .get::<CameraSensor>(owner.output.bound_entity)
        .unwrap()
        .clone();
    Arc::make_mut(&mut current.0).topic = "/forged".into();
    sim.world_mut()
        .entity_mut(owner.output.bound_entity)
        .insert(current);
    valid(&owner, &session, true);
    assert!(matches!(
        owner.output.request(&sim),
        Err(CameraOutputError::OwnerInvalid)
    ));
    assert!(
        !owner
            .output
            .trigger
            .as_ref()
            .unwrap()
            .state
            .active
            .load(Ordering::Acquire)
    );
    assert!(!pending(&owner));
    assert!(infos.try_recv().unwrap().is_none());
}

#[test]
fn callback_capture_keeps_all_three_keys_and_owner_capacity_until_quiescent() {
    let sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = prepare_owner(&sim, &session, &scope, "held", 1024);
    let capture = Arc::clone(&owner.output.trigger.as_ref().unwrap().state);
    let mut periodic = load();
    let id = periodic
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .id();
    let mut sensor = periodic.world().get::<CameraSensor>(id).unwrap().clone();
    let sdformat::SensorConfig::Camera(camera) = &mut Arc::make_mut(&mut sensor.0).config else {
        panic!()
    };
    camera.triggered = false;
    periodic.world_mut().entity_mut(id).insert(sensor);
    let legacy =
        ScheduledCameraOutput::prepare(&periodic, &session, &scope, config("legacy", 1024))
            .unwrap()
            .unwrap();
    assert_eq!(scope.entries.lock().unwrap().len(), 5);
    assert_eq!(scope.owners.load(Ordering::Relaxed), 2);
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_rgb(
            &sim,
            &session,
            &scope,
            config("third", 1024),
            "@/m116@/third/trigger".into()
        ),
        Err(CameraOutputError::WriterLimit)
    ));
    drop(owner);
    assert!(!capture.active.load(Ordering::Acquire));
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_rgb(
            &sim,
            &session,
            &scope,
            config("held", 1024),
            "@/m116@/held/trigger".into()
        ),
        Err(CameraOutputError::AlreadyPublishing)
    ));
    capture.receive(sample(&session, vec![], Some("gz.msgs.Boolean")));
    assert!(!capture.pending.load(Ordering::Acquire));
    assert_eq!(scope.owners.load(Ordering::Relaxed), 2);
    drop(capture);
    let deadline = Instant::now() + Duration::from_secs(5);
    while scope.owners.load(Ordering::Relaxed) != 1 {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
    let replacement = prepare_owner(&sim, &session, &scope, "held", 1024);
    assert!(!pending(&replacement));
    drop(replacement);
    drop(legacy);
    assert!(scope.entries.lock().unwrap().is_empty());
    assert_eq!(scope.owners.load(Ordering::Relaxed), 0);
}

#[test]
fn selected_reservation_and_payload_limits_refuse_without_partial_ownership() {
    let sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    for key in [
        "@/m116@/bad/image",
        "wild/**",
        "@/m116@/bad//trigger",
        "@/m116@/bad trigger",
    ] {
        assert!(
            ScheduledCameraOutput::prepare_triggered_rgb(
                &sim,
                &session,
                &scope,
                config("bad", 1024),
                key.into()
            )
            .is_err()
        );
        assert!(scope.entries.lock().unwrap().is_empty());
        assert_eq!(scope.owners.load(Ordering::Relaxed), 0);
    }
    let owner = prepare_owner(&sim, &session, &scope, "small", 1);
    valid(&owner, &session, true);
    assert!(
        !pending(&owner),
        "two-byte true bypassed configured one-byte cap"
    );
    valid(&owner, &session, false);
    assert!(pending(&owner), "default false is an empty valid Boolean");
    assert_eq!(owner.output.next_id, 1);
    drop(owner);
    assert!(scope.entries.lock().unwrap().is_empty());
}

#[test]
fn reset_removal_and_closed_session_disable_old_generation_before_inactive_gates() {
    for action in ["time", "loaded", "removed", "session"] {
        let mut sim = load();
        let session = session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let mut owner = prepare_owner(&sim, &session, &scope, "lifetime", 1024);
        let state = Arc::clone(&owner.output.trigger.as_ref().unwrap().state);
        valid(&owner, &session, true);
        owner.set_active(false);
        match action {
            "time" => sim.reset().unwrap(),
            "loaded" => {
                reset_loaded_world(&mut sim, |_| ()).unwrap();
            }
            "removed" => {
                let id = sim
                    .world()
                    .iter_entities()
                    .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::robot"))
                    .unwrap()
                    .get::<EntityId>()
                    .unwrap()
                    .get();
                remove_model(&mut sim, id).unwrap();
            }
            "session" => session.close().wait().unwrap(),
            _ => unreachable!(),
        }
        if action == "session" {
            assert!(matches!(
                owner.output.request(&sim),
                Err(CameraOutputError::SessionClosed)
            ));
        } else {
            assert!(matches!(
                owner.output.request(&sim),
                Err(CameraOutputError::OwnerInvalid)
            ));
        }
        assert!(matches!(
            owner.request_due(&sim),
            Err(CameraOutputError::OwnerInvalid)
        ));
        assert!(!state.active.load(Ordering::Acquire));
        assert!(!state.pending.load(Ordering::Acquire));
        assert!(owner.output.acquisition.is_none());
        assert!(owner.output.client.is_none());
        drop(owner);
        drop(state);
    }
}

#[test]
fn selected_triggered_cardinality_is_read_only_and_repairs_before_ownership() {
    let empty = Simulation::new(Duration::from_millis(1)).unwrap();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    assert!(
        ScheduledCameraOutput::prepare_triggered_rgb(
            &empty,
            &session,
            &scope,
            config("cardinality", 1024),
            "@/m116@/cardinality/trigger".into(),
        )
        .unwrap()
        .is_none()
    );
    assert_eq!(empty.elapsed(), Duration::ZERO);
    assert!(scope.entries.lock().unwrap().is_empty());
    assert_eq!(scope.owners.load(Ordering::Relaxed), 0);
    let mut sim = load();
    let sensor = sim
        .world()
        .iter_entities()
        .find_map(|node| node.get::<CameraSensor>())
        .unwrap()
        .clone();
    let second = sim.world_mut().spawn(sensor).id();
    let before = (
        sim.elapsed(),
        sim.world().entities().len(),
        gz_sim_core::next_entity_id(sim.world()).unwrap(),
    );
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_rgb(
            &sim,
            &session,
            &scope,
            config("cardinality", 1024),
            "@/m116@/cardinality/trigger".into(),
        ),
        Err(CameraOutputError::MultipleCameras)
    ));
    assert_eq!(
        (
            sim.elapsed(),
            sim.world().entities().len(),
            gz_sim_core::next_entity_id(sim.world()).unwrap()
        ),
        before
    );
    assert!(scope.entries.lock().unwrap().is_empty());
    assert_eq!(scope.owners.load(Ordering::Relaxed), 0);
    sim.world_mut().entity_mut(second).despawn();
    let owner = prepare_owner(&sim, &session, &scope, "cardinality", 1024);
    assert!(!pending(&owner));
    assert_eq!(scope.entries.lock().unwrap().len(), 3);
    assert_eq!(scope.owners.load(Ordering::Relaxed), 1);
    assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
    assert_eq!(sim.elapsed(), Duration::ZERO);
    drop(owner);
    let deadline = Instant::now() + Duration::from_secs(5);
    while scope.owners.load(Ordering::Relaxed) != 0 {
        assert!(Instant::now() < deadline, "repaired owner did not retire");
        std::thread::yield_now();
    }
    assert!(scope.entries.lock().unwrap().is_empty());
}

#[test]
fn closed_session_pump_clears_pending_and_holds_keys_until_captured_callback_retires() {
    let sim = load();
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut owner = prepare_owner(&sim, &session, &scope, "closed-pump", 1024);
    let captured = Arc::clone(&owner.output.trigger.as_ref().unwrap().state);
    valid(&owner, &session, false);
    assert!(pending(&owner));
    let before = (
        sim.elapsed(),
        sim.epoch(),
        owner.output.next_id,
        owner.output.sequence,
    );
    session.close().wait().unwrap();
    assert!(matches!(
        owner.output.pump(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
    assert_eq!(
        (
            sim.elapsed(),
            sim.epoch(),
            owner.output.next_id,
            owner.output.sequence
        ),
        before
    );
    assert!(!captured.active.load(Ordering::Acquire));
    assert!(!captured.pending.load(Ordering::Acquire));
    assert!(owner.output.client.is_none() && owner.output.acquisition.is_none());
    assert_eq!(scope.entries.lock().unwrap().len(), 3);
    drop(owner);
    assert_eq!(
        scope.entries.lock().unwrap().len(),
        3,
        "captured callback lost its atomic three-key reservation before quiescence"
    );
    assert_eq!(scope.owners.load(Ordering::Relaxed), 1);
    drop(captured);
    let deadline = Instant::now() + Duration::from_secs(5);
    while scope.owners.load(Ordering::Relaxed) != 0 {
        assert!(
            Instant::now() < deadline,
            "closed callback did not relinquish its reservation"
        );
        std::thread::yield_now();
    }
    assert!(scope.entries.lock().unwrap().is_empty());
    assert_eq!(sim.elapsed(), Duration::ZERO);
}
