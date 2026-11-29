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

fn source() -> String {
    include_str!("../fixtures/m6-depth.sdf")
        .replace("<camera>", "<camera><triggered>true</triggered>")
}
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m117-private",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn session() -> Session {
    zenoh::open(zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()).wait().unwrap()
}
fn config(suffix: &str, limit: usize) -> CameraOutputConfig {
    CameraOutputConfig {
        origin: [0.; 3],
        frame_id: "m117/depth".into(),
        image_key: format!("@/m117@/{suffix}/image"),
        info_key: format!("@/m117@/{suffix}/info"),
        worker_path: "/nonexistent/worker".into(),
        max_message_bytes: NonZeroUsize::new(limit).unwrap(),
    }
}
fn owner(
    sim: &Simulation,
    session: &Session,
    scope: &CameraWriterScope,
    suffix: &str,
    limit: usize,
) -> ScheduledCameraOutput {
    ScheduledCameraOutput::prepare_triggered_depth(
        sim,
        session,
        scope,
        config(suffix, limit),
        format!("@/m117@/{suffix}/trigger"),
    )
    .unwrap()
    .unwrap()
}
fn sample(session: &Session, bytes: &[u8], kind: Option<&str>) -> zenoh::sample::Sample {
    let tap = session.declare_subscriber("@/m117@/tap").wait().unwrap();
    let put = session.put("@/m117@/tap", bytes.to_vec());
    if let Some(kind) = kind {
        put.attachment(kind.to_owned()).wait().unwrap();
    } else {
        put.wait().unwrap();
    }
    tap.recv_timeout(Duration::from_secs(5)).unwrap().unwrap()
}
fn event(owner: &ScheduledCameraOutput, session: &Session, bytes: &[u8], kind: Option<&str>) {
    owner
        .output
        .trigger
        .as_ref()
        .unwrap()
        .state
        .receive(sample(session, bytes, kind));
}
fn boolean(owner: &ScheduledCameraOutput, session: &Session, value: bool) {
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
fn receive(
    infos: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
) -> Duration {
    let packet = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    let info = CameraInfo::decode(packet.payload().to_bytes().as_ref()).unwrap();
    assert_eq!((info.width, info.height), (64, 64));
    let header = info.header.unwrap();
    assert_eq!(header.data[0].value, ["m117/depth"]);
    let k = info.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    assert!((k[0] - 32.).abs() < 1e-12);
    assert!((k[4] - 32.).abs() < 1e-12);
    assert_eq!((k[2], k[5]), (32., 32.));
    let stamp = header.stamp.unwrap();
    Duration::new(
        stamp.sec.try_into().unwrap(),
        stamp.nsec.try_into().unwrap(),
    )
}

#[test]
fn depth_selection_preserves_legacy_rgb_refusal_and_readonly_cardinality() {
    let mut sim = load(&source());
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let id = sim
        .world()
        .iter_entities()
        .find(|n| n.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    for rgb in [false, true] {
        let result = if rgb {
            CameraOutput::new_triggered_rgb(
                &sim,
                &session,
                &scope,
                id,
                config("domain", 1024),
                "@/m117@/domain/trigger".into(),
            )
        } else {
            CameraOutput::new(&sim, &session, &scope, id, config("domain", 1024))
        };
        assert!(
            matches!(result,Err(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(actual))) if actual==id)
        );
        assert!(scope.entries.lock().unwrap().is_empty());
    }
    let empty = Simulation::new(Duration::from_millis(1)).unwrap();
    assert!(
        ScheduledCameraOutput::prepare_triggered_depth(
            &empty,
            &session,
            &scope,
            config("empty", 1024),
            "@/m117@/empty/trigger".into()
        )
        .unwrap()
        .is_none()
    );
    let sensor = sim
        .world()
        .iter_entities()
        .find_map(|n| n.get::<CameraSensor>())
        .unwrap()
        .clone();
    let extra = sim.world_mut().spawn(sensor).id();
    let before = (
        sim.elapsed(),
        gz_sim_core::next_entity_id(sim.world()).unwrap(),
    );
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_depth(
            &sim,
            &session,
            &scope,
            config("domain", 1024),
            "@/m117@/domain/trigger".into()
        ),
        Err(CameraOutputError::MultipleCameras)
    ));
    assert_eq!(
        (
            sim.elapsed(),
            gz_sim_core::next_entity_id(sim.world()).unwrap()
        ),
        before
    );
    sim.world_mut().entity_mut(extra).despawn();
    let depth = owner(&sim, &session, &scope, "domain", 1024);
    assert_eq!(
        depth.output.trigger.as_ref().unwrap().kind,
        TriggeredKind::Depth
    );
    let box_id = sim
        .world()
        .iter_entities()
        .find(|node| {
            node.get::<Name>()
                .is_some_and(|name| name.0 == "default::target::body::box")
        })
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    match TriggeredKind::Depth.extract(&sim, id, 1, [0.; 3]).unwrap() {
        gz_render_protocol::Request::CalibratedDepthSnapshot { visuals, .. } => {
            assert_eq!(visuals.len(), 1);
            assert_eq!(visuals[0].id, box_id);
            assert_eq!(visuals[0].size, [2.; 3]);
        }
        other => panic!("box-only fixture requires a calibrated depth snapshot, got {other:?}"),
    }
    assert_eq!(scope.entries.lock().unwrap().len(), 3);
    assert!(!pending(&depth));
    drop(depth);
    let rgb = load(&source().replace("type=\"depth_camera\"", "type=\"camera\""));
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_depth(
            &rgb,
            &session,
            &scope,
            config("rgb", 1024),
            "@/m117@/rgb/trigger".into()
        ),
        Err(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(_)))
    ));
    let periodic = load(&source().replace(
        "<triggered>true</triggered>",
        "<triggered>false</triggered>",
    ));
    assert!(matches!(
        ScheduledCameraOutput::prepare_triggered_depth(
            &periodic,
            &session,
            &scope,
            config("periodic", 1024),
            "@/m117@/periodic/trigger".into()
        ),
        Err(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(_)))
    ));
    assert!(scope.entries.lock().unwrap().is_empty());
}

#[test]
fn depth_boolean_bounds_and_early_info_preserve_one_bit_and_periodic_phase() {
    let mut sim = load(&source());
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut depth = owner(&sim, &session, &scope, "early", 1024);
    let infos = session
        .declare_subscriber("@/m117@/early/info")
        .wait()
        .unwrap();
    for value in [false, true, false] {
        boolean(&depth, &session, value);
    }
    let mut exact = vec![0x1a, 62];
    exact.extend([0; 62]);
    event(&depth, &session, &exact, Some("gz.msgs.Boolean"));
    assert!(pending(&depth));
    for (bytes, kind) in [
        (vec![0x80], Some("gz.msgs.Boolean")),
        (vec![0; 65], Some("gz.msgs.Boolean")),
        (vec![], Some("gz.msgs.Double")),
        (vec![], None),
    ] {
        event(&depth, &session, &bytes, kind);
        assert!(pending(&depth));
        depth.output.clear_trigger();
        event(&depth, &session, &bytes, kind);
        assert!(!pending(&depth));
        boolean(&depth, &session, false);
    }
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    sim.step_exact(1).unwrap();
    assert_eq!(
        depth.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(1));
    assert!(!pending(&depth));
    assert!(depth.schedule.is_due(Duration::ZERO));
    boolean(&depth, &session, true);
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    sim.step_exact(19).unwrap();
    assert_eq!(
        depth.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(20));
    assert!(depth.schedule.is_due(Duration::ZERO));
    sim.step_exact(200).unwrap();
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(infos.try_recv().unwrap().is_none());
    assert!(depth.output.client.is_none() && depth.output.acquisition.is_none());
    assert_eq!((depth.output.sequence, depth.output.next_id), (0, 1));
}

#[test]
fn depth_pause_busy_inactive_no_demand_and_worker_retirement_keep_forced_policy() {
    let mut sim = load(&source());
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let mut depth = owner(&sim, &session, &scope, "defer", 1024);
    boolean(&depth, &session, false);
    sim.set_paused(true);
    sim.tick().unwrap();
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    depth.set_active(false);
    sim.step_exact(1).unwrap();
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    depth.set_active(true);
    depth.output.acquisition = Some(crate::Acquisition {
        stamp: gz_render_protocol::Stamp {
            epoch: sim.epoch(),
            seconds: 0,
            nanoseconds: 1_000_000,
        },
        capture_id: 2,
        depth: true,
        phase: crate::Phase::SnapshotReply,
    });
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    assert_eq!(depth.output.request(&sim).unwrap(), Progress::NoDemand);
    assert!(pending(&depth));
    depth.output.acquisition = None;
    assert_eq!(depth.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert!(!pending(&depth));
    assert!(depth.output.client.is_none());
    assert!(depth.schedule.is_due(Duration::ZERO));
    let infos = session
        .declare_subscriber("@/m117@/defer/info")
        .wait()
        .unwrap();
    boolean(&depth, &session, true);
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(pending(&depth));
    depth.retire();
    assert!(!pending(&depth));
    assert!(
        depth
            .output
            .trigger
            .as_ref()
            .unwrap()
            .state
            .active
            .load(Ordering::Acquire)
    );
    boolean(&depth, &session, false);
    sim.step_exact(1).unwrap();
    assert_eq!(
        depth.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    assert_eq!(receive(&infos), Duration::from_millis(2));
    assert_eq!(depth.request_due(&sim).unwrap(), None);
    assert!(infos.try_recv().unwrap().is_none());
    assert!(depth.output.client.is_none());
}

#[test]
fn depth_terminal_generations_retain_callback_keys_until_quiescence_and_recover() {
    for action in ["time", "loaded", "removal", "drift", "session"] {
        let mut sim = load(&source());
        let session = session();
        let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
        let mut depth = owner(&sim, &session, &scope, "lifetime", 1024);
        let state = Arc::clone(&depth.output.trigger.as_ref().unwrap().state);
        let old_event = sample(&session, &[], Some("gz.msgs.Boolean"));
        boolean(&depth, &session, true);
        let camera = sim
            .world()
            .iter_entities()
            .find(|n| n.contains::<CameraSensor>())
            .unwrap()
            .id();
        let original = sim.world().get::<CameraSensor>(camera).unwrap().clone();
        match action {
            "time" => sim.reset().unwrap(),
            "loaded" => {
                reset_loaded_world(&mut sim, |_| ()).unwrap();
            }
            "removal" => {
                let id = sim
                    .world()
                    .iter_entities()
                    .find(|n| n.get::<Name>().is_some_and(|n| n.0 == "default::rig"))
                    .unwrap()
                    .get::<EntityId>()
                    .unwrap()
                    .get();
                remove_model(&mut sim, id).unwrap();
            }
            "drift" => {
                let mut changed = original.clone();
                Arc::make_mut(&mut changed.0).topic = "/changed".into();
                sim.world_mut().entity_mut(camera).insert(changed);
            }
            "session" => session.close().wait().unwrap(),
            _ => unreachable!(),
        }
        let before = (sim.elapsed(), sim.epoch());
        if action == "session" {
            assert!(matches!(
                depth.output.pump(&sim),
                Err(CameraOutputError::SessionClosed)
            ));
        } else {
            assert!(matches!(
                depth.request_due(&sim),
                Err(CameraOutputError::OwnerInvalid)
            ));
        }
        assert_eq!((sim.elapsed(), sim.epoch()), before);
        assert!(!state.active.load(Ordering::Acquire));
        assert!(!state.pending.load(Ordering::Acquire));
        assert!(depth.output.acquisition.is_none() && depth.output.client.is_none());
        drop(depth);
        state.receive(old_event);
        assert!(!state.pending.load(Ordering::Acquire));
        assert_eq!(scope.entries.lock().unwrap().len(), 3);
        if action == "drift" {
            sim.world_mut().entity_mut(camera).insert(original);
        }
        if action == "removal" {
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
        drop(state);
        let deadline = Instant::now() + Duration::from_secs(5);
        while scope.owners.load(Ordering::Relaxed) != 0 {
            assert!(Instant::now() < deadline);
            std::thread::yield_now();
        }
        assert!(scope.entries.lock().unwrap().is_empty());
        let fresh_session = if session.is_closed() {
            self::session()
        } else {
            session.clone()
        };
        let repaired = owner(&sim, &fresh_session, &scope, "lifetime", 1024);
        assert!(!pending(&repaired));
        assert_eq!(scope.entries.lock().unwrap().len(), 3);
        drop(repaired);
    }
}

#[test]
fn depth_key_and_global_payload_refusals_do_not_leave_partial_reservations() {
    let mut sim = load(&source());
    let session = session();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    for key in [
        "@/m117@/bad/image",
        "wild/**",
        "@/m117@/bad//trigger",
        "@/m117@/bad trigger",
    ] {
        assert!(
            ScheduledCameraOutput::prepare_triggered_depth(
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
    let mut depth = owner(&sim, &session, &scope, "limit", 1);
    boolean(&depth, &session, true);
    assert!(!pending(&depth));
    boolean(&depth, &session, false);
    assert!(pending(&depth));
    assert_eq!(sim.elapsed(), Duration::ZERO);
    assert_eq!(depth.output.next_id, 1);
    let infos = session
        .declare_subscriber("@/m117@/limit/info")
        .wait()
        .unwrap();
    sim.step_exact(1).unwrap();
    assert!(
        matches!(depth.request_due(&sim),Err(CameraOutputError::PublicationTooLarge { limit:1,size }) if size>1)
    );
    assert!(!pending(&depth));
    assert!(
        !depth
            .output
            .trigger
            .as_ref()
            .unwrap()
            .state
            .active
            .load(Ordering::Acquire)
    );
    assert!(matches!(
        depth.request_due(&sim),
        Err(CameraOutputError::OwnerInvalid)
    ));
    assert_eq!((depth.output.next_id, depth.output.sequence), (1, 0));
    assert!(depth.output.client.is_none() && depth.output.acquisition.is_none());
    assert!(infos.try_recv().unwrap().is_none());
    drop(depth);
}
