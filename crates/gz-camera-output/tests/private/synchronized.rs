// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::test_isolation as isolation;
use gz_sim_proto::msgs::{CameraInfo, Image};
use gz_sim_scene::{PhysicsEngine, WorldPose, load_world_with_sdf_step, reset_loaded_world};
const SOURCE: &str = include_str!("../fixtures/synchronized-rgbd.sdf");
fn simulation(source: &str) -> Simulation {
    load_world_with_sdf_step(
        source,
        "synchronized-rgbd.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn config() -> zenoh::Config {
    let mut c = zenoh::Config::default();
    for (k, v) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        c.insert_json5(k, v).unwrap();
    }
    c
}
fn configs() -> [CameraOutputConfig; 2] {
    std::array::from_fn(|i| CameraOutputConfig {
        origin: [0.; 3],
        frame_id: "rgbd_optical".into(),
        image_key: format!("@/r11@/{i}/image"),
        depth_key: None,
        info_key: format!("@/r11@/{i}/info"),
        worker_path: "/nonexistent/r11-worker".into(),
        max_message_bytes: NonZeroUsize::new(65536).unwrap(),
    })
}
fn setup(sim: &Simulation) -> (SynchronizedRgbdOutput, Session, CameraWriterScope) {
    let session = zenoh::open(config()).wait().unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = SynchronizedRgbdOutput::new(
        sim,
        &session,
        &scope,
        synchronized_rgbd_ids(sim).unwrap(),
        configs(),
    )
    .unwrap();
    (owner, session, scope)
}
fn mutate_camera(sim: &mut Simulation, index: usize, f: impl FnOnce(&mut sdformat::Sensor)) {
    let e = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<CameraSensor>().is_some_and(|s| {
                usize::from(
                    s.0.effective_type()
                        .is_some_and(|kind| kind.as_str() == "depth_camera"),
                ) == index
            })
        })
        .unwrap()
        .id();
    f(Arc::make_mut(
        &mut sim.world_mut().get_mut::<CameraSensor>(e).unwrap().0,
    ));
}
fn stamp(sim: &Simulation) -> Stamp {
    Stamp {
        epoch: sim.epoch(),
        seconds: sim.elapsed().as_secs(),
        nanoseconds: sim.elapsed().subsec_nanos(),
    }
}
fn depth() -> Vec<u8> {
    (0..4096).flat_map(|_| 2.5_f32.to_le_bytes()).collect()
}

#[test]
fn synchronized_admission_requires_loaded_coincident_pair_and_truthful_matrices() {
    let sim = simulation(SOURCE);
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let request = extract_synchronized_rgbd(&sim, ids, 7, [0.; 3]).unwrap();
    let Request::CalibratedRgbdShapeSnapshot {
        request_id,
        stamp,
        camera,
        ..
    } = request
    else {
        panic!("paired request required")
    };
    assert_eq!(request_id, 7);
    assert_eq!((stamp.epoch, stamp.seconds, stamp.nanoseconds), (0, 0, 0));
    assert_eq!((camera.width, camera.height), (64, 64));
    assert!(extract_synchronized_rgbd(&sim, [ids[1], ids[0]], 7, [0.; 3]).is_err());
    for fault in 0..11 {
        let mut sim = simulation(SOURCE);
        mutate_camera(&mut sim, 1, |s| {
            if fault == 0 {
                s.update_rate = 50.;
            }
            if fault == 1 {
                s.frame_id = "another_optical".into();
            }
            if fault == 2 {
                s.frame_id.clear();
                s.gz_frame_id = Some(String::new());
            }
            if fault == 3 {
                s.kind = "camera".into();
            }
            let sdformat::SensorConfig::Camera(c) = &mut s.config else {
                unreachable!()
            };
            match fault {
                4 => c.image_width = 320,
                5 => c.near_clip = 0.2,
                6 => c.visibility_mask = 1,
                7 => {
                    c.lens.has_intrinsics = true;
                    c.lens.intrinsics.fx = 32.;
                    c.lens.intrinsics.fy = 32.;
                    c.lens.intrinsics.cx = 32.;
                    c.lens.intrinsics.cy = 32.;
                    c.lens.intrinsics.skew = 1.;
                }
                8 => {
                    c.lens.has_projection = true;
                    c.lens.projection.fx = 31.;
                    c.lens.projection.fy = 32.;
                    c.lens.projection.cx = 32.;
                    c.lens.projection.cy = 32.;
                }
                9 => {
                    c.lens.has_projection = true;
                    c.lens.projection.fx = 32.;
                    c.lens.projection.fy = 32.;
                    c.lens.projection.cx = 32.;
                    c.lens.projection.cy = 32.;
                    c.lens.projection.tx = 1.;
                }
                10 => s.update_rate = f64::NAN,
                _ => {}
            }
        });
        assert!(synchronized_rgbd_ids(&sim).is_err(), "fault {fault}");
        assert_eq!((sim.elapsed(), sim.epoch()), (Duration::ZERO, 0));
    }
    for fault in 0..4 {
        let mut sim = simulation(SOURCE);
        let ids = synchronized_rgbd_ids(&sim).unwrap();
        let e = entity_by_id(sim.world(), ids[1]).unwrap();
        match fault {
            0 => {
                sim.world_mut().entity_mut(e).remove::<CameraSensor>();
            }
            1 => {
                let sensor = sim.world().get::<CameraSensor>(e).unwrap().clone();
                sim.world_mut().spawn(sensor);
            }
            2 => {
                let world = sim
                    .world()
                    .iter_entities()
                    .find(|e| e.get::<EntityKind>() == Some(&EntityKind::World))
                    .unwrap()
                    .id();
                sim.world_mut().entity_mut(e).insert(ChildOf(world));
            }
            3 => {
                sim.world_mut()
                    .entity_mut(e)
                    .remove::<gz_sim_core::EntityId>();
            }
            _ => unreachable!(),
        }
        assert!(
            synchronized_rgbd_ids(&sim).is_err(),
            "identity/count/parent fault {fault}"
        );
    }
    let mut calibrated = simulation(SOURCE);
    for index in 0..2 {
        mutate_camera(&mut calibrated, index, |s| {
            let sdformat::SensorConfig::Camera(c) = &mut s.config else {
                unreachable!()
            };
            c.lens.has_intrinsics = true;
            c.lens.intrinsics.fx = 40.;
            c.lens.intrinsics.fy = 36.;
            c.lens.intrinsics.cx = 29.;
            c.lens.intrinsics.cy = 35.;
            c.lens.intrinsics.skew = 0.;
            c.lens.has_projection = true;
            c.lens.projection.fx = 40.;
            c.lens.projection.fy = 36.;
            c.lens.projection.cx = 29.;
            c.lens.projection.cy = 35.;
            c.lens.projection.tx = 0.;
            c.lens.projection.ty = 0.;
        });
    }
    let ids = synchronized_rgbd_ids(&calibrated).unwrap();
    let Request::CalibratedRgbdShapeSnapshot { camera, .. } =
        extract_synchronized_rgbd(&calibrated, ids, 1, [0.; 3]).unwrap()
    else {
        unreachable!()
    };
    assert_eq!(
        [camera.fx, camera.fy, camera.cx, camera.cy],
        [40., 36., 29., 35.]
    );
    for local in [true, false] {
        let mut sim = simulation(SOURCE);
        let ids = synchronized_rgbd_ids(&sim).unwrap();
        let e = entity_by_id(sim.world(), ids[1]).unwrap();
        if local {
            sim.world_mut()
                .get_mut::<LocalPose>(e)
                .unwrap()
                .0
                .translation[0] = 0.1;
        } else {
            sim.world_mut().get_mut::<WorldPose>(e).unwrap().translation[0] = 0.1;
        }
        assert!(synchronized_rgbd_ids(&sim).is_err());
    }
}

#[test]
fn synchronized_preflight_covers_all_keys_worker_origin_and_both_message_budgets() {
    let sim = simulation(SOURCE);
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    for fault in 0..9 {
        let mut c = configs();
        match fault {
            0 => c[1].image_key = c[0].info_key.clone(),
            1 => c[1].info_key = "invalid**".into(),
            2 => c[1].origin[0] = 1.,
            3 => c[0].worker_path = "relative".into(),
            4 => c[1].frame_id = "different".into(),
            5 => c[0].max_message_bytes = NonZeroUsize::new(1).unwrap(),
            6 => c[1].max_message_bytes = NonZeroUsize::new(16000).unwrap(),
            7 => c[0].origin[0] = f64::NAN,
            8 => c[1].worker_path = "/different/r11-worker".into(),
            _ => unreachable!(),
        }
        assert!(
            preflight(&sim, ids, [&c[0], &c[1]]).is_err(),
            "fault {fault}"
        );
    }
    let c = configs();
    preflight(&sim, ids, [&c[0], &c[1]]).unwrap();
    assert_eq!((sim.elapsed(), sim.epoch()), (Duration::ZERO, 0));
}

#[test]
fn synchronized_reservations_rollback_second_writer_failure_and_release_all_four() {
    if isolation::child(
        "synchronized::tests::synchronized_reservations_rollback_second_writer_failure_and_release_all_four",
        30,
    ) {
        return;
    }
    let sim = simulation(SOURCE);
    let session = zenoh::open(config()).wait().unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    assert!(matches!(
        SynchronizedRgbdOutput::new(&sim, &session, &scope, ids, configs()),
        Err(CameraOutputError::WriterLimit)
    ));
    assert!(scope.entries.lock().unwrap().is_empty());
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = SynchronizedRgbdOutput::new(&sim, &session, &scope, ids, configs()).unwrap();
    assert_eq!(scope.entries.lock().unwrap().len(), 4);
    assert!(matches!(
        SynchronizedRgbdOutput::new(&sim, &session, &scope, ids, configs()),
        Err(CameraOutputError::AlreadyPublishing)
    ));
    drop(owner);
    assert!(scope.entries.lock().unwrap().is_empty());
    assert!(!session.is_closed());
    session.close().wait().unwrap();
}

#[test]
fn synchronized_lone_image_does_not_consume_and_info_only_preserves_common_phase() {
    if isolation::child(
        "synchronized::tests::synchronized_lone_image_does_not_consume_and_info_only_preserves_common_phase",
        30,
    ) {
        return;
    }
    let mut sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r11@/0/image").wait().unwrap();
    assert_eq!(o.demand(&sim).unwrap(), [(true, false), (false, false)]);
    sim.step_exact(1).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert!(o.last_attempt.is_none() && o.schedule.is_due(sim.elapsed()));
    assert!(o.client.is_none());
    let infos: Vec<_> = (0..2)
        .map(|i| {
            session
                .declare_subscriber(format!("@/r11@/{i}/info"))
                .wait()
                .unwrap()
        })
        .collect();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::InfoPublished));
    let messages: Vec<_> = infos
        .iter()
        .map(|s| {
            CameraInfo::decode(
                s.recv_timeout(Duration::from_secs(3))
                    .unwrap()
                    .unwrap()
                    .payload()
                    .to_bytes()
                    .as_ref(),
            )
            .unwrap()
        })
        .collect();
    assert_eq!(messages[0], messages[1]);
    assert_eq!(
        messages[0]
            .header
            .as_ref()
            .unwrap()
            .stamp
            .as_ref()
            .unwrap()
            .nsec,
        1_000_000
    );
    assert_eq!(o.request_due(&sim).unwrap(), None);
    assert!(o.client.is_none() && o.acquisition.is_none());
    sim.step_exact(8).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), None);
    sim.step_exact(1).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::InfoPublished));
    for s in &infos {
        let _ = s.recv_timeout(Duration::from_secs(3)).unwrap().unwrap();
    }
    // A late observation produces one current sample, never a catch-up backlog.
    sim.step_exact(34).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::InfoPublished));
    assert_eq!(o.request_due(&sim).unwrap(), None);
    assert!(!o.schedule.is_due(sim.elapsed()));
    for s in &infos {
        let _ = s.recv_timeout(Duration::from_secs(3)).unwrap().unwrap();
        assert!(s.try_recv().unwrap().is_none());
    }
    assert!(rgb.try_recv().unwrap().is_none());
    assert!(o.diagnostics().is_none());
    drop((o, infos, rgb));
    session.close().wait().unwrap();
}

#[test]
fn synchronized_busy_and_failed_admission_do_not_retry_or_consume_a_second_period() {
    if isolation::child(
        "synchronized::tests::synchronized_busy_and_failed_admission_do_not_retry_or_consume_a_second_period",
        30,
    ) {
        return;
    }
    let mut sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let _infos = session.declare_subscriber("@/r11@/0/info").wait().unwrap();
    sim.step_exact(1).unwrap();
    o.acquisition = Some(PairAcquisition {
        stamp: stamp(&sim),
        capture_id: 2,
        phase: PairPhase::CaptureReply,
    });
    assert!(matches!(o.request_due(&sim), Err(CameraOutputError::Busy)));
    assert!(
        o.last_attempt.is_none() && o.schedule.is_due(sim.elapsed()) && o.acquisition.is_some()
    );
    o.acquisition = None;
    o.endpoints[0].limit = NonZeroUsize::new(1).unwrap();
    assert!(matches!(
        o.request_due(&sim),
        Err(CameraOutputError::PublicationTooLarge { .. })
    ));
    assert_eq!(o.last_attempt, Some(sim.elapsed()));
    assert!(!o.schedule.is_due(sim.elapsed()));
    assert_eq!(o.request_due(&sim).unwrap(), None);
    assert!(o.client.is_none());
    drop(o);
    session.close().wait().unwrap();
}

#[test]
fn synchronized_both_planes_validate_before_first_put_and_share_stamp_sequence() {
    if isolation::child(
        "synchronized::tests::synchronized_both_planes_validate_before_first_put_and_share_stamp_sequence",
        30,
    ) {
        return;
    }
    let sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let subscribers: Vec<_> = (0..2)
        .map(|i| {
            session
                .declare_subscriber(format!("@/r11@/{i}/image"))
                .wait()
                .unwrap()
        })
        .collect();
    let time = Stamp {
        epoch: 0,
        seconds: 3,
        nanoseconds: 17,
    };
    let rgba = vec![17; 16384];
    let metres = depth();
    // A corrupt RGB plane cannot leak an otherwise valid depth plane either.
    assert!(matches!(
        o.publish_planes(time, &[], &metres),
        Err(CameraOutputError::Message(CameraMessageError::InvalidFrame))
    ));
    assert_eq!(o.sequence, 0);
    for sub in &subscribers {
        assert!(sub.try_recv().unwrap().is_none());
    }
    for bad in [
        Vec::new(),
        vec![0; 16384],
        (0..4096).flat_map(|_| f32::NAN.to_le_bytes()).collect(),
    ] {
        assert!(o.publish_planes(time, &rgba, &bad).is_err());
        assert_eq!(o.sequence, 0);
        for sub in &subscribers {
            assert!(sub.try_recv().unwrap().is_none());
        }
    }
    o.endpoints[1].limit = NonZeroUsize::new(1).unwrap();
    assert!(matches!(
        o.publish_planes(time, &rgba, &metres),
        Err(CameraOutputError::PublicationTooLarge { .. })
    ));
    assert_eq!(o.sequence, 0);
    assert!(subscribers[0].try_recv().unwrap().is_none());
    o.endpoints[1].limit = NonZeroUsize::new(65536).unwrap();
    o.sequence = u64::MAX;
    assert!(matches!(
        o.publish_planes(time, &rgba, &metres),
        Err(CameraOutputError::IdExhausted)
    ));
    for sub in &subscribers {
        assert!(sub.try_recv().unwrap().is_none());
    }
    o.sequence = 0;
    o.publish_planes(time, &rgba, &metres).unwrap();
    let images: Vec<_> = subscribers
        .iter()
        .map(|s| {
            Image::decode(
                s.recv_timeout(Duration::from_secs(3))
                    .unwrap()
                    .unwrap()
                    .payload()
                    .to_bytes()
                    .as_ref(),
            )
            .unwrap()
        })
        .collect();
    assert_eq!(images[0].header, images[1].header);
    assert_eq!(images[0].header.as_ref().unwrap().data[1].value, ["0"]);
    assert_eq!(
        (images[0].width, images[0].height, images[0].step),
        (64, 64, 192)
    );
    assert_eq!(
        (images[1].width, images[1].height, images[1].step),
        (64, 64, 256)
    );
    assert_eq!(images[0].data, vec![17; 12288]);
    assert_eq!(images[1].data, metres);
    assert_eq!(o.sequence, 1);
    drop((o, subscribers));
    session.close().wait().unwrap();
}

#[test]
fn synchronized_binding_drift_precedes_paused_no_demand_and_reset_invalidates_both() {
    if isolation::child(
        "synchronized::tests::synchronized_binding_drift_precedes_paused_no_demand_and_reset_invalidates_both",
        30,
    ) {
        return;
    }
    for fault in 0..5 {
        let mut sim = simulation(SOURCE);
        let (mut o, session, _scope) = setup(&sim);
        sim.set_paused(true);
        o.acquisition = Some(PairAcquisition {
            stamp: stamp(&sim),
            capture_id: 2,
            phase: PairPhase::CaptureReply,
        });
        let e = entity_by_id(sim.world(), o.ids[1]).unwrap();
        match fault {
            0 => {
                sim.world_mut()
                    .get_mut::<LocalPose>(e)
                    .unwrap()
                    .0
                    .translation[0] = 1.;
            }
            1 => {
                let old = sim
                    .world()
                    .get::<CameraSensor>(e)
                    .unwrap()
                    .0
                    .as_ref()
                    .clone();
                sim.world_mut().get_mut::<CameraSensor>(e).unwrap().0 = Arc::new(old);
            }
            2 => {
                sim.world_mut()
                    .entity_mut(e)
                    .remove::<gz_sim_core::EntityId>();
            }
            3 => {
                sim.world_mut().entity_mut(e).despawn();
            }
            4 => reset_loaded_world(&mut sim, |_| ()).unwrap(),
            _ => unreachable!(),
        }
        // Advisory reads must refuse the changed binding without cancelling it.
        assert!(matches!(
            o.demand(&sim),
            Err(CameraOutputError::OwnerInvalid)
        ));
        assert!(o.acquisition.is_some());
        assert!(
            matches!(o.request_due(&sim), Err(CameraOutputError::OwnerInvalid)),
            "fault {fault}"
        );
        assert!(o.acquisition.is_none() && o.invalidated);
        o.retire();
        assert!(o.invalidated);
        drop(o);
        session.close().wait().unwrap();
    }
}

#[test]
fn synchronized_image_withdrawal_retires_whole_pending_client_before_paused_info() {
    if isolation::child(
        "synchronized::tests::synchronized_image_withdrawal_retires_whole_pending_client_before_paused_info",
        30,
    ) {
        return;
    }
    let mut sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r11@/0/image").wait().unwrap();
    let depth = session.declare_subscriber("@/r11@/1/image").wait().unwrap();
    let info = session.declare_subscriber("@/r11@/0/info").wait().unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::Pending));
    let lifetime = o.diagnostics().unwrap().1;
    assert!(o.acquisition.is_some());
    let _ = info.recv_timeout(Duration::from_secs(3)).unwrap().unwrap();
    drop(depth);
    sim.set_paused(true);
    sim.tick().unwrap();
    // Read-only demand/diagnostics do not cancel or start another client.
    assert_eq!(o.demand(&sim).unwrap(), [(true, true), (false, false)]);
    assert!(o.acquisition.is_some());
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::RetireRequired));
    assert!(o.acquisition.is_none() && o.retiring);
    assert!(info.try_recv().unwrap().is_none());
    // No Info or replacement acquisition is admitted while retirement owns the slot.
    assert!(matches!(
        o.request_due(&sim),
        Err(CameraOutputError::RetireRequired)
    ));
    assert_eq!(o.pump(&sim).unwrap(), Progress::RetireRequired);
    assert!(info.try_recv().unwrap().is_none());
    o.retire();
    assert!(lifetime.is_retired());
    assert!(o.diagnostics().is_none());
    assert_eq!(o.request_due(&sim).unwrap(), None);
    sim.step_exact(9).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::InfoPublished));
    assert!(o.diagnostics().is_none());
    let _ = info.recv_timeout(Duration::from_secs(3)).unwrap().unwrap();
    drop((o, rgb, info));
    session.close().wait().unwrap();
}

#[test]
fn synchronized_closed_session_invalidates_pending_pair_without_publication() {
    if isolation::child(
        "synchronized::tests::synchronized_closed_session_invalidates_pending_pair_without_publication",
        30,
    ) {
        return;
    }
    let sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    o.acquisition = Some(PairAcquisition {
        stamp: stamp(&sim),
        capture_id: 2,
        phase: PairPhase::Publish {
            rgba: vec![0; 16384],
            metres_le: depth(),
        },
    });
    session.close().wait().unwrap();
    assert!(matches!(
        o.demand(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
    assert!(o.acquisition.is_some(), "read-only demand does not cancel");
    assert!(matches!(
        o.pump(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
    assert!(o.acquisition.is_none());
    assert_eq!(o.sequence, 0);
    assert!(o.client.is_none());
}

#[test]
fn synchronized_info_only_does_not_require_ipc_ids_but_image_exhaustion_precedes_every_put() {
    if isolation::child(
        "synchronized::tests::synchronized_info_only_does_not_require_ipc_ids_but_image_exhaustion_precedes_every_put",
        30,
    ) {
        return;
    }
    let mut sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let info = session.declare_subscriber("@/r11@/0/info").wait().unwrap();
    o.next_id = u64::MAX;
    sim.step_exact(1).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::InfoPublished));
    let packet = CameraInfo::decode(
        info.recv_timeout(Duration::from_secs(3))
            .unwrap()
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
    )
    .unwrap();
    assert_eq!(packet.header.unwrap().stamp.unwrap().nsec, 1_000_000);
    assert_eq!(o.next_id, u64::MAX);
    assert_eq!(o.sequence, 0);
    assert!(o.client.is_none() && o.acquisition.is_none());
    let images: Vec<_> = (0..2)
        .map(|i| {
            session
                .declare_subscriber(format!("@/r11@/{i}/image"))
                .wait()
                .unwrap()
        })
        .collect();
    assert_eq!(o.demand(&sim).unwrap(), [(true, true), (true, false)]);
    sim.step_exact(9).unwrap();
    assert!(matches!(
        o.request_due(&sim),
        Err(CameraOutputError::IdExhausted)
    ));
    assert_eq!(o.last_attempt, Some(sim.elapsed()));
    assert!(!o.schedule.is_due(sim.elapsed()));
    assert!(info.try_recv().unwrap().is_none());
    for sub in &images {
        assert!(sub.try_recv().unwrap().is_none());
    }
    assert_eq!(o.next_id, u64::MAX);
    assert_eq!(o.sequence, 0);
    assert!(o.client.is_none() && o.acquisition.is_none());
    assert_eq!(o.request_due(&sim).unwrap(), None);
    drop((o, images, info));
    session.close().wait().unwrap();
}

#[test]
fn synchronized_terminal_worker_startup_failure_clears_the_slot_without_retrying_the_cut() {
    if isolation::child(
        "synchronized::tests::synchronized_terminal_worker_startup_failure_clears_the_slot_without_retrying_the_cut",
        30,
    ) {
        return;
    }
    let mut sim = simulation(SOURCE);
    let (mut o, session, _scope) = setup(&sim);
    let images: Vec<_> = (0..2)
        .map(|i| {
            session
                .declare_subscriber(format!("@/r11@/{i}/image"))
                .wait()
                .unwrap()
        })
        .collect();
    assert_eq!(o.demand(&sim).unwrap(), [(true, false); 2]);
    sim.step_exact(1).unwrap();
    assert_eq!(o.request_due(&sim).unwrap(), Some(Progress::Pending));
    let lifetime = o.diagnostics().unwrap().1;
    let until = std::time::Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            std::time::Instant::now() < until,
            "terminal nonexistent-worker startup deadline"
        );
        let progress = o.pump(&sim);
        assert!(
            std::time::Instant::now() < until,
            "late terminal startup failure"
        );
        match progress {
            Err(CameraOutputError::Client(_)) => break,
            Ok(Progress::Pending | Progress::Backpressure) => std::thread::yield_now(),
            other => panic!("expected actual missing-worker failure, got {other:?}"),
        }
    }
    assert!(o.acquisition.is_none() && o.retiring);
    assert_eq!(o.sequence, 0);
    for sub in &images {
        assert!(sub.try_recv().unwrap().is_none());
    }
    o.retire();
    assert!(lifetime.is_retired());
    assert!(o.diagnostics().is_none());
    assert_eq!(o.last_attempt, Some(sim.elapsed()));
    assert!(!o.schedule.is_due(sim.elapsed()));
    let next_id = o.next_id;
    assert_eq!(o.request_due(&sim).unwrap(), None);
    assert_eq!(o.next_id, next_id);
    assert!(o.acquisition.is_none() && o.client.is_none());
    drop((o, images));
    session.close().wait().unwrap();
}

#[test]
fn synchronized_curved_scene_preserves_authored_geometry_origin_and_calibrated_cut() {
    let visuals = "<visual name='boundary_sphere'><pose>4 -0.5 0.25 0 0 0</pose><geometry><sphere><radius>0.4</radius></sphere></geometry><material><diffuse>1 0 0 1</diffuse></material></visual><visual name='boundary_cylinder'><pose>6 1 -0.5 0 0 0</pose><geometry><cylinder><radius>0.25</radius><length>1.2</length></cylinder></geometry><material><diffuse>0 1 0 1</diffuse></material></visual>";
    let source = SOURCE.replace("</link>", &format!("{visuals}</link>")).replace(
        "</clip>", "</clip><lens><intrinsics><fx>40</fx><fy>36</fy><cx>29</cx><cy>35</cy><s>0</s></intrinsics></lens>");
    let mut sim = simulation(&source);
    sim.step_exact(1).unwrap();
    let before = (sim.elapsed(), sim.epoch());
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let origin = [2.0, -3.0, 1.0];
    let request = extract_synchronized_rgbd(&sim, ids, 19, origin).unwrap();
    assert!(request.wire_valid());
    let Request::CalibratedRgbdShapeSnapshot {
        request_id,
        stamp: acquired,
        origin: actual_origin,
        visuals,
        camera,
        ..
    } = request
    else {
        panic!("curved paired snapshot required")
    };
    assert_eq!(request_id, 19);
    assert_eq!(acquired, stamp(&sim));
    assert_eq!(actual_origin, origin);
    let mut expected = [
        (
            "default::rig::body::boundary_sphere",
            [4.0, -0.5, 0.25],
            gz_render_protocol::Geometry::Sphere { radius: 0.4 },
            [1.0, 0.0, 0.0],
        ),
        (
            "default::rig::body::boundary_cylinder",
            [6.0, 1.0, -0.5],
            gz_render_protocol::Geometry::Cylinder {
                radius: 0.25,
                length: 1.2,
            },
            [0.0, 1.0, 0.0],
        ),
    ]
    .into_iter()
    .map(|(name, translation, geometry, color)| {
        let entity = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<gz_sim_scene::Name>().is_some_and(|n| n.0 == name))
            .unwrap();
        gz_render_protocol::ShapeVisual {
            id: entity.get::<gz_sim_core::EntityId>().unwrap().get(),
            translation,
            rotation: [0.0, 0.0, 0.0, 1.0],
            geometry,
            color,
        }
    })
    .collect::<Vec<_>>();
    expected.sort_by_key(|v| v.id);
    assert_eq!(visuals, expected);
    assert_eq!((camera.width, camera.height), (64, 64));
    assert_eq!(
        [camera.fx, camera.fy, camera.cx, camera.cy],
        [40.0, 36.0, 29.0, 35.0]
    );
    assert_eq!([camera.near, camera.far], [0.1, 10.0]);
    assert_eq!([camera.skew, camera.tx, camera.ty], [0.0; 3]);
    assert_eq!(camera.translation, [0.0; 3]);
    assert_eq!(camera.rotation, [0.0, 0.0, 0.0, 1.0]);
    assert_eq!(
        (sim.elapsed(), sim.epoch()),
        before,
        "pure extraction cannot advance the acquisition"
    );
}

#[test]
fn synchronized_wrong_identity_system_fault_and_closed_peer_refuse_cohort_admission() {
    if isolation::child(
        "synchronized::tests::synchronized_wrong_identity_system_fault_and_closed_peer_refuse_cohort_admission",
        30,
    ) {
        return;
    }
    let mut wrong = simulation(SOURCE);
    let ids = synchronized_rgbd_ids(&wrong).unwrap();
    let entity = entity_by_id(wrong.world(), ids[1]).unwrap();
    wrong
        .world_mut()
        .entity_mut(entity)
        .insert(EntityKind::Light);
    assert!(
        matches!(synchronized_rgbd_ids(&wrong), Err(SnapshotError::InvalidCamera(id)) if id == ids[1])
    );
    let mut failed = simulation(SOURCE);
    failed.add_systems(
        gz_sim_core::Phase::Finalize,
        |fault: bevy_ecs::prelude::Res<gz_sim_core::StepFault>| {
            fault.report(std::io::Error::other(
                "controlled R11 terminal system failure",
            ));
        },
    );
    assert!(matches!(
        failed.step_exact(1),
        Err(gz_sim_core::StepError::Faulted)
    ));
    assert!(failed.is_faulted());
    assert_eq!(
        failed.fault().unwrap().to_string(),
        "controlled R11 terminal system failure"
    );
    assert!(matches!(
        synchronized_rgbd_ids(&failed),
        Err(SnapshotError::Faulted)
    ));
    assert_eq!((failed.elapsed(), failed.epoch()), (Duration::ZERO, 0));
    let sim = simulation(SOURCE);
    let session = zenoh::open(config()).wait().unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    session.close().wait().unwrap();
    assert!(matches!(
        SynchronizedRgbdOutput::new(
            &sim,
            &session,
            &scope,
            synchronized_rgbd_ids(&sim).unwrap(),
            configs()
        ),
        Err(CameraOutputError::SessionClosed)
    ));
    assert!(
        scope.entries.lock().unwrap().is_empty(),
        "failed peer admission must release both writer reservations"
    );
    assert_eq!((sim.elapsed(), sim.epoch()), (Duration::ZERO, 0));
}

#[test]
fn a_pair_of_another_size_is_admitted_with_budgets_for_its_images() {
    let mut sim = simulation(SOURCE);
    for index in 0..2 {
        mutate_camera(&mut sim, index, |sensor| {
            let sdformat::SensorConfig::Camera(camera) = &mut sensor.config else {
                unreachable!()
            };
            (camera.image_width, camera.image_height) = (320, 200);
        });
    }
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let request = extract_synchronized_rgbd(&sim, ids, 1, [0.; 3]).unwrap();
    assert_eq!(request.dimensions(), Some([320, 200]));
    let mut configs = configs();
    // The budgets of a 64 by 64 pair.
    assert!(matches!(
        preflight(&sim, ids, [&configs[0], &configs[1]]),
        Err(CameraOutputError::PublicationTooLarge { size, limit: 65536 }) if size > 320 * 200 * 3
    ));
    for config in &mut configs {
        config.max_message_bytes = NonZeroUsize::new(300_000).unwrap();
    }
    preflight(&sim, ids, [&configs[0], &configs[1]]).unwrap();
}
