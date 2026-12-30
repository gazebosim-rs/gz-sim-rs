// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Owner boundary controls use authored planes, never claim actual GPU output.
use super::*;
use crate::test_isolation as isolation;
use gz_sim_proto::msgs::{CameraInfo, Image, PointCloudPacked};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, reset_loaded_world};

fn simulation() -> Simulation {
    load_world_with_sdf_step(
        include_str!("../fixtures/synchronized-rgbd.sdf"),
        "synchronized-rgbd.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn peer() -> zenoh::Config {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        config.insert_json5(key, value).unwrap();
    }
    config
}
fn configs() -> [CameraOutputConfig; 2] {
    std::array::from_fn(|i| CameraOutputConfig {
        origin: [0.; 3],
        frame_id: "rgbd_optical".into(),
        image_key: format!("@/r12@/{i}/image"),
        depth_key: None,
        info_key: format!("@/r12@/{i}/info"),
        worker_path: "/nonexistent/r12-worker".into(),
        max_message_bytes: NonZeroUsize::new(65536).unwrap(),
    })
}
fn cloud_config() -> XyzCloudConfig {
    XyzCloudConfig {
        key: "@/r12@/points".into(),
        max_message_bytes: NonZeroUsize::new(65536).unwrap(),
    }
}
fn setup(sim: &Simulation) -> (SynchronizedRgbdOutput, Session, CameraWriterScope) {
    let session = zenoh::open(peer()).wait().unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = SynchronizedRgbdOutput::new_with_xyz_cloud(
        sim,
        &session,
        &scope,
        synchronized_rgbd_ids(sim).unwrap(),
        configs(),
        Some(cloud_config()),
    )
    .unwrap();
    (owner, session, scope)
}
fn depth() -> Vec<u8> {
    (0..4096).flat_map(|_| 2_f32.to_le_bytes()).collect()
}
fn acquisition_stamp(sim: &Simulation) -> Stamp {
    Stamp {
        epoch: sim.epoch(),
        seconds: sim.elapsed().as_secs(),
        nanoseconds: sim.elapsed().subsec_nanos(),
    }
}
fn buffered(owner: &mut SynchronizedRgbdOutput) {
    owner.acquisition.as_mut().unwrap().phase = PairPhase::Publish {
        rgba: vec![17; 16384],
        metres_le: depth(),
    };
}
fn packet<M: Message + Default>(
    sub: &zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>,
) -> M {
    M::decode(
        sub.recv_timeout(Duration::from_secs(3))
            .unwrap()
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
    )
    .unwrap()
}

#[test]
fn xyz_preflight_covers_fifth_key_and_complete_maximum_envelope_before_effects() {
    let sim = simulation();
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let c = configs();
    for key in [
        &c[0].image_key,
        &c[0].info_key,
        &c[1].image_key,
        &c[1].info_key,
    ] {
        let mut cloud = cloud_config();
        cloud.key.clone_from(key);
        assert!(matches!(
            preflight_with_xyz_cloud(&sim, ids, [&c[0], &c[1]], Some(&cloud)),
            Err(CameraOutputError::DuplicateTopics)
        ));
    }
    for key in ["relative", "@/r12@/*", "@/r12@/bad//key"] {
        let mut cloud = cloud_config();
        cloud.key = key.into();
        assert!(matches!(
            preflight_with_xyz_cloud(&sim, ids, [&c[0], &c[1]], Some(&cloud)),
            Err(CameraOutputError::InvalidPublicationKey)
        ));
    }
    let sensor = sim
        .world()
        .get::<CameraSensor>(entity_by_id(sim.world(), ids[1]).unwrap())
        .unwrap();
    let k = camera_calibrations(&sensor.0, ids[1])
        .unwrap()
        .intrinsics
        .config();
    let nondense = crate::xyz_cloud_messages::xyz_cloud_packet(
        &(0..4096)
            .flat_map(|_| f32::INFINITY.to_le_bytes())
            .collect::<Vec<_>>(),
        Duration::new(i64::MAX as u64, 999_999_999),
        &c[1].frame_id,
        u64::MAX,
        IntrinsicValues {
            fx: k.fx,
            fy: k.fy,
            cx: k.cx,
            cy: k.cy,
        },
    )
    .unwrap()
    .encoded_len();
    let worst = crate::xyz_cloud_messages::xyz_cloud_packet(
        &depth(),
        Duration::new(i64::MAX as u64, 999_999_999),
        &c[1].frame_id,
        u64::MAX,
        IntrinsicValues {
            fx: k.fx,
            fy: k.fy,
            cx: k.cx,
            cy: k.cy,
        },
    )
    .unwrap()
    .encoded_len();
    assert_eq!(
        worst,
        nondense + 2,
        "canonical true density tag/value must be preflighted"
    );
    assert!(worst > 49152);
    let mut cloud = cloud_config();
    for limit in [32768, worst - 1] {
        cloud.max_message_bytes = NonZeroUsize::new(limit).unwrap();
        assert!(
            matches!(preflight_with_xyz_cloud(&sim, ids, [&c[0], &c[1]], Some(&cloud)), Err(CameraOutputError::PublicationTooLarge { size, limit: actual }) if size == worst && actual == limit)
        );
    }
    cloud.max_message_bytes = NonZeroUsize::new(worst).unwrap();
    preflight_with_xyz_cloud(&sim, ids, [&c[0], &c[1]], Some(&cloud)).unwrap();
    preflight_with_xyz_cloud(&sim, ids, [&c[0], &c[1]], None).unwrap();
    assert_eq!((sim.epoch(), sim.elapsed()), (0, Duration::ZERO));
}

#[test]
fn xyz_five_keys_are_two_owners_with_atomic_reservation_rollback_and_poison_recovery() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_five_keys_are_two_owners_with_atomic_reservation_rollback_and_poison_recovery",
        30,
    ) {
        return;
    }
    let sim = simulation();
    let session = zenoh::open(peer()).wait().unwrap();
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let small = CameraWriterScope::new(NonZeroUsize::new(1).unwrap());
    assert!(matches!(
        SynchronizedRgbdOutput::new_with_xyz_cloud(
            &sim,
            &session,
            &small,
            ids,
            configs(),
            Some(cloud_config())
        ),
        Err(CameraOutputError::WriterLimit)
    ));
    assert!(small.entries.lock().unwrap().is_empty());
    assert_eq!(small.entries.lock().unwrap().owners, 0);
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = SynchronizedRgbdOutput::new_with_xyz_cloud(
        &sim,
        &session,
        &scope,
        ids,
        configs(),
        Some(cloud_config()),
    )
    .unwrap();
    assert_eq!(
        owner.cloud.as_ref().unwrap().publisher.congestion_control(),
        zenoh::qos::CongestionControl::Drop,
        "a cloud too large for a slow peer must not close its link"
    );
    for endpoint in &owner.endpoints {
        assert_eq!(
            (
                endpoint.image.congestion_control(),
                endpoint.info.congestion_control()
            ),
            (
                zenoh::qos::CongestionControl::Drop,
                zenoh::qos::CongestionControl::Drop
            ),
            "cloud mode preserves both image and info declaration policies"
        );
    }
    assert_eq!(scope.entries.lock().unwrap().len(), 5);
    assert_eq!(scope.entries.lock().unwrap().owners, 2);
    assert!(matches!(
        scope.reserve(&session, ["@/r12@/points", "@/r12@/other"]),
        Err(CameraOutputError::AlreadyPublishing)
    ));
    assert!(matches!(
        scope.reserve(&session, ["@/r12@/other", "@/r12@/third"]),
        Err(CameraOutputError::WriterLimit)
    ));
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let _held = scope.entries.lock().unwrap();
            panic!("intentional reservation poison");
        }))
        .is_err()
    );
    drop(owner);
    let state = scope
        .entries
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .clone();
    assert!(state.is_empty());
    assert_eq!(state.owners, 0);
    let owner = SynchronizedRgbdOutput::new_with_xyz_cloud(
        &sim,
        &session,
        &scope,
        ids,
        configs(),
        Some(cloud_config()),
    )
    .unwrap();
    assert_eq!(owner.xyz_cloud_config(), Some(&cloud_config()));
    drop(owner);
    assert!(!session.is_closed());
    session.close().wait().unwrap();
}

#[test]
fn xyz_lone_image_and_info_only_do_not_start_worker_or_spend_ineligible_period() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_lone_image_and_info_only_do_not_start_worker_or_spend_ineligible_period",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r12@/0/image").wait().unwrap();
    assert_eq!(owner.cloud_demand(&sim).unwrap(), Some(false));
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::NoDemand));
    assert!(owner.last_attempt.is_none() && owner.schedule.is_due(sim.elapsed()));
    assert!(owner.client.is_none() && owner.acquisition.is_none());
    let info = session.declare_subscriber("@/r12@/1/info").wait().unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    let message: CameraInfo = packet(&info);
    assert_eq!(message.header.unwrap().stamp.unwrap().nsec, 1_000_000);
    assert!(owner.client.is_none() && owner.acquisition.is_none());
    assert_eq!(owner.sequence, 0);
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    assert!(rgb.try_recv().unwrap().is_none());
    drop((owner, info, rgb));
    session.close().wait().unwrap();
}

#[test]
fn xyz_cloud_only_freezes_outputs_and_late_images_wait_for_fresh_due_cut() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_cloud_only_freezes_outputs_and_late_images_wait_for_fresh_due_cut",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let cloud = session.declare_subscriber("@/r12@/points").wait().unwrap();
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    assert!(!owner.selected.images && owner.selected.cloud);
    let capture = owner.acquisition.as_ref().unwrap().capture_id;
    let life = owner.diagnostics().unwrap().1;
    let rgb = session.declare_subscriber("@/r12@/0/image").wait().unwrap();
    let depth = session.declare_subscriber("@/r12@/1/image").wait().unwrap();
    assert!(matches!(owner.request_due(&sim), Ok(None)));
    buffered(&mut owner);
    assert_eq!(owner.pump(&sim).unwrap(), Progress::XyzCloudPublished);
    let first: PointCloudPacked = packet(&cloud);
    assert_eq!(
        first.header.as_ref().unwrap().stamp.as_ref().unwrap().nsec,
        1_000_000
    );
    assert_eq!(first.header.as_ref().unwrap().data[1].value, ["0"]);
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    assert_eq!(owner.next_id, capture + 1);
    assert_eq!(owner.sequence, 1);
    assert_eq!(owner.request_due(&sim).unwrap(), None);
    sim.step_exact(9).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    assert!(owner.selected.images && owner.selected.cloud);
    assert!(
        !life.is_retired(),
        "the original client still owns the shared capture slot"
    );
    buffered(&mut owner);
    assert_eq!(
        owner.pump(&sim).unwrap(),
        Progress::RgbdImagesAndXyzCloudPublished
    );
    let rgb_packet: Image = packet(&rgb);
    let depth_packet: Image = packet(&depth);
    let points: PointCloudPacked = packet(&cloud);
    assert_eq!(rgb_packet.header, depth_packet.header);
    assert_eq!(rgb_packet.header, points.header);
    assert_eq!(points.header.unwrap().data[1].value, ["1"]);
    assert_eq!(owner.sequence, 2);
    assert!(owner.acquisition.is_none());
    owner.retire();
    assert!(life.is_retired());
    drop((owner, cloud, rgb, depth));
    session.close().wait().unwrap();
}

#[test]
fn xyz_withdrawal_of_either_selected_family_retires_completed_pixels_before_pause_and_info() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_withdrawal_of_either_selected_family_retires_completed_pixels_before_pause_and_info",
        30,
    ) {
        return;
    }
    for lose_cloud in [true, false] {
        let mut sim = simulation();
        let (mut owner, session, _scope) = setup(&sim);
        let rgb = session.declare_subscriber("@/r12@/0/image").wait().unwrap();
        let depth = session.declare_subscriber("@/r12@/1/image").wait().unwrap();
        let cloud = session.declare_subscriber("@/r12@/points").wait().unwrap();
        let info = session.declare_subscriber("@/r12@/0/info").wait().unwrap();
        sim.step_exact(1).unwrap();
        assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
        let _: CameraInfo = packet(&info);
        let life = owner.diagnostics().unwrap().1;
        buffered(&mut owner);
        if lose_cloud {
            cloud.undeclare().wait().unwrap();
        } else {
            depth.undeclare().wait().unwrap();
        }
        sim.set_paused(true);
        sim.tick().unwrap();
        assert_eq!(owner.pump(&sim).unwrap(), Progress::RetireRequired);
        assert!(owner.acquisition.is_none() && owner.retiring);
        assert_eq!(owner.sequence, 0);
        assert!(info.try_recv().unwrap().is_none() && rgb.try_recv().unwrap().is_none());
        assert!(matches!(
            owner.request_due(&sim),
            Err(CameraOutputError::RetireRequired)
        ));
        owner.retire();
        assert!(life.is_retired());
        assert!(owner.diagnostics().is_none());
        assert_eq!(owner.request_due(&sim).unwrap(), None);
        drop((owner, info, rgb));
        session.close().wait().unwrap();
    }
}

#[test]
fn xyz_all_selected_packets_validate_before_any_put_but_unselected_budgets_do_not_gate() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_all_selected_packets_validate_before_any_put_but_unselected_budgets_do_not_gate",
        30,
    ) {
        return;
    }
    let sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r12@/0/image").wait().unwrap();
    let depth_sub = session.declare_subscriber("@/r12@/1/image").wait().unwrap();
    let cloud = session.declare_subscriber("@/r12@/points").wait().unwrap();
    let selected = SelectedOutputs {
        images: true,
        cloud: true,
    };
    let stamp = acquisition_stamp(&sim);
    let rgba = vec![17; 16384];
    for (color, metres) in [
        (Vec::new(), depth()),
        (rgba.clone(), vec![0; 16384]),
        (
            rgba.clone(),
            (0..4096).flat_map(|_| f32::NAN.to_le_bytes()).collect(),
        ),
    ] {
        assert!(
            owner
                .publish_selected(stamp, &color, &metres, selected)
                .is_err()
        );
        assert_eq!(owner.sequence, 0);
        assert!(
            rgb.try_recv().unwrap().is_none()
                && depth_sub.try_recv().unwrap().is_none()
                && cloud.try_recv().unwrap().is_none()
        );
    }
    owner.cloud.as_mut().unwrap().config.max_message_bytes = NonZeroUsize::new(49152).unwrap();
    assert!(matches!(
        owner.publish_selected(stamp, &rgba, &depth(), selected),
        Err(CameraOutputError::PublicationTooLarge { .. })
    ));
    assert_eq!(owner.sequence, 0);
    assert!(rgb.try_recv().unwrap().is_none());
    owner.sequence = u64::MAX;
    assert!(matches!(
        owner.publish_selected(stamp, &rgba, &depth(), SelectedOutputs::IMAGES),
        Err(CameraOutputError::IdExhausted)
    ));
    assert!(rgb.try_recv().unwrap().is_none());
    owner.sequence = 0;
    assert_eq!(
        owner
            .publish_selected(stamp, &rgba, &depth(), SelectedOutputs::IMAGES)
            .unwrap(),
        Progress::RgbdImagesPublished
    );
    let _: Image = packet(&rgb);
    let _: Image = packet(&depth_sub);
    assert!(cloud.try_recv().unwrap().is_none());
    owner.cloud.as_mut().unwrap().config.max_message_bytes = NonZeroUsize::new(65536).unwrap();
    owner.endpoints[0].limit = NonZeroUsize::new(1).unwrap();
    owner.endpoints[1].limit = NonZeroUsize::new(1).unwrap();
    assert!(
        owner
            .publish_selected(
                stamp,
                &[],
                &depth(),
                SelectedOutputs {
                    images: false,
                    cloud: true
                }
            )
            .is_err()
    );
    assert_eq!(
        owner
            .publish_selected(
                stamp,
                &rgba,
                &depth(),
                SelectedOutputs {
                    images: false,
                    cloud: true
                }
            )
            .unwrap(),
        Progress::XyzCloudPublished
    );
    let points: PointCloudPacked = packet(&cloud);
    assert_eq!(points.header.unwrap().data[1].value, ["1"]);
    assert_eq!(owner.sequence, 2);
    assert!(rgb.try_recv().unwrap().is_none() && depth_sub.try_recv().unwrap().is_none());
    drop((owner, rgb, depth_sub, cloud));
    session.close().wait().unwrap();
}

#[test]
fn xyz_failed_later_put_spends_sequence_without_publishing_cloud_or_retrying_earlier_image() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_failed_later_put_spends_sequence_without_publishing_cloud_or_retrying_earlier_image",
        30,
    ) {
        return;
    }
    let sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r12@/0/image").wait().unwrap();
    let cloud = session.declare_subscriber("@/r12@/points").wait().unwrap();
    // A real closed publisher induces a later local put error. The owned session
    // stays open; this focused publication seam does not pretend to be a GPU reply.
    let broken = zenoh::open(peer()).wait().unwrap();
    owner.endpoints[1].image = broken.declare_publisher("@/r12@/1/image").wait().unwrap();
    broken.close().wait().unwrap();
    assert!(matches!(
        owner.publish_selected(
            acquisition_stamp(&sim),
            &vec![17; 16384],
            &depth(),
            SelectedOutputs {
                images: true,
                cloud: true
            }
        ),
        Err(CameraOutputError::Zenoh(_))
    ));
    assert_eq!(owner.sequence, 1);
    let first: Image = packet(&rgb);
    assert_eq!(first.header.unwrap().data[1].value, ["0"]);
    assert!(rgb.try_recv().unwrap().is_none() && cloud.try_recv().unwrap().is_none());
    assert!(!session.is_closed());
    drop((owner, rgb, cloud));
    session.close().wait().unwrap();
}

#[test]
fn xyz_advisory_binding_and_closed_peer_refusals_are_readonly_and_default_has_no_cloud() {
    if isolation::child(
        "synchronized::xyz_cloud_tests::xyz_advisory_binding_and_closed_peer_refusals_are_readonly_and_default_has_no_cloud",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, scope) = setup(&sim);
    owner.acquisition = Some(PairAcquisition {
        stamp: acquisition_stamp(&sim),
        capture_id: 2,
        phase: PairPhase::CaptureReply,
    });
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert!(matches!(
        owner.cloud_demand(&sim),
        Err(CameraOutputError::OwnerInvalid)
    ));
    assert!(owner.acquisition.is_some() && !owner.invalidated);
    assert!(matches!(
        owner.pump(&sim),
        Err(CameraOutputError::OwnerInvalid)
    ));
    assert!(owner.acquisition.is_none() && owner.invalidated);
    drop(owner);
    assert!(scope.entries.lock().unwrap().is_empty());
    let default = SynchronizedRgbdOutput::new(
        &sim,
        &session,
        &scope,
        synchronized_rgbd_ids(&sim).unwrap(),
        configs(),
    )
    .unwrap();
    assert!(default.xyz_cloud_config().is_none());
    assert_eq!(default.cloud_demand(&sim).unwrap(), None);
    for endpoint in &default.endpoints {
        assert_eq!(
            (
                endpoint.image.congestion_control(),
                endpoint.info.congestion_control()
            ),
            (
                zenoh::qos::CongestionControl::Drop,
                zenoh::qos::CongestionControl::Drop
            ),
            "the default no-cloud owner keeps the existing declaration policies"
        );
    }
    session.close().wait().unwrap();
    assert!(matches!(
        default.cloud_demand(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
}
