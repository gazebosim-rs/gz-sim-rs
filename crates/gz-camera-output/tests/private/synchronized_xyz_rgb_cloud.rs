// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Controlled owner completion is not GPU evidence; real worker courses are separate.
use super::*;
use crate::test_isolation as isolation;
use gz_sim_proto::msgs::{CameraInfo, Image, PointCloudPacked};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, reset_loaded_world};
use std::time::Instant;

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
    let mut c = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        c.insert_json5(key, value).unwrap();
    }
    c
}
fn configs() -> [CameraOutputConfig; 2] {
    std::array::from_fn(|i| CameraOutputConfig {
        origin: [0.; 3],
        frame_id: "rgbd_optical".into(),
        image_key: format!("@/r13@/{i}/image"),
        depth_key: None,
        info_key: format!("@/r13@/{i}/info"),
        worker_path: "/nonexistent/r13-worker".into(),
        max_message_bytes: NonZeroUsize::new(65536).unwrap(),
    })
}
fn cloud() -> XyzCloudConfig {
    XyzCloudConfig {
        key: "@/r13@/points".into(),
        max_message_bytes: NonZeroUsize::new(65536).unwrap(),
    }
}
fn setup(sim: &Simulation) -> (SynchronizedRgbdOutput, Session, CameraWriterScope) {
    let session = zenoh::open(peer()).wait().unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let owner = SynchronizedRgbdOutput::new_with_xyz_rgb_cloud(
        sim,
        &session,
        &scope,
        synchronized_rgbd_ids(sim).unwrap(),
        configs(),
        Some(cloud()),
    )
    .unwrap();
    (owner, session, scope)
}
fn rgba() -> Vec<u8> {
    (0..4096)
        .flat_map(|i| {
            [
                (i % 251) as u8,
                ((i * 7) % 256) as u8,
                ((i * 13) % 256) as u8,
                0,
            ]
        })
        .collect()
}
fn metres() -> Vec<u8> {
    (0..4096).flat_map(|_| 2_f32.to_le_bytes()).collect()
}
fn stamp(sim: &Simulation) -> Stamp {
    Stamp {
        epoch: sim.epoch(),
        seconds: sim.elapsed().as_secs(),
        nanoseconds: sim.elapsed().subsec_nanos(),
    }
}
fn buffered(owner: &mut SynchronizedRgbdOutput) {
    owner.acquisition.as_mut().unwrap().phase = PairPhase::Publish {
        rgba: rgba(),
        metres_le: metres(),
    };
}
type Sub = zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
fn packet<M: Message + Default>(sub: &Sub) -> M {
    M::decode(
        sub.recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
    )
    .unwrap()
}
fn matches(owner: &SynchronizedRgbdOutput, images: bool, cloud: bool) {
    let end = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(Instant::now() < end);
        let actual = owner
            .endpoints
            .iter()
            .all(|e| e.image.matching_status().wait().unwrap().matching());
        let points = owner
            .cloud
            .as_ref()
            .unwrap()
            .publisher
            .matching_status()
            .wait()
            .unwrap()
            .matching();
        assert!(Instant::now() < end);
        if (actual, points) == (images, cloud) {
            return;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

#[test]
fn xyz_rgb_preflight_six_field_dense_maximum_and_fifth_key_are_exact_before_io() {
    let sim = simulation();
    let ids = synchronized_rgbd_ids(&sim).unwrap();
    let c = configs();
    for key in [
        &c[0].image_key,
        &c[0].info_key,
        &c[1].image_key,
        &c[1].info_key,
    ] {
        let mut points = cloud();
        points.key.clone_from(key);
        assert!(matches!(
            preflight_with_xyz_rgb_cloud(&sim, ids, [&c[0], &c[1]], Some(&points)),
            Err(CameraOutputError::DuplicateTopics)
        ));
    }
    let sensor = sim
        .world()
        .get::<CameraSensor>(entity_by_id(sim.world(), ids[1]).unwrap())
        .unwrap();
    let intrinsics = camera_calibrations(&sensor.0, ids[1])
        .unwrap()
        .intrinsics
        .config();
    let k = IntrinsicValues {
        fx: intrinsics.fx,
        fy: intrinsics.fy,
        cx: intrinsics.cx,
        cy: intrinsics.cy,
    };
    let time = Duration::new(i64::MAX as u64, 999_999_999);
    let dense = crate::xyz_cloud_messages::xyz_rgb_cloud_packet(
        &rgba(),
        &metres(),
        time,
        &c[1].frame_id,
        u64::MAX,
        k,
    )
    .unwrap()
    .encoded_len();
    let missing = crate::xyz_cloud_messages::xyz_rgb_cloud_packet(
        &rgba(),
        &(0..4096)
            .flat_map(|_| f32::INFINITY.to_le_bytes())
            .collect::<Vec<_>>(),
        time,
        &c[1].frame_id,
        u64::MAX,
        k,
    )
    .unwrap()
    .encoded_len();
    assert_eq!(dense, missing + 2);
    assert!(dense > 61440);
    let mut points = cloud();
    for size in [61440, dense - 1] {
        points.max_message_bytes = NonZeroUsize::new(size).unwrap();
        assert!(
            matches!(preflight_with_xyz_rgb_cloud(&sim, ids, [&c[0], &c[1]], Some(&points)),
            Err(CameraOutputError::PublicationTooLarge { size: actual, limit }) if actual == dense && limit == size)
        );
    }
    points.max_message_bytes = NonZeroUsize::new(dense).unwrap();
    preflight_with_xyz_rgb_cloud(&sim, ids, [&c[0], &c[1]], Some(&points)).unwrap();
    assert_eq!((sim.epoch(), sim.elapsed()), (0, Duration::ZERO));
}

#[test]
fn xyz_rgb_family_reservation_format_and_transport_are_distinct_from_unchanged_xyz() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_family_reservation_format_and_transport_are_distinct_from_unchanged_xyz",
        30,
    ) {
        return;
    }
    let sim = simulation();
    let (owner, session, scope) = setup(&sim);
    assert_eq!(owner.xyz_cloud_format(), Some(CloudFormat::XyzRgb));
    assert_eq!(owner.xyz_cloud_config(), Some(&cloud()));
    assert_eq!(
        owner.cloud.as_ref().unwrap().publisher.congestion_control(),
        zenoh::qos::CongestionControl::Drop
    );
    for e in &owner.endpoints {
        assert_eq!(
            e.image.congestion_control(),
            zenoh::qos::CongestionControl::Drop
        );
        assert_eq!(
            e.info.congestion_control(),
            zenoh::qos::CongestionControl::Drop
        );
    }
    assert!(
        SynchronizedRgbdOutput::new_with_xyz_cloud(
            &sim,
            &session,
            &scope,
            synchronized_rgbd_ids(&sim).unwrap(),
            configs(),
            Some(cloud())
        )
        .is_err()
    );
    drop(owner);
    assert!(scope.entries.lock().unwrap().is_empty());
    let xyz = SynchronizedRgbdOutput::new_with_xyz_cloud(
        &sim,
        &session,
        &scope,
        synchronized_rgbd_ids(&sim).unwrap(),
        configs(),
        Some(cloud()),
    )
    .unwrap();
    assert_eq!(xyz.xyz_cloud_format(), Some(CloudFormat::Xyz));
    drop(xyz);
    assert!(scope.entries.lock().unwrap().is_empty());
    session.close().wait().unwrap();
}

#[test]
fn xyz_rgb_cloud_only_cut_freezes_color_then_combined_and_images_only_keep_sequence() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_cloud_only_cut_freezes_color_then_combined_and_images_only_keep_sequence",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let points = session.declare_subscriber("@/r13@/points").wait().unwrap();
    matches(&owner, false, true);
    sim.step_exact(1).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    let rgb = session.declare_subscriber("@/r13@/0/image").wait().unwrap();
    let depth = session.declare_subscriber("@/r13@/1/image").wait().unwrap();
    matches(&owner, true, true);
    buffered(&mut owner);
    assert_eq!(owner.pump(&sim).unwrap(), Progress::XyzRgbCloudPublished);
    let first: PointCloudPacked = packet(&points);
    assert_eq!(
        first.header.as_ref().unwrap().stamp.as_ref().unwrap().nsec,
        1_000_000
    );
    assert_eq!(first.header.as_ref().unwrap().data[1].value, ["0"]);
    let captured = rgba();
    for (i, point) in first.data.chunks_exact(15).enumerate() {
        assert_eq!(&point[12..], &captured[i * 4..i * 4 + 3]);
    }
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    sim.step_exact(9).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    buffered(&mut owner);
    assert_eq!(
        owner.pump(&sim).unwrap(),
        Progress::RgbdImagesAndXyzRgbCloudPublished
    );
    let color: Image = packet(&rgb);
    let z: Image = packet(&depth);
    let cloud: PointCloudPacked = packet(&points);
    assert_eq!(color.header, z.header);
    assert_eq!(color.header, cloud.header);
    assert_eq!(cloud.header.as_ref().unwrap().data[1].value, ["1"]);
    for (point, pixel) in cloud.data.chunks_exact(15).zip(color.data.chunks_exact(3)) {
        assert_eq!(&point[12..], pixel);
    }
    points.undeclare().wait().unwrap();
    matches(&owner, true, false);
    sim.step_exact(10).unwrap();
    assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
    buffered(&mut owner);
    assert_eq!(owner.pump(&sim).unwrap(), Progress::RgbdImagesPublished);
    let color: Image = packet(&rgb);
    let _: Image = packet(&depth);
    assert_eq!(color.header.unwrap().data[1].value, ["2"]);
    assert_eq!(owner.sequence, 3);
    owner.retire();
    drop((owner, rgb, depth));
    session.close().wait().unwrap();
}

#[test]
fn xyz_rgb_all_planes_and_selected_budgets_validate_before_put_and_sequence() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_all_planes_and_selected_budgets_validate_before_put_and_sequence",
        30,
    ) {
        return;
    }
    let sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r13@/0/image").wait().unwrap();
    let depth = session.declare_subscriber("@/r13@/1/image").wait().unwrap();
    let points = session.declare_subscriber("@/r13@/points").wait().unwrap();
    matches(&owner, true, true);
    let selected = SelectedOutputs {
        images: true,
        cloud: true,
    };
    for (color, z) in [
        (vec![], metres()),
        (rgba(), vec![]),
        (rgba(), vec![0; 16384]),
    ] {
        assert!(
            owner
                .publish_selected(stamp(&sim), &color, &z, selected)
                .is_err()
        );
        assert_eq!(owner.sequence, 0);
        assert!(
            rgb.try_recv().unwrap().is_none()
                && depth.try_recv().unwrap().is_none()
                && points.try_recv().unwrap().is_none()
        );
    }
    owner.cloud.as_mut().unwrap().config.max_message_bytes = NonZeroUsize::new(61440).unwrap();
    assert!(matches!(
        owner.publish_selected(stamp(&sim), &rgba(), &metres(), selected),
        Err(CameraOutputError::PublicationTooLarge { .. })
    ));
    assert_eq!(owner.sequence, 0);
    assert!(rgb.try_recv().unwrap().is_none());
    owner.sequence = u64::MAX;
    assert!(matches!(
        owner.publish_selected(stamp(&sim), &rgba(), &metres(), SelectedOutputs::IMAGES),
        Err(CameraOutputError::IdExhausted)
    ));
    assert!(rgb.try_recv().unwrap().is_none());
    owner.sequence = 0;
    assert_eq!(
        owner
            .publish_selected(stamp(&sim), &rgba(), &metres(), SelectedOutputs::IMAGES)
            .unwrap(),
        Progress::RgbdImagesPublished
    );
    let _: Image = packet(&rgb);
    let _: Image = packet(&depth);
    assert!(points.try_recv().unwrap().is_none());
    owner.cloud.as_mut().unwrap().config.max_message_bytes = NonZeroUsize::new(65536).unwrap();
    owner.endpoints[0].limit = NonZeroUsize::new(1).unwrap();
    owner.endpoints[1].limit = NonZeroUsize::new(1).unwrap();
    assert_eq!(
        owner
            .publish_selected(
                stamp(&sim),
                &rgba(),
                &metres(),
                SelectedOutputs {
                    images: false,
                    cloud: true
                }
            )
            .unwrap(),
        Progress::XyzRgbCloudPublished
    );
    let _: PointCloudPacked = packet(&points);
    assert_eq!(owner.sequence, 2);
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    drop((owner, rgb, depth, points));
    session.close().wait().unwrap();
}

#[test]
fn xyz_rgb_selected_withdrawal_retires_completed_pixels_before_pause_or_info() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_selected_withdrawal_retires_completed_pixels_before_pause_or_info",
        30,
    ) {
        return;
    }
    for lose_cloud in [true, false] {
        let mut sim = simulation();
        let (mut owner, session, _scope) = setup(&sim);
        let rgb = session.declare_subscriber("@/r13@/0/image").wait().unwrap();
        let depth = session.declare_subscriber("@/r13@/1/image").wait().unwrap();
        let points = session.declare_subscriber("@/r13@/points").wait().unwrap();
        matches(&owner, true, true);
        sim.step_exact(1).unwrap();
        assert_eq!(owner.request_due(&sim).unwrap(), Some(Progress::Pending));
        let life = owner.diagnostics().unwrap().1;
        buffered(&mut owner);
        if lose_cloud {
            points.undeclare().wait().unwrap();
        } else {
            depth.undeclare().wait().unwrap();
        }
        matches(&owner, lose_cloud, !lose_cloud);
        sim.set_paused(true);
        sim.tick().unwrap();
        assert_eq!(owner.pump(&sim).unwrap(), Progress::RetireRequired);
        assert!(owner.acquisition.is_none() && owner.retiring);
        assert_eq!(owner.sequence, 0);
        assert!(rgb.try_recv().unwrap().is_none());
        owner.retire();
        assert!(life.is_retired());
        drop((owner, rgb));
        session.close().wait().unwrap();
    }
}

#[test]
fn xyz_rgb_reset_advisory_and_closed_session_are_readonly_then_retire_and_release() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_reset_advisory_and_closed_session_are_readonly_then_retire_and_release",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, scope) = setup(&sim);
    owner.acquisition = Some(PairAcquisition {
        stamp: stamp(&sim),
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
    let (mut owner, other, _scope) = setup(&sim);
    other.close().wait().unwrap();
    assert!(matches!(
        owner.cloud_demand(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
    assert!(!owner.invalidated && owner.acquisition.is_none());
    assert!(matches!(
        owner.pump(&sim),
        Err(CameraOutputError::SessionClosed)
    ));
    drop(owner);
    session.close().wait().unwrap();
}

#[test]
fn xyz_rgb_later_cloud_put_failure_spends_sequence_and_info_never_needs_worker() {
    if isolation::child(
        "synchronized::xyz_rgb_cloud_tests::xyz_rgb_later_cloud_put_failure_spends_sequence_and_info_never_needs_worker",
        30,
    ) {
        return;
    }
    let mut sim = simulation();
    let (mut owner, session, _scope) = setup(&sim);
    let rgb = session.declare_subscriber("@/r13@/0/image").wait().unwrap();
    let info = session.declare_subscriber("@/r13@/1/info").wait().unwrap();
    owner.next_id = u64::MAX;
    sim.step_exact(1).unwrap();
    assert_eq!(
        owner.request_due(&sim).unwrap(),
        Some(Progress::InfoPublished)
    );
    let _: CameraInfo = packet(&info);
    assert!(owner.client.is_none() && owner.acquisition.is_none());
    assert_eq!(owner.next_id, u64::MAX);
    assert_eq!(owner.sequence, 0);
    let depth = session.declare_subscriber("@/r13@/1/image").wait().unwrap();
    let points = session.declare_subscriber("@/r13@/points").wait().unwrap();
    matches(&owner, true, true);
    let broken = zenoh::open(peer()).wait().unwrap();
    owner.cloud.as_mut().unwrap().publisher =
        broken.declare_publisher("@/r13@/points").wait().unwrap();
    broken.close().wait().unwrap();
    assert!(matches!(
        owner.publish_selected(
            stamp(&sim),
            &rgba(),
            &metres(),
            SelectedOutputs {
                images: true,
                cloud: true
            }
        ),
        Err(CameraOutputError::Zenoh(_))
    ));
    assert_eq!(owner.sequence, 1);
    let color: Image = packet(&rgb);
    let z: Image = packet(&depth);
    assert_eq!(color.header, z.header);
    assert!(
        rgb.try_recv().unwrap().is_none()
            && depth.try_recv().unwrap().is_none()
            && points.try_recv().unwrap().is_none()
    );
    drop((owner, rgb, info, depth, points));
    session.close().wait().unwrap();
}
