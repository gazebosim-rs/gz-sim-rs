// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::test_isolation as isolation;
use gz_sim_proto::{
    msgs::{WorldControl, WorldReset},
    prost::Message,
};
use std::{
    net::TcpListener,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    time::Duration,
};

const SOURCE: &str = include_str!("../fixtures/synchronized-rgbd.sdf");
fn simulation() -> Simulation {
    gz_sim_scene::load_world_with_sdf_step(
        SOURCE,
        "r13-application.sdf",
        "default",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn config() -> zenoh::Config {
    let mut result = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        result.insert_json5(key, value).unwrap();
    }
    result
}
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/r13-worker".into(),
        origin: [0.; 3],
        zenoh: config(),
    }
}
fn cloud(topic: &str, limit: usize) -> XyzRgbCloudOptions {
    XyzRgbCloudOptions {
        topic: topic.into(),
        max_message_bytes: NonZeroUsize::new(limit).unwrap(),
    }
}
fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("r13-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn application(
    sim: Simulation,
    camera: &CameraServerOptions,
    cloud: &XyzRgbCloudOptions,
    shared: bool,
) -> CameraServer {
    let constructor = if shared {
        CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud_and_server_session
    } else {
        CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud
    };
    constructor(
        sim,
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        camera,
        cloud,
    )
    .unwrap()
}
fn reset(app: &mut CameraServer) {
    assert!(app.server_mut().apply_local_control(WorldControl {
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
}

#[test]
fn xyz_rgb_public_modes_and_identical_key_budget_format_refuse_before_effects() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_public_modes_and_identical_key_budget_format_refuse_before_effects",
        35,
    ) {
        return;
    }
    let camera = settings();
    let selected = cloud("/r13/cloud", 65536);
    let xyz = XyzCloudOptions {
        topic: selected.topic.clone(),
        max_message_bytes: selected.max_message_bytes,
    };
    let mut legacy = CameraServer::new_synchronized_rgbd_pair_with_server_session(
        simulation(),
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        &camera,
    )
    .unwrap();
    let mut plain = CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session(
        simulation(),
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        &camera,
        &xyz,
    )
    .unwrap();
    for app in [&mut legacy, &mut plain] {
        let elapsed = app.server().simulation().elapsed();
        assert_eq!(app.synchronized_xyz_rgb_cloud_demand().unwrap(), None);
        assert!(matches!(
            app.prepare_io_with_xyz_rgb_cloud(&camera, &selected),
            Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
        ));
        assert!(matches!(
            app.tick_with_xyz_rgb_cloud(&camera, &selected),
            Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
        ));
        assert_eq!(app.server().simulation().elapsed(), elapsed);
        assert_eq!(app.server().simulation().epoch(), 0);
    }
    let mut sim = simulation();
    sim.set_paused(false);
    let mut app = application(sim, &camera, &selected, true);
    assert_eq!(app.synchronized_xyz_cloud_demand().unwrap(), None);
    assert_eq!(
        app.synchronized_xyz_rgb_cloud_demand().unwrap(),
        Some(false)
    );
    for result in [
        app.prepare_io(&camera),
        app.prepare_io_with_xyz_cloud(&camera, &xyz),
    ] {
        assert!(matches!(
            result,
            Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
        ));
    }
    assert!(matches!(
        app.tick_with_xyz_cloud(&camera, &xyz),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    assert!(matches!(
        app.prepare_io_inner(&camera, Some(CloudSettingsRef::xyz(&xyz))),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    for altered in [cloud("/r13/other", 65536), cloud("/r13/cloud", 65537)] {
        assert!(matches!(
            app.prepare_io_with_xyz_rgb_cloud(&camera, &altered),
            Err(CameraServerError::Camera(
                CameraOutputError::CloudSettingsMismatch
            ))
        ));
    }
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert_eq!(app.server().simulation().epoch(), 0);
    app.prepare_io_with_xyz_rgb_cloud(&camera, &selected)
        .unwrap();
    app.tick_with_xyz_rgb_cloud(&camera, &selected).unwrap();
    let advanced = app.server().simulation().elapsed();
    assert!(advanced > Duration::ZERO);
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert_eq!(
        app.capture_synchronized_rgbd().unwrap().requested,
        Some(Progress::NoDemand)
    );
    // No demand leaves the due period available without repeating physics.
    assert_eq!(
        app.capture_synchronized_rgbd().unwrap().requested,
        Some(Progress::NoDemand)
    );
    assert_eq!(app.server().simulation().elapsed(), advanced);
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    app.shutdown();
    legacy.shutdown();
    plain.shutdown();
}

/// Independently assemble the maximum protobuf envelope, not the production builder.
fn maximum_cloud_envelope(frame: &str) -> usize {
    use gz_sim_proto::msgs::{
        Header, PointCloudPacked, Time, header::Map, point_cloud_packed::Field,
    };
    PointCloudPacked {
        header: Some(Header {
            stamp: Some(Time {
                sec: i64::MAX,
                nsec: 999_999_999,
            }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![frame.into()],
                },
                Map {
                    key: "seq".into(),
                    value: vec![u64::MAX.to_string()],
                },
            ],
        }),
        field: [
            ("x", 0, 6),
            ("y", 4, 6),
            ("z", 8, 6),
            ("r", 12, 1),
            ("g", 13, 1),
            ("b", 14, 1),
        ]
        .into_iter()
        .map(|(name, offset, datatype)| Field {
            name: name.into(),
            offset,
            datatype,
            count: 1,
        })
        .collect(),
        width: 64,
        height: 64,
        is_bigendian: false,
        point_step: 15,
        row_step: 960,
        data: vec![0; 61440],
        is_dense: true,
    }
    .encoded_len()
}

#[test]
fn xyz_rgb_constructor_checks_six_field_max_envelope_and_aliases_before_io() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_constructor_checks_six_field_max_envelope_and_aliases_before_io",
        35,
    ) {
        return;
    }
    let camera = settings();
    let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut blocked = config();
    blocked
        .insert_json5(
            "listen/endpoints",
            &format!("[\"tcp/{}\"]", occupied.local_addr().unwrap()),
        )
        .unwrap();
    let prepared = prepare_pair_kind(&simulation(), &options(), &camera, PairKind::Mixed).unwrap();
    let maximum = maximum_cloud_envelope(&prepared[0].config.frame_id);
    assert!(maximum > 61440);
    for shared in [false, true] {
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud_and_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud
        };
        for topic in [
            "",
            "cloud",
            "/cloud/*",
            "/bad topic",
            "/cloud//child",
            "/bad@name",
        ] {
            assert!(matches!(
                constructor(
                    simulation(),
                    "default",
                    options(),
                    blocked.clone(),
                    NonZeroUsize::new(1).unwrap(),
                    &camera,
                    &cloud(topic, 65536)
                ),
                Err(CameraServerError::Topic(SetupError::InvalidName))
            ));
        }
        for limit in [61439, 61440, maximum - 1] {
            assert!(matches!(
                constructor(
                    simulation(),
                    "default",
                    options(),
                    blocked.clone(),
                    NonZeroUsize::new(1).unwrap(),
                    &camera,
                    &cloud("/r13/cloud", limit)
                ),
                Err(CameraServerError::Camera(
                    CameraOutputError::PublicationTooLarge { .. }
                ))
            ));
        }
        for alias in [
            "/r11/rgb/image",
            "/r11/rgb/info",
            "/r11/depth/image",
            "/r11/depth/info",
        ] {
            let mut opts = options();
            opts.add_topic_remap("/r13/cloud", alias).unwrap();
            assert!(matches!(
                constructor(
                    simulation(),
                    "default",
                    opts,
                    blocked.clone(),
                    NonZeroUsize::new(1).unwrap(),
                    &camera,
                    &cloud("/r13/cloud", 65536)
                ),
                Err(CameraServerError::Camera(
                    CameraOutputError::DuplicateTopics
                ))
            ));
        }
        let mut remapped = options();
        remapped.add_topic_remap("/r13/cloud", "/wild/*").unwrap();
        assert!(matches!(
            constructor(
                simulation(),
                "default",
                remapped,
                blocked.clone(),
                NonZeroUsize::new(1).unwrap(),
                &camera,
                &cloud("/r13/cloud", 65536)
            ),
            Err(CameraServerError::Topic(SetupError::InvalidName))
        ));
        let mut admitted =
            application(simulation(), &camera, &cloud("/r13/cloud", maximum), shared);
        assert_eq!(
            admitted.rgbd.as_ref().unwrap().output.xyz_cloud_format(),
            Some(CloudFormat::XyzRgb)
        );
        admitted.shutdown();
    }
    assert!(TcpListener::bind(occupied.local_addr().unwrap()).is_err());
}

#[test]
fn xyz_rgb_absence_committed_reset_failure_and_corrected_retry_restore_format_ids() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_absence_committed_reset_failure_and_corrected_retry_restore_format_ids",
        35,
    ) {
        return;
    }
    let camera = settings();
    let selected = cloud("/r13/cloud", 65536);
    let removal = Arc::new(AtomicU64::new(0));
    let trigger = removal.clone();
    let mut sim = simulation();
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            let id = trigger.swap(0, Ordering::AcqRel);
            if id != 0 {
                assert!(world.despawn(entity_by_id(world, id).unwrap()));
            }
        },
    );
    let mut app = application(sim, &camera, &selected, true);
    let ids = app.rgbd_ids.unwrap();
    let world = app.server().zenoh_session();
    removal.store(ids[1], Ordering::Release);
    app.tick_with_xyz_rgb_cloud(&camera, &selected).unwrap();
    let frame = app.capture_synchronized_rgbd().unwrap();
    assert!(frame.pumped.is_none() && frame.requested.is_none());
    assert!(app.rgbd.is_none() && !app.has_camera_output());
    assert!(
        app.xyz_cloud_mode
            && app.xyz_cloud_format == CloudFormat::XyzRgb
            && app.rgbd_ids == Some(ids)
    );
    assert_eq!(app.synchronized_xyz_rgb_cloud_demand().unwrap(), None);
    assert_eq!(app.pump_synchronized_rgbd().unwrap(), None);
    let replacement = cloud("/r13/restored", 65536);
    app.prepare_io_with_xyz_rgb_cloud(&camera, &replacement)
        .unwrap();
    assert!(app.rgbd.is_none() && !world.is_closed());
    reset(&mut app);
    assert!(matches!(
        app.synchronized_xyz_rgb_cloud_demand(),
        Err(CameraServerError::Server(
            gz_sim_server::Error::IoPreparationRequired
        ))
    ));
    assert!(matches!(
        app.prepare_io_with_xyz_rgb_cloud(&camera, &cloud("/r13/restored", 61440)),
        Err(CameraServerError::Camera(
            CameraOutputError::PublicationTooLarge { .. }
        ))
    ));
    assert_eq!(app.server().simulation().epoch(), 1);
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert!(app.rgbd.is_none());
    assert_eq!(app.prepared_epoch, 0);
    app.prepare_io_with_xyz_rgb_cloud(&camera, &replacement)
        .unwrap();
    assert_eq!(app.prepared_epoch, 1);
    assert_eq!(app.rgbd_ids, Some(ids));
    let runtime = app.rgbd.as_ref().unwrap();
    assert_eq!(runtime.output.xyz_cloud_format(), Some(CloudFormat::XyzRgb));
    assert_eq!(
        runtime.output.xyz_cloud_config().unwrap().key,
        app.server().options().topic_key("/r13/restored").unwrap()
    );
    assert_eq!([runtime.bindings[0].id, runtime.bindings[1].id], ids);
    assert_eq!(
        app.synchronized_xyz_rgb_cloud_demand().unwrap(),
        Some(false)
    );
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert_eq!(app.capture_synchronized_rgbd().unwrap().requested, None);
    assert!(!world.is_closed());
    app.shutdown();
}

#[test]
fn xyz_rgb_live_prepared_format_mismatch_is_readonly_then_reset_restores_selection() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_live_prepared_format_mismatch_is_readonly_then_reset_restores_selection",
        35,
    ) {
        return;
    }
    let camera = settings();
    let selected = cloud("/r13/cloud", 65536);
    let mut app = application(simulation(), &camera, &selected, true);
    let config = app
        .rgbd
        .as_ref()
        .unwrap()
        .output
        .xyz_cloud_config()
        .unwrap()
        .clone();
    let [rgb, depth] = prepare(
        app.server().simulation(),
        app.server().options(),
        &camera,
        Some(&config),
        CloudFormat::Xyz,
    )
    .unwrap();
    let scope = CameraWriterScope::new(NonZeroUsize::new(2).unwrap());
    let wrong = SynchronizedRgbdOutput::new_with_xyz_cloud(
        app.server().simulation(),
        &app.server().zenoh_session(),
        &scope,
        app.rgbd_ids.unwrap(),
        [rgb.config, depth.config],
        Some(config),
    )
    .unwrap();
    let old = std::mem::replace(&mut app.rgbd.as_mut().unwrap().output, wrong);
    drop(old);
    let elapsed = app.server().simulation().elapsed();
    let peer = app.rgbd.as_ref().unwrap().session.clone();
    assert!(matches!(
        app.prepare_io_with_xyz_rgb_cloud(&camera, &selected),
        Err(CameraServerError::Camera(
            CameraOutputError::CloudSettingsMismatch
        ))
    ));
    assert!(matches!(
        app.synchronized_xyz_rgb_cloud_demand(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert_eq!(app.server().simulation().elapsed(), elapsed);
    assert_eq!(app.server().simulation().epoch(), 0);
    assert_eq!(
        app.rgbd.as_ref().unwrap().output.xyz_cloud_format(),
        Some(CloudFormat::Xyz)
    );
    assert!(!peer.is_closed());
    reset(&mut app);
    app.prepare_io_with_xyz_rgb_cloud(&camera, &selected)
        .unwrap();
    assert_eq!(app.server().simulation().epoch(), 1);
    assert_eq!(
        app.rgbd.as_ref().unwrap().output.xyz_cloud_format(),
        Some(CloudFormat::XyzRgb)
    );
    assert_eq!(
        app.synchronized_xyz_rgb_cloud_demand().unwrap(),
        Some(false)
    );
    let server = app.into_server();
    assert!(!peer.is_closed());
    drop(server);
}

#[test]
fn xyz_rgb_dedicated_config_refuses_before_io_and_each_reset_while_shared_ignores_it() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_dedicated_config_refuses_before_io_and_each_reset_while_shared_ignores_it",
        35,
    ) {
        return;
    }
    let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut blocked = config();
    blocked
        .insert_json5(
            "listen/endpoints",
            &format!("[\"tcp/{}\"]", occupied.local_addr().unwrap()),
        )
        .unwrap();
    let selected = cloud("/r13/cloud", 65536);
    for value in ["-1", "0", "1", "99999", "100001", "5000001"] {
        let mut supplied = settings();
        supplied.zenoh = blocked.clone();
        supplied.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
        let before = supplied.zenoh.get_json("transport").unwrap();
        assert!(matches!(
            CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud(
                simulation(),
                "default",
                options(),
                blocked.clone(),
                NonZeroUsize::new(1).unwrap(),
                &supplied,
                &selected
            ),
            Err(CameraServerError::XyzCloudPeerConfiguration)
        ));
        assert_eq!(supplied.zenoh.get_json("transport").unwrap(), before);
    }
    for value in [None, Some("5000000"), Some("100000")] {
        let mut supplied = settings();
        if let Some(value) = value {
            supplied.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
        }
        let before = supplied.zenoh.get_json("transport").unwrap();
        let mut app = application(simulation(), &supplied, &selected, false);
        let ids = app.rgbd_ids.unwrap();
        let original = app.rgbd.as_ref().unwrap().session.clone();
        let world = app.server().zenoh_session();
        assert_ne!(original.zid(), world.zid());
        app.tick_with_xyz_rgb_cloud(&supplied, &selected).unwrap();
        let elapsed = app.server().simulation().elapsed();
        reset(&mut app);
        let mut invalid = settings();
        invalid.zenoh.insert_json5(XYZ_BLOCK_WAIT, "0").unwrap();
        for result in [
            app.prepare_io_with_xyz_rgb_cloud(&invalid, &selected),
            app.tick_with_xyz_rgb_cloud(&invalid, &selected).map(|_| ()),
        ] {
            assert!(matches!(
                result,
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ));
        }
        assert!(app.server().io_preparation_required());
        assert_eq!(app.server().simulation().epoch(), 0);
        assert_eq!(app.server().simulation().elapsed(), elapsed);
        assert_eq!(app.prepared_epoch, 0);
        assert_eq!(app.rgbd.as_ref().unwrap().session.zid(), original.zid());
        assert!(!original.is_closed());
        app.prepare_io_with_xyz_rgb_cloud(&supplied, &selected)
            .unwrap();
        assert_eq!(app.rgbd_ids, Some(ids));
        assert_eq!(
            app.rgbd.as_ref().unwrap().output.xyz_cloud_format(),
            Some(CloudFormat::XyzRgb)
        );
        assert_ne!(app.rgbd.as_ref().unwrap().session.zid(), original.zid());
        assert!(original.is_closed() && !world.is_closed());
        assert_eq!(supplied.zenoh.get_json("transport").unwrap(), before);
        app.shutdown();
    }
    let mut unused = settings();
    unused.zenoh.insert_json5(XYZ_BLOCK_WAIT, "0").unwrap();
    let mut shared = application(simulation(), &unused, &selected, true);
    let peer = shared.server().zenoh_session();
    shared.tick_with_xyz_rgb_cloud(&unused, &selected).unwrap();
    reset(&mut shared);
    shared
        .prepare_io_with_xyz_rgb_cloud(&unused, &selected)
        .unwrap();
    assert_eq!(shared.rgbd.as_ref().unwrap().session.zid(), peer.zid());
    let server = shared.into_server();
    assert!(!peer.is_closed());
    drop(server);
    assert!(TcpListener::bind(occupied.local_addr().unwrap()).is_err());
}

#[test]
fn xyz_rgb_advisory_preserves_closed_pending_reset_and_binding_errors_without_repair() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_rgb_tests::xyz_rgb_advisory_preserves_closed_pending_reset_and_binding_errors_without_repair",
        35,
    ) {
        return;
    }
    let camera = settings();
    let selected = cloud("/r13/cloud", 65536);
    let mut app = application(simulation(), &camera, &selected, false);
    let peer = app.rgbd.as_ref().unwrap().session.clone();
    peer.close().wait().unwrap();
    let elapsed = app.server().simulation().elapsed();
    assert!(matches!(
        app.synchronized_xyz_rgb_cloud_demand(),
        Err(CameraServerError::Camera(CameraOutputError::SessionClosed))
    ));
    assert_eq!(app.server().simulation().elapsed(), elapsed);
    assert!(app.rgbd.is_some());
    app.shutdown();
    assert!(matches!(
        app.synchronized_xyz_rgb_cloud_demand(),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    let drift = Arc::new(AtomicU64::new(0));
    let trigger = drift.clone();
    let mut sim = simulation();
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            let id = trigger.swap(0, Ordering::AcqRel);
            if id != 0 {
                world
                    .entity_mut(entity_by_id(world, id).unwrap())
                    .insert(gz_sim_scene::Name("drifted::camera".into()));
            }
        },
    );
    let mut app = application(sim, &camera, &selected, true);
    drift.store(app.rgbd_ids.unwrap()[0], Ordering::Release);
    app.tick_with_xyz_rgb_cloud(&camera, &selected).unwrap();
    let elapsed = app.server().simulation().elapsed();
    let peer = app.rgbd.as_ref().unwrap().session.clone();
    for _ in 0..2 {
        assert!(matches!(
            app.synchronized_xyz_rgb_cloud_demand(),
            Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
        ));
    }
    assert!(app.rgbd.is_some() && !peer.is_closed());
    assert_eq!(app.server().simulation().elapsed(), elapsed);
    reset(&mut app);
    assert!(matches!(
        app.synchronized_xyz_rgb_cloud_demand(),
        Err(CameraServerError::Server(
            gz_sim_server::Error::IoPreparationRequired
        ))
    ));
    assert_eq!(app.server().simulation().epoch(), 0);
    app.prepare_io_with_xyz_rgb_cloud(&camera, &selected)
        .unwrap();
    assert_eq!(
        app.synchronized_xyz_rgb_cloud_demand().unwrap(),
        Some(false)
    );
    assert_eq!(
        app.rgbd.as_ref().unwrap().output.xyz_cloud_format(),
        Some(CloudFormat::XyzRgb)
    );
    app.shutdown();
}
