// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::test_isolation as isolation;
use gz_sim_proto::msgs::{WorldControl, WorldReset};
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
        "r12-application.sdf",
        "default",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Tpe,
    )
    .unwrap()
}
fn config() -> zenoh::Config {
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
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/r12-worker".into(),
        origin: [0.; 3],
        zenoh: config(),
    }
}
fn cloud(topic: &str, limit: usize) -> XyzCloudOptions {
    XyzCloudOptions {
        topic: topic.into(),
        max_message_bytes: NonZeroUsize::new(limit).unwrap(),
    }
}
fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("r12-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn application(
    sim: Simulation,
    settings: &CameraServerOptions,
    cloud: &XyzCloudOptions,
    shared: bool,
) -> CameraServer {
    let constructor = if shared {
        CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session
    } else {
        CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud
    };
    constructor(
        sim,
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        settings,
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
fn xyz_application_rejects_topic_budget_and_remapped_alias_before_world_io() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_application_rejects_topic_budget_and_remapped_alias_before_world_io",
        35,
    ) {
        return;
    }
    let settings = settings();
    let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut blocked = config();
    blocked
        .insert_json5(
            "listen/endpoints",
            &format!("[\"tcp/{}\"]", occupied.local_addr().unwrap()),
        )
        .unwrap();
    for shared in [false, true] {
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud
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
                    &settings,
                    &cloud(topic, 65536)
                ),
                Err(CameraServerError::Topic(SetupError::InvalidName))
            ));
        }
        assert!(
            matches!(constructor(simulation(), "default", options(), blocked.clone(), NonZeroUsize::new(1).unwrap(), &settings, &cloud("/r12/cloud", 32768)),
            Err(CameraServerError::Camera(CameraOutputError::PublicationTooLarge { size, limit: 32768 })) if size > 32768)
        );
        for alias in [
            "/r11/rgb/image",
            "/r11/rgb/info",
            "/r11/depth/image",
            "/r11/depth/info",
        ] {
            let mut remapped = options();
            remapped.add_topic_remap("/r12/cloud", alias).unwrap();
            assert!(matches!(
                constructor(
                    simulation(),
                    "default",
                    remapped,
                    blocked.clone(),
                    NonZeroUsize::new(1).unwrap(),
                    &settings,
                    &cloud("/r12/cloud", 65536)
                ),
                Err(CameraServerError::Camera(
                    CameraOutputError::DuplicateTopics
                ))
            ));
        }
        let mut wildcard = options();
        wildcard.add_topic_remap("/r12/cloud", "/wild/*").unwrap();
        assert!(matches!(
            constructor(
                simulation(),
                "default",
                wildcard,
                blocked.clone(),
                NonZeroUsize::new(1).unwrap(),
                &settings,
                &cloud("/r12/cloud", 65536)
            ),
            Err(CameraServerError::Topic(SetupError::InvalidName))
        ));
    }
    assert!(TcpListener::bind(occupied.local_addr().unwrap()).is_err());
}

#[test]
fn xyz_application_modes_and_live_settings_refuse_before_any_step() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_application_modes_and_live_settings_refuse_before_any_step",
        35,
    ) {
        return;
    }
    let settings = settings();
    let selected = cloud("/r12/cloud", 65536);
    let mut app = application(simulation(), &settings, &selected, true);
    assert_eq!(app.synchronized_xyz_cloud_demand().unwrap(), Some(false));
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert!(matches!(
        app.prepare_io(&settings),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    assert!(matches!(
        app.tick(&settings),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    for altered in [cloud("/r12/other", 65536), cloud("/r12/cloud", 65537)] {
        assert!(matches!(
            app.prepare_io_with_xyz_cloud(&settings, &altered),
            Err(CameraServerError::Camera(
                CameraOutputError::CloudSettingsMismatch
            ))
        ));
        assert!(matches!(
            app.tick_with_xyz_cloud(&settings, &altered),
            Err(CameraServerError::Camera(
                CameraOutputError::CloudSettingsMismatch
            ))
        ));
    }
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert_eq!(app.server().simulation().epoch(), 0);
    assert!(!app.server().io_preparation_required());
    app.prepare_io_with_xyz_cloud(&settings, &selected).unwrap();
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    let mut legacy = CameraServer::new_synchronized_rgbd_pair(
        simulation(),
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        &settings,
    )
    .unwrap();
    assert_eq!(legacy.synchronized_xyz_cloud_demand().unwrap(), None);
    assert!(matches!(
        legacy.prepare_io_with_xyz_cloud(&settings, &selected),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    assert!(matches!(
        legacy.tick_with_xyz_cloud(&settings, &selected),
        Err(CameraServerError::Camera(CameraOutputError::XyzCloudMode))
    ));
    assert_eq!(legacy.server().simulation().elapsed(), Duration::ZERO);
    app.shutdown();
    assert!(matches!(
        app.synchronized_xyz_cloud_demand(),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(matches!(
        app.prepare_io_with_xyz_cloud(&settings, &selected),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    legacy.shutdown();
}

#[test]
fn xyz_application_removal_keeps_only_intent_and_committed_reset_readmits_borrowed_settings() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_application_removal_keeps_only_intent_and_committed_reset_readmits_borrowed_settings",
        35,
    ) {
        return;
    }
    let settings = settings();
    let selected = cloud("/r12/cloud", 65536);
    let removal = Arc::new(AtomicU64::new(0));
    let trigger = Arc::clone(&removal);
    let mut sim = simulation();
    sim.set_paused(true);
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            let id = trigger.swap(0, Ordering::AcqRel);
            if id != 0 {
                assert!(world.despawn(entity_by_id(world, id).unwrap()));
            }
        },
    );
    let mut app = application(sim, &settings, &selected, true);
    let ids = app.rgbd_ids.unwrap();
    let world = app.server().zenoh_session();
    removal.store(ids[1], Ordering::Release);
    app.tick_with_xyz_cloud(&settings, &selected).unwrap();
    let frame = app.capture_synchronized_rgbd().unwrap();
    assert!(frame.pumped.is_none() && frame.requested.is_none());
    assert!(!app.has_camera_output() && app.rgbd.is_none());
    assert!(app.xyz_cloud_mode && app.rgbd_ids == Some(ids));
    assert_eq!(app.synchronized_xyz_cloud_demand().unwrap(), None);
    assert_eq!(app.pump_synchronized_rgbd().unwrap(), None);
    // There are no runtime settings to compare or retain after family removal.
    let replacement = cloud("/r12/after-reset", 65536);
    app.prepare_io_with_xyz_cloud(&settings, &replacement)
        .unwrap();
    assert!(app.rgbd.is_none() && !world.is_closed());
    reset(&mut app);
    assert!(matches!(
        app.synchronized_xyz_cloud_demand(),
        Err(CameraServerError::Server(
            gz_sim_server::Error::IoPreparationRequired
        ))
    ));
    assert_eq!(app.server().simulation().epoch(), 0);
    // Raw data fits exactly, but the restored complete protobuf envelope does not.
    assert!(matches!(
        app.prepare_io_with_xyz_cloud(&settings, &cloud("/r12/after-reset", 49152)),
        Err(CameraServerError::Camera(
            CameraOutputError::PublicationTooLarge { .. }
        ))
    ));
    assert_eq!(
        app.server().simulation().epoch(),
        1,
        "committed reset is not rolled back on camera admission failure"
    );
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert!(app.rgbd.is_none());
    assert_eq!(app.prepared_epoch, 0);
    app.prepare_io_with_xyz_cloud(&settings, &replacement)
        .unwrap();
    assert_eq!(app.prepared_epoch, 1);
    assert_eq!(app.rgbd_ids, Some(ids));
    assert!(app.xyz_cloud_mode && app.has_camera_output());
    let config = app
        .rgbd
        .as_ref()
        .unwrap()
        .output
        .xyz_cloud_config()
        .unwrap();
    assert_eq!(
        config.key,
        app.server()
            .options()
            .topic_key("/r12/after-reset")
            .unwrap()
    );
    assert_eq!(config.max_message_bytes.get(), 65536);
    assert_eq!(app.synchronized_xyz_cloud_demand().unwrap(), Some(false));
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert_eq!(app.capture_synchronized_rgbd().unwrap().requested, None);
    assert!(!world.is_closed());
    app.shutdown();
}

#[test]
fn xyz_application_resolves_one_remap_and_retires_only_its_owned_camera_session() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_application_resolves_one_remap_and_retires_only_its_owned_camera_session",
        35,
    ) {
        return;
    }
    let settings = settings();
    let selected = cloud("/r12/cloud", 65536);
    for shared in [false, true] {
        let mut opts = options();
        opts.partition = "r12-remap".into();
        opts.namespace = "not-used-for-absolute-topics".into();
        opts.add_topic_remap("/r12/cloud", "/remapped/cloud")
            .unwrap();
        opts.add_topic_remap("/remapped/cloud", "/must-not-follow")
            .unwrap();
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud
        };
        let app = constructor(
            simulation(),
            "default",
            opts,
            config(),
            NonZeroUsize::new(1).unwrap(),
            &settings,
            &selected,
        )
        .unwrap();
        assert_eq!(
            app.rgbd
                .as_ref()
                .unwrap()
                .output
                .xyz_cloud_config()
                .unwrap()
                .key,
            "@/r12-remap@/remapped/cloud"
        );
        let world = app.server().zenoh_session();
        let camera = app.rgbd.as_ref().unwrap().session.clone();
        assert_eq!(camera.zid() == world.zid(), shared);
        assert_eq!(app.rgbd.as_ref().unwrap().owns_session, !shared);
        assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        let receiver = world
            .declare_subscriber("@/r12-sentinel@/alive")
            .wait()
            .unwrap();
        let sender = world
            .declare_publisher("@/r12-sentinel@/alive")
            .wait()
            .unwrap();
        assert!(sender.matching_status().wait().unwrap().matching());
        let server = app.into_server();
        assert_eq!(camera.is_closed(), !shared);
        assert!(!world.is_closed());
        sender
            .put(b"camera-family-retired".as_slice())
            .wait()
            .unwrap();
        assert_eq!(
            receiver
                .recv_timeout(Duration::from_secs(3))
                .unwrap()
                .unwrap()
                .payload()
                .to_bytes()
                .as_ref(),
            b"camera-family-retired"
        );
        drop(server);
    }
}

#[test]
fn xyz_advisory_refuses_live_binding_and_peer_faults_without_preparing_or_retiring() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_advisory_refuses_live_binding_and_peer_faults_without_preparing_or_retiring",
        35,
    ) {
        return;
    }
    let settings = settings();
    let selected = cloud("/r12/cloud", 65536);
    let changed = Arc::new(AtomicU64::new(0));
    let trigger = Arc::clone(&changed);
    let mut sim = simulation();
    sim.set_paused(true);
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            let id = trigger.swap(0, Ordering::AcqRel);
            if id != 0 {
                world
                    .get_mut::<Name>(entity_by_id(world, id).unwrap())
                    .unwrap()
                    .0 = "default::changed".into();
            }
        },
    );
    let mut app = application(sim, &settings, &selected, false);
    let camera = app.rgbd.as_ref().unwrap().session.clone();
    let world = app.server().zenoh_session();
    changed.store(
        app.rgbd.as_ref().unwrap().bindings[0].nodes[1].id,
        Ordering::Release,
    );
    app.tick_with_xyz_cloud(&settings, &selected).unwrap();
    assert!(matches!(
        app.synchronized_xyz_cloud_demand(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(app.rgbd.is_some() && !camera.is_closed());
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert!(matches!(
        app.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(app.rgbd.is_none() && camera.is_closed() && !world.is_closed());
    app.shutdown();
    let mut closed = application(simulation(), &settings, &selected, false);
    closed
        .rgbd
        .as_ref()
        .unwrap()
        .session
        .close()
        .wait()
        .unwrap();
    assert!(matches!(
        closed.synchronized_xyz_cloud_demand(),
        Err(CameraServerError::Camera(CameraOutputError::SessionClosed))
    ));
    assert!(
        closed.rgbd.is_some(),
        "advisory observation cannot discard the runtime"
    );
    assert!(matches!(
        closed.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(CameraOutputError::SessionClosed))
    ));
    assert!(closed.synchronized_rgbd_worker_diagnostics().is_none());
    closed.shutdown();
}

#[test]
fn xyz_dedicated_peer_normalizes_only_the_selected_block_queue_wait() {
    let mut refused = config();
    let before = refused.get_json("transport").unwrap();
    assert!(refused.insert_json5(XYZ_BLOCK_WAIT, "null").is_err());
    assert_eq!(refused.get_json("transport").unwrap(), before);
    for selected in [None, Some("5000000"), Some("100000")] {
        let mut original = config();
        original
            .insert_json5("transport/link/tx/lease", "2000")
            .unwrap();
        original
            .insert_json5(
                "transport/link/tx/queue/congestion_control/drop/wait_before_drop",
                "77",
            )
            .unwrap();
        if let Some(value) = selected {
            original.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
        }
        let before = original.get_json("transport").unwrap();
        let prepared = xyz_cloud_peer_config(&original).unwrap();
        assert_eq!(prepared.get_json(XYZ_BLOCK_WAIT).unwrap(), "100000");
        assert_eq!(original.get_json("transport").unwrap(), before);
        assert_eq!(
            prepared.get_json("transport/link/tx/lease").unwrap(),
            "2000"
        );
        assert_eq!(
            prepared
                .get_json("transport/link/tx/queue/congestion_control/drop/wait_before_drop",)
                .unwrap(),
            "77"
        );
        assert_eq!(
            prepared.get_json("listen/endpoints").unwrap(),
            original.get_json("listen/endpoints").unwrap()
        );
        assert_eq!(
            prepared.get_json("connect/endpoints").unwrap(),
            original.get_json("connect/endpoints").unwrap()
        );
    }
}

#[test]
fn xyz_dedicated_peer_rejects_custom_wait_before_world_or_camera_io() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_dedicated_peer_rejects_custom_wait_before_world_or_camera_io",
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
    for value in ["-1", "0", "1", "99999", "100001", "5000001"] {
        let mut supplied = settings();
        supplied.zenoh = blocked.clone();
        supplied.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
        let before = supplied.zenoh.get_json("transport").unwrap();
        assert!(
            matches!(
                CameraServer::new_synchronized_rgbd_pair_with_xyz_cloud(
                    simulation(),
                    "default",
                    options(),
                    blocked.clone(),
                    NonZeroUsize::new(1).unwrap(),
                    &supplied,
                    &cloud("/r12/cloud", 65536),
                ),
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ),
            "custom queue wait {value} must fail before the occupied world or camera port"
        );
        assert_eq!(supplied.zenoh.get_json("transport").unwrap(), before);
    }
    assert!(TcpListener::bind(occupied.local_addr().unwrap()).is_err());
}

#[test]
fn xyz_dedicated_peer_checks_each_prepare_before_committing_reset_and_restores_ids() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_dedicated_peer_checks_each_prepare_before_committing_reset_and_restores_ids",
        35,
    ) {
        return;
    }
    for selected in [None, Some("5000000"), Some("100000")] {
        let mut supplied = settings();
        if let Some(value) = selected {
            supplied.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
        }
        let caller_before = supplied.zenoh.get_json("transport").unwrap();
        let selected_cloud = cloud("/r12/cloud", 65536);
        let mut app = application(simulation(), &supplied, &selected_cloud, false);
        let ids = app.rgbd_ids.unwrap();
        let original_peer = app.rgbd.as_ref().unwrap().session.clone();
        let world = app.server().zenoh_session();
        assert_ne!(original_peer.zid(), world.zid());
        app.tick_with_xyz_cloud(&supplied, &selected_cloud).unwrap();
        let elapsed = app.server().simulation().elapsed();
        assert_eq!(app.server().simulation().epoch(), 0);
        for value in ["-1", "0", "1", "99999", "100001", "5000001"] {
            let mut invalid = settings();
            invalid.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
            assert!(matches!(
                app.prepare_io_with_xyz_cloud(&invalid, &selected_cloud),
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ));
            assert!(matches!(
                app.tick_with_xyz_cloud(&invalid, &selected_cloud),
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ));
            assert_eq!(app.server().simulation().elapsed(), elapsed);
            assert_eq!(app.server().simulation().epoch(), 0);
            assert_eq!(
                app.rgbd.as_ref().unwrap().session.zid(),
                original_peer.zid()
            );
            assert!(!original_peer.is_closed());
        }
        reset(&mut app);
        assert!(app.server().io_preparation_required());
        for value in ["-1", "0", "1", "99999", "100001", "5000001"] {
            let mut invalid = settings();
            invalid.zenoh.insert_json5(XYZ_BLOCK_WAIT, value).unwrap();
            assert!(matches!(
                app.prepare_io_with_xyz_cloud(&invalid, &selected_cloud),
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ));
            assert!(matches!(
                app.tick_with_xyz_cloud(&invalid, &selected_cloud),
                Err(CameraServerError::XyzCloudPeerConfiguration)
            ));
            assert!(app.server().io_preparation_required());
            assert_eq!(app.server().simulation().epoch(), 0);
            assert_eq!(app.server().simulation().elapsed(), elapsed);
            assert_eq!(app.prepared_epoch, 0);
            assert_eq!(app.rgbd_ids, Some(ids));
            assert_eq!(
                app.rgbd.as_ref().unwrap().session.zid(),
                original_peer.zid()
            );
            assert!(!original_peer.is_closed() && !world.is_closed());
            assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        }
        app.prepare_io_with_xyz_cloud(&supplied, &selected_cloud)
            .unwrap();
        assert_eq!(app.server().simulation().epoch(), 1);
        assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
        assert_eq!(app.prepared_epoch, 1);
        assert_eq!(app.rgbd_ids, Some(ids));
        let restored = app.rgbd.as_ref().unwrap();
        assert_eq!([restored.bindings[0].id, restored.bindings[1].id], ids);
        assert_ne!(restored.session.zid(), original_peer.zid());
        assert!(original_peer.is_closed() && !restored.session.is_closed() && !world.is_closed());
        assert_eq!(app.synchronized_xyz_cloud_demand().unwrap(), Some(false));
        assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        assert_eq!(supplied.zenoh.get_json("transport").unwrap(), caller_before);
        app.shutdown();
    }
}

#[test]
fn xyz_shared_peer_ignores_unused_camera_config_and_legacy_admission_is_unchanged() {
    if isolation::child(
        "application::synchronized_rgbd::xyz_tests::xyz_shared_peer_ignores_unused_camera_config_and_legacy_admission_is_unchanged",
        35,
    ) {
        return;
    }
    let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut supplied = settings();
    supplied
        .zenoh
        .insert_json5(
            "listen/endpoints",
            &format!("[\"tcp/{}\"]", occupied.local_addr().unwrap()),
        )
        .unwrap();
    supplied.zenoh.insert_json5(XYZ_BLOCK_WAIT, "-1").unwrap();
    let caller_before = supplied.zenoh.get_json("transport").unwrap();
    let selected = cloud("/r12/cloud", 65536);
    let mut shared = application(simulation(), &supplied, &selected, true);
    let world = shared.server().zenoh_session();
    assert_eq!(shared.rgbd.as_ref().unwrap().session.zid(), world.zid());
    let ids = shared.rgbd_ids;
    reset(&mut shared);
    shared
        .prepare_io_with_xyz_cloud(&supplied, &selected)
        .unwrap();
    assert_eq!(shared.server().simulation().epoch(), 1);
    assert_eq!(shared.rgbd_ids, ids);
    assert_eq!(shared.rgbd.as_ref().unwrap().session.zid(), world.zid());
    assert!(!world.is_closed());
    shared.shutdown();
    assert!(
        matches!(
            CameraServer::new_synchronized_rgbd_pair(
                simulation(),
                "default",
                options(),
                config(),
                NonZeroUsize::new(1).unwrap(),
                &supplied,
            ),
            Err(CameraServerError::Camera(CameraOutputError::Zenoh(_)))
        ),
        "legacy separate peer must retain its existing occupied-port failure, not cloud config admission"
    );
    let mut legacy = CameraServer::new_synchronized_rgbd_pair_with_server_session(
        simulation(),
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        &supplied,
    )
    .unwrap();
    assert!(legacy.synchronized_xyz_cloud_demand().unwrap().is_none());
    assert!(legacy.has_camera_output());
    assert_eq!(
        legacy.rgbd.as_ref().unwrap().session.zid(),
        legacy.server().zenoh_session().zid()
    );
    legacy.shutdown();
    assert_eq!(supplied.zenoh.get_json("transport").unwrap(), caller_before);
    assert!(TcpListener::bind(occupied.local_addr().unwrap()).is_err());
}
