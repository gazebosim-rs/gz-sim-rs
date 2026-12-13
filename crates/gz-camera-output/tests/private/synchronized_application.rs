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
};
const SOURCE: &str = include_str!("../fixtures/synchronized-rgbd.sdf");
fn simulation() -> Simulation {
    gz_sim_scene::load_world_with_sdf_step(
        SOURCE,
        "r11-application.sdf",
        "default",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Tpe,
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
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/r11-worker".into(),
        origin: [0.; 3],
        zenoh: config(),
    }
}
fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("r11-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn application(sim: Simulation, settings: &CameraServerOptions, shared: bool) -> CameraServer {
    let constructor = if shared {
        CameraServer::new_synchronized_rgbd_pair_with_server_session
    } else {
        CameraServer::new_synchronized_rgbd_pair
    };
    constructor(
        sim,
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        settings,
    )
    .unwrap()
}

#[test]
fn synchronized_application_refuses_complete_invalid_pair_before_world_io() {
    if isolation::child(
        "application::synchronized_rgbd::tests::synchronized_application_refuses_complete_invalid_pair_before_world_io",
        30,
    ) {
        return;
    }
    let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
    let mut transport = config();
    transport
        .insert_json5(
            "listen/endpoints",
            &format!("[\"tcp/{}\"]", occupied.local_addr().unwrap()),
        )
        .unwrap();
    for shared in [false, true] {
        let mut sim = simulation();
        let ids = synchronized_rgbd_ids(&sim).unwrap();
        let e = entity_by_id(sim.world(), ids[1]).unwrap();
        Arc::make_mut(&mut sim.world_mut().get_mut::<CameraSensor>(e).unwrap().0).frame_id =
            "wrong".into();
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair
        };
        assert!(matches!(
            constructor(
                sim,
                "default",
                options(),
                transport.clone(),
                NonZeroUsize::new(1).unwrap(),
                &settings()
            ),
            Err(CameraServerError::Camera(CameraOutputError::Snapshot(_)))
        ));
    }
    assert_eq!(
        TcpListener::bind(occupied.local_addr().unwrap())
            .unwrap_err()
            .kind(),
        std::io::ErrorKind::AddrInUse
    );
}

#[test]
fn synchronized_application_is_explicit_and_legacy_mutators_refuse_before_tick() {
    if isolation::child(
        "application::synchronized_rgbd::tests::synchronized_application_is_explicit_and_legacy_mutators_refuse_before_tick",
        30,
    ) {
        return;
    }
    let settings = settings();
    let mut app = application(simulation(), &settings, true);
    let ids = app.rgbd_ids.unwrap();
    for refusal in [
        app.capture_all().map(|_| ()),
        app.capture().map(|_| ()),
        app.pump().map(|_| ()),
        app.update(&settings).map(|_| ()),
        app.camera_demand().map(|_| ()),
        app.camera_demand_for(ids[0]).map(|_| ()),
        app.pump_camera(ids[0]).map(|_| ()),
    ] {
        assert!(matches!(
            refusal,
            Err(CameraServerError::Camera(
                CameraOutputError::SynchronizedMode
            ))
        ));
    }
    assert_eq!(
        app.server().simulation().elapsed(),
        std::time::Duration::ZERO
    );
    assert_eq!(
        app.synchronized_rgbd_demand().unwrap(),
        Some([(false, false); 2])
    );
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert!(
        app.camera_worker_diagnostics(ids[0]).is_none()
            && app.camera_worker_diagnostics(ids[1]).is_none()
    );
    let mut legacy = CameraServer::new_mixed_pair(
        simulation(),
        "default",
        options(),
        config(),
        NonZeroUsize::new(1).unwrap(),
        &settings,
    )
    .unwrap();
    assert!(matches!(
        legacy.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(
            CameraOutputError::SynchronizedMode
        ))
    ));
    assert!(matches!(
        legacy.pump_synchronized_rgbd(),
        Err(CameraServerError::Camera(
            CameraOutputError::SynchronizedMode
        ))
    ));
    assert_eq!(legacy.synchronized_rgbd_demand().unwrap(), None);
    assert!(legacy.synchronized_rgbd_worker_diagnostics().is_none());
    assert_eq!(
        legacy.server().simulation().elapsed(),
        std::time::Duration::ZERO
    );
    app.shutdown();
    assert!(matches!(
        app.synchronized_rgbd_demand(),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    legacy.shutdown();
}

#[test]
fn synchronized_application_one_member_removal_retires_pair_reset_restores_original_intent() {
    if isolation::child(
        "application::synchronized_rgbd::tests::synchronized_application_one_member_removal_retires_pair_reset_restores_original_intent",
        35,
    ) {
        return;
    }
    let settings = settings();
    let mut sim = simulation();
    sim.set_paused(true);
    let removal = Arc::new(AtomicU64::new(0));
    let trigger = Arc::clone(&removal);
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            let id = trigger.swap(0, Ordering::AcqRel);
            if id != 0 {
                assert!(world.despawn(entity_by_id(world, id).unwrap()));
            }
        },
    );
    let mut app = application(sim, &settings, true);
    let ids = app.rgbd_ids.unwrap();
    let world = app.server().zenoh_session();
    assert_eq!(app.rgbd.as_ref().unwrap().session.zid(), world.zid());
    assert!(!app.rgbd.as_ref().unwrap().owns_session);
    removal.store(ids[1], Ordering::Release);
    app.tick(&settings).unwrap();
    let progress = app.capture_synchronized_rgbd().unwrap();
    assert!(progress.pumped.is_none() && progress.requested.is_none());
    assert!(!app.has_camera_output() && !world.is_closed());
    assert_eq!(app.rgbd_ids, Some(ids));
    assert_eq!(app.synchronized_rgbd_demand().unwrap(), None);
    assert_eq!(app.pump_synchronized_rgbd().unwrap(), None);
    let empty = app.capture_synchronized_rgbd().unwrap();
    assert!(empty.pumped.is_none() && empty.requested.is_none());
    assert!(app.server_mut().apply_local_control(WorldControl {
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    assert!(matches!(
        app.synchronized_rgbd_demand(),
        Err(CameraServerError::Server(
            gz_sim_server::Error::IoPreparationRequired
        ))
    ));
    assert_eq!(app.server().simulation().epoch(), 0);
    app.prepare_io(&settings).unwrap();
    assert_eq!(app.server().simulation().epoch(), 1);
    assert!(app.has_camera_output());
    assert_eq!(app.rgbd_ids, Some(ids));
    assert!(!world.is_closed());
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    assert_eq!(app.capture_synchronized_rgbd().unwrap().requested, None);
    let server = app.into_server();
    assert!(!world.is_closed());
    drop(server);
}

#[test]
fn synchronized_application_validates_ancestor_identity_before_no_demand_and_owns_only_separate_session()
 {
    if isolation::child(
        "application::synchronized_rgbd::tests::synchronized_application_validates_ancestor_identity_before_no_demand_and_owns_only_separate_session",
        35,
    ) {
        return;
    }
    let settings = settings();
    let mut sim = simulation();
    sim.set_paused(true);
    let corrupt = Arc::new(AtomicU64::new(0));
    let trigger = Arc::clone(&corrupt);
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
    let mut app = application(sim, &settings, false);
    let world = app.server().zenoh_session();
    let camera_session = app.rgbd.as_ref().unwrap().session.clone();
    assert_ne!(world.zid(), camera_session.zid());
    assert!(app.rgbd.as_ref().unwrap().owns_session);
    let parent = app.rgbd.as_ref().unwrap().bindings[0].nodes[1].id;
    corrupt.store(parent, Ordering::Release);
    app.tick(&settings).unwrap();
    assert!(matches!(
        app.synchronized_rgbd_demand(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(
        app.rgbd.is_some(),
        "read-only demand must not retire the owner"
    );
    assert!(matches!(
        app.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(!app.has_camera_output() && camera_session.is_closed() && !world.is_closed());
    assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
    app.shutdown();
}

#[test]
fn synchronized_public_failure_paths_preserve_the_cut_and_retire_terminal_clients() {
    if isolation::child(
        "application::synchronized_rgbd::tests::synchronized_public_failure_paths_preserve_the_cut_and_retire_terminal_clients",
        35,
    ) {
        return;
    }
    use gz_sim_proto::prost::Message;
    use std::time::{Duration, Instant};
    for capture_errors in [true, false] {
        let visual = "<visual name='boundary_scene'><pose>4 0 0 0 0 0</pose><geometry><sphere><radius>0.4</radius></sphere></geometry><material><diffuse>1 0 0 1</diffuse></material></visual>";
        let source = SOURCE.replace("</link>", &format!("{visual}</link>"));
        let mut sim = gz_sim_scene::load_world_with_sdf_step(
            &source,
            "r11-boundary.sdf",
            "default",
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::Tpe,
        )
        .unwrap();
        sim.set_paused(false);
        let visual_id = sim
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::rig::body::boundary_scene")
            })
            .unwrap()
            .get::<gz_sim_core::EntityId>()
            .unwrap()
            .get();
        let corrupt = Arc::new(AtomicU64::new(0));
        let trigger = Arc::clone(&corrupt);
        sim.add_systems(
            gz_sim_core::Phase::Finalize,
            move |world: &mut bevy_ecs::world::World| {
                let entity = entity_by_id(world, visual_id).unwrap();
                world
                    .get_mut::<gz_sim_scene::VisualMaterial>(entity)
                    .unwrap()
                    .0
                    .diffuse[3] = if trigger.load(Ordering::Acquire) == 0 {
                    1.0
                } else {
                    0.5
                };
            },
        );
        let settings = settings();
        let mut app = application(sim, &settings, true);
        let session = app.server().zenoh_session();
        let images: Vec<_> = ["/r11/rgb/image", "/r11/depth/image"]
            .into_iter()
            .map(|topic| {
                session
                    .declare_subscriber(app.server().options().topic_key(topic).unwrap())
                    .wait()
                    .unwrap()
            })
            .collect();
        let infos: Vec<_> = ["/r11/rgb/info", "/r11/depth/info"]
            .into_iter()
            .map(|topic| {
                session
                    .declare_subscriber(app.server().options().topic_key(topic).unwrap())
                    .wait()
                    .unwrap()
            })
            .collect();
        assert_eq!(
            app.synchronized_rgbd_demand().unwrap(),
            Some([(true, true); 2])
        );
        corrupt.store(1, Ordering::Release);
        assert_eq!(
            app.tick(&settings).unwrap().sim_time,
            Duration::from_millis(1)
        );
        assert!(
            matches!(app.capture_synchronized_rgbd(), Err(CameraServerError::Camera(CameraOutputError::Snapshot(SnapshotError::UnsupportedMaterial(id)))) if id == visual_id)
        );
        assert_eq!(
            app.server().simulation().elapsed(),
            Duration::from_millis(1)
        );
        assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        for sub in images.iter().chain(&infos) {
            assert!(sub.try_recv().unwrap().is_none());
        }
        // The rejected scene consumes this due attempt; output calls cannot replay the cut.
        corrupt.store(0, Ordering::Release);
        assert_eq!(app.capture_synchronized_rgbd().unwrap().requested, None);
        while app.server().simulation().elapsed() < Duration::from_millis(10) {
            app.tick(&settings).unwrap();
        }
        assert_eq!(
            app.capture_synchronized_rgbd().unwrap().requested,
            Some(Progress::Pending)
        );
        for sub in &infos {
            let packet = gz_sim_proto::msgs::CameraInfo::decode(
                sub.recv_timeout(Duration::from_secs(3))
                    .unwrap()
                    .unwrap()
                    .payload()
                    .to_bytes()
                    .as_ref(),
            )
            .unwrap();
            assert_eq!(packet.header.unwrap().stamp.unwrap().nsec, 10_000_000);
        }
        let lifetime = app.synchronized_rgbd_worker_diagnostics().unwrap().1;
        let until = Instant::now() + Duration::from_secs(5);
        loop {
            assert!(
                Instant::now() < until,
                "public terminal worker failure deadline"
            );
            let result = if capture_errors {
                app.capture_synchronized_rgbd().map(|row| row.pumped)
            } else {
                app.pump_synchronized_rgbd()
            };
            assert!(Instant::now() < until, "late public worker failure");
            match result {
                Err(CameraServerError::Camera(CameraOutputError::Client(_))) => break,
                Ok(Some(Progress::Pending | Progress::Backpressure)) => std::thread::yield_now(),
                other => panic!("actual missing worker must fail its public cohort: {other:?}"),
            }
        }
        assert!(lifetime.is_retired());
        assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        assert!(
            app.has_camera_output(),
            "failure retires the client without discarding valid camera intent"
        );
        assert_eq!(
            app.server().simulation().elapsed(),
            Duration::from_millis(10)
        );
        assert_eq!(app.capture_synchronized_rgbd().unwrap().requested, None);
        assert!(app.synchronized_rgbd_worker_diagnostics().is_none());
        for sub in images.iter().chain(&infos) {
            assert!(sub.try_recv().unwrap().is_none());
        }
        app.shutdown();
    }
}
