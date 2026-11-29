// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::camera_test_isolation as isolation;
use gz_sim_proto::{
    msgs::{CameraInfo, WorldControl, WorldReset},
    prost::Message,
};
use std::{
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    time::Duration,
};

const XML: &str = include_str!("../../../../examples/m69_two_depth_cameras.sdf");
type Subscriber =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;

fn network() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/worker".into(),
        origin: [0.; 3],
        zenoh: network(),
    }
}
fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("m121-depth-pair-private-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn load(xml: &str) -> Simulation {
    let mut sim = gz_sim_scene::load_world_with_sdf_step(
        xml,
        "m121-depth-pair-private",
        "default",
        &sdformat::NoResources,
        gz_sim_scene::PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.set_paused(false);
    sim
}
fn build(sim: Simulation, shared: bool) -> CameraServer {
    let constructor = if shared {
        CameraServer::new_with_server_session
    } else {
        CameraServer::new_depth_pair
    };
    constructor(
        sim,
        "default",
        ServerOptions {
            partition: format!("m121-depth-pair-private-{}", uuid::Uuid::new_v4()),
            ..Default::default()
        },
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap()
}
fn peer(sim: &Simulation) -> Entity {
    sim.world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::rig_b::body::camera")
        })
        .unwrap()
        .id()
}
fn subscribe(app: &CameraServer, side: &str, image: bool) -> Subscriber {
    app.pair
        .as_ref()
        .unwrap()
        .session
        .declare_subscriber(
            app.server()
                .options()
                .topic_key(&format!(
                    "/m69/{side}/{}",
                    if image { "image" } else { "camera_info" }
                ))
                .unwrap(),
        )
        .wait()
        .unwrap()
}
fn keys(app: &CameraServer) -> Vec<u64> {
    app.pair.as_ref().unwrap().outputs.keys().copied().collect()
}
fn assert_invalid(app: &mut CameraServer, id: u64) {
    assert!(matches!(
        app.depth_pair_camera_update_rate(id),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        app.set_depth_pair_camera_update_rate(id, 1e-300),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
}
fn assert_rates(app: &CameraServer, expected: [f64; 2]) {
    let ids = app.pair_ids.unwrap();
    for (index, id) in ids.into_iter().enumerate() {
        let rate = app.depth_pair_camera_update_rate(id).unwrap();
        assert_eq!(
            (rate.authored_rate_hz, rate.effective_rate_hz),
            ([10., 20.][index], expected[index])
        );
    }
}
fn reset(app: &mut CameraServer) {
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: false,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
}
fn receive_initial(infos: &Subscriber, side: &str) {
    let sample = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    let packet = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
    let header = packet.header.unwrap();
    let stamp = header.stamp.unwrap();
    assert_eq!((stamp.sec, stamp.nsec), (0, 1_000_000));
    assert_eq!(header.data[0].value, [format!("rig_{side}/body/camera")]);
}

#[test]
fn m121_depth_pair_rate_whole_peer_metadata_and_ancestry_refusals_preserve_inflight_owners_and_repair()
 {
    if isolation::child(
        "application::depth_pair_rate_tests::m121_depth_pair_rate_whole_peer_metadata_and_ancestry_refusals_preserve_inflight_owners_and_repair",
        40,
    ) {
        return;
    }
    let mut sim = load(XML);
    let camera = peer(&sim);
    let honest = sim.world().get::<CameraSensor>(camera).unwrap().clone();
    assert_eq!(
        honest.0.effective_type(),
        Some(sdformat::SensorType::DepthCamera)
    );
    assert_eq!(
        honest.0.camera().unwrap().pixel_format,
        sdformat::CameraPixelFormat::RgbInt8
    );
    let link = sim.world().get::<ChildOf>(camera).unwrap().parent();
    let name = sim.world().get::<Name>(link).unwrap().0.clone();
    let root = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<EntityKind>() == Some(&EntityKind::World))
        .unwrap()
        .id();
    let command = Arc::new(AtomicU8::new(0));
    let action = command.clone();
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| match action.swap(0, Ordering::AcqRel) {
            0 => {}
            1 => world.get_mut::<CameraSensor>(camera).unwrap().0 = Arc::new((*honest.0).clone()),
            2 | 6 => {
                world.entity_mut(camera).insert(honest.clone());
            }
            3 => world.get_mut::<Name>(link).unwrap().0.push_str("_drift"),
            4 => world.get_mut::<Name>(link).unwrap().0 = name.clone(),
            5 => {
                world.entity_mut(camera).remove::<CameraSensor>();
            }
            7 => {
                world
                    .entity_mut(root)
                    .remove::<RenderingSensorsConfiguration>();
            }
            8 => {
                world.entity_mut(root).insert(RenderingSensorsConfiguration);
            }
            _ => unreachable!(),
        },
    );
    let mut app = build(sim, false);
    let ids = app.pair_ids.unwrap();
    let session = app.pair.as_ref().unwrap().session.clone();
    let images = [subscribe(&app, "a", true), subscribe(&app, "b", true)];
    let infos = [subscribe(&app, "a", false), subscribe(&app, "b", false)];
    app.tick(&settings()).unwrap();
    let rows = app.capture_all().unwrap();
    assert_eq!(rows.len(), 2);
    for row in rows {
        assert_eq!(row.result.unwrap().requested, Some(Progress::Pending));
    }
    receive_initial(&infos[0], "a");
    receive_initial(&infos[1], "b");
    let lifetimes = ids.map(|id| app.camera_worker_diagnostics(id).unwrap().1);
    app.set_depth_pair_camera_update_rate(ids[0], 50.).unwrap();
    app.set_depth_pair_camera_update_rate(ids[1], 25.).unwrap();
    for (drift, repair) in [(1, 2), (3, 4), (5, 6), (7, 8)] {
        command.store(drift, Ordering::Release);
        app.tick(&settings()).unwrap();
        let before = (
            app.server().simulation().elapsed(),
            app.server().simulation().epoch(),
        );
        assert_invalid(&mut app, ids[0]);
        assert_invalid(&mut app, ids[1]);
        assert_eq!(
            before,
            (
                app.server().simulation().elapsed(),
                app.server().simulation().epoch()
            )
        );
        assert_eq!(keys(&app), ids.to_vec());
        assert!(!session.is_closed());
        assert_eq!(app.pair.as_ref().unwrap().session.zid(), session.zid());
        assert!(lifetimes.iter().all(|lifetime| !lifetime.is_retired()));
        for subscriber in images.iter().chain(infos.iter()) {
            assert!(subscriber.try_recv().unwrap().is_none());
        }
        command.store(repair, Ordering::Release);
        app.tick(&settings()).unwrap();
        assert_rates(&app, [50., 25.]);
    }
    let before = app.server().simulation().elapsed();
    for invalid in [1e-300, f64::MIN_POSITIVE] {
        assert!(matches!(
            app.set_depth_pair_camera_update_rate(ids[0], invalid),
            Err(CameraServerError::Rate(CameraRateError::InvalidPeriod))
        ));
        assert_rates(&app, [50., 25.]);
        assert!(lifetimes.iter().all(|lifetime| !lifetime.is_retired()));
    }
    assert_eq!(app.server().simulation().elapsed(), before);
    while app.server().simulation().elapsed() < Duration::from_millis(50) {
        app.tick(&settings()).unwrap();
    }
    // The original A deadline is still 100 ms; B is due at its original 50 ms
    // deadline and must report Busy without pumping either admitted acquisition.
    let sim = app.server.simulation();
    let pair = app.pair.as_mut().unwrap();
    assert_eq!(
        pair.outputs
            .get_mut(&ids[0])
            .unwrap()
            .output
            .request_due(sim)
            .unwrap(),
        None
    );
    assert!(matches!(
        pair.outputs
            .get_mut(&ids[1])
            .unwrap()
            .output
            .request_due(sim),
        Err(CameraOutputError::Busy)
    ));
    assert!(lifetimes.iter().all(|lifetime| !lifetime.is_retired()));
    for owner in app.pair.as_mut().unwrap().outputs.values_mut() {
        owner.output.retire();
    }
    assert!(lifetimes.iter().all(|lifetime| lifetime.is_retired()));
    assert_rates(&app, [50., 25.]);
    assert_eq!(keys(&app), ids.to_vec());
    for subscriber in images.iter().chain(infos.iter()) {
        assert!(subscriber.try_recv().unwrap().is_none());
    }
}

#[test]
fn m121_depth_pair_rate_rejects_unowned_missing_and_transplanted_peer_identity_without_enrollment()
{
    if isolation::child(
        "application::depth_pair_rate_tests::m121_depth_pair_rate_rejects_unowned_missing_and_transplanted_peer_identity_without_enrollment",
        40,
    ) {
        return;
    }
    let mut sim = load(XML);
    let camera = peer(&sim);
    let honest = sim.world().get::<CameraSensor>(camera).unwrap().clone();
    let reserved = gz_sim_core::reserve_id(sim.world(), camera).unwrap();
    let command = Arc::new(AtomicU8::new(0));
    let action = command.clone();
    let mut extra = None;
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| match action.swap(0, Ordering::AcqRel) {
            0 => {}
            1 => {
                extra = Some(world.spawn(honest.clone()).id());
            }
            2 => {
                gz_sim_core::assign_id(world, extra.unwrap()).unwrap();
            }
            3 => {
                assert!(world.despawn(extra.take().unwrap()));
            }
            4 => {
                let identity = world.entity_mut(camera).take::<EntityId>().unwrap();
                let metadata = world.entity_mut(camera).take::<CameraSensor>().unwrap();
                extra = Some(world.spawn((identity, metadata)).id());
            }
            5 => {
                assert!(world.despawn(extra.take().unwrap()));
                world.entity_mut(camera).insert(honest.clone());
                gz_sim_core::restore_id(world, camera, &reserved).unwrap();
            }
            _ => unreachable!(),
        },
    );
    let mut app = build(sim, false);
    let ids = app.pair_ids.unwrap();
    let session = app.pair.as_ref().unwrap().session.clone();
    let infos = subscribe(&app, "a", false);
    app.set_depth_pair_camera_update_rate(ids[0], 50.).unwrap();
    app.set_depth_pair_camera_update_rate(ids[1], 25.).unwrap();
    for action in [1, 2, 3, 4, 5] {
        command.store(action, Ordering::Release);
        app.tick(&settings()).unwrap();
        if action == 3 || action == 5 {
            assert_rates(&app, [50., 25.]);
        } else {
            assert_invalid(&mut app, ids[0]);
        }
        assert_eq!(keys(&app), ids.to_vec());
        assert_eq!(app.pair.as_ref().unwrap().session.zid(), session.zid());
        assert!(!session.is_closed());
        assert!(infos.try_recv().unwrap().is_none());
        assert!(
            ids.into_iter()
                .all(|id| app.camera_worker_diagnostics(id).is_none())
        );
    }
    // The established capture API may retire an invalid whole pair. A later rate
    // operation must observe that loss rather than silently recreating the owner.
    command.store(1, Ordering::Release);
    app.tick(&settings()).unwrap();
    assert!(matches!(
        app.capture_all(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(app.pair.is_none());
    assert!(session.is_closed());
    command.store(3, Ordering::Release);
    app.tick(&settings()).unwrap();
    assert_invalid(&mut app, ids[0]);
    assert!(app.pair.is_none());
    assert_eq!(app.pair_ids, Some(ids));
    reset(&mut app);
    app.prepare_io(&settings()).unwrap();
    assert_rates(&app, [10., 20.]);
}

#[test]
fn m121_depth_pair_rate_original_removal_survives_pruning_and_cannot_reenroll_a_reintroduced_id() {
    if isolation::child(
        "application::depth_pair_rate_tests::m121_depth_pair_rate_original_removal_survives_pruning_and_cannot_reenroll_a_reintroduced_id",
        40,
    ) {
        return;
    }
    let mut sim = load(XML);
    let camera = peer(&sim);
    let honest = sim.world().get::<CameraSensor>(camera).unwrap().clone();
    let reserved = gz_sim_core::reserve_id(sim.world(), camera).unwrap();
    let command = Arc::new(AtomicU8::new(0));
    let action = command.clone();
    let mut replacement = None;
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| match action.swap(0, Ordering::AcqRel) {
            0 => {}
            1 => {
                assert!(world.despawn(camera));
            }
            2 => {
                let entity = world.spawn(honest.clone()).id();
                gz_sim_core::restore_id(world, entity, &reserved).unwrap();
                replacement = Some(entity);
            }
            3 => {
                assert!(world.despawn(replacement.take().unwrap()));
            }
            _ => unreachable!(),
        },
    );
    let mut app = build(sim, false);
    let ids = app.pair_ids.unwrap();
    let session = app.pair.as_ref().unwrap().session.clone();
    app.set_depth_pair_camera_update_rate(ids[0], 50.).unwrap();
    command.store(1, Ordering::Release);
    app.tick(&settings()).unwrap();
    let before = app.server().simulation().elapsed();
    assert_invalid(&mut app, ids[1]);
    assert_eq!(
        app.depth_pair_camera_update_rate(ids[0])
            .unwrap()
            .effective_rate_hz,
        50.
    );
    app.set_depth_pair_camera_update_rate(ids[0], 25.).unwrap();
    assert_eq!(
        keys(&app),
        ids.to_vec(),
        "pure admission must not prune the removed peer"
    );
    assert_eq!(app.server().simulation().elapsed(), before);
    assert!(!session.is_closed());
    let rows = app.capture_all().unwrap();
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].sensor_id, ids[0]);
    assert_eq!(
        rows[0].result.as_ref().unwrap().requested,
        Some(Progress::NoDemand)
    );
    assert_eq!(keys(&app), vec![ids[0]]);
    assert_invalid(&mut app, ids[1]);
    assert_eq!(
        app.depth_pair_camera_update_rate(ids[0])
            .unwrap()
            .effective_rate_hz,
        25.
    );
    assert!(
        matches!(app.set_depth_pair_camera_update_rate(u64::MAX, 1e-300), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    command.store(2, Ordering::Release);
    app.tick(&settings()).unwrap();
    assert_invalid(&mut app, ids[0]);
    assert_eq!(keys(&app), vec![ids[0]]);
    assert!(!session.is_closed());
    command.store(3, Ordering::Release);
    app.tick(&settings()).unwrap();
    assert_eq!(
        app.depth_pair_camera_update_rate(ids[0])
            .unwrap()
            .effective_rate_hz,
        25.
    );
    assert_eq!(app.pair_ids, Some(ids));
    reset(&mut app);
    app.prepare_io(&settings()).unwrap();
    assert_rates(&app, [10., 20.]);
    assert_eq!(keys(&app), ids.to_vec());
}

#[test]
fn m121_depth_pair_rate_pending_and_committed_reset_refusals_keep_old_owners_until_explicit_preparation()
 {
    if isolation::child(
        "application::depth_pair_rate_tests::m121_depth_pair_rate_pending_and_committed_reset_refusals_keep_old_owners_until_explicit_preparation",
        40,
    ) {
        return;
    }
    for shared in [false, true] {
        let mut app = build(load(XML), shared);
        let ids = app.pair_ids.unwrap();
        let session = app.pair.as_ref().unwrap().session.clone();
        app.set_depth_pair_camera_update_rate(ids[0], 50.).unwrap();
        app.set_depth_pair_camera_update_rate(ids[1], 25.).unwrap();
        let original_epoch = app.prepared_epoch;
        reset(&mut app);
        assert_invalid(&mut app, ids[0]);
        assert_eq!(keys(&app), ids.to_vec());
        assert!(!session.is_closed());
        assert_eq!(app.prepared_epoch, original_epoch);
        // Public Server preparation commits the actual reset; the application
        // owner is still stale until its own explicit preparation is called.
        app.server_mut().prepare_io().unwrap();
        assert!(!app.server().io_preparation_required());
        assert_eq!(app.server().simulation().epoch(), original_epoch + 1);
        assert_invalid(&mut app, ids[1]);
        assert_eq!(keys(&app), ids.to_vec());
        assert_eq!(app.prepared_epoch, original_epoch);
        assert!(!session.is_closed());
        app.prepare_io(&settings()).unwrap();
        assert_eq!(app.prepared_epoch, original_epoch + 1);
        assert_eq!(app.pair_ids, Some(ids));
        assert_rates(&app, [10., 20.]);
        assert_eq!(session.is_closed(), !shared);
        if shared {
            assert_eq!(app.pair.as_ref().unwrap().session.zid(), session.zid());
        }
        assert!(
            ids.into_iter()
                .all(|id| app.camera_worker_diagnostics(id).is_none())
        );
    }
}

#[test]
fn m121_depth_pair_rate_closed_clock_mode_id_and_period_errors_preserve_the_original_owner() {
    if isolation::child(
        "application::depth_pair_rate_tests::m121_depth_pair_rate_closed_clock_mode_id_and_period_errors_preserve_the_original_owner",
        40,
    ) {
        return;
    }
    let mut absent = CameraServer::new_with_server_session(
        load("<sdf version='1.12'><world name='default'/></sdf>"),
        "default",
        options(),
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap();
    assert!(matches!(
        absent.depth_pair_camera_update_rate(u64::MAX),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(matches!(
        absent.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    absent
        .server()
        .simulation()
        .world()
        .resource::<gz_sim_core::StepFault>()
        .report(std::io::Error::other("m121 depth-pair absent clock first"));
    assert!(matches!(
        absent.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
        Err(CameraServerError::Rate(CameraRateError::Clock(
            gz_sim_core::StepError::Faulted
        )))
    ));
    assert!(!absent.has_camera_output());

    let mut scalar = CameraServer::new_with_server_session(
        load(include_str!("../fixtures/m5-rgb.sdf")),
        "default",
        options(),
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap();
    assert!(matches!(
        scalar.depth_pair_camera_update_rate(u64::MAX),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        scalar.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert_eq!(scalar.camera_update_rate().unwrap().effective_rate_hz, 10.);
    assert!(scalar.has_camera_output());

    let mut rgb = CameraServer::new_pair(
        load(include_str!("../../../../examples/m63_two_rgb_cameras.sdf")),
        "default",
        options(),
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap();
    let rgb_ids = rgb.pair_ids.unwrap();
    assert!(matches!(
        rgb.depth_pair_camera_update_rate(u64::MAX),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        rgb.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert_eq!(
        rgb.pair_camera_update_rate(rgb_ids[0])
            .unwrap()
            .effective_rate_hz,
        10.
    );
    rgb.set_pair_camera_update_rate(rgb_ids[1], 25.).unwrap();
    assert_eq!(
        rgb.pair_camera_update_rate(rgb_ids[1])
            .unwrap()
            .effective_rate_hz,
        25.
    );

    let mut app = build(load(XML), false);
    let ids = app.pair_ids.unwrap();
    let session = app.pair.as_ref().unwrap().session.clone();
    app.set_depth_pair_camera_update_rate(ids[0], 50.).unwrap();
    assert!(matches!(
        app.pair_camera_update_rate(ids[0]),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        app.set_pair_camera_update_rate(ids[0], 1e-300),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        app.camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        app.depth_camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        app.set_camera_update_rate(1e-300),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    assert!(matches!(
        app.set_depth_camera_update_rate(1e-300),
        Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
    ));
    for result in [
        app.depth_pair_camera_update_rate(u64::MAX),
        app.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
    ] {
        assert!(
            matches!(result, Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
        );
    }
    session.close().wait().unwrap();
    assert_invalid(&mut app, ids[0]);
    assert_eq!(keys(&app), ids.to_vec());
    assert!(
        matches!(app.depth_pair_camera_update_rate(u64::MAX), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    app.server()
        .simulation()
        .world()
        .resource::<gz_sim_core::StepFault>()
        .report(std::io::Error::other(
            "m121 depth-pair clock before ID and closed pair session",
        ));
    for id in [ids[0], u64::MAX] {
        assert!(matches!(
            app.set_depth_pair_camera_update_rate(id, 1e-300),
            Err(CameraServerError::Rate(CameraRateError::Clock(
                gz_sim_core::StepError::Faulted
            )))
        ));
    }
    assert_invalid_getter(&app, ids[0]);
    assert_eq!(keys(&app), ids.to_vec());
    let before = (app.server().simulation().elapsed(), app.prepared_epoch);
    app.server_mut().shutdown();
    assert!(matches!(
        app.depth_pair_camera_update_rate(ids[0]),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(matches!(
        app.set_depth_pair_camera_update_rate(u64::MAX, 1e-300),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert_eq!(keys(&app), ids.to_vec());
    assert_eq!(
        (app.server().simulation().elapsed(), app.prepared_epoch),
        before
    );
}

fn assert_invalid_getter(app: &CameraServer, id: u64) {
    assert!(matches!(
        app.depth_pair_camera_update_rate(id),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
}
