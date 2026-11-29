// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_camera_output::{
    CameraOutputError, CameraServer, CameraServerError, CameraServerOptions, Progress,
};
use gz_render_scene::SnapshotError;
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Boolean, CameraInfo, WorldControl, WorldReset},
    prost::{Message, Name as ProtoName},
};
use gz_sim_scene::{CameraSensor, Name, PhysicsEngine, load_world_with_sdf_step, remove_model};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};
use zenoh::{Session, Wait};

type Infos = zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
fn network() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn source(topic: &str, trigger: &str) -> String {
    include_str!("fixtures/m6-depth.sdf")
        .replace(
            "<topic>/m6/depth/image</topic>",
            &format!("<topic>{topic}</topic>"),
        )
        .replace(
            "<camera>",
            &format!("<camera><triggered>true</triggered><trigger_topic>{trigger}</trigger_topic>"),
        )
        .replace(
            "<camera_info_topic>/m6/depth/camera_info</camera_info_topic>",
            "<camera_info_topic>/m117/info</camera_info_topic>",
        )
}
fn load(xml: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        xml,
        "m117-public",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.set_paused(false);
    sim
}
fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("m117-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/worker".into(),
        origin: [0.; 3],
        zenoh: network(),
    }
}
fn build(sim: Simulation, options: ServerOptions) -> CameraServer {
    CameraServer::new_triggered_depth_with_server_session(
        sim,
        "default",
        options,
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap()
}
fn send(app: &CameraServer, session: &Session, key: &str, value: bool) {
    session
        .put(
            key.to_owned(),
            Boolean {
                data: value,
                ..Default::default()
            }
            .encode_to_vec(),
        )
        .attachment(Boolean::full_name())
        .wait()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while app.camera_trigger_pending() != Some(true) {
        assert!(Instant::now() < deadline, "depth event was not admitted");
        std::thread::yield_now();
    }
}
fn demand(app: &mut CameraServer) {
    let deadline = Instant::now() + Duration::from_secs(5);
    while app.camera_demand().unwrap() != Some((false, true)) {
        assert!(Instant::now() < deadline);
        std::thread::yield_now();
    }
}
fn receive(infos: &Infos, expected: Duration) {
    let packet = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    let message = CameraInfo::decode(packet.payload().to_bytes().as_ref()).unwrap();
    assert_eq!((message.width, message.height), (64, 64));
    let header = message.header.unwrap();
    let stamp = header.stamp.unwrap();
    assert_eq!(
        Duration::new(
            stamp.sec.try_into().unwrap(),
            stamp.nsec.try_into().unwrap()
        ),
        expected
    );
    assert_eq!(header.data[0].value, ["rig/body/depth_camera"]);
    let k = message.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    assert!((k[0] - 32.).abs() < 1e-12);
    assert!((k[4] - 32.).abs() < 1e-12);
    assert_eq!((k[2], k[5]), (32., 32.));
}
fn camera_id(sim: &Simulation) -> u64 {
    sim.world()
        .iter_entities()
        .find(|node| node.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}

#[test]
fn explicit_depth_false_and_burst_events_publish_early_info_without_worker_or_periodic_replay() {
    let sim = load(&source("/m117/image", ""));
    let id = camera_id(&sim);
    let options = options();
    let trigger = format!("@/{}@/m117/image/trigger", options.partition);
    let info = format!("@/{}@/m117/info", options.partition);
    let mut app = build(sim, options);
    let session = app.server().zenoh_session();
    let infos = session.declare_subscriber(info).wait().unwrap();
    demand(&mut app);
    assert_eq!(app.camera_trigger_pending(), Some(false));
    send(&app, &session, &trigger, false);
    assert_eq!(app.capture().unwrap().1, None);
    assert_eq!(app.camera_trigger_pending(), Some(true));
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    app.tick(&settings()).unwrap();
    assert_eq!(app.capture().unwrap().1, Some(Progress::InfoPublished));
    receive(&infos, Duration::from_millis(1));
    assert_eq!(app.camera_trigger_pending(), Some(false));
    for value in [true, false, true] {
        send(&app, &session, &trigger, value);
    }
    assert_eq!(app.capture().unwrap().1, None);
    for _ in 0..19 {
        app.tick(&settings()).unwrap();
    }
    assert_eq!(app.capture().unwrap().1, Some(Progress::InfoPublished));
    receive(&infos, Duration::from_millis(20));
    for _ in 0..120 {
        app.tick(&settings()).unwrap();
        assert_eq!(app.capture().unwrap().1, None);
    }
    assert!(infos.try_recv().unwrap().is_none());
    assert!(app.camera_worker_diagnostics(id).is_none());
    assert_eq!(
        app.server().simulation().elapsed(),
        Duration::from_millis(140)
    );
    let server = app.into_server();
    assert!(!session.is_closed());
    drop(server);
}

#[test]
fn depth_default_trigger_is_derived_before_single_remap_and_other_modes_still_refuse() {
    for explicit in [false, true] {
        let xml = source("/depth/", if explicit { "/authored/control" } else { "" }).replace(
            "<camera_info_topic>/m117/info</camera_info_topic>",
            "<camera_info_topic></camera_info_topic>",
        );
        let mut options = options();
        options
            .add_topic_remap("/depth/", "/renamed/image")
            .unwrap();
        options
            .add_topic_remap(
                if explicit {
                    "/authored/control"
                } else {
                    "/depthtrigger"
                },
                "/selected/control",
            )
            .unwrap();
        options
            .add_topic_remap("/selected/control", "/must-not-follow")
            .unwrap();
        let trigger = format!("@/{}@/selected/control", options.partition);
        let info = format!("@/{}@/depth/camera_info", options.partition);
        let wrong = format!("@/{}@/renamed/image/trigger", options.partition);
        let mut app = build(load(&xml), options);
        let session = app.server().zenoh_session();
        let infos = session.declare_subscriber(info).wait().unwrap();
        demand(&mut app);
        let publisher = session.declare_publisher(wrong).wait().unwrap();
        assert!(!publisher.matching_status().wait().unwrap().matching());
        publisher
            .put(
                Boolean {
                    data: true,
                    ..Default::default()
                }
                .encode_to_vec(),
            )
            .attachment(Boolean::full_name())
            .wait()
            .unwrap();
        app.tick(&settings()).unwrap();
        assert_eq!(app.capture().unwrap().1, None);
        assert!(infos.try_recv().unwrap().is_none());
        send(&app, &session, &trigger, false);
        assert_eq!(app.capture().unwrap().1, Some(Progress::InfoPublished));
        receive(&infos, Duration::from_millis(1));
        app.shutdown();
    }
    let depth = source("/m117/image", "");
    for rgb in [false, true] {
        let sim = load(&depth);
        let id = camera_id(&sim);
        let refused = if rgb {
            CameraServer::new_triggered_rgb_with_server_session(
                sim,
                "default",
                options(),
                network(),
                NonZeroUsize::new(8).unwrap(),
                &settings(),
            )
        } else {
            CameraServer::new_with_server_session(
                sim,
                "default",
                options(),
                network(),
                NonZeroUsize::new(8).unwrap(),
                &settings(),
            )
        };
        assert!(
            matches!(refused,Err(CameraServerError::Camera(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(actual)))) if actual==id)
        );
    }
    for wrong in [
        depth.replace("type=\"depth_camera\"", "type=\"camera\""),
        depth.replace(
            "<triggered>true</triggered>",
            "<triggered>false</triggered>",
        ),
    ] {
        let sim = load(&wrong);
        let id = camera_id(&sim);
        assert!(
            matches!(CameraServer::new_triggered_depth_with_server_session(sim,"default",options(),network(),NonZeroUsize::new(8).unwrap(),&settings()),Err(CameraServerError::Camera(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(actual)))) if actual==id)
        );
    }
}

#[test]
fn removed_depth_original_keeps_endpoint_role_and_reconstructs_fresh_on_loaded_reset() {
    let xml = source("/m117/image", "");
    let absent = || {
        let mut sim = load(&xml);
        let rig = sim
            .world()
            .iter_entities()
            .find(|node| node.get::<Name>().is_some_and(|n| n.0 == "default::rig"))
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        remove_model(&mut sim, rig).unwrap();
        sim
    };
    let mut collision = options();
    collision
        .add_topic_remap("/world/default/clock", "/m117/image")
        .unwrap();
    assert!(matches!(
        CameraServer::new_triggered_depth_with_server_session(
            absent(),
            "default",
            collision,
            network(),
            NonZeroUsize::new(8).unwrap(),
            &settings()
        ),
        Err(CameraServerError::Server(
            gz_sim_server::Error::CameraTopics
        ))
    ));
    let options = options();
    let trigger = format!("@/{}@/m117/image/trigger", options.partition);
    let info = format!("@/{}@/m117/info", options.partition);
    let mut app = build(absent(), options);
    let session = app.server().zenoh_session();
    assert!(!app.has_camera_output());
    assert_eq!(app.camera_trigger_pending(), None);
    let publisher = session.declare_publisher(trigger.clone()).wait().unwrap();
    assert!(!publisher.matching_status().wait().unwrap().matching());
    publisher
        .put(
            Boolean {
                data: true,
                ..Default::default()
            }
            .encode_to_vec(),
        )
        .attachment(Boolean::full_name())
        .wait()
        .unwrap();
    let infos = session.declare_subscriber(info).wait().unwrap();
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: false,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    app.prepare_io(&settings()).unwrap();
    assert!(app.has_camera_output());
    assert_eq!(app.camera_trigger_pending(), Some(false));
    assert_eq!(app.tick(&settings()).unwrap().dt, Duration::ZERO);
    assert_eq!(app.capture().unwrap().1, None);
    assert!(infos.try_recv().unwrap().is_none());
    demand(&mut app);
    send(&app, &session, &trigger, false);
    assert_eq!(app.capture().unwrap().1, None);
    assert_eq!(app.camera_trigger_pending(), Some(true));
    app.tick(&settings()).unwrap();
    assert_eq!(app.capture().unwrap().1, Some(Progress::InfoPublished));
    receive(&infos, Duration::from_millis(1));
    assert_eq!(app.server().simulation().epoch(), 1);
    app.shutdown();
    assert_eq!(app.camera_trigger_pending(), None);
}

#[test]
fn triggered_depth_ancestry_drift_retires_before_publication_and_honest_reset_repairs() {
    let mut sim = load(&source("/m117/image", ""));
    let camera = sim
        .world()
        .iter_entities()
        .find(|node| node.contains::<CameraSensor>())
        .unwrap()
        .id();
    let once = Arc::new(AtomicBool::new(true));
    let gate = Arc::clone(&once);
    sim.add_systems(
        gz_sim_core::Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| {
            if gate.swap(false, Ordering::AcqRel) {
                world
                    .entity_mut(camera)
                    .insert(Name("default::forged".into()));
            }
        },
    );
    let options = options();
    let trigger = format!("@/{}@/m117/image/trigger", options.partition);
    let info = format!("@/{}@/m117/info", options.partition);
    let mut app = build(sim, options);
    let session = app.server().zenoh_session();
    let infos = session.declare_subscriber(info).wait().unwrap();
    demand(&mut app);
    send(&app, &session, &trigger, false);
    app.tick(&settings()).unwrap();
    assert!(!once.load(Ordering::Acquire));
    assert_eq!(app.camera_trigger_pending(), None);
    assert!(matches!(
        app.capture(),
        Err(CameraServerError::Camera(CameraOutputError::OwnerInvalid))
    ));
    assert!(!app.has_camera_output());
    assert!(infos.try_recv().unwrap().is_none());
    assert!(!session.is_closed());
    assert_eq!(
        app.server().simulation().elapsed(),
        Duration::from_millis(1)
    );
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: false,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    app.prepare_io(&settings()).unwrap();
    assert_eq!(app.camera_trigger_pending(), Some(false));
    assert_eq!(app.tick(&settings()).unwrap().dt, Duration::ZERO);
    assert_eq!(app.capture().unwrap().1, None);
    demand(&mut app);
    send(&app, &session, &trigger, true);
    app.tick(&settings()).unwrap();
    assert_eq!(app.capture().unwrap().1, Some(Progress::InfoPublished));
    receive(&infos, Duration::from_millis(1));
    assert_eq!(app.server().simulation().epoch(), 1);
    app.shutdown();
}

#[test]
fn camera_free_and_bare_depth_selection_ignore_worker_settings_and_own_no_trigger() {
    let empty = "<sdf version='1.12'><world name='default'><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/></world></sdf>";
    let mut bare = Simulation::new(Duration::from_millis(1)).unwrap();
    bare.initialize_schedules().unwrap();
    for sim in [load(empty), bare] {
        let options = options();
        let trigger = format!("@/{}@/m117/image/trigger", options.partition);
        let invalid = CameraServerOptions {
            worker_path: "relative".into(),
            origin: [f64::NAN; 3],
            zenoh: network(),
        };
        let mut app = CameraServer::new_triggered_depth_with_server_session(
            sim,
            "default",
            options,
            network(),
            NonZeroUsize::new(8).unwrap(),
            &invalid,
        )
        .unwrap();
        assert!(!app.has_camera_output());
        assert_eq!(app.camera_trigger_pending(), None);
        assert_eq!(app.capture().unwrap(), (None, None));
        let session = app.server().zenoh_session();
        let publisher = session.declare_publisher(trigger).wait().unwrap();
        assert!(!publisher.matching_status().wait().unwrap().matching());
        assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
        let server = app.into_server();
        assert!(!session.is_closed());
        drop(server);
    }
}
