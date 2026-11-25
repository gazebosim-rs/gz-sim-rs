// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_camera_output::{CameraServer, CameraServerOptions, Progress};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Boolean, CameraInfo, WorldControl, WorldReset},
    prost::{Message, Name as ProtoName},
};
use gz_sim_scene::{CameraSensor, Name, PhysicsEngine, load_world_with_sdf_step, remove_model};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::{Session, Wait};

type Infos = zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
fn network() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn xml(topic: &str, trigger: &str) -> String {
    include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace("<world name=\"default\">","<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>")
        .replace("<topic>/explicit-camera</topic>",&format!("<update_rate>10</update_rate><topic>{topic}</topic>"))
        .replace("<camera>",&format!("<camera><triggered>true</triggered><trigger_topic>{trigger}</trigger_topic><camera_info_topic>/m116/info</camera_info_topic>"))
}
fn load(source: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        source,
        "m116-public",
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
        partition: format!("m116-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn settings() -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/worker".into(),
        origin: [1e9, 0., 0.],
        zenoh: network(),
    }
}
fn build(sim: Simulation, options: ServerOptions, settings: &CameraServerOptions) -> CameraServer {
    CameraServer::new_triggered_rgb_with_server_session(
        sim,
        "default",
        options,
        network(),
        NonZeroUsize::new(8).unwrap(),
        settings,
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
        assert!(Instant::now() < deadline, "trigger was not admitted");
        std::thread::yield_now();
    }
}
fn receive(app: &mut CameraServer, infos: &Infos, expected: Duration) {
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        assert_eq!(
            app.server().simulation().elapsed(),
            expected,
            "waiting must not advance physics"
        );
        app.capture().unwrap();
        if let Some(sample) = infos.try_recv().unwrap() {
            let msg = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
            assert_eq!((msg.width, msg.height), (64, 64));
            let header = msg.header.unwrap();
            let stamp = header.stamp.unwrap();
            assert_eq!(
                Duration::new(
                    stamp.sec.try_into().unwrap(),
                    stamp.nsec.try_into().unwrap()
                ),
                expected
            );
            assert_eq!(header.data[0].value, ["robot::body::camera"]);
            let k = msg.intrinsics.unwrap().k;
            assert_eq!(k.len(), 9);
            assert!((k[0] - 32.).abs() < 1e-12);
            assert!((k[4] - 32.).abs() < 1e-12);
            assert_eq!(k[2], 32.);
            assert_eq!(k[5], 32.);
            assert_eq!(app.camera_trigger_pending(), Some(false));
            return;
        }
        assert!(Instant::now() < deadline, "missing triggered CameraInfo");
        std::thread::yield_now();
    }
}

#[test]
fn canonical_boolean_trigger_drives_info_at_fixed_early_times_without_a_worker() {
    let sim = load(&xml("/m116/image", ""));
    let id = sim
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    let options = options();
    let trigger = options.topic_key("/m116/image/trigger").unwrap();
    let info = options.topic_key("/m116/info").unwrap();
    let settings = settings();
    let mut app = build(sim, options, &settings);
    let session = app.server().zenoh_session();
    let infos = session.declare_subscriber(info).wait().unwrap();
    assert_eq!(app.camera_trigger_pending(), Some(false));
    assert!(app.camera_worker_diagnostics(id).is_none());
    send(&app, &session, &trigger, false);
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert_eq!(app.capture().unwrap().1, None);
    assert_eq!(app.camera_trigger_pending(), Some(true));
    app.tick(&settings).unwrap();
    receive(&mut app, &infos, Duration::from_millis(1));
    // The second trigger is before the authored100ms period, yet captures20ms.
    send(&app, &session, &trigger, true);
    assert_eq!(app.capture().unwrap().1, None);
    for _ in 0..19 {
        app.tick(&settings).unwrap();
    }
    receive(&mut app, &infos, Duration::from_millis(20));
    for _ in 0..120 {
        app.tick(&settings).unwrap();
        let (_, request) = app.capture().unwrap();
        assert_eq!(request, None);
    }
    assert!(infos.try_recv().unwrap().is_none());
    assert!(app.camera_worker_diagnostics(id).is_none());
    let server = app.into_server();
    assert!(
        !session.is_closed(),
        "camera owner closed the shared Server session"
    );
    drop(server);
}

#[test]
fn trigger_fallback_uses_normalized_pre_remap_image_and_explicit_topics_remap_once() {
    for explicit in [false, true] {
        let source = xml("/cam/", if explicit { "/explicit/control" } else { "" });
        let mut options = options();
        options.add_topic_remap("/cam/", "/renamed/image").unwrap();
        options
            .add_topic_remap(
                if explicit {
                    "/explicit/control"
                } else {
                    "/camtrigger"
                },
                "/m116/control",
            )
            .unwrap();
        options
            .add_topic_remap("/m116/control", "/must-not-follow")
            .unwrap();
        let control = format!("@/{}@/m116/control", options.partition);
        let wrong = options.topic_key("/renamed/image/trigger").unwrap();
        let info = options.topic_key("/m116/info").unwrap();
        let settings = settings();
        let mut app = build(load(&source), options, &settings);
        let session = app.server().zenoh_session();
        let infos = session.declare_subscriber(info).wait().unwrap();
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
        app.tick(&settings).unwrap();
        assert_eq!(app.capture().unwrap().1, None);
        assert!(infos.try_recv().unwrap().is_none());
        send(&app, &session, &control, false);
        receive(&mut app, &infos, Duration::from_millis(1));
        assert_eq!(
            app.server()
                .simulation()
                .world()
                .iter_entities()
                .find_map(|e| e.get::<CameraSensor>())
                .unwrap()
                .0
                .topic,
            "/cam/"
        );
        app.shutdown();
    }
}

#[test]
fn removed_original_reconstructs_triggered_owner_on_loaded_reset_without_old_events() {
    let mut sim = load(&xml("/m116/image", ""));
    let model = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::robot"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut sim, model).unwrap();
    let options = options();
    let trigger = options.topic_key("/m116/image/trigger").unwrap();
    let info = options.topic_key("/m116/info").unwrap();
    let settings = settings();
    let mut app = build(sim, options, &settings);
    assert!(!app.has_camera_output());
    assert_eq!(app.camera_trigger_pending(), None);
    let session = app.server().zenoh_session();
    let infos = session.declare_subscriber(info).wait().unwrap();
    session
        .put(
            trigger.clone(),
            Boolean {
                data: true,
                ..Default::default()
            }
            .encode_to_vec(),
        )
        .attachment(Boolean::full_name())
        .wait()
        .unwrap();
    assert!(app.server_mut().apply_local_control(WorldControl {
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    app.prepare_io(&settings).unwrap();
    assert!(app.has_camera_output());
    assert_eq!(app.camera_trigger_pending(), Some(false));
    let reset = app.tick(&settings).unwrap();
    assert_eq!(reset.dt, Duration::ZERO);
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    assert!(!app.server().simulation().is_paused());
    assert_eq!(app.capture().unwrap().1, None);
    assert!(infos.try_recv().unwrap().is_none());
    send(&app, &session, &trigger, false);
    assert_eq!(app.camera_trigger_pending(), Some(true));
    assert_eq!(app.capture().unwrap().1, None);
    assert_eq!(app.camera_trigger_pending(), Some(true));
    assert_eq!(app.server().simulation().elapsed(), Duration::ZERO);
    app.tick(&settings).unwrap();
    receive(&mut app, &infos, Duration::from_millis(1));
    app.shutdown();
    assert_eq!(app.camera_trigger_pending(), None);
}

#[test]
fn ordinary_periodic_output_and_camera_free_selected_mode_own_no_trigger() {
    let source = xml("/m116/image", "").replace(
        "<triggered>true</triggered>",
        "<triggered>false</triggered>",
    );
    let ordinary_options = options();
    let trigger = ordinary_options.topic_key("/m116/image/trigger").unwrap();
    let info = ordinary_options.topic_key("/m116/info").unwrap();
    let settings = settings();
    let mut ordinary = CameraServer::new_with_server_session(
        load(&source),
        "default",
        ordinary_options,
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings,
    )
    .unwrap();
    let session = ordinary.server().zenoh_session();
    let infos = session.declare_subscriber(info).wait().unwrap();
    let publisher = session.declare_publisher(trigger).wait().unwrap();
    assert!(!publisher.matching_status().wait().unwrap().matching());
    assert_eq!(ordinary.camera_trigger_pending(), None);
    ordinary.tick(&settings).unwrap();
    assert_eq!(ordinary.capture().unwrap().1, Some(Progress::InfoPublished));
    let message = CameraInfo::decode(
        infos
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
    )
    .unwrap();
    assert_eq!(message.header.unwrap().stamp.unwrap().nsec, 1_000_000);
    ordinary.shutdown();
    let source = xml("/m116/image", "");
    let start = source.find("<model name=\"robot\">").unwrap();
    let end = start + source[start..].find("</model>").unwrap() + "</model>".len();
    let empty = source[..start].to_owned() + &source[end..];
    let mut absent = build(load(&empty), options(), &settings);
    assert!(!absent.has_camera_output());
    assert_eq!(absent.camera_trigger_pending(), None);
    let key = absent
        .server()
        .options()
        .topic_key("/m116/image/trigger")
        .unwrap();
    let peer = absent.server().zenoh_session();
    assert!(
        !peer
            .declare_publisher(key)
            .wait()
            .unwrap()
            .matching_status()
            .wait()
            .unwrap()
            .matching()
    );
    assert_eq!(absent.capture().unwrap(), (None, None));
    absent.shutdown();
    let mut bare = Simulation::new(Duration::from_millis(1)).unwrap();
    bare.initialize_schedules().unwrap();
    let mut absent = build(bare, options(), &settings);
    assert!(!absent.has_camera_output());
    assert_eq!(absent.camera_trigger_pending(), None);
    absent.shutdown();
}
