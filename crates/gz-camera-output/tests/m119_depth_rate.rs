// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_camera_output::{
    CameraRateError, CameraServer, CameraServerError, CameraServerOptions, Progress,
};
use gz_sim_core::{EntityId, Phase, Simulation, StepError, StepFault};
use gz_sim_proto::{
    msgs::{CameraInfo, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{CameraSensor, Name, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    time::{Duration, Instant},
};
use zenoh::Wait;

type Infos = zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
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
fn source() -> String {
    include_str!("fixtures/m6-depth.sdf").replace(
        "<update_rate>10</update_rate>",
        "<update_rate>100</update_rate>",
    )
}
fn load(xml: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        xml,
        "m119-public",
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
        partition: format!("m119-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn build(sim: Simulation) -> CameraServer {
    CameraServer::new_with_server_session(
        sim,
        "default",
        options(),
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings(),
    )
    .unwrap()
}
fn id(app: &CameraServer) -> u64 {
    app.server()
        .simulation()
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}
fn subscribe(app: &mut CameraServer) -> Infos {
    let session = app.server().zenoh_session();
    let infos = session
        .declare_subscriber(
            app.server()
                .options()
                .topic_key("/m6/depth/camera_info")
                .unwrap(),
        )
        .wait()
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while app.camera_demand().unwrap() != Some((false, true)) {
        assert!(Instant::now() < deadline, "local info demand not observed");
        std::thread::yield_now();
    }
    infos
}
fn receive(infos: &Infos, ms: u64) {
    let sample = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.CameraInfo"
    );
    let info = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
    assert_eq!((info.width, info.height), (64, 64));
    let header = info.header.unwrap();
    let stamp = header.stamp.unwrap();
    assert_eq!((stamp.sec, stamp.nsec), (0, (ms * 1_000_000) as i32));
    assert_eq!(header.data[0].value, ["rig/body/depth_camera"]);
    assert!(header.data.iter().all(|v| v.key != "seq"));
    assert_eq!(info.intrinsics.unwrap().k.len(), 9);
}
fn advance(app: &mut CameraServer, infos: &Infos, end: u64, expected: &[u64]) {
    while app.server().simulation().elapsed() < Duration::from_millis(end) {
        app.tick(&settings()).unwrap();
        let ms = app.server().simulation().elapsed().as_millis() as u64;
        let (_, request) = app.capture().unwrap();
        if expected.contains(&ms) {
            assert_eq!(
                request,
                Some(Progress::InfoPublished),
                "missing frame at {ms}"
            );
            receive(infos, ms);
        } else {
            assert_eq!(request, None, "unexpected frame at {ms}");
        }
        assert_eq!(app.capture().unwrap().1, None, "same timestamp repeated");
        assert!(infos.try_recv().unwrap().is_none());
    }
}

#[test]
fn periodic_depth_application_changes_preserve_phase_and_accept_above_authored_rate() {
    for (hz, times) in [
        (50., vec![10, 30, 50]),
        (200., vec![10, 15, 20, 25, 30, 35, 40, 45, 50]),
    ] {
        let mut app = build(load(&source()));
        let sensor_id = id(&app);
        let infos = subscribe(&mut app);
        advance(&mut app, &infos, 3, &[1]);
        let before = app.server().simulation().elapsed();
        let updated = app.set_depth_camera_update_rate(hz).unwrap();
        assert_eq!(
            (updated.authored_rate_hz, updated.effective_rate_hz),
            (100., hz)
        );
        assert_eq!(
            app.depth_camera_update_rate().unwrap().effective_rate_hz,
            hz
        );
        assert!(matches!(
            app.camera_update_rate(),
            Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
        ));
        assert!(matches!(
            app.set_camera_update_rate(25.),
            Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
        ));
        assert_eq!(
            app.depth_camera_update_rate().unwrap().effective_rate_hz,
            hz
        );
        assert_eq!(app.server().simulation().elapsed(), before);
        assert_eq!(
            app.server()
                .simulation()
                .world()
                .iter_entities()
                .find_map(|e| e.get::<CameraSensor>())
                .unwrap()
                .0
                .update_rate,
            100.
        );
        assert!(app.camera_worker_diagnostics(sensor_id).is_none());
        advance(&mut app, &infos, 50, &times);
        app.shutdown();
    }
}

#[test]
fn depth_rate_failures_and_nonfinite_controls_preserve_cadence_time_and_metadata() {
    let mut negative = build(load(&source().replace(
        "<update_rate>100</update_rate>",
        "<update_rate>-10</update_rate>",
    )));
    let initial = negative.depth_camera_update_rate().unwrap();
    assert_eq!(
        (initial.authored_rate_hz, initial.effective_rate_hz),
        (-10., -10.)
    );
    assert_eq!(
        negative
            .set_depth_camera_update_rate(-10.)
            .unwrap()
            .effective_rate_hz
            .to_bits(),
        0f64.to_bits()
    );
    negative.shutdown();
    let mut app = build(load(&source()));
    let sensor_id = id(&app);
    let before = app.server().simulation().elapsed();
    for hz in [
        50.,
        200.,
        -3.,
        f64::NEG_INFINITY,
        -0.,
        f64::NAN,
        f64::INFINITY,
    ] {
        let info = app.set_depth_camera_update_rate(hz).unwrap();
        assert_eq!(info.authored_rate_hz, 100.);
        if hz.is_nan() {
            assert!(info.effective_rate_hz.is_nan());
        } else if hz < 0. {
            assert_eq!(info.effective_rate_hz.to_bits(), 0f64.to_bits());
        } else {
            assert_eq!(info.effective_rate_hz.to_bits(), hz.to_bits());
        }
        assert_eq!(app.server().simulation().elapsed(), before);
        assert!(app.camera_worker_diagnostics(sensor_id).is_none());
    }
    app.set_depth_camera_update_rate(50.).unwrap();
    assert!(matches!(
        app.set_depth_camera_update_rate(f64::MIN_POSITIVE),
        Err(CameraServerError::Rate(CameraRateError::InvalidPeriod))
    ));
    assert_eq!(
        app.depth_camera_update_rate().unwrap().effective_rate_hz,
        50.
    );
    // With no demand, even a due attempt does not consume cadence.
    app.tick(&settings()).unwrap();
    assert_eq!(app.capture().unwrap().1, Some(Progress::NoDemand));
    let infos = subscribe(&mut app);
    advance(&mut app, &infos, 3, &[2]);
    // The old finite deadline is 20 ms; continuous must become eligible at 4 ms.
    app.set_depth_camera_update_rate(0.).unwrap();
    advance(&mut app, &infos, 6, &[4, 5, 6]);
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: true,
        ..Default::default()
    }));
    let paused_time = app.server().simulation().elapsed();
    assert_eq!(
        app.set_depth_camera_update_rate(200.)
            .unwrap()
            .effective_rate_hz,
        200.
    );
    assert!(app.server().simulation().is_paused());
    let paused = app.tick(&settings()).unwrap();
    assert!(paused.paused);
    assert_eq!(paused.sim_time, paused_time);
    assert_eq!(app.capture().unwrap().1, None);
    assert!(infos.try_recv().unwrap().is_none());
    assert!(app.camera_worker_diagnostics(sensor_id).is_none());
    app.shutdown();
}

#[test]
fn depth_rate_identity_and_reset_refusals_are_pure_and_reconstruction_restores_authored_rate() {
    let mut sim = load(&source());
    let camera = sim
        .world()
        .iter_entities()
        .find(|node| node.contains::<CameraSensor>())
        .unwrap()
        .id();
    let original_name = sim.world().get::<Name>(camera).unwrap().0.clone();
    let edit = Arc::new(AtomicU8::new(0));
    let pending = Arc::clone(&edit);
    sim.add_systems(
        Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| match pending.swap(0, Ordering::AcqRel) {
            1 => {
                world
                    .entity_mut(camera)
                    .insert(Name("default::forged".into()));
            }
            2 => {
                world.entity_mut(camera).insert(Name(original_name.clone()));
            }
            _ => {}
        },
    );
    let mut app = build(sim);
    app.set_depth_camera_update_rate(50.).unwrap();
    let sensor_id = id(&app);
    let session = app.server().zenoh_session();
    edit.store(1, Ordering::Release);
    app.tick(&settings()).unwrap();
    let time = app.server().simulation().elapsed();
    assert!(matches!(
        app.depth_camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        app.set_depth_camera_update_rate(200.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        app.has_camera_output(),
        "pure ancestry failure retired the output"
    );
    assert!(!session.is_closed());
    assert!(app.camera_worker_diagnostics(sensor_id).is_none());
    assert_eq!(app.server().simulation().elapsed(), time);
    // Repair through the existing test system; neither failed rate call rebuilds IO.
    edit.store(2, Ordering::Release);
    app.tick(&settings()).unwrap();
    assert_eq!(
        app.depth_camera_update_rate().unwrap().effective_rate_hz,
        50.
    );
    app.set_depth_camera_update_rate(200.).unwrap();
    assert_eq!(
        app.depth_camera_update_rate().unwrap().effective_rate_hz,
        200.
    );
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    let time = app.server().simulation().elapsed();
    assert!(matches!(
        app.depth_camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        app.set_depth_camera_update_rate(200.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        app.has_camera_output(),
        "rate failure retired the original owner"
    );
    assert!(app.server().io_preparation_required());
    assert_eq!(app.server().simulation().elapsed(), time);
    assert!(!session.is_closed());
    let epoch = app.server().simulation().epoch();
    app.server_mut().prepare_io().unwrap();
    assert!(app.server().simulation().epoch() > epoch);
    assert!(!app.server().io_preparation_required());
    let reset_time = app.server().simulation().elapsed();
    assert!(matches!(
        app.depth_camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        app.set_depth_camera_update_rate(25.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        app.has_camera_output(),
        "stale-epoch failure retired the output"
    );
    assert!(!session.is_closed());
    assert_eq!(app.server().simulation().elapsed(), reset_time);
    app.prepare_io(&settings()).unwrap();
    let rate = app.depth_camera_update_rate().unwrap();
    assert_eq!(
        (rate.authored_rate_hz, rate.effective_rate_hz),
        (100., 100.)
    );
    app.server_mut().shutdown();
    assert!(app.has_camera_output());
    assert!(matches!(
        app.depth_camera_update_rate(),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(matches!(
        app.set_depth_camera_update_rate(50.),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(
        app.has_camera_output(),
        "pure rate refusal performed terminal cleanup"
    );
    app.shutdown();
}

fn multiple_source(count: usize, depth: bool, mixed: bool) -> String {
    let xml = include_str!("fixtures/m5-rgb.sdf").replace(
        "<update_rate>10</update_rate>",
        "<update_rate>100</update_rate>",
    );
    let start = xml.find("<sensor ").unwrap();
    let end = start + xml[start..].find("</sensor>").unwrap() + "</sensor>".len();
    let original = &xml[start..end];
    let mut sensors = String::new();
    for index in 0..count {
        let mut sensor = original
            .replace("name=\"camera\"", &format!("name=\"camera{index}\""))
            .replace("/m5/rgb/", &format!("/m119/{index}/"));
        if depth || (mixed && index == 1) {
            sensor = sensor
                .replace("type=\"camera\"", "type=\"depth_camera\"")
                .replace("<format>R8G8B8</format>", "");
        }
        sensors.push_str(&sensor);
    }
    xml.replacen(original, &sensors, 1)
}
#[test]
fn depth_rate_api_refuses_absent_rgb_triggered_pair_mixed_and_family_without_side_effects() {
    let mut absent = build(load("<sdf version='1.12'><world name='default'/></sdf>"));
    assert!(matches!(
        absent.depth_camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(matches!(
        absent.set_depth_camera_update_rate(50.),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(!absent.has_camera_output());
    absent.shutdown();
    for mode in [
        "rgb",
        "triggered",
        "triggered_depth",
        "pair",
        "depth_pair",
        "mixed",
        "family",
    ] {
        let xml = match mode {
            "rgb" => include_str!("fixtures/m5-rgb.sdf").replace(
                "<update_rate>10</update_rate>",
                "<update_rate>100</update_rate>",
            ),
            "pair" => multiple_source(2, false, false),
            "depth_pair" => multiple_source(2, true, false),
            "mixed" => multiple_source(2, false, true),
            "family" => multiple_source(3, false, false),
            _ => {
                let mut xml = source().replace("<camera>", "<camera><triggered>true</triggered>");
                if mode == "triggered" {
                    xml = xml.replace("type=\"depth_camera\"", "type=\"camera\"");
                }
                xml
            }
        };
        let args = (load(&xml), options(), settings());
        let mut app = match mode {
            "triggered" => CameraServer::new_triggered_rgb_with_server_session(
                args.0,
                "default",
                args.1,
                network(),
                NonZeroUsize::new(8).unwrap(),
                &args.2,
            ),
            "triggered_depth" => CameraServer::new_triggered_depth_with_server_session(
                args.0,
                "default",
                args.1,
                network(),
                NonZeroUsize::new(8).unwrap(),
                &args.2,
            ),
            "mixed" => CameraServer::new_mixed_pair_with_server_session(
                args.0,
                "default",
                args.1,
                network(),
                NonZeroUsize::new(8).unwrap(),
                &args.2,
            ),
            "family" => CameraServer::new_rgb_family_with_server_session(
                args.0,
                "default",
                args.1,
                network(),
                NonZeroUsize::new(8).unwrap(),
                &args.2,
            ),
            _ => CameraServer::new_with_server_session(
                args.0,
                "default",
                args.1,
                network(),
                NonZeroUsize::new(8).unwrap(),
                &args.2,
            ),
        }
        .unwrap();
        if mode == "rgb" {
            assert_eq!(
                app.set_camera_update_rate(75.).unwrap().effective_rate_hz,
                75.
            );
        }
        let before = app.server().simulation().elapsed();
        assert!(
            matches!(
                app.depth_camera_update_rate(),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        assert!(
            matches!(
                app.set_depth_camera_update_rate(50.),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        assert!(app.has_camera_output());
        assert_eq!(app.server().simulation().elapsed(), before);
        if mode == "rgb" {
            assert_eq!(app.camera_update_rate().unwrap().effective_rate_hz, 75.);
            app.server()
                .simulation()
                .world()
                .resource::<StepFault>()
                .report(std::io::Error::other("m119 depth setter clock precedence"));
            assert!(matches!(
                app.set_depth_camera_update_rate(f64::MIN_POSITIVE),
                Err(CameraServerError::Rate(CameraRateError::Clock(
                    StepError::Faulted
                )))
            ));
            assert!(
                app.has_camera_output(),
                "clock refusal retired the RGB output"
            );
            assert_eq!(app.server().simulation().elapsed(), before);
        }
        app.shutdown();
    }
}
