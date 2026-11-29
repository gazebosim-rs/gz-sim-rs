// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_camera_output::{
    CameraRateError, CameraServer, CameraServerError, CameraServerOptions, Progress,
};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{CameraInfo, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{CameraSensor, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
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
    include_str!("fixtures/m5-rgb.sdf").replace(
        "<update_rate>10</update_rate>",
        "<update_rate>100</update_rate>",
    )
}
fn load(xml: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        xml,
        "m118-public",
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
        partition: format!("m118-{}", uuid::Uuid::new_v4()),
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
                .topic_key("/m5/rgb/camera_info")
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
    assert_eq!(header.data[0].value, ["rig/body/camera"]);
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
fn periodic_application_rate_changes_preserve_phase_and_accept_above_authored_rate() {
    for (hz, times) in [
        (50., vec![10, 30, 50]),
        (200., vec![10, 15, 20, 25, 30, 35, 40, 45, 50]),
    ] {
        let mut app = build(load(&source()));
        let sensor_id = id(&app);
        let infos = subscribe(&mut app);
        advance(&mut app, &infos, 3, &[1]);
        let before = app.server().simulation().elapsed();
        let updated = app.set_camera_update_rate(hz).unwrap();
        assert_eq!(
            (updated.authored_rate_hz, updated.effective_rate_hz),
            (100., hz)
        );
        assert_eq!(app.camera_update_rate().unwrap().effective_rate_hz, hz);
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
fn rate_failures_and_continuous_transitions_do_not_consume_time_demand_or_metadata() {
    let mut negative = build(load(&source().replace(
        "<update_rate>100</update_rate>",
        "<update_rate>-10</update_rate>",
    )));
    let initial = negative.camera_update_rate().unwrap();
    assert_eq!(
        (initial.authored_rate_hz, initial.effective_rate_hz),
        (-10., -10.)
    );
    assert_eq!(
        negative
            .set_camera_update_rate(-10.)
            .unwrap()
            .effective_rate_hz
            .to_bits(),
        0f64.to_bits()
    );
    negative.shutdown();
    let mut app = build(load(&source()));
    let sensor_id = id(&app);
    let before = app.server().simulation().elapsed();
    for hz in [50., 200., -3., -0., f64::NAN, f64::INFINITY] {
        let info = app.set_camera_update_rate(hz).unwrap();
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
    app.set_camera_update_rate(50.).unwrap();
    assert!(matches!(
        app.set_camera_update_rate(f64::MIN_POSITIVE),
        Err(CameraServerError::Rate(CameraRateError::InvalidPeriod))
    ));
    assert_eq!(app.camera_update_rate().unwrap().effective_rate_hz, 50.);
    // With no demand, even a due attempt does not consume cadence.
    app.tick(&settings()).unwrap();
    assert_eq!(app.capture().unwrap().1, Some(Progress::NoDemand));
    let infos = subscribe(&mut app);
    advance(&mut app, &infos, 3, &[2]);
    // The old finite deadline is 20 ms; continuous must become eligible at 4 ms.
    app.set_camera_update_rate(0.).unwrap();
    advance(&mut app, &infos, 6, &[4, 5, 6]);
    assert!(app.camera_worker_diagnostics(sensor_id).is_none());
    app.shutdown();
}

#[test]
fn pending_reset_refuses_without_rebuild_and_reconstruction_restores_authored_rate() {
    let mut app = build(load(&source()));
    app.set_camera_update_rate(50.).unwrap();
    let session = app.server().zenoh_session();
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
        app.camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        app.set_camera_update_rate(200.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        app.has_camera_output(),
        "rate failure retired the original owner"
    );
    assert!(app.server().io_preparation_required());
    assert_eq!(app.server().simulation().elapsed(), time);
    assert!(!session.is_closed());
    app.prepare_io(&settings()).unwrap();
    let rate = app.camera_update_rate().unwrap();
    assert_eq!(
        (rate.authored_rate_hz, rate.effective_rate_hz),
        (100., 100.)
    );
    app.server_mut().shutdown();
    assert!(app.has_camera_output());
    assert!(matches!(
        app.camera_update_rate(),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(matches!(
        app.set_camera_update_rate(50.),
        Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
    ));
    assert!(
        app.has_camera_output(),
        "pure rate refusal performed terminal cleanup"
    );
    app.shutdown();
}

fn multiple_source(count: usize, depth: bool, mixed: bool) -> String {
    let xml = source();
    let start = xml.find("<sensor ").unwrap();
    let end = start + xml[start..].find("</sensor>").unwrap() + "</sensor>".len();
    let original = &xml[start..end];
    let mut sensors = String::new();
    for index in 0..count {
        let mut sensor = original
            .replace("name=\"camera\"", &format!("name=\"camera{index}\""))
            .replace("/m5/rgb/", &format!("/m118/{index}/"));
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
fn rate_api_refuses_absent_triggered_depth_pair_mixed_and_family_without_side_effects() {
    let mut absent = build(load("<sdf version='1.12'><world name='default'/></sdf>"));
    assert!(matches!(
        absent.camera_update_rate(),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(matches!(
        absent.set_camera_update_rate(50.),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(!absent.has_camera_output());
    absent.shutdown();
    for mode in [
        "triggered",
        "triggered_depth",
        "pair",
        "depth_pair",
        "mixed",
        "family",
    ] {
        let xml = match mode {
            "pair" => multiple_source(2, false, false),
            "depth_pair" => multiple_source(2, true, false),
            "mixed" => multiple_source(2, false, true),
            "family" => multiple_source(3, false, false),
            _ => {
                let mut xml = source().replace("<camera>", "<camera><triggered>true</triggered>");
                if mode == "triggered_depth" {
                    xml = xml
                        .replace("type=\"camera\"", "type=\"depth_camera\"")
                        .replace("<format>R8G8B8</format>", "");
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
        let before = app.server().simulation().elapsed();
        assert!(
            matches!(
                app.camera_update_rate(),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        assert!(
            matches!(
                app.set_camera_update_rate(50.),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        assert!(app.has_camera_output());
        assert_eq!(app.server().simulation().elapsed(), before);
        app.shutdown();
    }
}
