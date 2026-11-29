// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "support/isolated_camera.rs"]
mod isolation;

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
    net::TcpListener,
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    },
    time::{Duration, Instant},
};
use zenoh::Wait;

const XML: &str = include_str!("../../../examples/m69_two_depth_cameras.sdf");
type Infos = zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
fn network(endpoint: Option<&str>, listen: Option<&str>) -> zenoh::Config {
    let endpoints =
        |value: Option<&str>| value.map_or_else(|| "[]".to_string(), |v| format!("['{v}']"));
    let connect = endpoints(endpoint);
    let listen = endpoints(listen);
    zenoh::Config::from_json5(&format!("{{mode:'peer',listen:{{endpoints:{listen}}},connect:{{endpoints:{connect},timeout_ms:2000}},scouting:{{multicast:{{enabled:false}},gossip:{{enabled:false}}}}}}")).unwrap()
}
fn load(xml: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        xml,
        "m121-public",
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
        partition: format!("m121-{}", uuid::Uuid::new_v4()),
        ..Default::default()
    }
}
fn settings(endpoint: Option<&str>) -> CameraServerOptions {
    CameraServerOptions {
        worker_path: "/nonexistent/worker".into(),
        origin: [0.; 3],
        zenoh: network(endpoint, None),
    }
}
fn ids(sim: &Simulation) -> [u64; 2] {
    std::array::from_fn(|side| {
        sim.world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>().is_some_and(|n| {
                    n.0 == format!(
                        "default::rig_{}::body::camera",
                        if side == 0 { "a" } else { "b" }
                    )
                })
            })
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get()
    })
}
struct Rig {
    app: CameraServer,
    settings: CameraServerOptions,
    observer: zenoh::Session,
    ids: [u64; 2],
}
impl Rig {
    fn new(sim: Simulation) -> Self {
        Self::with_session(sim, false)
    }
    fn with_session(sim: Simulation, shared: bool) -> Self {
        // A single explicit loopback bind, with no discovery or retry. Test isolation owns the namespace.
        let reserved = TcpListener::bind("127.0.0.1:0").unwrap();
        let endpoint = format!("tcp/{}", reserved.local_addr().unwrap());
        drop(reserved);
        let observer = zenoh::open(network(None, Some(&endpoint))).wait().unwrap();
        let settings = settings(Some(&endpoint));
        let ids = ids(&sim);
        let constructor = if shared {
            CameraServer::new_with_server_session
        } else {
            CameraServer::new_depth_pair
        };
        let app = constructor(
            sim,
            "default",
            options(),
            network(Some(&endpoint), None),
            NonZeroUsize::new(8).unwrap(),
            &settings,
        )
        .unwrap();
        Self {
            app,
            settings,
            observer,
            ids,
        }
    }
    fn infos(&mut self) -> [Infos; 2] {
        let infos = std::array::from_fn(|side| {
            self.observer
                .declare_subscriber(
                    self.app
                        .server()
                        .options()
                        .topic_key(&format!(
                            "/m69/{}/camera_info",
                            if side == 0 { "a" } else { "b" }
                        ))
                        .unwrap(),
                )
                .wait()
                .unwrap()
        });
        let deadline = Instant::now() + Duration::from_secs(5);
        while self
            .ids
            .iter()
            .any(|id| self.app.camera_demand_for(*id).unwrap() != Some((false, true)))
        {
            assert!(Instant::now() < deadline, "pair info matching deadline");
            std::thread::yield_now();
        }
        infos
    }
    fn advance(&mut self, infos: &[Infos; 2], end: u64, expected: [&[u64]; 2]) {
        while self.app.server().simulation().elapsed() < Duration::from_millis(end) {
            self.app.tick(&self.settings).unwrap();
            let ms = self.app.server().simulation().elapsed().as_millis() as u64;
            let rows = self.app.capture_all().unwrap();
            assert_eq!(rows.len(), 2);
            for side in 0..2 {
                let row = rows
                    .iter()
                    .find(|r| r.sensor_id == self.ids[side])
                    .unwrap()
                    .result
                    .as_ref()
                    .unwrap();
                if expected[side].contains(&ms) {
                    assert_eq!(
                        row.requested,
                        Some(Progress::InfoPublished),
                        "owner {side} at {ms}"
                    );
                    receive(&infos[side], side, ms);
                } else {
                    assert_eq!(row.requested, None, "unexpected owner {side} at {ms}");
                }
                assert!(infos[side].try_recv().unwrap().is_none());
                assert!(self.app.camera_worker_diagnostics(self.ids[side]).is_none());
            }
            for row in self.app.capture_all().unwrap() {
                assert_eq!(row.result.unwrap().requested, None);
            }
        }
    }
}
fn receive(infos: &Infos, side: usize, ms: u64) {
    let sample = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.CameraInfo"
    );
    let info = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
    assert_eq!((info.width, info.height), (64, 64));
    let header = info.header.unwrap();
    assert_eq!(header.data.len(), 1);
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(
        header.data[0].value,
        [format!(
            "rig_{}/body/camera",
            if side == 0 { "a" } else { "b" }
        )]
    );
    let stamp = header.stamp.unwrap();
    assert_eq!((stamp.sec, stamp.nsec), (0, (ms * 1_000_000) as i32));
    assert_eq!(info.intrinsics.unwrap().k.len(), 9);
}

#[test]
fn depth_pair_rates_keep_independent_pending_phases_and_accept_above_authored_rates() {
    if isolation::child(
        "depth_pair_rates_keep_independent_pending_phases_and_accept_above_authored_rates",
        120,
    ) {
        return;
    }
    for (hz, a) in [
        (5., vec![100, 300, 500]),
        (50., vec![100, 120, 140, 160, 180, 200]),
    ] {
        for shared in [false, true] {
            let mut rig = Rig::with_session(load(XML), shared);
            let infos = rig.infos();
            rig.advance(&infos, 3, [&[1], &[1]]);
            let rate = rig
                .app
                .set_depth_pair_camera_update_rate(rig.ids[0], hz)
                .unwrap();
            assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (10., hz));
            assert_eq!(
                rig.app
                    .depth_pair_camera_update_rate(rig.ids[1])
                    .unwrap()
                    .effective_rate_hz,
                20.
            );
            rig.advance(&infos, 7, [&[], &[]]);
            let rate = rig
                .app
                .set_depth_pair_camera_update_rate(rig.ids[1], 25.)
                .unwrap();
            assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (20., 25.));
            assert_eq!(
                rig.app
                    .depth_pair_camera_update_rate(rig.ids[0])
                    .unwrap()
                    .effective_rate_hz,
                hz
            );
            assert_eq!(
                rig.app.server().simulation().elapsed(),
                Duration::from_millis(7)
            );
            for result in [
                rig.app.camera_update_rate(),
                rig.app.depth_camera_update_rate(),
            ] {
                assert!(matches!(
                    result,
                    Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
                ));
            }
            for result in [
                rig.app.set_camera_update_rate(3.),
                rig.app.set_depth_camera_update_rate(3.),
            ] {
                assert!(matches!(
                    result,
                    Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
                ));
            }
            for id in rig.ids {
                assert!(matches!(
                    rig.app.pair_camera_update_rate(id),
                    Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
                ));
                assert!(matches!(
                    rig.app.set_pair_camera_update_rate(id, 5.),
                    Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
                ));
            }
            for (id, authored) in rig.ids.into_iter().zip([10., 20.]) {
                let raw = rig
                    .app
                    .server()
                    .simulation()
                    .world()
                    .iter_entities()
                    .find(|e| e.get::<EntityId>().is_some_and(|v| v.get() == id))
                    .unwrap();
                let sensor = &raw.get::<CameraSensor>().unwrap().0;
                assert_eq!(sensor.update_rate, authored);
                assert_eq!(
                    sensor.effective_type(),
                    Some(sdformat::SensorType::DepthCamera)
                );
                assert_eq!(
                    sensor.camera().unwrap().pixel_format,
                    sdformat::CameraPixelFormat::RgbInt8
                );
            }
            let end = *a.last().unwrap();
            let b: Vec<_> = (50..=end).step_by(40).collect();
            rig.advance(&infos, end, [&a, &b]);
            rig.app.shutdown();
        }
    }
}

#[test]
fn depth_pair_rate_nonfinite_and_invalid_requests_are_atomic_without_demand_or_time_changes() {
    if isolation::child(
        "depth_pair_rate_nonfinite_and_invalid_requests_are_atomic_without_demand_or_time_changes",
        120,
    ) {
        return;
    }
    let mut negative = Rig::new(load(&XML.replace(
        "<update_rate>10</update_rate>",
        "<update_rate>-10</update_rate>",
    )));
    let raw = negative
        .app
        .depth_pair_camera_update_rate(negative.ids[0])
        .unwrap();
    assert_eq!((raw.authored_rate_hz, raw.effective_rate_hz), (-10., -10.));
    assert_eq!(
        negative
            .app
            .set_depth_pair_camera_update_rate(negative.ids[0], -4.)
            .unwrap()
            .effective_rate_hz
            .to_bits(),
        0f64.to_bits()
    );
    assert_eq!(
        negative
            .app
            .depth_pair_camera_update_rate(negative.ids[1])
            .unwrap()
            .effective_rate_hz,
        20.
    );
    negative.app.shutdown();
    let mut rig = Rig::new(load(XML));
    let before = rig.app.server().simulation().elapsed();
    for hz in [
        5.,
        50.,
        -3.,
        f64::NEG_INFINITY,
        -0.,
        f64::NAN,
        f64::INFINITY,
    ] {
        let rate = rig
            .app
            .set_depth_pair_camera_update_rate(rig.ids[0], hz)
            .unwrap();
        assert_eq!(rate.authored_rate_hz, 10.);
        if hz.is_nan() {
            assert!(rate.effective_rate_hz.is_nan());
        } else {
            assert_eq!(
                rate.effective_rate_hz.to_bits(),
                if hz < 0. {
                    0f64.to_bits()
                } else {
                    hz.to_bits()
                }
            );
        }
        assert_eq!(
            rig.app
                .depth_pair_camera_update_rate(rig.ids[1])
                .unwrap()
                .effective_rate_hz,
            20.
        );
        assert_eq!(rig.app.server().simulation().elapsed(), before);
        for id in rig.ids {
            assert!(rig.app.camera_worker_diagnostics(id).is_none());
        }
    }
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[0], 5.)
        .unwrap();
    for hz in [f64::MIN_POSITIVE, f64::from_bits(1)] {
        assert!(matches!(
            rig.app.set_depth_pair_camera_update_rate(rig.ids[0], hz),
            Err(CameraServerError::Rate(CameraRateError::InvalidPeriod))
        ));
        assert_eq!(
            rig.app
                .depth_pair_camera_update_rate(rig.ids[0])
                .unwrap()
                .effective_rate_hz,
            5.
        );
        assert_eq!(
            rig.app
                .depth_pair_camera_update_rate(rig.ids[1])
                .unwrap()
                .effective_rate_hz,
            20.
        );
    }
    rig.app.tick(&rig.settings).unwrap();
    for row in rig.app.capture_all().unwrap() {
        assert_eq!(row.result.unwrap().requested, Some(Progress::NoDemand));
    }
    let infos = rig.infos();
    rig.advance(&infos, 3, [&[2], &[2]]);
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[0], f64::NAN)
        .unwrap();
    rig.advance(&infos, 6, [&[4, 5, 6], &[]]);
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[0], f64::INFINITY)
        .unwrap();
    // Continuous NaN sampling preserves the pending finite 200 ms deadline.
    // Positive infinity resumes that phase, then samples each advancing 1 ms step.
    rig.advance(&infos, 199, [&[], &[50, 100, 150]]);
    rig.advance(&infos, 201, [&[200, 201], &[200]]);
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        ..Default::default()
    }));
    let time = rig.app.server().simulation().elapsed();
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[0], 50.)
        .unwrap();
    assert!(rig.app.tick(&rig.settings).unwrap().paused);
    for row in rig.app.capture_all().unwrap() {
        assert_eq!(row.result.unwrap().requested, None);
    }
    assert_eq!(rig.app.server().simulation().elapsed(), time);
    for info in &infos {
        assert!(info.try_recv().unwrap().is_none());
    }
    rig.app.shutdown();
}

#[test]
fn depth_pair_rate_peer_identity_refusals_are_pure_and_removed_originals_keep_survivor_control() {
    if isolation::child(
        "depth_pair_rate_peer_identity_refusals_are_pure_and_removed_originals_keep_survivor_control",
        120,
    ) {
        return;
    }
    let mut sim = load(XML);
    let pair = ids(&sim);
    let peer = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<EntityId>().is_some_and(|id| id.get() == pair[1]))
        .unwrap()
        .id();
    let name = sim.world().get::<Name>(peer).unwrap().0.clone();
    let edit = Arc::new(AtomicU8::new(0));
    let pending = Arc::clone(&edit);
    sim.add_systems(
        Phase::Finalize,
        move |world: &mut bevy_ecs::world::World| match pending.swap(0, Ordering::AcqRel) {
            1 => {
                world
                    .entity_mut(peer)
                    .insert(Name("default::forged_peer".into()));
            }
            2 => {
                world.entity_mut(peer).insert(Name(name.clone()));
            }
            3 => {
                assert!(world.despawn(peer));
            }
            _ => {}
        },
    );
    let mut rig = Rig::new(sim);
    rig.app
        .set_depth_pair_camera_update_rate(pair[0], 5.)
        .unwrap();
    edit.store(1, Ordering::Release);
    rig.app.tick(&rig.settings).unwrap();
    let time = rig.app.server().simulation().elapsed();
    assert!(matches!(
        rig.app.depth_pair_camera_update_rate(pair[0]),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(matches!(
        rig.app.set_depth_pair_camera_update_rate(pair[0], 50.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        matches!(rig.app.set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    assert!(rig.app.has_camera_output());
    assert_eq!(rig.app.server().simulation().elapsed(), time);
    for id in pair {
        assert!(rig.app.camera_worker_diagnostics(id).is_none());
    }
    edit.store(2, Ordering::Release);
    rig.app.tick(&rig.settings).unwrap();
    assert_eq!(
        rig.app
            .depth_pair_camera_update_rate(pair[0])
            .unwrap()
            .effective_rate_hz,
        5.
    );
    assert_eq!(
        rig.app
            .depth_pair_camera_update_rate(pair[1])
            .unwrap()
            .effective_rate_hz,
        20.
    );
    edit.store(3, Ordering::Release);
    rig.app.tick(&rig.settings).unwrap();
    // Pure admission skips a genuinely missing nontarget before capture prunes it.
    rig.app
        .set_depth_pair_camera_update_rate(pair[0], 50.)
        .unwrap();
    assert!(matches!(
        rig.app.depth_pair_camera_update_rate(pair[1]),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    let rows = rig.app.capture_all().unwrap();
    assert_eq!(rows.len(), 1);
    assert_eq!(rows[0].sensor_id, pair[0]);
    assert_eq!(
        rows[0].result.as_ref().unwrap().requested,
        Some(Progress::NoDemand)
    );
    assert_eq!(
        rig.app
            .depth_pair_camera_update_rate(pair[0])
            .unwrap()
            .effective_rate_hz,
        50.
    );
    rig.app
        .set_depth_pair_camera_update_rate(pair[0], 25.)
        .unwrap();
    assert!(matches!(
        rig.app.set_depth_pair_camera_update_rate(pair[1], 1.),
        Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
    ));
    assert!(
        matches!(rig.app.depth_pair_camera_update_rate(u64::MAX), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    rig.app.shutdown();
}

#[test]
fn depth_pair_rate_pending_reset_and_epoch_refusals_do_not_retire_and_reconstruction_restores_both_rates()
 {
    if isolation::child(
        "depth_pair_rate_pending_reset_and_epoch_refusals_do_not_retire_and_reconstruction_restores_both_rates",
        120,
    ) {
        return;
    }
    let mut rig = Rig::with_session(load(XML), true);
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[0], 5.)
        .unwrap();
    rig.app
        .set_depth_pair_camera_update_rate(rig.ids[1], 25.)
        .unwrap();
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    for id in rig.ids {
        assert!(matches!(
            rig.app.depth_pair_camera_update_rate(id),
            Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
        ));
        assert!(matches!(
            rig.app.set_depth_pair_camera_update_rate(id, 50.),
            Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
        ));
    }
    assert!(rig.app.has_camera_output());
    assert!(rig.app.server().io_preparation_required());
    let epoch = rig.app.server().simulation().epoch();
    rig.app.server_mut().prepare_io().unwrap();
    assert!(rig.app.server().simulation().epoch() > epoch);
    assert!(!rig.app.server().io_preparation_required());
    for id in rig.ids {
        assert!(matches!(
            rig.app.depth_pair_camera_update_rate(id),
            Err(CameraServerError::Rate(CameraRateError::OwnerInvalid))
        ));
    }
    assert!(rig.app.has_camera_output());
    rig.app.prepare_io(&rig.settings).unwrap();
    for (id, authored) in rig.ids.into_iter().zip([10., 20.]) {
        let rate = rig.app.depth_pair_camera_update_rate(id).unwrap();
        assert_eq!(
            (rate.authored_rate_hz, rate.effective_rate_hz),
            (authored, authored)
        );
    }
    rig.app.server_mut().shutdown();
    for id in [rig.ids[0], u64::MAX] {
        assert!(matches!(
            rig.app.depth_pair_camera_update_rate(id),
            Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
        ));
        assert!(matches!(
            rig.app
                .set_depth_pair_camera_update_rate(id, f64::MIN_POSITIVE),
            Err(CameraServerError::Server(gz_sim_server::Error::WorldClosed))
        ));
    }
    assert!(
        rig.app.has_camera_output(),
        "pure closed-server refusal retired the pair"
    );
    rig.app.shutdown();
}

#[test]
fn depth_pair_rate_mode_and_clock_errors_precede_unknown_id_and_period_errors() {
    if isolation::child(
        "depth_pair_rate_mode_and_clock_errors_precede_unknown_id_and_period_errors",
        120,
    ) {
        return;
    }
    let mut absent = CameraServer::new_with_server_session(
        load("<sdf version='1.12'><world name='default'/></sdf>"),
        "default",
        options(),
        network(None, None),
        NonZeroUsize::new(8).unwrap(),
        &settings(None),
    )
    .unwrap();
    assert!(matches!(
        absent.depth_pair_camera_update_rate(u64::MAX),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    assert!(matches!(
        absent.set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE),
        Err(CameraServerError::Rate(CameraRateError::NoCamera))
    ));
    absent.shutdown();
    for mode in [
        "rgb",
        "depth",
        "triggered",
        "triggered_depth",
        "rgb_pair",
        "mixed",
        "family",
    ] {
        let xml = match mode {
            "rgb" => include_str!("fixtures/m5-rgb.sdf").to_string(),
            "depth" => include_str!("fixtures/m6-depth.sdf").to_string(),
            "triggered" => include_str!("fixtures/m5-rgb.sdf")
                .replace("<camera>", "<camera><triggered>true</triggered>"),
            "triggered_depth" => include_str!("fixtures/m6-depth.sdf")
                .replace("<camera>", "<camera><triggered>true</triggered>"),
            "rgb_pair" => include_str!("../../../examples/m63_two_rgb_cameras.sdf").to_string(),
            "mixed" => XML.replacen("type=\"depth_camera\"", "type=\"camera\"", 1),
            _ => {
                let source = include_str!("../../../examples/m63_two_rgb_cameras.sdf");
                let start = source.find("<sensor ").unwrap();
                let end = start + source[start..].find("</sensor>").unwrap() + "</sensor>".len();
                let third = source[start..end]
                    .replace("name=\"camera\"", "name=\"third\"")
                    .replace("/m63/a/", "/m121/c/");
                source.replacen("</sensor>", &format!("</sensor>{third}"), 1)
            }
        };
        let args = (
            load(&xml),
            options(),
            network(None, None),
            NonZeroUsize::new(8).unwrap(),
            settings(None),
        );
        let mut app = match mode {
            "triggered" => CameraServer::new_triggered_rgb_with_server_session(
                args.0, "default", args.1, args.2, args.3, &args.4,
            ),
            "triggered_depth" => CameraServer::new_triggered_depth_with_server_session(
                args.0, "default", args.1, args.2, args.3, &args.4,
            ),
            "rgb_pair" => {
                CameraServer::new_pair(args.0, "default", args.1, args.2, args.3, &args.4)
            }
            "mixed" => {
                CameraServer::new_mixed_pair(args.0, "default", args.1, args.2, args.3, &args.4)
            }
            "family" => CameraServer::new_rgb_family_with_server_session(
                args.0, "default", args.1, args.2, args.3, &args.4,
            ),
            _ => CameraServer::new_with_server_session(
                args.0, "default", args.1, args.2, args.3, &args.4,
            ),
        }
        .unwrap();
        assert!(
            matches!(
                app.depth_pair_camera_update_rate(u64::MAX),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        assert!(
            matches!(
                app.set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE),
                Err(CameraServerError::Rate(CameraRateError::UnsupportedMode))
            ),
            "{mode}"
        );
        let before = app.server().simulation().elapsed();
        app.server()
            .simulation()
            .world()
            .resource::<StepFault>()
            .report(std::io::Error::other("m121 clock precedence"));
        assert!(matches!(
            app.set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE),
            Err(CameraServerError::Rate(CameraRateError::Clock(
                StepError::Faulted
            )))
        ));
        assert!(app.has_camera_output());
        assert_eq!(app.server().simulation().elapsed(), before);
        app.shutdown();
    }
    let mut rig = Rig::new(load(XML));
    assert!(
        matches!(rig.app.depth_pair_camera_update_rate(u64::MAX), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    assert!(
        matches!(rig.app.set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE), Err(CameraServerError::Rate(CameraRateError::UnknownCamera(id))) if id == u64::MAX)
    );
    rig.app
        .server()
        .simulation()
        .world()
        .resource::<StepFault>()
        .report(std::io::Error::other("m121 pair clock precedence"));
    assert!(matches!(
        rig.app
            .set_depth_pair_camera_update_rate(u64::MAX, f64::MIN_POSITIVE),
        Err(CameraServerError::Rate(CameraRateError::Clock(
            StepError::Faulted
        )))
    ));
    assert!(rig.app.has_camera_output());
    rig.app.shutdown();
}
