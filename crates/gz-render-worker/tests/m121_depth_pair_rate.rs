// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_camera_output::{CameraCapture, CameraServer, CameraServerOptions, Progress};
use gz_sim_core::EntityId;
use gz_sim_proto::{
    msgs::{CameraInfo, Header, Image, PixelFormatType, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{CameraSensor, Name, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    net::TcpListener,
    num::NonZeroUsize,
    sync::atomic::{AtomicU64, Ordering},
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

const XML: &str = include_str!("../../../examples/m69_two_depth_cameras.sdf");
type Packets =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
struct Feed {
    images: Packets,
    infos: Packets,
}
struct Rig {
    app: CameraServer,
    settings: CameraServerOptions,
    observer: zenoh::Session,
    ids: [u64; 2],
}
fn network(endpoint: Option<&str>, listen: Option<&str>) -> zenoh::Config {
    zenoh::Config::from_json5(
        &serde_json::json!({"mode":"peer",
        "listen":{"endpoints":listen.into_iter().collect::<Vec<_>>()},
        "connect":{"endpoints":endpoint.into_iter().collect::<Vec<_>>(),"timeout_ms":2000},
        "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},
        "transport":{"shared_memory":{"enabled":false}}})
        .to_string(),
    )
    .unwrap()
}
impl Rig {
    fn new(shared: bool) -> Self {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let reserved = TcpListener::bind("127.0.0.1:0").unwrap();
        let endpoint = format!("tcp/{}", reserved.local_addr().unwrap());
        drop(reserved);
        let observer = zenoh::open(network(None, Some(&endpoint))).wait().unwrap();
        let mut sim = load_world_with_sdf_step(
            XML,
            "m121-worker",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Tpe,
        )
        .unwrap();
        sim.set_paused(false);
        let sensors: Vec<_> = sim
            .world()
            .iter_entities()
            .filter_map(|entity| entity.get::<CameraSensor>())
            .collect();
        assert_eq!(sensors.len(), 2);
        for sensor in sensors {
            assert_eq!(
                sensor.0.effective_type(),
                Some(sdformat::SensorType::DepthCamera)
            );
            assert_eq!(
                sensor.0.camera().unwrap().pixel_format,
                sdformat::CameraPixelFormat::RgbInt8
            );
        }
        let ids = std::array::from_fn(|side| {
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
        });
        let settings = CameraServerOptions {
            worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
            origin: [0.; 3],
            zenoh: network(Some(&endpoint), None),
        };
        let constructor = if shared {
            CameraServer::new_with_server_session
        } else {
            CameraServer::new_depth_pair
        };
        let app = constructor(
            sim,
            "default",
            ServerOptions {
                partition: format!(
                    "m121-worker-{}-{}",
                    std::process::id(),
                    NEXT.fetch_add(1, Ordering::Relaxed)
                ),
                ..Default::default()
            },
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
    fn feeds(&mut self) -> [Feed; 2] {
        let feeds = std::array::from_fn(|side| {
            let key = |leaf| {
                self.app
                    .server()
                    .options()
                    .topic_key(&format!(
                        "/m69/{}/{leaf}",
                        if side == 0 { "a" } else { "b" }
                    ))
                    .unwrap()
            };
            Feed {
                images: self
                    .observer
                    .declare_subscriber(key("image"))
                    .wait()
                    .unwrap(),
                infos: self
                    .observer
                    .declare_subscriber(key("camera_info"))
                    .wait()
                    .unwrap(),
            }
        });
        let deadline = Instant::now() + Duration::from_secs(5);
        while self
            .ids
            .iter()
            .any(|id| self.app.camera_demand_for(*id).unwrap() != Some((true, true)))
        {
            assert!(Instant::now() < deadline, "two-camera matching deadline");
            thread::yield_now();
        }
        feeds
    }
    fn tick_to(&mut self, ms: u64) {
        while self.app.server().simulation().elapsed() < Duration::from_millis(ms) {
            self.app.tick(&self.settings).unwrap();
        }
        assert_eq!(
            self.app.server().simulation().elapsed(),
            Duration::from_millis(ms)
        );
    }
    fn capture(&mut self) -> Vec<CameraCapture> {
        let time = self.app.server().simulation().elapsed();
        let rows = self.app.capture_all().unwrap();
        assert_eq!(rows.len(), 2);
        assert_eq!(
            rows.iter()
                .map(|r| r.sensor_id)
                .collect::<std::collections::BTreeSet<_>>()
                .len(),
            2
        );
        assert_eq!(self.app.server().simulation().elapsed(), time);
        rows
    }
    fn publish(&mut self, side: usize, feed: &Feed, ms: u64, sequence: u64) -> Vec<u8> {
        let time = self.app.server().simulation().elapsed();
        let deadline = Instant::now() + Duration::from_secs(20);
        let (mut snapshot, mut submitted) = (false, false);
        loop {
            match self.app.pump_camera(self.ids[side]).unwrap().unwrap() {
                Progress::SnapshotAccepted => snapshot = true,
                Progress::CaptureSubmitted => {
                    assert!(snapshot);
                    submitted = true;
                }
                Progress::FrameReady => {
                    assert!(submitted);
                    break;
                }
                Progress::Pending | Progress::Backpressure => thread::yield_now(),
                other => panic!("unexpected owner {side} readback: {other:?}"),
            }
            assert!(Instant::now() < deadline, "actual pair readback deadline");
        }
        assert_eq!(
            self.app.pump_camera(self.ids[side]).unwrap(),
            Some(Progress::ImagePublished)
        );
        assert_eq!(
            self.app.server().simulation().elapsed(),
            time,
            "readback advanced physics"
        );
        let wire = receive(&feed.images, b"gz.msgs.Image");
        let image = Image::decode(wire.as_slice()).unwrap();
        assert_eq!(image.encode_to_vec(), wire);
        header(image.header.as_ref().unwrap(), side, ms, Some(sequence));
        assert_eq!((image.width, image.height, image.step), (64, 64, 256));
        assert_eq!(image.pixel_format_type, PixelFormatType::RFloat32 as i32);
        assert_eq!(image.pixel_format_type, 13);
        assert_eq!(image.data.len(), 16_384);
        for (index, word) in image.data.chunks_exact(4).enumerate() {
            let actual = f32::from_le_bytes(word.try_into().unwrap());
            let expected = expected_depth(side, index % 64, index / 64);
            assert!(actual.is_finite() && actual > 0.0);
            assert!(
                (f64::from(actual) - expected).abs() < 1e-4,
                "owner{side} pixel({},{}): actual{actual} expected{expected}",
                index % 64,
                index / 64
            );
        }
        let center = f32::from_le_bytes(
            image.data[(32 * 64 + 32) * 4..(32 * 64 + 32) * 4 + 4]
                .try_into()
                .unwrap(),
        );
        assert!((f64::from(center) - if side == 0 { 1.8 } else { 2.8 }).abs() < 1e-4);
        assert!(feed.images.try_recv().unwrap().is_none());
        assert!(feed.infos.try_recv().unwrap().is_none());
        image.data
    }
    fn advance(&mut self, feeds: &[Feed; 2], end: u64, frames: [&[(u64, u64)]; 2]) {
        while self.app.server().simulation().elapsed() < Duration::from_millis(end) {
            self.app.tick(&self.settings).unwrap();
            let ms = self.app.server().simulation().elapsed().as_millis() as u64;
            let rows = self.capture();
            for side in 0..2 {
                let request = rows
                    .iter()
                    .find(|r| r.sensor_id == self.ids[side])
                    .unwrap()
                    .result
                    .as_ref()
                    .unwrap()
                    .requested;
                if let Some((_, sequence)) = frames[side].iter().find(|(stamp, _)| *stamp == ms) {
                    assert_eq!(request, Some(Progress::Pending), "owner {side} at {ms}");
                    info(&feeds[side].infos, side, ms);
                    self.publish(side, &feeds[side], ms, *sequence);
                } else {
                    assert_eq!(request, None, "unexpected owner {side} at {ms}");
                    assert!(feeds[side].images.try_recv().unwrap().is_none());
                    assert!(feeds[side].infos.try_recv().unwrap().is_none());
                }
            }
            for row in self.capture() {
                assert_eq!(
                    row.result.unwrap().requested,
                    None,
                    "same timestamp repeated"
                );
            }
        }
    }
    fn change_with_both_inflight(
        &mut self,
        feeds: &[Feed; 2],
        hz: f64,
    ) -> [gz_render_client::ClientLifetime; 2] {
        self.tick_to(1);
        for row in self.capture() {
            assert_eq!(row.result.unwrap().requested, Some(Progress::Pending));
        }
        for (side, feed) in feeds.iter().enumerate() {
            info(&feed.infos, side, 1);
        }
        // Child PID publication is asynchronous; observe both without pumping
        // the pending acquisitions before taking the ownership baseline.
        let deadline = Instant::now() + Duration::from_secs(15);
        let owners = loop {
            assert!(Instant::now() < deadline, "pair worker startup deadline");
            let owners = self
                .ids
                .map(|id| self.app.camera_worker_diagnostics(id).unwrap());
            for (side, (_, lifetime)) in owners.iter().enumerate() {
                assert!(
                    !lifetime.is_retired(),
                    "worker {side} retired during startup"
                );
            }
            if owners.iter().all(|(pid, _)| pid.is_some()) {
                break owners;
            }
            thread::yield_now();
        };
        assert_eq!(
            self.app.server().simulation().elapsed(),
            Duration::from_millis(1),
            "worker startup observation advanced physics"
        );
        self.tick_to(3);
        let rate = self
            .app
            .set_depth_pair_camera_update_rate(self.ids[0], hz)
            .unwrap();
        assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (10., hz));
        assert_eq!(
            self.app
                .depth_pair_camera_update_rate(self.ids[1])
                .unwrap()
                .effective_rate_hz,
            20.
        );
        self.tick_to(7);
        let rate = self
            .app
            .set_depth_pair_camera_update_rate(self.ids[1], 25.)
            .unwrap();
        assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (20., 25.));
        assert_eq!(
            self.app
                .depth_pair_camera_update_rate(self.ids[0])
                .unwrap()
                .effective_rate_hz,
            hz
        );
        for (side, (pid, lifetime)) in owners.iter().enumerate() {
            assert!(!lifetime.is_retired(), "rate setter retired owner {side}");
            assert_eq!(
                self.app
                    .camera_worker_diagnostics(self.ids[side])
                    .unwrap()
                    .0,
                *pid
            );
        }
        let first_a = self.publish(0, &feeds[0], 1, 0);
        let first_b = self.publish(1, &feeds[1], 1, 0);
        assert_ne!(first_a, first_b, "the two real camera views collapsed");
        let workers = self
            .ids
            .map(|id| self.app.camera_worker_diagnostics(id).unwrap().0.unwrap());
        assert_ne!(
            workers[0], workers[1],
            "two camera outputs reused one worker process"
        );
        owners.map(|(_, lifetime)| lifetime)
    }
}
// Independently declared fixture geometry: no output/calibration/production
// extraction or ECS transform is used to construct this expected depth field.
fn expected_depth(owner: usize, x: usize, y: usize) -> f64 {
    assert!(owner < 2 && x < 64 && y < 64);
    let origin = [0.0, if owner == 0 { -2.0 } else { 2.0 }, 1.0];
    // Pixel-centre rays with forward X=1: the slab parameter is axial metres,
    // not normalized Euclidean range. SDF +Y points left and +Z points up.
    let direction = [
        1.0,
        (32.0 - (x as f64 + 0.5)) / 32.0,
        (32.0 - (y as f64 + 0.5)) / 32.0,
    ];
    let boxes = [
        ([6.0, 0.0, 1.0], [0.2, 16.0, 16.0]),
        ([2.0, -2.0, 1.0], [0.4, 0.4, 0.4]),
        ([3.0, 2.0, 1.0], [0.4, 0.4, 0.4]),
    ];
    let mut closest = f64::INFINITY;
    for (center, size) in boxes {
        let (mut enter, mut leave) = (0.1_f64, 10.0_f64);
        let mut hit = true;
        for (((coordinate, extent), eye), ray) in
            center.into_iter().zip(size).zip(origin).zip(direction)
        {
            let low = coordinate - extent / 2.0;
            let high = coordinate + extent / 2.0;
            if ray == 0.0 {
                if eye < low || eye > high {
                    hit = false;
                    break;
                }
            } else {
                let a = (low - eye) / ray;
                let b = (high - eye) / ray;
                enter = enter.max(a.min(b));
                leave = leave.min(a.max(b));
                if enter > leave {
                    hit = false;
                    break;
                }
            }
        }
        if hit {
            closest = closest.min(enter);
        }
    }
    assert!(
        closest.is_finite() && closest > 0.1 && closest < 10.0,
        "the declared finite backdrop covers every fixture ray"
    );
    closest
}
fn receive(packets: &Packets, attachment: &[u8]) -> Vec<u8> {
    let sample = packets
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(sample.attachment().unwrap().to_bytes().as_ref(), attachment);
    assert!(sample.payload().len() <= 32_768);
    sample.payload().to_bytes().into_owned()
}
fn header(header: &Header, side: usize, ms: u64, sequence: Option<u64>) {
    let stamp = header.stamp.as_ref().unwrap();
    assert_eq!((stamp.sec, stamp.nsec), (0, (ms * 1_000_000) as i32));
    assert_eq!(header.data.len(), if sequence.is_some() { 2 } else { 1 });
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(
        header.data[0].value,
        [format!(
            "rig_{}/body/camera",
            if side == 0 { "a" } else { "b" }
        )]
    );
    if let Some(sequence) = sequence {
        assert_eq!(header.data[1].key, "seq");
        assert_eq!(header.data[1].value, [sequence.to_string()]);
    }
}
fn info(packets: &Packets, side: usize, ms: u64) {
    let wire = receive(packets, b"gz.msgs.CameraInfo");
    let info = CameraInfo::decode(wire.as_slice()).unwrap();
    assert_eq!(info.encode_to_vec(), wire);
    header(info.header.as_ref().unwrap(), side, ms, None);
    assert_eq!((info.width, info.height), (64, 64));
    let k = info.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    for (actual, expected) in k.into_iter().zip([32., 0., 32., 0., 32., 32., 0., 0., 1.]) {
        assert!((actual - expected).abs() < 1e-12);
    }
    let distortion = info.distortion.unwrap();
    assert_eq!(
        distortion.model,
        gz_sim_proto::msgs::camera_info::distortion::DistortionModelType::PlumbBob as i32
    );
    assert_eq!(distortion.k, [0.; 5]);
    assert_eq!(
        info.rectification_matrix,
        [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    );
    let p = info.projection.unwrap().p;
    assert_eq!(p.len(), 12);
    for (actual, expected) in p
        .into_iter()
        .zip([32., 0., 32., 0., 0., 32., 32., 0., 0., 0., 1., 0.])
    {
        assert!((actual - expected).abs() < 1e-12);
    }
}

#[test]
fn two_depth_workers_keep_slower_a_and_changed_b_phases_with_original_inflight_frames() {
    if isolation::child(
        "two_depth_workers_keep_slower_a_and_changed_b_phases_with_original_inflight_frames",
        120,
    ) {
        return;
    }
    let mut rig = Rig::new(false);
    let feeds = rig.feeds();
    let lifetimes = rig.change_with_both_inflight(&feeds, 5.);
    let b: Vec<_> = (50..=500)
        .step_by(40)
        .enumerate()
        .map(|(n, ms)| (ms, n as u64 + 1))
        .collect();
    rig.advance(&feeds, 500, [&[(100, 1), (300, 2), (500, 3)], &b]);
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
        25.
    );
    rig.app.shutdown();
    for lifetime in lifetimes {
        assert!(lifetime.is_retired());
    }
}

#[test]
fn two_depth_workers_keep_faster_independent_sequences_over_retirement_and_reset_authored_rates() {
    if isolation::child(
        "two_depth_workers_keep_faster_independent_sequences_over_retirement_and_reset_authored_rates",
        120,
    ) {
        return;
    }
    let mut rig = Rig::new(true);
    let feeds = rig.feeds();
    let lifetimes = rig.change_with_both_inflight(&feeds, 50.);
    rig.advance(
        &feeds,
        200,
        [
            &[(100, 1), (120, 2), (140, 3), (160, 4), (180, 5), (200, 6)],
            &[(50, 1), (90, 2), (130, 3), (170, 4)],
        ],
    );
    drop(feeds);
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut retired = [false; 2];
    while retired.iter().any(|done| !done) {
        for (side, done) in retired.iter_mut().enumerate() {
            if *done {
                continue;
            }
            match rig.app.pump_camera(rig.ids[side]).unwrap() {
                Some(Progress::RetireRequired) => *done = true,
                Some(Progress::NoDemand) => thread::yield_now(),
                other => panic!("unexpected owner {side} retirement: {other:?}"),
            }
        }
        assert!(Instant::now() < deadline, "pair retirement deadline");
    }
    for (side, effective) in [50., 25.].into_iter().enumerate() {
        assert!(lifetimes[side].is_retired());
        assert_eq!(
            rig.app
                .depth_pair_camera_update_rate(rig.ids[side])
                .unwrap()
                .effective_rate_hz,
            effective
        );
    }
    let feeds = rig.feeds();
    rig.advance(&feeds, 220, [&[(220, 7)], &[(210, 5)]]);
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: false,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    rig.app.prepare_io(&rig.settings).unwrap();
    for (side, authored) in [10., 20.].into_iter().enumerate() {
        let rate = rig
            .app
            .depth_pair_camera_update_rate(rig.ids[side])
            .unwrap();
        assert_eq!(
            (rate.authored_rate_hz, rate.effective_rate_hz),
            (authored, authored)
        );
    }
    let deadline = Instant::now() + Duration::from_secs(5);
    while rig
        .ids
        .iter()
        .any(|id| rig.app.camera_demand_for(*id).unwrap() != Some((true, true)))
    {
        assert!(Instant::now() < deadline, "reset pair matching deadline");
        thread::yield_now();
    }
    let reset = rig.app.tick(&rig.settings).unwrap();
    assert_eq!(reset.sim_time, Duration::ZERO);
    for row in rig.capture() {
        assert_eq!(row.result.unwrap().requested, None);
    }
    rig.advance(
        &feeds,
        100,
        [&[(1, 0), (100, 1)], &[(1, 0), (50, 1), (100, 2)]],
    );
    rig.app.shutdown();
}
