// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_camera_output::{CameraServer, CameraServerOptions, Progress};
use gz_sim_core::EntityId;
use gz_sim_proto::{
    msgs::{CameraInfo, Image, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{CameraSensor, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    sync::atomic::{AtomicU64, Ordering},
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

type Packets =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;
fn network() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:['tcp/127.0.0.1:0']},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn build() -> (CameraServer, CameraServerOptions, u64) {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let source = include_str!("../../gz-camera-output/tests/fixtures/m5-rgb.sdf").replace(
        "<update_rate>10</update_rate>",
        "<update_rate>100</update_rate>",
    );
    let mut sim = load_world_with_sdf_step(
        &source,
        "m118-worker",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.set_paused(false);
    let id = sim
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    let settings = CameraServerOptions {
        worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
        origin: [0.; 3],
        zenoh: network(),
    };
    let app = CameraServer::new_with_server_session(
        sim,
        "default",
        ServerOptions {
            partition: format!(
                "m118-worker-{}-{}",
                std::process::id(),
                NEXT.fetch_add(1, Ordering::Relaxed)
            ),
            ..Default::default()
        },
        network(),
        NonZeroUsize::new(8).unwrap(),
        &settings,
    )
    .unwrap();
    (app, settings, id)
}
fn subscribers(app: &mut CameraServer) -> (Packets, Packets) {
    let session = app.server().zenoh_session();
    let images = session
        .declare_subscriber(app.server().options().topic_key("/m5/rgb/image").unwrap())
        .wait()
        .unwrap();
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
    while app.camera_demand().unwrap() != Some((true, true)) {
        assert!(Instant::now() < deadline, "camera matching deadline");
        thread::yield_now();
    }
    (images, infos)
}
fn publish(
    app: &mut CameraServer,
    images: &Packets,
    infos: &Packets,
    stamp_ms: u64,
    sequence: u64,
) {
    let time = app.server().simulation().elapsed();
    let deadline = Instant::now() + Duration::from_secs(20);
    let (mut snapshot, mut submitted) = (false, false);
    loop {
        match app.pump().unwrap().unwrap() {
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
            other => panic!("unexpected readback progress: {other:?}"),
        }
        assert!(Instant::now() < deadline, "software camera deadline");
    }
    assert_eq!(app.pump().unwrap(), Some(Progress::ImagePublished));
    assert_eq!(
        app.server().simulation().elapsed(),
        time,
        "readback advanced physics"
    );
    let image_sample = images
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    let info_sample = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    assert_eq!(
        image_sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Image"
    );
    assert_eq!(
        info_sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.CameraInfo"
    );
    let image = Image::decode(image_sample.payload().to_bytes().as_ref()).unwrap();
    let info = CameraInfo::decode(info_sample.payload().to_bytes().as_ref()).unwrap();
    assert_eq!((image.width, image.height, image.step), (64, 64, 192));
    assert_eq!(image.data.len(), 64 * 64 * 3);
    assert_eq!(
        &image.data[(32 * 64 + 32) * 3..(32 * 64 + 32) * 3 + 3],
        &[255, 0, 0]
    );
    assert_eq!((info.width, info.height), (64, 64));
    for (header, count) in [
        (image.header.as_ref().unwrap(), 2),
        (info.header.as_ref().unwrap(), 1),
    ] {
        let stamp = header.stamp.as_ref().unwrap();
        assert_eq!((stamp.sec, stamp.nsec), (0, (stamp_ms * 1_000_000) as i32));
        assert_eq!(header.data.len(), count);
        assert_eq!(header.data[0].key, "frame_id");
        assert_eq!(header.data[0].value, ["rig/body/camera"]);
    }
    // Image owns its sequence; CameraInfo intentionally has no sequence field.
    let header = image.header.unwrap();
    assert_eq!(header.data[1].key, "seq");
    assert_eq!(header.data[1].value, [sequence.to_string()]);
    let k = info.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    assert!((k[0] - 32.).abs() < 1e-12 && (k[4] - 32.).abs() < 1e-12);
    assert_eq!((k[2], k[5], k[8]), (32., 32., 1.));
    let p = info.projection.unwrap().p;
    assert_eq!(p.len(), 12);
    assert!((p[0] - 32.).abs() < 1e-12 && (p[5] - 32.).abs() < 1e-12);
    assert_eq!((p[2], p[6], p[10]), (32., 32., 1.));
    assert!(images.try_recv().unwrap().is_none());
    assert!(infos.try_recv().unwrap().is_none());
}
fn advance(
    app: &mut CameraServer,
    settings: &CameraServerOptions,
    images: &Packets,
    infos: &Packets,
    end: u64,
    frames: &[(u64, u64)],
) {
    while app.server().simulation().elapsed() < Duration::from_millis(end) {
        app.tick(settings).unwrap();
        let ms = app.server().simulation().elapsed().as_millis() as u64;
        let (_, request) = app.capture().unwrap();
        if let Some((_, sequence)) = frames.iter().find(|(stamp, _)| *stamp == ms) {
            assert_eq!(
                request,
                Some(Progress::Pending),
                "expected acquisition at {ms}"
            );
            publish(app, images, infos, ms, *sequence);
        } else {
            assert_eq!(request, None, "unexpected acquisition at {ms}");
            assert!(images.try_recv().unwrap().is_none());
            assert!(infos.try_recv().unwrap().is_none());
        }
        assert_eq!(app.capture().unwrap().1, None, "same timestamp repeated");
    }
}

#[test]
fn software_images_preserve_inflight_stamp_and_sequence_across_slower_and_faster_rates() {
    if isolation::child(
        "software_images_preserve_inflight_stamp_and_sequence_across_slower_and_faster_rates",
        120,
    ) {
        return;
    }
    for (hz, frames) in [
        (50., vec![(10, 1), (30, 2)]),
        (200., vec![(10, 1), (15, 2)]),
    ] {
        let (mut app, settings, id) = build();
        let (images, infos) = subscribers(&mut app);
        app.tick(&settings).unwrap();
        assert_eq!(app.capture().unwrap().1, Some(Progress::Pending));
        let lifetime = app.camera_worker_diagnostics(id).unwrap().1;
        // The acquisition remains at1ms while only the simulation advances.
        app.tick(&settings).unwrap();
        app.tick(&settings).unwrap();
        let rate = app.set_camera_update_rate(hz).unwrap();
        assert_eq!((rate.authored_rate_hz, rate.effective_rate_hz), (100., hz));
        assert_eq!(
            app.server().simulation().elapsed(),
            Duration::from_millis(3)
        );
        assert!(
            !lifetime.is_retired(),
            "rate change retired the in-flight worker"
        );
        publish(&mut app, &images, &infos, 1, 0);
        advance(
            &mut app,
            &settings,
            &images,
            &infos,
            frames.last().unwrap().0,
            &frames,
        );
        app.shutdown();
        assert!(lifetime.is_retired());
    }
}

#[test]
fn worker_retirement_preserves_override_and_loaded_reset_restarts_authored_cadence() {
    if isolation::child(
        "worker_retirement_preserves_override_and_loaded_reset_restarts_authored_cadence",
        120,
    ) {
        return;
    }
    let (mut app, settings, id) = build();
    let (images, infos) = subscribers(&mut app);
    app.set_camera_update_rate(50.).unwrap();
    advance(&mut app, &settings, &images, &infos, 1, &[(1, 0)]);
    let lifetime = app.camera_worker_diagnostics(id).unwrap().1;
    drop(images);
    drop(infos);
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match app.pump().unwrap() {
            Some(Progress::RetireRequired) => break,
            Some(Progress::NoDemand) => thread::yield_now(),
            other => panic!("unexpected retirement state: {other:?}"),
        }
        assert!(Instant::now() < deadline, "interest retirement deadline");
    }
    assert!(lifetime.is_retired());
    assert_eq!(app.camera_update_rate().unwrap().effective_rate_hz, 50.);
    let (images, infos) = subscribers(&mut app);
    advance(&mut app, &settings, &images, &infos, 20, &[(20, 1)]);
    assert!(app.server_mut().apply_local_control(WorldControl {
        pause: false,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    app.prepare_io(&settings).unwrap();
    assert_eq!(app.camera_update_rate().unwrap().effective_rate_hz, 100.);
    let deadline = Instant::now() + Duration::from_secs(5);
    while app.camera_demand().unwrap() != Some((true, true)) {
        assert!(Instant::now() < deadline, "reset camera matching deadline");
        thread::yield_now();
    }
    let reset = app.tick(&settings).unwrap();
    assert_eq!(reset.sim_time, Duration::ZERO);
    assert_eq!(app.capture().unwrap().1, None);
    advance(&mut app, &settings, &images, &infos, 10, &[(1, 0), (10, 1)]);
    app.shutdown();
}
