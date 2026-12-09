// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
// Compiled by gz-render-worker's integration target so the real worker binary
// comes from Cargo's exact CARGO_BIN_EXE binding, not a guessed installed path.
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_camera_output::{
    CameraOutputError, CameraServer, CameraServerError, CameraServerOptions, Progress,
};
use gz_sim_proto::{
    msgs::{CameraInfo, Header, Image, PixelFormatType, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

const XML: &str = include_str!("../../../examples/m67_rgb_ellipsoid.sdf");

fn configuration(endpoint: Option<&str>) -> zenoh::Config {
    let mut config = zenoh::Config::default();
    let connect = endpoint.map_or_else(|| "[]".to_owned(), |value| format!("[\"{value}\"]"));
    for (path, value) in [
        ("mode", "\"peer\""),
        (
            "listen/endpoints",
            if endpoint.is_none() {
                "[\"tcp/127.0.0.1:0\"]"
            } else {
                "[]"
            },
        ),
        ("connect/endpoints", &connect),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        config.insert_json5(path, value).unwrap();
    }
    config
}

struct Rig {
    app: CameraServer,
    settings: CameraServerOptions,
    observer: zenoh::Session,
    image: String,
    info: String,
}

impl Rig {
    fn new() -> Self {
        Self::with_source(XML)
    }

    fn with_source(source: &str) -> Self {
        Self::with_source_origin(source, [0.0; 3])
    }

    fn with_source_origin(source: &str, origin: [f64; 3]) -> Self {
        // Keep the actual listening Session alive: there is no dropped socket
        // reservation or port guess between the observer and its two peers.
        let observer = zenoh::open(configuration(None)).wait().unwrap();
        let locators: Vec<_> = observer
            .info()
            .locators()
            .wait()
            .into_iter()
            .map(|l| l.to_string())
            .collect();
        assert_eq!(locators.len(), 1);
        assert!(locators[0].starts_with("tcp/127.0.0.1:"));
        assert_ne!(locators[0], "tcp/127.0.0.1:0");
        let mut simulation = load_world_with_sdf_step(
            source,
            "m67-ellipsoid.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        simulation.set_paused(false);
        let options = ServerOptions {
            partition: format!("m67-ellipsoid-{}", std::process::id()),
            ..Default::default()
        };
        let image = options.topic_key("/m67/rgb/image").unwrap();
        let info = options.topic_key("/m67/rgb/camera_info").unwrap();
        let settings = CameraServerOptions {
            worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
            origin,
            zenoh: configuration(Some(&locators[0])),
        };
        let app = CameraServer::new(
            simulation,
            "default",
            options,
            configuration(Some(&locators[0])),
            NonZeroUsize::new(8).unwrap(),
            &settings,
        )
        .unwrap();
        Self {
            app,
            settings,
            observer,
            image,
            info,
        }
    }

    fn matching(&mut self) {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if self.app.camera_demand().unwrap() == Some((true, true)) {
                return;
            }
            assert!(
                Instant::now() < deadline,
                "real image/info subscribers did not match"
            );
            thread::yield_now();
        }
    }

    fn frame_ready(&mut self, snapshot_may_be_consumed: bool) {
        let deadline = Instant::now() + Duration::from_secs(20);
        // capture() may have consumed SnapshotAccepted before returning Busy.
        let mut snapshot = snapshot_may_be_consumed;
        let mut capture = false;
        loop {
            match self.app.pump().unwrap().unwrap() {
                Progress::SnapshotAccepted => snapshot = true,
                Progress::CaptureSubmitted => {
                    assert!(snapshot);
                    capture = true;
                }
                Progress::FrameReady => {
                    assert!(capture);
                    return;
                }
                Progress::Pending | Progress::Backpressure => thread::yield_now(),
                other => panic!("unexpected actual worker transition: {other:?}"),
            }
            assert!(Instant::now() < deadline, "actual RGB readback timed out");
        }
    }

    fn control(&mut self, pause: bool, reset: bool) {
        assert!(self.app.server_mut().apply_local_control(WorldControl {
            pause,
            reset: reset.then_some(WorldReset {
                all: true,
                ..Default::default()
            }),
            ..Default::default()
        }));
    }
}

fn header(header: Header, stamp: Duration, sequence: Option<u64>) {
    let time = header.stamp.unwrap();
    assert_eq!(time.sec, i64::try_from(stamp.as_secs()).unwrap());
    assert_eq!(time.nsec, i32::try_from(stamp.subsec_nanos()).unwrap());
    assert_eq!(header.data.len(), if sequence.is_some() { 2 } else { 1 });
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(header.data[0].value, ["rig/body/camera"]);
    if let Some(value) = sequence {
        assert_eq!(header.data[1].key, "seq");
        assert_eq!(header.data[1].value, [value.to_string()]);
    }
}

fn decoded_image(sample: zenoh::sample::Sample, stamp: Duration, sequence: u64) -> Image {
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Image"
    );
    assert!(
        sample.payload().len() <= 16384,
        "canonical Image packet cap"
    );
    let image = Image::decode(sample.payload().to_bytes().as_ref()).unwrap();
    header(image.header.clone().unwrap(), stamp, Some(sequence));
    assert_eq!((image.width, image.height, image.step), (64, 64, 192));
    assert_eq!(image.pixel_format_type, PixelFormatType::RgbInt8 as i32);
    assert_eq!(image.data.len(), 64 * 64 * 3);
    image
}

fn image(sample: zenoh::sample::Sample, stamp: Duration, sequence: u64) -> Image {
    let image = decoded_image(sample, stamp, sequence);
    for (x, y, expected) in [
        (32, 32, [0, 255, 0]), // near opaque box occludes the ellipsoid
        (42, 32, [255, 0, 0]),
        (32, 27, [255, 0, 0]), // unequal-axis ellipsoid interior
        (43, 37, [0, 0, 255]), // inside projected box proxy, outside ellipse
        (32, 41, [0, 0, 255]), // rejects max-radius sphere / swapped axes
    ] {
        let offset = (y * 64 + x) * 3;
        assert_eq!(
            &image.data[offset..offset + 3],
            &expected,
            "pixel ({x},{y})"
        );
    }
    image
}

fn info(sample: zenoh::sample::Sample, stamp: Duration) {
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.CameraInfo"
    );
    assert!(
        sample.payload().len() <= 16384,
        "canonical CameraInfo packet cap"
    );
    let info = CameraInfo::decode(sample.payload().to_bytes().as_ref()).unwrap();
    header(info.header.unwrap(), stamp, None);
    assert_eq!((info.width, info.height), (64, 64));
    let k = info.intrinsics.unwrap().k;
    assert_eq!(k.len(), 9);
    for (actual, expected) in k
        .into_iter()
        .zip([32.0, 0.0, 32.0, 0.0, 32.0, 32.0, 0.0, 0.0, 1.0])
    {
        assert!((actual - expected).abs() < 1e-12);
    }
    assert_eq!(info.distortion.unwrap().k, [0.0; 5]);
    assert_eq!(
        info.rectification_matrix,
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    );
    let projection = info.projection.unwrap().p;
    assert_eq!(projection.len(), 12);
    for (actual, expected) in projection.into_iter().zip([
        32.0, 0.0, 32.0, 0.0, 0.0, 32.0, 32.0, 0.0, 0.0, 0.0, 1.0, 0.0,
    ]) {
        assert!((actual - expected).abs() < 1e-12);
    }
}

#[test]
fn canonical_rgb_ellipsoid_frame_preserves_silhouette_occlusion_and_large_origin() {
    if isolation::child(
        "canonical_rgb_ellipsoid_frame_preserves_silhouette_occlusion_and_large_origin",
        90,
    ) {
        return;
    }
    let mut rig = Rig::new();
    let images = rig
        .observer
        .declare_subscriber(rig.image.clone())
        .wait()
        .unwrap();
    let infos = rig
        .observer
        .declare_subscriber(rig.info.clone())
        .wait()
        .unwrap();
    rig.matching();
    let mut acquired = Vec::new();
    let mut first_pixels = None;
    while rig.app.server().simulation().elapsed() < Duration::from_millis(200) {
        let tick = rig.app.tick(&rig.settings).unwrap();
        let (_, request) = rig.app.capture().unwrap();
        match request {
            Some(Progress::Pending) => {
                info(
                    infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
                    tick.sim_time,
                );
                rig.frame_ready(false);
                assert_eq!(rig.app.pump().unwrap(), Some(Progress::ImagePublished));
                let actual = image(
                    images
                        .recv_timeout(Duration::from_secs(5))
                        .unwrap()
                        .unwrap(),
                    tick.sim_time,
                    acquired.len() as u64,
                );
                if first_pixels.is_none() {
                    first_pixels = Some(actual.data.clone());
                }
                acquired.push(tick.sim_time);
            }
            None => {}
            other => panic!("unexpected ellipsoid admission: {other:?}"),
        }
    }
    assert_eq!(
        acquired,
        [
            Duration::from_millis(1),
            Duration::from_millis(100),
            Duration::from_millis(200)
        ]
    );
    rig.control(true, false);
    for _ in 0..3 {
        let frame = rig.app.update(&rig.settings).unwrap();
        assert!(frame.info.paused && frame.info.dt.is_zero() && frame.requested.is_none());
        assert_eq!(frame.info.sim_time, Duration::from_millis(200));
    }
    assert!(images.try_recv().unwrap().is_none());
    assert!(infos.try_recv().unwrap().is_none());
    rig.app.shutdown();
    assert!(!rig.app.has_camera_output());
    // Translating the whole loaded fixture and camera by a large f64 origin
    // must preserve every rendered RGB byte, including ellipsoid and occluder.
    let source = XML
        .replace(
            "<pose>0 0 0 0 0 0</pose>",
            "<pose>1000000000 0 0 0 0 0</pose>",
        )
        .replace(
            "<pose>4 0 0 0 0 0</pose>",
            "<pose>1000000004 0 0 0 0 0</pose>",
        )
        .replace(
            "<pose>7 0 0 0 0 0</pose>",
            "<pose>1000000007 0 0 0 0 0</pose>",
        )
        .replace(
            "<pose>2 0 0 0 0 0</pose>",
            "<pose>1000000002 0 0 0 0 0</pose>",
        );
    assert_ne!(source, XML);
    let mut shifted = Rig::with_source_origin(&source, [1e9, 0.0, 0.0]);
    let pixels = shifted
        .observer
        .declare_subscriber(shifted.image.clone())
        .wait()
        .unwrap();
    let metadata = shifted
        .observer
        .declare_subscriber(shifted.info.clone())
        .wait()
        .unwrap();
    shifted.matching();
    let frame = shifted.app.update(&shifted.settings).unwrap();
    assert_eq!(frame.requested, Some(Progress::Pending));
    info(
        metadata
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap(),
        frame.info.sim_time,
    );
    shifted.frame_ready(false);
    assert_eq!(shifted.app.pump().unwrap(), Some(Progress::ImagePublished));
    let actual = image(
        pixels
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap(),
        frame.info.sim_time,
        0,
    );
    assert_eq!(actual.data, first_pixels.unwrap());
    shifted.app.shutdown();
    assert!(!shifted.app.has_camera_output());
}

#[test]
fn rgb_ellipsoid_reset_cancels_buffered_shape_capture_without_replaying_old_stamp() {
    if isolation::child(
        "rgb_ellipsoid_reset_cancels_buffered_shape_capture_without_replaying_old_stamp",
        90,
    ) {
        return;
    }
    let mut rig = Rig::new();
    let images = rig
        .observer
        .declare_subscriber(rig.image.clone())
        .wait()
        .unwrap();
    let infos = rig
        .observer
        .declare_subscriber(rig.info.clone())
        .wait()
        .unwrap();
    rig.matching();
    let first = rig.app.update(&rig.settings).unwrap();
    assert_eq!(first.requested, Some(Progress::Pending));
    info(
        infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
        first.info.sim_time,
    );
    for _ in 1..99 {
        rig.app.server_mut().update().unwrap();
    }
    let tick = rig.app.tick(&rig.settings).unwrap();
    assert_eq!(tick.sim_time, Duration::from_millis(100));
    assert!(matches!(
        rig.app.capture(),
        Err(CameraServerError::Camera(CameraOutputError::Busy))
    ));
    assert_eq!(
        rig.app.server().simulation().elapsed(),
        Duration::from_millis(100)
    );
    rig.frame_ready(true);
    rig.control(true, true);
    assert!(matches!(
        rig.app.pump(),
        Err(CameraServerError::Server(
            gz_sim_server::Error::IoPreparationRequired
        ))
    ));
    assert!(!rig.app.has_camera_output());
    assert!(images.try_recv().unwrap().is_none());
    rig.app.prepare_io(&rig.settings).unwrap();
    let reset = rig.app.update(&rig.settings).unwrap();
    assert_eq!((reset.info.epoch, reset.info.sim_time), (1, Duration::ZERO));
    assert!(reset.info.paused && reset.requested.is_none());
    rig.matching();
    rig.control(false, false);
    let frame = rig.app.update(&rig.settings).unwrap();
    assert_eq!(
        (frame.info.epoch, frame.info.sim_time),
        (1, Duration::from_millis(1))
    );
    assert_eq!(frame.requested, Some(Progress::Pending));
    info(
        infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
        frame.info.sim_time,
    );
    rig.frame_ready(false);
    assert_eq!(rig.app.pump().unwrap(), Some(Progress::ImagePublished));
    image(
        images
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap(),
        frame.info.sim_time,
        0,
    );
    assert!(images.try_recv().unwrap().is_none());
    rig.app.shutdown();
    assert!(!rig.app.has_camera_output());
    // Existing CameraServer retirement discards the worker status: this test
    // claims output retirement, not an invented renderer exit/reap code.
}

#[test]
fn wire_ellipsoid_consumer_receives_real_software_pixels_and_full_canonical_messages() {
    if isolation::child(
        "wire_ellipsoid_consumer_receives_real_software_pixels_and_full_canonical_messages",
        90,
    ) {
        return;
    }
    let mut rig = Rig::new();
    // Both independent subscriber queues observe actual canonical wire data.
    // Their shared live observer keeps routing established before acquisition.
    let wire_images = rig
        .observer
        .declare_subscriber(rig.image.clone())
        .wait()
        .unwrap();
    let wire_infos = rig
        .observer
        .declare_subscriber(rig.info.clone())
        .wait()
        .unwrap();
    rig.matching();
    let images = rig
        .observer
        .declare_subscriber(rig.image.clone())
        .wait()
        .unwrap();
    let infos = rig
        .observer
        .declare_subscriber(rig.info.clone())
        .wait()
        .unwrap();
    assert_eq!(rig.app.server().simulation().elapsed(), Duration::ZERO);
    let frame = rig.app.update(&rig.settings).unwrap();
    assert_eq!(frame.info.sim_time, Duration::from_millis(1));
    assert_eq!(frame.requested, Some(Progress::Pending));
    let metadata = infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    let expected_info = CameraInfo::decode(metadata.payload().to_bytes().as_ref()).unwrap();
    info(metadata, frame.info.sim_time);
    rig.frame_ready(false);
    assert_eq!(rig.app.pump().unwrap(), Some(Progress::ImagePublished));
    let expected_image = image(
        images
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap(),
        frame.info.sim_time,
        0,
    );
    let observed_image = wire_images
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(observed_image.key_expr().as_str(), rig.image);
    assert_eq!(
        observed_image.payload().to_bytes().as_ref(),
        expected_image.encode_to_vec()
    );
    assert_eq!(
        image(observed_image, frame.info.sim_time, 0),
        expected_image
    );
    let observed_info = wire_infos
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert_eq!(observed_info.key_expr().as_str(), rig.info);
    assert_eq!(
        observed_info.payload().to_bytes().as_ref(),
        expected_info.encode_to_vec()
    );
    info(observed_info, frame.info.sim_time);
    assert!(wire_images.try_recv().unwrap().is_none());
    assert!(wire_infos.try_recv().unwrap().is_none());
    drop((wire_images, wire_infos));
    rig.app.shutdown();
    assert!(!rig.app.has_camera_output());
}

fn one_frame_with_patches(source: &str, patches: &[(usize, usize, [u8; 3])]) -> Vec<u8> {
    let mut rig = Rig::with_source(source);
    let images = rig
        .observer
        .declare_subscriber(rig.image.clone())
        .wait()
        .unwrap();
    let infos = rig
        .observer
        .declare_subscriber(rig.info.clone())
        .wait()
        .unwrap();
    rig.matching();
    let frame = rig.app.update(&rig.settings).unwrap();
    assert_eq!(frame.info.sim_time, Duration::from_millis(1));
    assert_eq!(frame.requested, Some(Progress::Pending));
    info(
        infos.recv_timeout(Duration::from_secs(5)).unwrap().unwrap(),
        frame.info.sim_time,
    );
    rig.frame_ready(false);
    assert_eq!(rig.app.pump().unwrap(), Some(Progress::ImagePublished));
    let actual = decoded_image(
        images
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap(),
        frame.info.sim_time,
        0,
    );
    for &(x, y, expected) in patches {
        let offset = (y * 64 + x) * 3;
        assert_eq!(
            &actual.data[offset..offset + 3],
            &expected,
            "pixel ({x},{y})"
        );
    }
    assert!(images.try_recv().unwrap().is_none());
    assert!(infos.try_recv().unwrap().is_none());
    rig.app.shutdown();
    assert!(!rig.app.has_camera_output());
    actual.data
}

#[test]
fn rgb_ellipsoid_local_roll_swaps_real_silhouette_axes_without_moving_camera_or_body() {
    if isolation::child(
        "rgb_ellipsoid_local_roll_swaps_real_silhouette_axes_without_moving_camera_or_body",
        90,
    ) {
        return;
    }
    // Off-edge samples distinguish the ellipse both from a max-radius sphere
    // and from an AABB proxy. No sample relies on the antialiased silhouette.
    let baseline = one_frame_with_patches(
        XML,
        &[
            (32, 32, [0, 255, 0]),
            (42, 32, [255, 0, 0]),
            (32, 27, [255, 0, 0]),
            (43, 37, [0, 0, 255]),
            (32, 41, [0, 0, 255]),
        ],
    );
    let rolled = XML.replace(
        "<visual name=\"red_ellipsoid\">",
        "<visual name=\"red_ellipsoid\"><pose>0 0 0 1.5707963267948966 0 0</pose>",
    );
    assert_ne!(rolled, XML);
    let actual = one_frame_with_patches(
        &rolled,
        &[
            (32, 32, [0, 255, 0]),
            (32, 42, [255, 0, 0]),
            (27, 32, [255, 0, 0]),
            (37, 43, [0, 0, 255]),
            (41, 32, [0, 0, 255]),
        ],
    );
    assert_ne!(actual, baseline);
    let simulation = load_world_with_sdf_step(
        &rolled,
        "m67-local-roll.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    for (name, translation) in [
        ("default::ellipsoid::body", [4.0, 0.0, 0.0]),
        ("default::rig::body", [0.0; 3]),
    ] {
        let body = simulation
            .world()
            .iter_entities()
            .find(|entity| {
                entity
                    .get::<gz_sim_scene::Name>()
                    .is_some_and(|value| value.0 == name)
            })
            .unwrap();
        let pose = body.get::<gz_sim_scene::WorldPose>().unwrap();
        assert_eq!(pose.translation, translation);
        assert_eq!(pose.rotation, [0.0, 0.0, 0.0, 1.0]);
    }
    assert_eq!(
        (simulation.elapsed(), simulation.epoch()),
        (Duration::ZERO, 0)
    );
}

#[test]
fn rgb_equal_radii_ellipsoid_matches_every_accepted_sphere_rgb_byte() {
    if isolation::child(
        "rgb_equal_radii_ellipsoid_matches_every_accepted_sphere_rgb_byte",
        90,
    ) {
        return;
    }
    let equal = XML.replace("<radii>0.5 1.5 0.75</radii>", "<radii>1 1 1</radii>");
    let sphere = equal.replace(
        "<ellipsoid><radii>1 1 1</radii></ellipsoid>",
        "<sphere><radius>1</radius></sphere>",
    );
    assert_ne!(equal, XML);
    assert_ne!(sphere, equal);
    let sphere_patches = [
        (32, 32, [0, 255, 0]),
        (32, 26, [255, 0, 0]),
        (38, 32, [255, 0, 0]),
        (24, 24, [0, 0, 255]),
        (39, 39, [0, 0, 255]),
    ];
    let accepted = one_frame_with_patches(&sphere, &sphere_patches);
    let actual = one_frame_with_patches(&equal, &sphere_patches);
    assert_eq!(actual, accepted);
}
