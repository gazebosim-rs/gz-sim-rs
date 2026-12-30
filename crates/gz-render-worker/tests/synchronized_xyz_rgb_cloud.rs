// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Actual one-cut organized XYZ+RGB with independent authored geometry/colors.
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_camera_output::{
    CameraOutputError, CameraServer, CameraServerError, CameraServerOptions, Progress,
    XyzRgbCloudOptions,
};
use gz_render_client::ClientLifetime;
use gz_sim_core::{EntityId, Phase, entity_by_id};
use gz_sim_proto::{
    msgs::{
        CameraInfo, Header, Image, PixelFormatType, PointCloudPacked, WorldControl, WorldReset,
    },
    prost::Message,
};
use gz_sim_scene::{Name, PhysicsEngine, WorldPose, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

type Subscriber =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;

fn config(endpoint: Option<&str>) -> zenoh::Config {
    zenoh::Config::from_json5(
        &serde_json::json!({
            "mode":"peer",
            "listen":{"endpoints":if endpoint.is_none(){vec!["tcp/127.0.0.1:0"]}else{vec![]}},
            "connect":{"endpoints":endpoint.into_iter().collect::<Vec<_>>(),"timeout_ms":2000},
            "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},
            "transport":{
                "shared_memory":{"enabled":false},
                // One TCP priority pipeline. A cohort spans more batches than the default
                // queue of two holds, which drops the rest while its sender is stalled.
                "unicast":{"qos":{"enabled":false}},
                "link":{"tx":{"batch_size":65535,"queue":{"size":{"data":8}}}}
            }
        })
        .to_string(),
    )
    .unwrap()
}

struct Rig {
    app: CameraServer,
    camera: CameraServerOptions,
    cloud: XyzRgbCloudOptions,
    observer: zenoh::Session,
    distance: Arc<AtomicU64>,
    remove_depth: Arc<AtomicBool>,
    changed_colors: Arc<AtomicBool>,
}

impl Rig {
    fn new(shared: bool) -> Self {
        let observer = zenoh::open(config(None)).wait().unwrap();
        let endpoints = observer
            .info()
            .locators()
            .wait()
            .into_iter()
            .map(|v| v.to_string())
            .collect::<Vec<_>>();
        assert_eq!(endpoints.len(), 1);
        assert_ne!(endpoints[0], "tcp/127.0.0.1:0");
        let mut sim = load_world_with_sdf_step(
            include_str!("fixtures/synchronized-xyz-rgb-cut.sdf"),
            "synchronized-xyz-rgb-cut.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        sim.set_paused(false);
        let id = |name: &str| {
            sim.world()
                .iter_entities()
                .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
                .unwrap()
                .get::<EntityId>()
                .unwrap()
                .get()
        };
        let red_visual = id("default::red_box::body::surface");
        let blue_visual = id("default::blue_box::body::surface");
        let depth = id("default::rig::body::depth");
        let distance = Arc::new(AtomicU64::new(4.0_f64.to_bits()));
        let remove_depth = Arc::new(AtomicBool::new(false));
        let position = Arc::clone(&distance);
        let changed_colors = Arc::new(AtomicBool::new(false));
        let colors = Arc::clone(&changed_colors);
        let removal = Arc::clone(&remove_depth);
        // Deliberate final render-pose/removal inputs exercise cut custody;
        // they do not claim physical-motion accuracy for this static fixture.
        sim.add_systems(
            Phase::Finalize,
            move |world: &mut bevy_ecs::world::World| {
                let distance = f64::from_bits(position.load(Ordering::Acquire));
                let changed = colors.load(Ordering::Acquire);
                for (visual, offset, initial, later) in [
                    (red_visual, 0.0, [1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 1.0]),
                    (blue_visual, 0.4, [0.0, 0.0, 1.0, 1.0], [1.0, 1.0, 0.0, 1.0]),
                ] {
                    let entity = entity_by_id(world, visual).unwrap();
                    world.get_mut::<WorldPose>(entity).unwrap().translation[1] =
                        2.0 + distance + offset;
                    world
                        .get_mut::<gz_sim_scene::VisualMaterial>(entity)
                        .unwrap()
                        .0
                        .diffuse = if changed { later } else { initial };
                }
                if removal.load(Ordering::Acquire)
                    && let Some(entity) = entity_by_id(world, depth)
                {
                    assert!(world.despawn(entity));
                }
            },
        );
        let camera = CameraServerOptions {
            worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
            origin: [1.0, 2.0, 3.0],
            zenoh: config(Some(&endpoints[0])),
        };
        let cloud = XyzRgbCloudOptions {
            topic: "/r13/points".into(),
            max_message_bytes: NonZeroUsize::new(65536).unwrap(),
        };
        let discovery = observer
            .liveliness()
            .declare_subscriber("@gz/**")
            .history(true)
            .wait()
            .unwrap();
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud_and_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud
        };
        let mut app = constructor(
            sim,
            "default",
            ServerOptions {
                partition: format!("r13-{}-{}", std::process::id(), u8::from(shared)),
                ..Default::default()
            },
            config(Some(&endpoints[0])),
            NonZeroUsize::new(8).unwrap(),
            &camera,
            &cloud,
        )
        .unwrap();
        let before = app.server().simulation().elapsed();
        assert!(app.prepare_io(&camera).is_err());
        assert_eq!(app.server().simulation().elapsed(), before);
        let key = app.server().options().topic_key("/r13/points").unwrap();
        let partition = key
            .strip_prefix('@')
            .unwrap()
            .split_once('@')
            .unwrap()
            .0
            .replace('/', "%");
        let expected = std::collections::BTreeMap::from([
            ("%r13%rgb%image", "gz.msgs.Image"),
            ("%r13%rgb%camera_info", "gz.msgs.CameraInfo"),
            ("%r13%depth%image", "gz.msgs.Image"),
            ("%r13%depth%camera_info", "gz.msgs.CameraInfo"),
            ("%r13%points", "gz.msgs.PointCloudPacked"),
        ]);
        let mut seen = std::collections::BTreeSet::new();
        let mut nodes = std::collections::BTreeMap::new();
        let mut process = None;
        let until = Instant::now() + Duration::from_secs(5);
        while seen.len() != 5 {
            assert!(Instant::now() < until, "cloud discovery deadline");
            let sample = discovery
                .recv_timeout(until.saturating_duration_since(Instant::now()))
                .unwrap()
                .unwrap();
            assert!(Instant::now() < until);
            if sample.kind() != zenoh::sample::SampleKind::Put {
                continue;
            }
            let fields = sample.key_expr().as_str().split('/').collect::<Vec<_>>();
            if fields.len() != 13 || fields[5] != "MP" {
                continue;
            }
            let Some(message) = expected.get(fields[9]) else {
                continue;
            };
            assert_eq!(fields[0], "@gz");
            assert_eq!(fields[1], partition);
            assert!(fields[2].parse::<zenoh::session::ZenohId>().is_ok());
            if let Some(old) = &process {
                assert_eq!(fields[2], old);
            } else {
                process = Some(fields[2].to_owned());
            }
            assert_eq!(fields[3], fields[4]);
            assert_eq!(fields[3].len(), 36);
            assert!(
                fields[3]
                    .bytes()
                    .enumerate()
                    .all(|(i, b)| if matches!(i, 8 | 13 | 18 | 23) {
                        b == b'-'
                    } else {
                        b.is_ascii_digit() || (b'a'..=b'f').contains(&b)
                    })
            );
            assert_eq!(&fields[6..9], &["%", "%", "%"]);
            assert_eq!(fields[10], *message);
            assert_eq!(&fields[11..], &["%", "%"]);
            assert!(
                seen.insert(fields[9].to_owned()),
                "duplicate cloud-family publisher"
            );
            nodes.insert(fields[9].to_owned(), fields[3].to_owned());
        }
        assert_eq!(nodes["%r13%rgb%image"], nodes["%r13%rgb%camera_info"]);
        assert_eq!(nodes["%r13%depth%image"], nodes["%r13%depth%camera_info"]);
        assert_eq!(nodes["%r13%depth%image"], nodes["%r13%points"]);
        assert_ne!(nodes["%r13%rgb%image"], nodes["%r13%depth%image"]);
        let world = app.server().zenoh_session().zid().to_string();
        let process = process.unwrap();
        if shared {
            assert_eq!(process, world);
        } else {
            assert_ne!(process, world);
            assert!(
                observer
                    .info()
                    .peers_zid()
                    .wait()
                    .any(|peer| peer.to_string() == process)
            );
        }
        Self {
            app,
            camera,
            cloud,
            observer,
            distance,
            remove_depth,
            changed_colors,
        }
    }

    fn sub(&self, topic: &str) -> Subscriber {
        self.observer
            .declare_subscriber(self.app.server().options().topic_key(topic).unwrap())
            .wait()
            .unwrap()
    }

    fn matching(&self, image_info: [(bool, bool); 2], cloud: bool) {
        let until = Instant::now() + Duration::from_secs(5);
        loop {
            assert!(Instant::now() < until, "cloud-family matching deadline");
            let actual_images = self.app.synchronized_rgbd_demand().unwrap();
            let actual_cloud = self.app.synchronized_xyz_rgb_cloud_demand().unwrap();
            assert!(Instant::now() < until, "cloud-family matching deadline");
            if actual_images == Some(image_info) && actual_cloud == Some(cloud) {
                return;
            }
            thread::yield_now();
        }
    }

    fn advance(&mut self, millis: u64) {
        let target = Duration::from_millis(millis);
        let mut steps = 0;
        while self.app.server().simulation().elapsed() < target {
            assert!(steps < 1000, "bounded fixture advancement");
            let update = self
                .app
                .tick_with_xyz_rgb_cloud(&self.camera, &self.cloud)
                .unwrap();
            assert!(!update.paused && !update.dt.is_zero());
            steps += 1;
        }
        assert_eq!(self.app.server().simulation().elapsed(), target);
    }

    fn request(&mut self) -> Option<Progress> {
        let before = self.app.server().simulation().elapsed();
        let progress = self.app.capture_synchronized_rgbd().unwrap();
        assert_eq!(
            self.app.server().simulation().elapsed(),
            before,
            "capture cannot repeat physics"
        );
        progress.requested
    }

    fn ready(&mut self) {
        let until = Instant::now() + Duration::from_secs(20);
        let (mut snapshots, mut captures) = (0, 0);
        loop {
            assert!(
                Instant::now() < until,
                "existing twenty-second readback budget"
            );
            let progress = self.app.pump_synchronized_rgbd().unwrap();
            assert!(Instant::now() < until, "late cloud worker result");
            match progress {
                Some(Progress::SnapshotAccepted) => snapshots += 1,
                Some(Progress::CaptureSubmitted) => captures += 1,
                Some(Progress::FrameReady) => {
                    assert_eq!(
                        (snapshots, captures),
                        (1, 1),
                        "one existing paired capture per cohort"
                    );
                    return;
                }
                Some(Progress::Pending | Progress::Backpressure) => {}
                other => panic!("unexpected cloud worker phase {other:?}"),
            }
            assert!(
                Instant::now() < until,
                "existing twenty-second readback budget"
            );
            thread::yield_now();
        }
    }
}

#[track_caller]
fn receive(
    sub: &Subscriber,
    attachment: &[u8],
    limit: usize,
    millis: u64,
    sequence: Option<u64>,
) -> Vec<u8> {
    let context = format!(
        "key={} type={} stamp_ms={millis} sequence={sequence:?} caller={}",
        sub.key_expr(),
        std::str::from_utf8(attachment).unwrap(),
        std::panic::Location::caller(),
    );
    let until = Instant::now() + Duration::from_secs(5);
    let sample = sub
        .recv_timeout(Duration::from_secs(5))
        .unwrap_or_else(|error| panic!("canonical wire receive error: {context}: {error:?}"))
        .unwrap_or_else(|| panic!("canonical wire receipt missing: {context}"));
    assert!(
        Instant::now() < until,
        "late canonical wire receipt: {context}"
    );
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        attachment,
        "{context}"
    );
    assert!(sample.payload().len() <= limit, "{context}");
    sample.payload().to_bytes().into_owned()
}

fn header(value: &Header, stamp: Duration, sequence: Option<u64>) {
    let time = value.stamp.as_ref().unwrap();
    assert_eq!(
        (time.sec, time.nsec),
        (stamp.as_secs() as i64, stamp.subsec_nanos() as i32)
    );
    assert_eq!(value.data.len(), if sequence.is_some() { 2 } else { 1 });
    assert_eq!(value.data[0].key, "frame_id");
    assert_eq!(value.data[0].value, ["r13_sensor_frame"]);
    if let Some(sequence) = sequence {
        assert_eq!(value.data[1].key, "seq");
        assert_eq!(value.data[1].value, [sequence.to_string()]);
    }
}

#[track_caller]
fn info(sub: &Subscriber, millis: u64) {
    let wire = receive(sub, b"gz.msgs.CameraInfo", 32768, millis, None);
    let value = CameraInfo::decode(wire.as_slice()).unwrap();
    assert_eq!(value.encode_to_vec(), wire);
    header(
        value.header.as_ref().unwrap(),
        Duration::from_millis(millis),
        None,
    );
    assert_eq!((value.width, value.height), (64, 64));
    assert_eq!(
        value.intrinsics.unwrap().k,
        [40.0, 0.0, 29.0, 0.0, 36.0, 35.0, 0.0, 0.0, 1.0]
    );
    assert_eq!(
        value.projection.unwrap().p,
        [
            40.0, 0.0, 29.0, 0.0, 0.0, 36.0, 35.0, 0.0, 0.0, 0.0, 1.0, 0.0
        ]
    );
    assert_eq!(
        value.rectification_matrix,
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    );
    assert_eq!(value.distortion.unwrap().k, [0.0; 5]);
}

// Independent authored scene, not renderer projection/depth/color helpers.
// The camera has WORLD translation[1,2,3], yaw90deg. Each box below is described
// in SENSOR forward/left/up with an independent center/yaw/half-extent/color.
// Unlit saturated primaries have exact RGB8 endpoints (tonemapping/dither off).
// The accepted renderer clear color is RGB[43,44,47], including no-hit slots.
struct AuthoredBox {
    center: [f64; 3],
    yaw: f64,
    half: [f64; 3],
    rgb: [u8; 3],
}

// Rounded authored dimensions were selected using projected silhouette clearance
// at BOTH4m/6m cuts. No expected color/geometry is taken from a received payload.
fn authored_boxes(distance: f64, changed: bool) -> [AuthoredBox; 2] {
    [
        AuthoredBox {
            center: [distance, 0.891, 0.148],
            yaw: 0.117,
            half: [0.458, 0.401, 0.450],
            rgb: if changed { [0, 255, 0] } else { [255, 0, 0] },
        },
        AuthoredBox {
            center: [distance + 0.4, -0.862, 0.0],
            yaw: -0.136,
            half: [0.538, 0.380, 0.520],
            rgb: if changed { [255, 255, 0] } else { [0, 0, 255] },
        },
    ]
}

fn cross_2d(origin: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - origin[0]) * (b[1] - origin[1]) - (a[1] - origin[1]) * (b[0] - origin[0])
}

// An independent projected-vertex hull guards the authored fixture's distance
// from raster silhouettes; it does not replace any of the4096 slab/color checks.
fn projected_hull(shape: &AuthoredBox) -> Vec<[f64; 2]> {
    let (sin, cos) = shape.yaw.sin_cos();
    let mut points = Vec::with_capacity(8);
    for x in [-shape.half[0], shape.half[0]] {
        for y in [-shape.half[1], shape.half[1]] {
            for z in [-shape.half[2], shape.half[2]] {
                let point = [
                    shape.center[0] + cos * x - sin * y,
                    shape.center[1] + sin * x + cos * y,
                    shape.center[2] + z,
                ];
                assert!(point[0] > 0.1 && point[0] < 10.0);
                points.push([
                    29.0 - 40.0 * point[1] / point[0],
                    35.0 - 36.0 * point[2] / point[0],
                ]);
            }
        }
    }
    points.sort_by(|a, b| a[0].total_cmp(&b[0]).then_with(|| a[1].total_cmp(&b[1])));
    points.dedup();
    let mut lower: Vec<[f64; 2]> = Vec::new();
    let mut upper: Vec<[f64; 2]> = Vec::new();
    for point in &points {
        while lower.len() >= 2
            && cross_2d(lower[lower.len() - 2], lower[lower.len() - 1], *point) <= 0.0
        {
            lower.pop();
        }
        lower.push(*point);
    }
    for point in points.iter().rev() {
        while upper.len() >= 2
            && cross_2d(upper[upper.len() - 2], upper[upper.len() - 1], *point) <= 0.0
        {
            upper.pop();
        }
        upper.push(*point);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    assert!(lower.len() >= 4);
    lower
}

fn assert_authored_clearance() {
    for distance in [4.0, 6.0] {
        let hulls = authored_boxes(distance, false).map(|shape| projected_hull(&shape));
        let right_of_left = hulls[0]
            .iter()
            .map(|p| p[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let left_of_right = hulls[1].iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        assert!(
            right_of_left + 0.5 < left_of_right,
            "authored silhouettes remain disjoint, so no ambiguous nearest color"
        );
        for hull in hulls {
            let mut inside_min = f64::INFINITY;
            let mut outside_min = f64::INFINITY;
            for row in 0..64 {
                for column in 0..64 {
                    let point = [column as f64 + 0.5, row as f64 + 0.5];
                    let mut inside = true;
                    let mut margin = f64::INFINITY;
                    for (a, b) in hull
                        .iter()
                        .zip(hull.iter().cycle().skip(1))
                        .take(hull.len())
                    {
                        inside &= cross_2d(*a, *b, point) >= 0.0;
                        let delta = [b[0] - a[0], b[1] - a[1]];
                        let denominator = delta[0] * delta[0] + delta[1] * delta[1];
                        let fraction = (((point[0] - a[0]) * delta[0]
                            + (point[1] - a[1]) * delta[1])
                            / denominator)
                            .clamp(0.0, 1.0);
                        let edge_distance = (point[0] - a[0] - fraction * delta[0])
                            .hypot(point[1] - a[1] - fraction * delta[1]);
                        margin = margin.min(edge_distance);
                    }
                    if inside {
                        inside_min = inside_min.min(margin);
                    } else {
                        outside_min = outside_min.min(margin);
                    }
                }
            }
            assert!(
                inside_min > 0.25 && outside_min > 0.25,
                "both sides of every authored silhouette need quarter-pixel clearance: \
                     distance={distance} inside={inside_min} outside={outside_min}"
            );
        }
    }
}

fn authored_sample(
    row: usize,
    column: usize,
    distance: f64,
    changed: bool,
) -> (Option<[f64; 3]>, [u8; 3], Option<usize>) {
    let ray = [
        1.0,
        -(column as f64 + 0.5 - 29.0) / 40.0,
        -(row as f64 + 0.5 - 35.0) / 36.0,
    ];
    let boxes = authored_boxes(distance, changed);
    let mut nearest: Option<(f64, [u8; 3], usize)> = None;
    for (which, shape) in boxes.into_iter().enumerate() {
        let AuthoredBox {
            center,
            yaw: angle,
            half,
            rgb: color,
        } = shape;
        let (sin, cos) = angle.sin_cos();
        let origin = [
            -cos * center[0] - sin * center[1],
            sin * center[0] - cos * center[1],
            -center[2],
        ];
        let direction = [
            cos * ray[0] + sin * ray[1],
            -sin * ray[0] + cos * ray[1],
            ray[2],
        ];
        let (mut enter, mut exit) = (0.1_f64, 10.0_f64);
        let mut misses = false;
        for axis in 0..3 {
            if direction[axis] == 0.0 {
                misses |= origin[axis] < -half[axis] || origin[axis] > half[axis];
            } else {
                let a = (-half[axis] - origin[axis]) / direction[axis];
                let b = (half[axis] - origin[axis]) / direction[axis];
                enter = enter.max(a.min(b));
                exit = exit.min(a.max(b));
            }
        }
        if !misses && enter <= exit && nearest.as_ref().is_none_or(|old| enter < old.0) {
            nearest = Some((enter, color, which));
        }
    }
    match nearest {
        Some((depth, color, which)) => (
            Some([depth, ray[1] * depth, ray[2] * depth]),
            color,
            Some(which),
        ),
        None => (None, [43, 44, 47], None),
    }
}

#[track_caller]
fn cloud(
    sub: &Subscriber,
    millis: u64,
    sequence: u64,
    distance: f64,
    changed: bool,
) -> PointCloudPacked {
    let wire = receive(
        sub,
        b"gz.msgs.PointCloudPacked",
        65536,
        millis,
        Some(sequence),
    );
    let value = PointCloudPacked::decode(wire.as_slice()).unwrap();
    assert_eq!(value.encode_to_vec(), wire);
    header(
        value.header.as_ref().unwrap(),
        Duration::from_millis(millis),
        Some(sequence),
    );
    assert_eq!(
        (value.width, value.height, value.point_step, value.row_step),
        (64, 64, 15, 960)
    );
    assert!(!value.is_bigendian);
    assert_eq!(value.field.len(), 6);
    for (field, (name, offset, datatype)) in value.field.iter().zip([
        ("x", 0, 6),
        ("y", 4, 6),
        ("z", 8, 6),
        ("r", 12, 1),
        ("g", 13, 1),
        ("b", 14, 1),
    ]) {
        assert_eq!(
            (&*field.name, field.offset, field.datatype, field.count),
            (name, offset, datatype, 1)
        );
    }
    assert_eq!(value.data.len(), 61440);
    let mut hits = [0_usize; 2];
    assert!(value.data.chunks_exact(15).remainder().is_empty());
    for index in 0..4096 {
        // Explicit byte addressing includes the unaligned second point at15,
        // end-of-row945, next-row960 and final record61425.
        let base = index * 15;
        let point = &value.data[base..base + 15];
        let (expected, expected_rgb, which) =
            authored_sample(index / 64, index % 64, distance, changed);
        assert_eq!(
            &point[12..15],
            &expected_rgb,
            "independent authored RGB point{index}"
        );
        if let Some(which) = which {
            hits[which] += 1;
        }
        let words: [f32; 3] = std::array::from_fn(|axis| {
            f32::from_le_bytes(point[axis * 4..axis * 4 + 4].try_into().unwrap())
        });
        if let Some(expected) = expected {
            for axis in 0..3 {
                assert!(
                    words[axis].is_finite()
                        && (f64::from(words[axis]) - expected[axis]).abs() < 1e-4,
                    "point{index} axis{axis}: {} vs {}",
                    words[axis],
                    expected[axis]
                );
            }
            // Independently check the declared sensor frame against the authored
            // WORLD yaw/translation: world=[1-Y,2+X,3+Z], not an optical XYZ tuple.
            let actual_world = [
                1.0 - f64::from(words[1]),
                2.0 + f64::from(words[0]),
                3.0 + f64::from(words[2]),
            ];
            let expected_world = [1.0 - expected[1], 2.0 + expected[0], 3.0 + expected[2]];
            for axis in 0..3 {
                assert!((actual_world[axis] - expected_world[axis]).abs() < 1e-4);
            }
        } else {
            assert_eq!(
                words.map(f32::to_bits),
                [0x7f80_0000; 3],
                "no-hit point{index}"
            );
        }
    }
    assert!(hits.iter().all(|count| *count > 10 && *count < 300));
    assert!(hits.iter().sum::<usize>() < 600);
    assert_eq!(
        hits,
        if distance == 4.0 { [81, 80] } else { [36, 30] },
        "complete authored silhouette populations at both cuts"
    );
    for (index, offset) in [(1, 15), (63, 945), (64, 960), (4095, 61425)] {
        assert_eq!(
            &value.data[offset + 12..offset + 15],
            &authored_sample(index / 64, index % 64, distance, changed).1
        );
    }
    assert!(!value.is_dense);
    value
}

#[track_caller]
fn images(
    rgb: &Subscriber,
    depth: &Subscriber,
    points: &PointCloudPacked,
    millis: u64,
    sequence: u64,
    distance: f64,
    changed: bool,
) {
    let rgb_wire = receive(rgb, b"gz.msgs.Image", 32768, millis, Some(sequence));
    let depth_wire = receive(depth, b"gz.msgs.Image", 32768, millis, Some(sequence));
    assert!(
        rgb_wire.len() + depth_wire.len() + points.encoded_len() > 65535,
        "the received canonical cohort exceeds one transport batch, not an aggregate cap"
    );
    let color = Image::decode(rgb_wire.as_slice()).unwrap();
    let depth = Image::decode(depth_wire.as_slice()).unwrap();
    assert_eq!(color.encode_to_vec(), rgb_wire);
    assert_eq!(depth.encode_to_vec(), depth_wire);
    for h in [
        color.header.as_ref().unwrap(),
        depth.header.as_ref().unwrap(),
    ] {
        header(h, Duration::from_millis(millis), Some(sequence));
    }
    assert_eq!(
        (
            color.width,
            color.height,
            color.step,
            color.pixel_format_type
        ),
        (64, 64, 192, PixelFormatType::RgbInt8 as i32)
    );
    assert_eq!(
        (
            depth.width,
            depth.height,
            depth.step,
            depth.pixel_format_type
        ),
        (64, 64, 256, PixelFormatType::RFloat32 as i32)
    );
    assert_eq!((color.data.len(), depth.data.len()), (12288, 16384));
    for (index, word) in depth.data.chunks_exact(4).enumerate() {
        let d = f32::from_le_bytes(word.try_into().unwrap());
        let point_x =
            f32::from_le_bytes(points.data[index * 15..index * 15 + 4].try_into().unwrap());
        assert_eq!(
            d.to_bits(),
            point_x.to_bits(),
            "cloud/depth axial word{index}"
        );
        let actual_rgb = &color.data[index * 3..index * 3 + 3];
        let cloud_rgb = &points.data[index * 15 + 12..index * 15 + 15];
        let (expected, expected_rgb, _) =
            authored_sample(index / 64, index % 64, distance, changed);
        assert_eq!(
            actual_rgb, &expected_rgb,
            "independent authored imageRGB point{index}"
        );
        assert_eq!(
            cloud_rgb, actual_rgb,
            "EXACT same-cut image/cloud RGB point{index}"
        );
        if let Some(expected) = expected {
            assert!(d.is_finite() && (f64::from(d) - expected[0]).abs() < 1e-4);
            // Exact R12 operation order from the actual same-cut depth word,
            // in addition to the independently authored ray/geometry oracle.
            let depth64 = f64::from(d);
            let legacy_xyz = [
                d,
                (-((index % 64) as f64 + 0.5 - 29.0) * depth64 / 40.0) as f32,
                (-((index / 64) as f64 + 0.5 - 35.0) * depth64 / 36.0) as f32,
            ];
            for (axis, value) in legacy_xyz.into_iter().enumerate() {
                let start = index * 15 + axis * 4;
                assert_eq!(
                    &points.data[start..start + 4],
                    &value.to_le_bytes(),
                    "exact acceptedXYZ bits point{index} axis{axis}"
                );
            }
        } else {
            assert_eq!(d, f32::INFINITY);
            assert_eq!(
                cloud_rgb,
                &[43, 44, 47],
                "no-hit retains actual captured background"
            );
        }
    }
}

fn identity(rig: &Rig) -> (u32, u64, ClientLifetime) {
    let (pid, lifetime) = rig.app.synchronized_rgbd_worker_diagnostics().unwrap();
    let pid = pid.unwrap();
    let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap();
    let ticks = stat[stat.rfind(')').unwrap() + 2..]
        .split_whitespace()
        .nth(19)
        .unwrap()
        .parse()
        .unwrap();
    (pid, ticks, lifetime)
}

fn retired((pid, ticks, lifetime): (u32, u64, ClientLifetime)) {
    let until = Instant::now() + Duration::from_secs(20);
    loop {
        assert!(
            Instant::now() < until,
            "owned cloud worker/lifetime retirement"
        );
        let absent = match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
            Ok(stat) => {
                stat[stat.rfind(')').unwrap() + 2..]
                    .split_whitespace()
                    .nth(19)
                    .unwrap()
                    .parse::<u64>()
                    .unwrap()
                    != ticks
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => true,
            Err(e) => panic!("owned cloud worker identity: {e}"),
        };
        let released = lifetime.is_retired();
        assert!(
            Instant::now() < until,
            "late owned cloud worker/lifetime retirement"
        );
        if absent && released {
            return;
        }
        thread::yield_now();
    }
}

fn course(shared: bool) {
    assert_authored_clearance();
    let mut rig = Rig::new(shared);
    rig.matching([(false, false); 2], false);
    rig.advance(1);
    assert_eq!(rig.request(), Some(Progress::NoDemand));
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    let rgb_info = rig.sub("/r13/rgb/camera_info");
    let depth_info = rig.sub("/r13/depth/camera_info");
    rig.matching([(false, true); 2], false);
    assert_eq!(rig.request(), Some(Progress::InfoPublished));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 1);
    }
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    let rgb = rig.sub("/r13/rgb/image");
    rig.matching([(true, true), (false, true)], false);
    rig.advance(10);
    assert_eq!(rig.request(), Some(Progress::InfoPublished));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 10);
    }
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    assert!(rgb.try_recv().unwrap().is_none());
    let points = rig.sub("/r13/points");
    rig.matching([(true, true), (false, true)], true);
    rig.advance(20);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 20);
    }
    let depth = rig.sub("/r13/depth/image");
    rig.matching([(true, true); 2], true);
    rig.distance.store(6.0_f64.to_bits(), Ordering::Release);
    rig.changed_colors.store(true, Ordering::Release);
    rig.advance(30);
    let before = rig.app.server().simulation().elapsed();
    assert!(matches!(
        rig.app.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(CameraOutputError::Busy))
    ));
    assert_eq!(
        rig.app.server().simulation().elapsed(),
        before,
        "Busy cannot repeat physics or consume the next due cohort"
    );
    rig.ready();
    let first = identity(&rig);
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::XyzRgbCloudPublished)
    );
    cloud(&points, 20, 0, 4.0, false);
    assert!(
        rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none(),
        "late image demand cannot join old cut"
    );
    assert_eq!(identity(&rig).0, first.0);
    rig.advance(30);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 30);
    }
    rig.ready();
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RgbdImagesAndXyzRgbCloudPublished)
    );
    let combined = cloud(&points, 30, 1, 6.0, true);
    images(&rgb, &depth, &combined, 30, 1, 6.0, true);
    assert_eq!(identity(&rig).0, first.0);
    assert_eq!(rig.request(), None);
    rig.advance(31);
    assert_eq!(rig.request(), None);
    rig.advance(40);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 40);
    }
    rig.ready();
    drop(points);
    rig.matching([(true, true); 2], false);
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RetireRequired)
    );
    retired(first);
    assert!(
        rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none(),
        "selected cloud withdrawal cancels complete pending cohort"
    );
    rig.advance(50);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 50);
    }
    rig.ready();
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RgbdImagesPublished)
    );
    let rgb_wire = receive(&rgb, b"gz.msgs.Image", 32768, 50, Some(2));
    let depth_wire = receive(&depth, b"gz.msgs.Image", 32768, 50, Some(2));
    for wire in [&rgb_wire, &depth_wire] {
        let value = Image::decode(wire.as_slice()).unwrap();
        assert_eq!(value.encode_to_vec(), *wire);
        header(
            value.header.as_ref().unwrap(),
            Duration::from_millis(50),
            Some(2),
        );
    }
    let previous = identity(&rig);
    let points = rig.sub("/r13/points");
    rig.matching([(true, true); 2], true);
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        ..Default::default()
    }));
    let paused = rig
        .app
        .tick_with_xyz_rgb_cloud(&rig.camera, &rig.cloud)
        .unwrap();
    assert!(paused.paused && paused.dt.is_zero());
    assert_eq!(rig.request(), None);
    rig.distance.store(4.0_f64.to_bits(), Ordering::Release);
    rig.changed_colors.store(false, Ordering::Release);
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    assert!(rig.app.pump_synchronized_rgbd().is_err());
    rig.app
        .prepare_io_with_xyz_rgb_cloud(&rig.camera, &rig.cloud)
        .unwrap();
    retired(previous);
    let reset = rig
        .app
        .tick_with_xyz_rgb_cloud(&rig.camera, &rig.cloud)
        .unwrap();
    assert!(reset.sim_time.is_zero() && reset.dt.is_zero());
    rig.matching([(true, true); 2], true);
    assert_eq!(rig.request(), None);
    assert!(
        points.try_recv().unwrap().is_none()
            && rgb.try_recv().unwrap().is_none()
            && depth.try_recv().unwrap().is_none()
    );
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: false,
        ..Default::default()
    }));
    rig.advance(1);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        info(sub, 1);
    }
    rig.ready();
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RgbdImagesAndXyzRgbCloudPublished)
    );
    let reset_cloud = cloud(&points, 1, 0, 4.0, false);
    images(&rgb, &depth, &reset_cloud, 1, 0, 4.0, false);
    let last = identity(&rig);
    let world = rig.app.server().zenoh_session();
    let sentinel_key = rig
        .app
        .server()
        .options()
        .topic_key("/r13/sentinel")
        .unwrap();
    let sentinel_sub = rig
        .observer
        .declare_subscriber(sentinel_key.clone())
        .wait()
        .unwrap();
    let sentinel = world.declare_publisher(sentinel_key).wait().unwrap();
    let until = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(Instant::now() < until, "sentinel matching deadline");
        let matched = sentinel.matching_status().wait().unwrap().matching();
        assert!(Instant::now() < until, "late sentinel matching result");
        if matched {
            break;
        }
        thread::yield_now();
    }
    rig.remove_depth.store(true, Ordering::Release);
    rig.advance(2);
    let removed = rig.app.capture_synchronized_rgbd().unwrap();
    assert!(removed.requested.is_none() && removed.pumped.is_none());
    retired(last);
    assert_eq!(rig.app.synchronized_xyz_rgb_cloud_demand().unwrap(), None);
    sentinel.put("world-alive").wait().unwrap();
    let until = Instant::now() + Duration::from_secs(5);
    let sample = sentinel_sub
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap();
    assert!(Instant::now() < until, "late shared-world sentinel receipt");
    assert_eq!(sample.payload().to_bytes().as_ref(), b"world-alive");
    assert!(
        points.try_recv().unwrap().is_none()
            && rgb.try_recv().unwrap().is_none()
            && depth.try_recv().unwrap().is_none()
    );
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    rig.app.shutdown();
    println!(
        "R13 actual shared-cut XYZ+RGB/GPU/wire course: shared_session={shared}; all4096 transformed two-box geometry and color records checked, local put success only"
    );
}

#[test]
fn organized_xyz_rgb_cloud_uses_one_real_color_and_geometry_cut() {
    if isolation::child(
        "organized_xyz_rgb_cloud_uses_one_real_color_and_geometry_cut",
        180,
    ) {
        return;
    }
    course(false);
}

#[test]
fn organized_xyz_rgb_cloud_shares_peer_and_releases_removed_family() {
    if isolation::child(
        "organized_xyz_rgb_cloud_shares_peer_and_releases_removed_family",
        180,
    ) {
        return;
    }
    course(true);
}
