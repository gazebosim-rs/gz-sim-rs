// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Real paired-worker output, independent ray/box geometry and canonical wire.
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_camera_output::{
    CameraOutputError, CameraServer, CameraServerError, CameraServerOptions, Progress,
};
use gz_render_client::ClientLifetime;
use gz_sim_core::{EntityId, Phase, entity_by_id};
use gz_sim_proto::{
    msgs::{CameraInfo, Header, Image, PixelFormatType, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{Name, PhysicsEngine, WorldPose, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    sync::{
        Arc,
        atomic::{AtomicU64, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

const XML: &str = include_str!("fixtures/synchronized-rgbd-cut.sdf");
type Subscriber =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;

fn config(endpoint: Option<&str>) -> zenoh::Config {
    zenoh::Config::from_json5(
        &serde_json::json!({
            "mode":"peer",
            "listen":{"endpoints":if endpoint.is_none(){vec!["tcp/127.0.0.1:0"]}else{vec![]}},
            "connect":{"endpoints":endpoint.into_iter().collect::<Vec<_>>(),"timeout_ms":2000},
            "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},
            "transport":{"shared_memory":{"enabled":false}}
        })
        .to_string(),
    )
    .unwrap()
}

struct Rig {
    app: CameraServer,
    settings: CameraServerOptions,
    observer: zenoh::Session,
    target_x: Arc<AtomicU64>,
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
            XML,
            "synchronized-rgbd-cut.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        sim.set_paused(false);
        let visual = sim
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::measured_box::body::surface")
            })
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        let target_x = Arc::new(AtomicU64::new(4.0_f64.to_bits()));
        let position = Arc::clone(&target_x);
        // This deliberate render-pose change is independent of the native renderer.
        // It tests immutable snapshot custody, not a physical-motion accuracy claim.
        sim.add_systems(
            Phase::Finalize,
            move |world: &mut bevy_ecs::world::World| {
                let entity = entity_by_id(world, visual).unwrap();
                world.get_mut::<WorldPose>(entity).unwrap().translation[0] =
                    f64::from_bits(position.load(Ordering::Acquire));
            },
        );
        let settings = CameraServerOptions {
            worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
            origin: [0.0; 3],
            zenoh: config(Some(&endpoints[0])),
        };
        // Observe actual upstream discovery puts from before owner construction;
        // a query racing initial discovery is not treated as a missing publisher.
        let discovery = observer
            .liveliness()
            .declare_subscriber("@gz/**")
            .history(true)
            .wait()
            .unwrap();
        let constructor = if shared {
            CameraServer::new_synchronized_rgbd_pair_with_server_session
        } else {
            CameraServer::new_synchronized_rgbd_pair
        };
        let app = constructor(
            sim,
            "default",
            ServerOptions {
                partition: format!("r11-{}-{}", std::process::id(), u8::from(shared)),
                ..Default::default()
            },
            config(Some(&endpoints[0])),
            NonZeroUsize::new(8).unwrap(),
            &settings,
        )
        .unwrap();
        let image_key = app.server().options().topic_key("/r11/rgb/image").unwrap();
        let (partition, _) = image_key
            .strip_prefix('@')
            .unwrap()
            .split_once('@')
            .unwrap();
        let partition = partition.replace('/', "%");
        let mut expected = std::collections::BTreeMap::new();
        for plane in ["rgb", "depth"] {
            for (topic, message) in [
                ("image", "gz.msgs.Image"),
                ("camera_info", "gz.msgs.CameraInfo"),
            ] {
                expected.insert(format!("%r11%{plane}%{topic}"), message);
            }
        }
        let until = Instant::now() + Duration::from_secs(5);
        let mut seen = std::collections::BTreeSet::new();
        let mut process: Option<String> = None;
        while seen.len() != 4 {
            assert!(Instant::now() < until, "paired discovery receipt deadline");
            let sample = discovery
                .recv_timeout(until.saturating_duration_since(Instant::now()))
                .unwrap()
                .unwrap();
            assert!(Instant::now() < until, "late paired discovery receipt");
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
            if let Some(process) = &process {
                assert_eq!(fields[2], process);
            } else {
                process = Some(fields[2].to_owned());
            }
            assert_eq!(fields[3], fields[4]);
            assert_eq!(fields[3].len(), 36);
            assert!(fields[3].bytes().enumerate().all(|(index, byte)| {
                if matches!(index, 8 | 13 | 18 | 23) {
                    byte == b'-'
                } else {
                    byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte)
                }
            }));
            assert_eq!(&fields[6..9], &["%", "%", "%"]);
            assert_eq!(fields[10], *message);
            assert_eq!(&fields[11..], &["%", "%"]);
            assert!(
                seen.insert(fields[9].to_owned()),
                "duplicate pair publisher token"
            );
        }
        let process = process.unwrap();
        let world_process = app.server().zenoh_session().zid().to_string();
        if shared {
            assert_eq!(process, world_process);
        } else {
            assert_ne!(process, world_process);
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
            settings,
            observer,
            target_x,
        }
    }

    fn sub(&self, plane: &str, payload: &str) -> Subscriber {
        self.observer
            .declare_subscriber(
                self.app
                    .server()
                    .options()
                    .topic_key(&format!("/r11/{plane}/{payload}"))
                    .unwrap(),
            )
            .wait()
            .unwrap()
    }

    fn matching(&self, expected: [(bool, bool); 2]) {
        let until = Instant::now() + Duration::from_secs(5);
        while self.app.synchronized_rgbd_demand().unwrap() != Some(expected) {
            assert!(
                Instant::now() < until,
                "paired demand did not match within the existing budget"
            );
            thread::yield_now();
        }
    }

    fn advance(&mut self, millis: u64) {
        while self.app.server().simulation().elapsed() < Duration::from_millis(millis) {
            self.app.tick(&self.settings).unwrap();
        }
        assert_eq!(
            self.app.server().simulation().elapsed(),
            Duration::from_millis(millis)
        );
    }

    fn request(&mut self) -> Option<Progress> {
        let before = self.app.server().simulation().elapsed();
        let result = self.app.capture_synchronized_rgbd().unwrap();
        assert_eq!(
            self.app.server().simulation().elapsed(),
            before,
            "capture cannot repeat physics"
        );
        result.requested
    }

    fn ready(&mut self) {
        let until = Instant::now() + Duration::from_secs(20);
        loop {
            match self.app.pump_synchronized_rgbd().unwrap() {
                Some(Progress::FrameReady) => return,
                Some(
                    Progress::Pending
                    | Progress::Backpressure
                    | Progress::SnapshotAccepted
                    | Progress::CaptureSubmitted,
                ) => {}
                other => panic!("unexpected paired worker phase {other:?}"),
            }
            assert!(
                Instant::now() < until,
                "existing twenty-second readback budget"
            );
            thread::yield_now();
        }
    }
}

fn receive(sub: &Subscriber, attachment: &[u8]) -> Vec<u8> {
    let sample = sub.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    assert_eq!(sample.attachment().unwrap().to_bytes().as_ref(), attachment);
    assert!(sample.payload().len() <= 32768);
    sample.payload().to_bytes().into_owned()
}

fn header(header: &Header, stamp: Duration, sequence: Option<u64>) {
    let time = header.stamp.as_ref().unwrap();
    assert_eq!(
        (time.sec, time.nsec),
        (stamp.as_secs() as i64, stamp.subsec_nanos() as i32)
    );
    assert_eq!(header.data.len(), if sequence.is_some() { 2 } else { 1 });
    assert_eq!(header.data[0].key, "frame_id");
    assert_eq!(header.data[0].value, ["rgbd_optical"]);
    if let Some(sequence) = sequence {
        assert_eq!(header.data[1].key, "seq");
        assert_eq!(header.data[1].value, [sequence.to_string()]);
    }
}

fn calibration(sub: &Subscriber, stamp: Duration) {
    let wire = receive(sub, b"gz.msgs.CameraInfo");
    let info = CameraInfo::decode(wire.as_slice()).unwrap();
    assert_eq!(info.encode_to_vec(), wire);
    header(info.header.as_ref().unwrap(), stamp, None);
    assert_eq!((info.width, info.height), (64, 64));
    assert_eq!(
        info.intrinsics.unwrap().k,
        [40.0, 0.0, 29.0, 0.0, 36.0, 35.0, 0.0, 0.0, 1.0]
    );
    assert_eq!(
        info.projection.unwrap().p,
        [
            40.0, 0.0, 29.0, 0.0, 0.0, 36.0, 35.0, 0.0, 0.0, 0.0, 1.0, 0.0
        ]
    );
    assert_eq!(
        info.rectification_matrix,
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    );
    assert_eq!(info.distortion.unwrap().k, [0.0; 5]);
}

// Independent slab intersection of the authored metre-space box. No renderer,
// camera projection helper or captured pixels supply this reference geometry.
fn axial_box_distance(row: usize, column: usize, x: f64) -> f64 {
    let ray = [
        1.0,
        -(column as f64 + 0.5 - 29.0) / 40.0,
        -(row as f64 + 0.5 - 35.0) / 36.0,
    ];
    let low = [x - 0.5, -0.53, -0.47];
    let high = [x + 0.5, 0.53, 0.47];
    let (mut enter, mut exit) = (0.1_f64, 10.0_f64);
    for axis in 0..3 {
        if ray[axis] == 0.0 {
            if low[axis] > 0.0 || high[axis] < 0.0 {
                return f64::INFINITY;
            }
        } else {
            let (a, b) = (low[axis] / ray[axis], high[axis] / ray[axis]);
            enter = enter.max(a.min(b));
            exit = exit.min(a.max(b));
        }
    }
    if enter <= exit { enter } else { f64::INFINITY }
}

fn images(rgb: &Subscriber, depth: &Subscriber, stamp: Duration, sequence: u64, box_x: f64) {
    let rgb_wire = receive(rgb, b"gz.msgs.Image");
    let depth_wire = receive(depth, b"gz.msgs.Image");
    let color = Image::decode(rgb_wire.as_slice()).unwrap();
    let depth = Image::decode(depth_wire.as_slice()).unwrap();
    assert_eq!(color.encode_to_vec(), rgb_wire);
    assert_eq!(depth.encode_to_vec(), depth_wire);
    header(color.header.as_ref().unwrap(), stamp, Some(sequence));
    header(depth.header.as_ref().unwrap(), stamp, Some(sequence));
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
    assert_eq!(color.data.len(), 12288);
    assert_eq!(depth.data.len(), 16384);
    let mut foreground = 0;
    for (index, word) in depth.data.chunks_exact(4).enumerate() {
        let actual = f32::from_le_bytes(word.try_into().unwrap());
        let expected = axial_box_distance(index / 64, index % 64, box_x);
        let red = &color.data[index * 3..index * 3 + 3];
        let is_red = red[0] > 200 && red[1] < 10 && red[2] < 10;
        if expected.is_finite() {
            foreground += 1;
            assert!(
                actual.is_finite() && (f64::from(actual) - expected).abs() < 1e-4,
                "pixel {index}: {actual} versus authored axial {expected}"
            );
            assert!(
                is_red,
                "paired foreground/color mismatch at pixel {index}: {red:?}"
            );
        } else {
            assert_eq!(actual, f32::INFINITY, "authored background pixel {index}");
            assert!(
                !is_red,
                "RGB silhouette crosses the registered depth edge at {index}"
            );
        }
    }
    assert!(foreground > 20 && foreground < 300);
}

fn worker_identity(rig: &Rig) -> (u32, u64, ClientLifetime) {
    let (pid, lifetime) = rig.app.synchronized_rgbd_worker_diagnostics().unwrap();
    let pid = pid.expect("actual paired worker PID");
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
        let old_identity_absent = match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
            Ok(stat) => {
                stat[stat.rfind(')').unwrap() + 2..]
                    .split_whitespace()
                    .nth(19)
                    .unwrap()
                    .parse::<u64>()
                    .unwrap()
                    != ticks
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => true,
            Err(error) => panic!("owned worker identity: {error}"),
        };
        if old_identity_absent && lifetime.is_retired() {
            break;
        }
        assert!(
            Instant::now() < until,
            "owned paired worker/lifetime did not retire"
        );
        thread::yield_now();
    }
    println!(
        "R11 owned worker retired: pid={pid} start_ticks={ticks}; lifetime and exact identity absent"
    );
}

fn publish(rig: &mut Rig) {
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RgbdImagesPublished)
    );
}

fn course(shared: bool) {
    let mut rig = Rig::new(shared);
    let hidden = "<sdf version='1.12'><model name='hidden'><link name='l'><collision name='c'><geometry><sphere/></geometry></collision><visual name='v'><geometry><capsule/></geometry></visual></link></model></sdf>";
    let source = gz_sim_scene::ModelSource::Sdf(hidden);
    let refused = rig.app.server_mut().create_model(source, None, false, None);
    let why = refused.unwrap_err().to_string();
    assert!(why.contains("unsupported geometry"), "{why}");
    let rgb_info = rig.sub("rgb", "camera_info");
    let depth_info = rig.sub("depth", "camera_info");
    rig.matching([(false, true); 2]);
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    rig.advance(1);
    assert_eq!(rig.request(), Some(Progress::InfoPublished));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(1));
    }
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());

    let rgb = rig.sub("rgb", "image");
    rig.matching([(true, true), (false, true)]);
    rig.advance(10);
    assert_eq!(rig.request(), Some(Progress::InfoPublished));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(10));
    }
    assert!(rgb.try_recv().unwrap().is_none());
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());

    let depth = rig.sub("depth", "image");
    rig.matching([(true, true); 2]);
    rig.advance(20);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(20));
    }
    // The owner already froze x=4. Change the committed render pose while it is
    // holding that acquisition, and let ten physical ticks continue independently.
    rig.target_x.store(6.0_f64.to_bits(), Ordering::Release);
    rig.advance(30);
    let before = rig.app.server().simulation().elapsed();
    assert!(matches!(
        rig.app.capture_synchronized_rgbd(),
        Err(CameraServerError::Camera(CameraOutputError::Busy))
    ));
    assert_eq!(rig.app.server().simulation().elapsed(), before);
    rig.ready();
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    let original = worker_identity(&rig);
    publish(&mut rig);
    images(&rgb, &depth, Duration::from_millis(20), 0, 4.0);

    // A later cohort from the same actual worker sees the changed scene and a
    // fresh stamp/sequence. The independent full-plane oracle changes with it.
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(30));
    }
    rig.ready();
    assert_eq!(worker_identity(&rig).0, original.0);
    publish(&mut rig);
    images(&rgb, &depth, Duration::from_millis(30), 1, 6.0);

    // Complete both readbacks but withdraw one image demand before the separate
    // local-publication transition: neither stale plane may then escape.
    rig.advance(40);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(40));
    }
    rig.ready();
    drop(depth);
    rig.matching([(true, true), (false, true)]);
    assert_eq!(
        rig.app.pump_synchronized_rgbd().unwrap(),
        Some(Progress::RetireRequired)
    );
    retired(original);
    assert!(rgb.try_recv().unwrap().is_none());
    assert!(rig.app.synchronized_rgbd_worker_diagnostics().is_none());
    let key = rig
        .app
        .server()
        .options()
        .topic_key("/r11/session_survived")
        .unwrap();
    let witness = rig.observer.declare_subscriber(key.clone()).wait().unwrap();
    assert!(!rig.app.server().zenoh_session().is_closed());
    let writer = rig
        .app
        .server()
        .zenoh_session()
        .declare_publisher(key)
        .wait()
        .unwrap();
    let until = Instant::now() + Duration::from_secs(5);
    loop {
        assert!(
            Instant::now() < until,
            "shared-session publisher matching deadline"
        );
        let matching = writer.matching_status().wait().unwrap().matching();
        assert!(
            Instant::now() < until,
            "late shared-session matching cannot qualify"
        );
        if matching {
            break;
        }
        thread::yield_now();
    }
    writer.put(b"alive".as_slice()).wait().unwrap();
    assert_eq!(
        witness
            .recv_timeout(Duration::from_secs(5))
            .unwrap()
            .unwrap()
            .payload()
            .to_bytes()
            .as_ref(),
        b"alive"
    );

    let depth = rig.sub("depth", "image");
    rig.matching([(true, true); 2]);
    rig.advance(50);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(50));
    }
    rig.ready();
    publish(&mut rig);
    images(&rgb, &depth, Duration::from_millis(50), 2, 6.0);

    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        ..Default::default()
    }));
    let paused = rig.app.tick(&rig.settings).unwrap();
    assert!(paused.paused && paused.dt.is_zero());
    assert_eq!(rig.request(), None);
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    let previous = worker_identity(&rig);
    rig.target_x.store(4.0_f64.to_bits(), Ordering::Release);
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    assert!(rig.app.pump_synchronized_rgbd().is_err());
    rig.app.prepare_io(&rig.settings).unwrap();
    retired(previous);
    let reset = rig.app.tick(&rig.settings).unwrap();
    assert!(reset.sim_time.is_zero() && reset.dt.is_zero());
    rig.matching([(true, true); 2]);
    assert_eq!(rig.request(), None);
    assert!(rgb.try_recv().unwrap().is_none() && depth.try_recv().unwrap().is_none());
    assert!(rig.app.server_mut().apply_local_control(WorldControl {
        pause: false,
        ..Default::default()
    }));
    rig.advance(1);
    assert_eq!(rig.request(), Some(Progress::Pending));
    for sub in [&rgb_info, &depth_info] {
        calibration(sub, Duration::from_millis(1));
    }
    rig.ready();
    publish(&mut rig);
    images(&rgb, &depth, Duration::from_millis(1), 0, 4.0);
    let final_worker = worker_identity(&rig);
    rig.app.shutdown();
    retired(final_worker);
    println!(
        "R11 actual paired GPU/wire course complete: shared_session={shared}, both planes checked at four authored cuts, no atomic network claim"
    );
}

#[test]
fn real_synchronized_rgbd_preserves_one_cut_calibration_demand_and_reset() {
    if isolation::child(
        "real_synchronized_rgbd_preserves_one_cut_calibration_demand_and_reset",
        180,
    ) {
        return;
    }
    course(false);
}

#[test]
fn real_synchronized_rgbd_shares_world_session_without_retiring_its_other_endpoints() {
    if isolation::child(
        "real_synchronized_rgbd_shares_world_session_without_retiring_its_other_endpoints",
        180,
    ) {
        return;
    }
    course(true);
}
