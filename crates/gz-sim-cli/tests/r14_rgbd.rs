// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! External canonical wire proof of the CLI route; optionally uses a relocated installation.
#![cfg(all(feature = "rgb-camera", feature = "gpu-batch"))]

#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod isolation;

use gz_sim_proto::{
    msgs::{
        Boolean, CameraInfo, Clock, Header, Image, PixelFormatType, PointCloudPacked, WorldControl,
        WorldReset,
    },
    prost::Message,
};
use std::{
    fs,
    path::PathBuf,
    process::{Child, Command, Stdio},
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

type Subscriber =
    zenoh::pubsub::Subscriber<zenoh::handlers::FifoChannelHandler<zenoh::sample::Sample>>;

struct Owned(Child);
impl Drop for Owned {
    fn drop(&mut self) {
        if self.0.try_wait().ok().flatten().is_none() {
            let pid = rustix::process::Pid::from_raw(self.0.id() as i32).unwrap();
            let _ = rustix::process::kill_process(pid, rustix::process::Signal::TERM);
            let until = Instant::now() + Duration::from_secs(5);
            while self.0.try_wait().ok().flatten().is_none() && Instant::now() < until {
                thread::sleep(Duration::from_millis(10));
            }
            if self.0.try_wait().ok().flatten().is_none() {
                // Remain in the private helper's watchdog-owned group. A hung
                // CLI must not leave its worker beyond a failing test process.
                let _ = rustix::process::kill_process_group(
                    rustix::process::getpgrp(),
                    rustix::process::Signal::KILL,
                );
            }
        }
        let _ = self.0.wait();
    }
}

// Linux attaches child ownership to the spawning thread, not necessarily the
// leader. The camera actor creates its worker on a background thread.
fn children(pid: u32) -> Vec<u32> {
    let mut children = std::collections::BTreeSet::new();
    for task in fs::read_dir(format!("/proc/{pid}/task")).unwrap() {
        let path = task.unwrap().path().join("children");
        match fs::read_to_string(path) {
            Ok(value) => {
                children.extend(value.split_whitespace().map(|p| p.parse::<u32>().unwrap()))
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => panic!("owned CLI task children read failed: {error}"),
        }
    }
    children.into_iter().collect()
}

fn read_clock(
    subscription: &Subscriber,
    owned: &mut Owned,
    stdout: &std::path::Path,
    stderr: &std::path::Path,
    phase: &str,
    until: Instant,
) -> Clock {
    let remaining = until.saturating_duration_since(Instant::now());
    let sample = match subscription.recv_timeout(remaining) {
        Ok(Some(sample)) => sample,
        result => panic!(
            "{phase}: clock read {result:?}; CLI status {:?}; stdout={:?}; stderr={:?}",
            owned.0.try_wait(),
            fs::read_to_string(stdout),
            fs::read_to_string(stderr),
        ),
    };
    assert_eq!(
        sample.attachment().unwrap().to_bytes().as_ref(),
        b"gz.msgs.Clock",
        "{phase}"
    );
    Clock::decode(sample.payload().to_bytes().as_ref()).unwrap()
}

fn control(peer: &zenoh::Session, key: &str, request: WorldControl) {
    let replies = peer
        .get(key)
        .payload(request.encode_to_vec())
        .timeout(Duration::from_secs(5))
        .wait()
        .unwrap();
    let reply = replies
        .recv_timeout(Duration::from_secs(5))
        .unwrap()
        .unwrap()
        .into_result()
        .unwrap();
    assert!(
        Boolean::decode(reply.payload().to_bytes().as_ref())
            .unwrap()
            .data
    );
}

fn header(header: &Option<Header>) -> &Header {
    let header = header.as_ref().unwrap();
    assert!(
        header
            .data
            .iter()
            .any(|v| v.key == "frame_id" && v.value == ["rig/body/rgbd"])
    );
    header
}

fn cohort(subs: &[Subscriber], reset: bool) {
    let until = Instant::now() + Duration::from_secs(15);
    // Matching propagates independently: a cloud-only acquisition need not
    // include images. Accumulate bounded real packets and choose a complete
    // same-cut cohort instead of assuming the first packet has every output.
    let mut rgb_packets = Vec::<Image>::new();
    let mut depth_packets = Vec::<Image>::new();
    let mut clouds = Vec::<PointCloudPacked>::new();
    let mut calibration: [Vec<CameraInfo>; 2] = std::array::from_fn(|_| Vec::new());
    let (rgb, depth, points, infos) = loop {
        assert!(
            Instant::now() < until,
            "no complete acquired RGBD/cloud cohort"
        );
        for (i, sub) in subs.iter().enumerate() {
            while let Some(sample) = sub.try_recv().unwrap() {
                let bytes = sample.payload().to_bytes();
                let kind = sample.attachment().unwrap().to_bytes();
                match i {
                    0 | 1 => {
                        assert_eq!(kind.as_ref(), b"gz.msgs.Image");
                        let packets = if i == 0 {
                            &mut rgb_packets
                        } else {
                            &mut depth_packets
                        };
                        packets.push(Image::decode(bytes.as_ref()).unwrap());
                        if packets.len() > 16 {
                            packets.remove(0);
                        }
                    }
                    2 => {
                        assert_eq!(kind.as_ref(), b"gz.msgs.PointCloudPacked");
                        clouds.push(PointCloudPacked::decode(bytes.as_ref()).unwrap());
                        if clouds.len() > 16 {
                            clouds.remove(0);
                        }
                    }
                    _ => {
                        assert_eq!(kind.as_ref(), b"gz.msgs.CameraInfo");
                        calibration[i - 3].push(CameraInfo::decode(bytes.as_ref()).unwrap());
                        if calibration[i - 3].len() > 16 {
                            calibration[i - 3].remove(0);
                        }
                    }
                }
            }
        }
        let complete = clouds.iter().find_map(|points| {
            let h = header(&points.header);
            if reset
                && !(h
                    .stamp
                    .as_ref()
                    .is_some_and(|t| t.sec == 0 && t.nsec == 1_000_000)
                    && h.data.iter().any(|v| v.key == "seq" && v.value == ["0"]))
            {
                return None;
            }
            let rgb = rgb_packets.iter().find(|p| header(&p.header) == h)?;
            let depth = depth_packets.iter().find(|p| header(&p.header) == h)?;
            let a = calibration[0]
                .iter()
                .find(|p| header(&p.header).stamp == h.stamp)?;
            let b = calibration[1]
                .iter()
                .find(|p| header(&p.header).stamp == h.stamp)?;
            Some((
                rgb.clone(),
                depth.clone(),
                points.clone(),
                [a.clone(), b.clone()],
            ))
        });
        if let Some(complete) = complete {
            break complete;
        }
        thread::sleep(Duration::from_millis(1));
    };
    let focal = 32.0 / (std::f64::consts::FRAC_PI_2 / 2.0).tan();
    let h = header(&rgb.header);
    assert_eq!(h, header(&depth.header));
    assert_eq!(h, header(&points.header));
    if reset {
        assert!(h.data.iter().any(|v| v.key == "seq" && v.value == ["0"]));
    }
    for info in &infos {
        assert_eq!((info.width, info.height), (64, 64));
        assert_eq!(header(&info.header).stamp, h.stamp);
        let k = info.intrinsics.as_ref().unwrap();
        assert_eq!(k.k.len(), 9);
        assert!((k.k[0] - focal).abs() < 1e-10 && (k.k[4] - focal).abs() < 1e-10);
        assert_eq!((k.k[2], k.k[5]), (32.0, 32.0));
    }
    assert_eq!(
        (rgb.width, rgb.height, rgb.step, rgb.data.len()),
        (64, 64, 192, 12288)
    );
    assert_eq!(
        (depth.width, depth.height, depth.step, depth.data.len()),
        (64, 64, 256, 16384)
    );
    assert_eq!(rgb.pixel_format_type, PixelFormatType::RgbInt8 as i32);
    assert_eq!(depth.pixel_format_type, PixelFormatType::RFloat32 as i32);
    assert_eq!(
        (
            points.width,
            points.height,
            points.point_step,
            points.row_step
        ),
        (64, 64, 15, 960)
    );
    assert!(!points.is_bigendian && !points.is_dense);
    assert_eq!(points.data.len(), 61440);
    let fields: Vec<_> = points
        .field
        .iter()
        .map(|f| (f.name.as_str(), f.offset, f.datatype, f.count))
        .collect();
    assert_eq!(
        fields,
        [
            ("x", 0, 6, 1),
            ("y", 4, 6, 1),
            ("z", 8, 6, 1),
            ("r", 12, 1, 1),
            ("g", 13, 1, 1),
            ("b", 14, 1, 1)
        ]
    );
    let mut hits = 0;
    for (i, point) in points.data.chunks_exact(15).enumerate() {
        assert_eq!(&point[12..15], &rgb.data[i * 3..i * 3 + 3]);
        let d = f32::from_le_bytes(depth.data[i * 4..i * 4 + 4].try_into().unwrap());
        let expected_hit = (27..=36).contains(&(i % 64)) && (27..=36).contains(&(i / 64));
        assert_eq!(d.is_finite(), expected_hit, "pixel {i} silhouette");
        let expected = if d == f32::INFINITY {
            [f32::INFINITY; 3]
        } else {
            hits += 1;
            assert!((d - 3.5).abs() < 1e-4, "pixel {i}: {d}");
            let d = f64::from(d);
            [
                d as f32,
                (-((i % 64) as f64 + 0.5 - 32.0) * d / focal) as f32,
                (-((i / 64) as f64 + 0.5 - 32.0) * d / focal) as f32,
            ]
        };
        for (word, expected) in point[..12].chunks_exact(4).zip(expected) {
            assert_eq!(
                f32::from_le_bytes(word.try_into().unwrap()).to_bits(),
                expected.to_bits()
            );
        }
    }
    assert_eq!(
        hits, 100,
        "independent projected front face is ten by ten pixel centers"
    );
}

#[test]
fn external_rgbd_xyzrgb_cli_acquires_pauses_resets_and_reaps_worker() {
    if isolation::child(
        "external_rgbd_xyzrgb_cli_acquires_pauses_resets_and_reaps_worker",
        100,
    ) {
        return;
    }
    let installed = std::env::var_os("GZ_R14_INSTALLED_PREFIX").map(PathBuf::from);
    let (binary, worker, scene) = if let Some(prefix) = installed {
        (
            prefix.join("bin/gz-sim-rs"),
            prefix.join("bin/gz-render-worker"),
            prefix.join("share/examples/r14_rgbd.sdf"),
        )
    } else {
        (
            PathBuf::from(env!("CARGO_BIN_EXE_gz-sim-rs")),
            PathBuf::from(
                std::env::var_os("GZ_RENDER_WORKER_PATH")
                    .expect("renderer qualification must supply its matching worker"),
            ),
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/r14_rgbd.sdf"),
        )
    };
    let peer = zenoh::open(
        zenoh::Config::from_json5(
            r#"{
        mode:"peer",listen:{endpoints:["tcp/127.0.0.1:0"]},connect:{endpoints:[]},
        scouting:{multicast:{enabled:false},gossip:{enabled:false}}
    }"#,
        )
        .unwrap(),
    )
    .wait()
    .unwrap();
    let endpoints: Vec<_> = peer
        .info()
        .locators()
        .wait()
        .into_iter()
        .map(|v| v.to_string())
        .collect();
    assert_eq!(endpoints.len(), 1);
    let key = |topic: &str| format!("@/r14-cli-proof@{topic}");
    let subs: Vec<_> = [
        "/r14/rgb/image",
        "/r14/depth/image",
        "/r14/points",
        "/r14/rgb/camera_info",
        "/r14/depth/camera_info",
    ]
    .into_iter()
    .map(|topic| {
        peer.declare_subscriber(key(topic))
            .with(zenoh::handlers::FifoChannel::new(16))
            .wait()
            .unwrap()
    })
    .collect();
    let clock = peer
        .declare_subscriber(key("/world/default/clock"))
        .with(zenoh::handlers::FifoChannel::new(32768))
        .wait()
        .unwrap();
    let temporary = tempfile::tempdir().unwrap();
    let config = temporary.path().join("zenoh.json");
    fs::write(&config, serde_json::json!({"mode":"peer", "listen":{"endpoints":[]}, "connect":{"endpoints":endpoints},
        "scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}}}).to_string()).unwrap();
    let stdout = temporary.path().join("stdout");
    let stderr = temporary.path().join("stderr");
    let mut owned = Owned(
        Command::new(&binary)
            .arg(scene)
            .args([
                "--server",
                "--physics-engine",
                "rapier",
                "--camera-rgbd-pair",
                "--camera-xyzrgb-topic",
                "/r14/points",
                "--camera-worker",
            ])
            .arg(&worker)
            .env("ZENOH_CONFIG", config)
            .env("GZ_PARTITION", "r14-cli-proof")
            .env_remove("GZ_TRANSPORT_ZENOH_CONFIG_OVERRIDE")
            .env_remove("GZ_RELAY")
            .env_remove("SDF_PATH")
            .env_remove("GZ_SIM_RESOURCE_PATH")
            .stdin(Stdio::null())
            .stdout(fs::File::create(&stdout).unwrap())
            .stderr(fs::File::create(&stderr).unwrap())
            .spawn()
            .unwrap(),
    );
    let initial = read_clock(
        &clock,
        &mut owned,
        &stdout,
        &stderr,
        "initial paused world",
        Instant::now() + Duration::from_secs(5),
    );
    assert_eq!(initial.sim.unwrap().nsec, 0);
    // The first clock proves the world is live, not camera matching. Run
    // under cohort's fixed deadline so a cloud-only first capture cannot
    // exhaust the advancing interval before all image matching propagates.
    let ctl = key("/world/default/control");
    control(
        &peer,
        &ctl,
        WorldControl {
            pause: false,
            ..Default::default()
        },
    );
    cohort(&subs, false);
    let pid = owned.0.id();
    let mut worker_pids = children(pid);
    assert_eq!(worker_pids.len(), 1);
    assert_eq!(
        fs::read_link(format!("/proc/{}/exe", worker_pids[0])).unwrap(),
        worker.canonicalize().unwrap()
    );
    // Admission acknowledgement precedes the pause boundary. Observe three
    // repeated live clock publications before asserting a stationary pause.
    while clock.try_recv().unwrap().is_some() {}
    control(
        &peer,
        &ctl,
        WorldControl {
            pause: true,
            ..Default::default()
        },
    );
    let clock_until = Instant::now() + Duration::from_secs(5);
    let mut last = None;
    let mut stationary = 0;
    while stationary < 2 {
        let observed = read_clock(
            &clock,
            &mut owned,
            &stdout,
            &stderr,
            "pause boundary",
            clock_until,
        );
        let stamp = observed.sim.unwrap();
        stationary = if last.as_ref() == Some(&stamp) {
            stationary + 1
        } else {
            0
        };
        last = Some(stamp);
    }
    let paused = last.unwrap();
    assert!(paused.sec > 0 || paused.nsec > 0);
    // Queued/pending old output is not assumed absent. Reset commits on a
    // following server tick; require its observed Clock0 before requesting work.
    while clock.try_recv().unwrap().is_some() {}
    control(
        &peer,
        &ctl,
        WorldControl {
            pause: true,
            reset: Some(WorldReset {
                all: true,
                ..Default::default()
            }),
            ..Default::default()
        },
    );
    let reset_until = Instant::now() + Duration::from_secs(5);
    loop {
        let observed = read_clock(
            &clock,
            &mut owned,
            &stdout,
            &stderr,
            "committed reset boundary",
            reset_until,
        );
        if observed
            .sim
            .as_ref()
            .is_some_and(|t| t.sec == 0 && t.nsec == 0)
        {
            break;
        }
    }
    for sub in &subs {
        while sub.try_recv().unwrap().is_some() {}
    }
    // Reset is committed and remains paused; a following finite step reacquires
    // fresh sequence zero from the restored sensor family.
    control(
        &peer,
        &ctl,
        WorldControl {
            pause: true,
            multi_step: 1,
            ..Default::default()
        },
    );
    cohort(&subs, true);
    assert!(
        !PathBuf::from(format!("/proc/{}", worker_pids[0])).exists(),
        "reset did not retire old worker"
    );
    let successors = children(pid);
    assert_eq!(successors.len(), 1);
    assert_eq!(
        fs::read_link(format!("/proc/{}/exe", successors[0])).unwrap(),
        worker.canonicalize().unwrap()
    );
    worker_pids.extend(successors);
    let cli = rustix::process::Pid::from_raw(pid as i32).unwrap();
    rustix::process::kill_process(cli, rustix::process::Signal::INT).unwrap();
    let until = Instant::now() + Duration::from_secs(5);
    let status = loop {
        if let Some(status) = owned.0.try_wait().unwrap() {
            break status;
        }
        assert!(Instant::now() < until, "CLI shutdown exceeded deadline");
        thread::sleep(Duration::from_millis(10));
    };
    assert!(
        status.success(),
        "{status}: {}",
        fs::read_to_string(stderr).unwrap()
    );
    for pid in worker_pids {
        assert!(
            !PathBuf::from(format!("/proc/{pid}")).exists(),
            "owned worker was not reaped"
        );
    }
    let output = fs::read_to_string(stdout).unwrap();
    let first = output.lines().next().unwrap();
    let iterations = first
        .strip_prefix("simulation_ns=1000000 iterations=")
        .unwrap()
        .parse::<u64>()
        .unwrap();
    assert!(iterations > 1);
}
