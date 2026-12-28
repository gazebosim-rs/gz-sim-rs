// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_render_protocol::Camera;

fn snapshot(id: u64, depth: bool, size: [u32; 2]) -> Request {
    let stamp = Stamp {
        epoch: 4,
        seconds: 0,
        nanoseconds: id as u32,
    };
    let camera = Box::new(Camera {
        width: size[0],
        height: size[1],
        fx: f64::from(size[0]) / 2.,
        fy: f64::from(size[0]) / 2.,
        cx: f64::from(size[0]) / 2.,
        cy: f64::from(size[1]) / 2.,
        skew: 0.,
        tx: 0.,
        ty: 0.,
        near: 0.1,
        far: 10.,
        translation: [0.; 3],
        rotation: [0., 0., 0., 1.],
    });
    let visuals = vec![
        Visual {
            id: 1,
            translation: [3., 0., 0.],
            rotation: [0., 0., 0., 1.],
            size: [1., 20., 20.],
            color: [0.8, 0.1, 0.05],
        },
        Visual {
            id: 2,
            translation: [2., 0., 0.],
            rotation: [0., 0., 0., 1.],
            size: [0.5; 3],
            color: [0.05, 0.1, 0.8],
        },
    ];
    if depth {
        Request::CalibratedDepthSnapshot {
            request_id: id,
            stamp,
            origin: [0.; 3],
            visuals,
            camera,
        }
    } else {
        Request::CalibratedSnapshot {
            request_id: id,
            stamp,
            origin: [0.; 3],
            visuals,
            camera,
        }
    }
}

fn assert_depths(metres_le: &[u8], size: [u32; 2]) {
    let [w, h] = size.map(|side| side as usize);
    let half = size.map(|side| f64::from(side) / 2.);
    // Independent literal forward-X rays intersect the foreground
    // face x=1.75 or the broad backdrop face x=2.5.
    assert_eq!(metres_le.len(), w * h * 4);
    for (pixel, bytes) in metres_le.chunks_exact(4).enumerate() {
        let y = -((pixel % w) as f64 + 0.5 - half[0]) / half[0];
        let z = -((pixel / w) as f64 + 0.5 - half[1]) / half[0];
        let expected = if (y * 1.75).abs() < 0.25 && (z * 1.75).abs() < 0.25 {
            1.75
        } else {
            2.5
        };
        let actual = f32::from_le_bytes(bytes.try_into().unwrap());
        assert!(
            (actual - expected).abs() < 1e-4,
            "pixel {pixel}: actual depth {actual}, expected {expected}"
        );
    }
}

fn assert_colors(rgba: &[u8], size: [u32; 2]) {
    let [w, h] = size.map(|side| side as usize);
    let half = size.map(|side| f64::from(side) / 2.);
    assert_eq!(rgba.len(), w * h * 4);
    for (index, pixel) in rgba.chunks_exact(4).enumerate() {
        let x = ((index % w) as f64 + 0.5 - half[0]).abs();
        let y = ((index / w) as f64 + 0.5 - half[1]).abs();
        let edge = half[0] / 7.;
        if x < edge - 2. && y < edge - 2. {
            assert!(pixel[2] > pixel[1] && pixel[1] >= pixel[0]);
        }
        if x > edge + 2. || y > edge + 2. {
            assert!(pixel[0] > pixel[1] && pixel[1] >= pixel[2]);
        }
        assert_eq!(pixel[3], 255);
    }
}

#[test]
fn every_pixel_of_images_of_any_size_survives_target_replacement() {
    let mut worker = Worker::start();
    assert!(matches!(
        worker.next(),
        Reply::Ready {
            version: gz_render_protocol::PROTOCOL_VERSION
        }
    ));
    for (id, depth, size) in [
        (1, false, [320, 240]),
        (2, true, [320, 240]),
        (3, false, [64, 64]),
        (4, false, [101, 67]),
        (5, true, [101, 67]),
        (6, false, [1280, 800]),
        (7, true, [1280, 800]),
        (8, true, [320, 240]),
    ] {
        worker.send(snapshot(id, depth, size));
        assert_eq!(worker.next(), Reply::SnapshotAccepted { request_id: id });
        let start = Instant::now();
        worker.send(Request::Capture { request_id: id });
        let reply = worker.next();
        let status =
            std::fs::read_to_string(format!("/proc/{}/status", worker.child.id())).unwrap();
        let high_water = status
            .lines()
            .find(|line| line.starts_with("VmHWM:"))
            .expect("worker resident high water");
        println!(
            "scalar capture {size:?} depth={depth} elapsed={:?}; {high_water}",
            start.elapsed()
        );
        assert_eq!(reply.dimensions(), Some(size));
        let expected = Stamp {
            epoch: 4,
            seconds: 0,
            nanoseconds: id as u32,
        };
        match reply {
            Reply::SizedDepthFrame {
                request_id,
                stamp,
                width,
                height,
                metres_le,
            } => {
                assert_eq!((request_id, stamp, [width, height]), (id, expected, size));
                assert_depths(&metres_le, size);
            }
            Reply::SizedFrame {
                request_id,
                stamp,
                width,
                height,
                rgba,
            } => {
                assert!(!depth);
                assert_eq!((request_id, stamp, [width, height]), (id, expected, size));
                assert_colors(&rgba, size);
            }
            Reply::Frame {
                request_id,
                stamp,
                rgba,
            } => {
                assert_eq!(size, [64, 64]);
                assert!(!depth);
                assert_eq!((request_id, stamp), (id, expected));
                assert_eq!(rgba.len(), 64 * 64 * 4);
            }
            other => panic!("wrong scalar reply {other:?}"),
        }
    }
    // Invalid dimensions reject atomically; the last snapshot remains capturable.
    worker.send(snapshot(9, true, [4097, 1]));
    assert!(matches!(
        worker.next(),
        Reply::Error {
            kind: FailureKind::InvalidSnapshot,
            request_id: Some(9),
            ..
        }
    ));
    worker.send(Request::Capture { request_id: 9 });
    assert!(matches!(
        worker.next(),
        Reply::SizedDepthFrame {
            width: 320,
            height: 240,
            ..
        }
    ));
    worker.finish();
}

#[test]
fn both_planes_of_one_render_fill_images_of_any_size() {
    let mut worker = Worker::start();
    assert!(matches!(worker.next(), Reply::Ready { .. }));
    for (id, size) in [(1, [101, 67]), (2, [1280, 800])] {
        let Request::CalibratedSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
        } = snapshot(id, false, size)
        else {
            unreachable!()
        };
        worker.send(Request::CalibratedRgbdShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals: visuals
                .into_iter()
                .map(|v| gz_render_protocol::ShapeVisual {
                    id: v.id,
                    translation: v.translation,
                    rotation: v.rotation,
                    geometry: gz_render_protocol::Geometry::Box { size: v.size },
                    color: v.color,
                })
                .collect(),
            camera,
            lighting: None,
        });
        assert_eq!(worker.next(), Reply::SnapshotAccepted { request_id: id });
        worker.send(Request::Capture { request_id: id });
        let reply = worker.next();
        assert_eq!(reply.dimensions(), Some(size));
        let Reply::RgbdFrame {
            rgba, metres_le, ..
        } = reply
        else {
            panic!("wrong paired reply {reply:?}")
        };
        assert_colors(&rgba, size);
        assert_depths(&metres_le, size);
    }
}
