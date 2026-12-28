// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

struct ScriptedReader<'a> {
    bytes: &'a [u8],
    error_once: Option<io::ErrorKind>,
}
impl Read for ScriptedReader<'_> {
    fn read(&mut self, output: &mut [u8]) -> io::Result<usize> {
        if let Some(error) = self.error_once.take() {
            return Err(error.into());
        }
        self.bytes.read(output)
    }
}

#[test]
fn typed_roundtrip_preserves_large_f64_and_frame() {
    let request = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 5,
            seconds: u64::MAX,
            nanoseconds: 999_999_999,
        },
        origin: [1e12, -1e12, 0.25],
        visuals: vec![Visual {
            id: 1,
            translation: [1e12 + 1.25, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [1.0; 3],
            color: [0.5; 3],
        }],
    };
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let frame = Reply::Frame {
        request_id: 9,
        stamp: Stamp {
            epoch: 5,
            seconds: 3,
            nanoseconds: 4,
        },
        rgba: vec![255; PIXELS],
    };
    wire.clear();
    write_reply(&mut wire, &frame).unwrap();
    assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(frame));
}
#[test]
fn rejects_truncated_oversize_and_invalid_messages() {
    assert_eq!(read_request(&mut &[][..]).unwrap(), None);
    assert_eq!(
        read_request(&mut &[1, 2][..]).unwrap_err().kind(),
        io::ErrorKind::UnexpectedEof
    );
    assert_eq!(
        read_request(&mut (MAX_MESSAGE as u32 + 1).to_le_bytes().as_slice())
            .unwrap_err()
            .kind(),
        io::ErrorKind::InvalidData
    );
    assert_eq!(
        read_request(&mut &[3, 0, 0, 0, b'{'][..])
            .unwrap_err()
            .kind(),
        io::ErrorKind::UnexpectedEof
    );
    assert!(
        write_reply(
            &mut Vec::new(),
            &Reply::Frame {
                request_id: 9,
                stamp: Stamp {
                    epoch: 0,
                    seconds: 0,
                    nanoseconds: 0
                },
                rgba: vec![]
            }
        )
        .is_err()
    );
    assert!(
        write_reply(
            &mut Vec::new(),
            &Reply::Error {
                kind: FailureKind::Protocol,
                request_id: None,
                message: "x".repeat(1025)
            }
        )
        .is_err()
    );
    let bad = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 0,
            seconds: 0,
            nanoseconds: 1_000_000_000,
        },
        origin: [0.0; 3],
        visuals: vec![],
    };
    assert!(write_request(&mut Vec::new(), &bad).is_err());
}

#[test]
fn all_control_messages_and_typed_failures_roundtrip() {
    for request in [
        Request::Capture { request_id: 42 },
        Request::Cancel { request_id: 42 },
        Request::Shutdown,
    ] {
        let mut wire = Vec::new();
        write_request(&mut wire, &request).unwrap();
        assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    }
    for reply in [
        Reply::Ready {
            version: PROTOCOL_VERSION,
        },
        Reply::CancelAccepted { request_id: 42 },
        Reply::Busy { request_id: 42 },
        Reply::SnapshotBusy { request_id: 42 },
        Reply::SnapshotAccepted { request_id: 42 },
        Reply::Cancelled { request_id: 42 },
        Reply::Error {
            kind: FailureKind::Device,
            request_id: Some(42),
            message: "device lost".into(),
        },
    ] {
        let mut wire = Vec::new();
        write_reply(&mut wire, &reply).unwrap();
        assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
    }
}

#[test]
fn rejects_invalid_values_on_both_wire_directions() {
    let invalid_request = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [f64::NAN, 0.0, 0.0],
        visuals: vec![],
    };
    assert!(write_request(&mut Vec::new(), &invalid_request).is_err());
    let invalid_visual = Visual {
        id: 0,
        translation: [0.0; 3],
        rotation: [0.0, 0.0, 0.0, 1.0],
        size: [1.0; 3],
        color: [0.0; 3],
    };
    let invalid_request = Request::Snapshot {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        origin: [0.0; 3],
        visuals: vec![invalid_visual],
    };
    let mut wire = Vec::new();
    encode(&mut wire, &invalid_request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    let invalid_reply = Reply::Frame {
        request_id: 1,
        stamp: Stamp {
            epoch: 1,
            seconds: 0,
            nanoseconds: 0,
        },
        rgba: vec![],
    };
    wire.clear();
    encode(&mut wire, &invalid_reply).unwrap();
    assert_eq!(
        read_reply(&mut wire.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    assert_eq!(
        read_reply(&mut &[1, 0, 0, 0, b'!'][..]).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
}

#[test]
fn interrupted_input_retries_and_write_failures_propagate() {
    struct Broken;
    impl Write for Broken {
        fn write(&mut self, _: &[u8]) -> io::Result<usize> {
            Err(io::ErrorKind::BrokenPipe.into())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let mut wire = Vec::new();
    write_request(&mut wire, &Request::Shutdown).unwrap();
    let mut input = ScriptedReader {
        bytes: &wire,
        error_once: Some(io::ErrorKind::Interrupted),
    };
    assert_eq!(read_request(&mut input).unwrap(), Some(Request::Shutdown));
    wire.clear();
    write_reply(
        &mut wire,
        &Reply::Ready {
            version: PROTOCOL_VERSION,
        },
    )
    .unwrap();
    let mut input = ScriptedReader {
        bytes: &wire,
        error_once: Some(io::ErrorKind::Interrupted),
    };
    assert_eq!(
        read_reply(&mut input).unwrap(),
        Some(Reply::Ready {
            version: PROTOCOL_VERSION
        })
    );
    for reply_direction in [false, true] {
        let mut input = ScriptedReader {
            bytes: &[1, 0, 0, 0, b'!'],
            error_once: Some(io::ErrorKind::Interrupted),
        };
        let error = if reply_direction {
            read_reply(&mut input).unwrap_err()
        } else {
            read_request(&mut input).unwrap_err()
        };
        assert_eq!(error.kind(), io::ErrorKind::InvalidData);
    }
    assert_eq!(
        read_request(&mut &[1, 0, 0, 0, b'!'][..])
            .unwrap_err()
            .kind(),
        io::ErrorKind::InvalidData
    );
    assert_eq!(
        write_request(&mut Broken, &Request::Shutdown)
            .unwrap_err()
            .kind(),
        io::ErrorKind::BrokenPipe
    );
}

#[test]
fn oversized_serialization_and_input_errors_are_explicit() {
    let mut output = Vec::new();
    assert_eq!(
        encode(&mut output, &"x".repeat(MAX_MESSAGE))
            .unwrap_err()
            .kind(),
        io::ErrorKind::InvalidData
    );
    assert!(output.is_empty());
    assert_eq!(
        read_request(&mut ScriptedReader {
            bytes: &[],
            error_once: Some(io::ErrorKind::PermissionDenied)
        })
        .unwrap_err()
        .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(
        read_reply(&mut ScriptedReader {
            bytes: &[],
            error_once: Some(io::ErrorKind::PermissionDenied)
        })
        .unwrap_err()
        .kind(),
        io::ErrorKind::PermissionDenied
    );
    assert_eq!(
        read_reply(&mut (MAX_MESSAGE as u32 + 1).to_le_bytes().as_slice())
            .unwrap_err()
            .kind(),
        io::ErrorKind::InvalidData
    );
    assert_eq!(
        read_reply(&mut &[1, 2][..]).unwrap_err().kind(),
        io::ErrorKind::UnexpectedEof
    );
}

#[test]
fn reply_stream_errors_and_partial_body_writes_are_reported() {
    struct FailsAfterHeader {
        bytes: Vec<u8>,
    }
    impl Write for FailsAfterHeader {
        fn write(&mut self, input: &[u8]) -> io::Result<usize> {
            if self.bytes.len() >= 4 {
                return Err(io::ErrorKind::BrokenPipe.into());
            }
            self.bytes.extend_from_slice(input);
            Ok(input.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
    let mut request_output = FailsAfterHeader { bytes: vec![] };
    assert_eq!(
        write_request(&mut request_output, &Request::Shutdown)
            .unwrap_err()
            .kind(),
        io::ErrorKind::BrokenPipe
    );
    assert_eq!(request_output.bytes.len(), 4);
    let mut reply_output = FailsAfterHeader { bytes: vec![] };
    assert_eq!(
        write_reply(
            &mut reply_output,
            &Reply::Ready {
                version: PROTOCOL_VERSION
            }
        )
        .unwrap_err()
        .kind(),
        io::ErrorKind::BrokenPipe
    );
    assert_eq!(reply_output.bytes.len(), 4);
    assert_eq!(read_reply(&mut &[][..]).unwrap(), None);
    assert_eq!(
        read_reply(&mut &[2, 0, 0, 0, b'!'][..]).unwrap_err().kind(),
        io::ErrorKind::UnexpectedEof
    );
}

#[test]
fn serialization_errors_and_invalid_identifiers_are_rejected() {
    struct FailingSerialize;
    impl Serialize for FailingSerialize {
        fn serialize<S: serde::Serializer>(&self, _: S) -> Result<S::Ok, S::Error> {
            Err(serde::ser::Error::custom("serialization failed"))
        }
    }
    let mut output = Vec::new();
    assert_eq!(
        encode(&mut output, &FailingSerialize).unwrap_err().kind(),
        io::ErrorKind::Other
    );
    assert!(output.is_empty());
    for request in [
        Request::Capture { request_id: 0 },
        Request::Cancel { request_id: 0 },
    ] {
        assert_eq!(
            write_request(&mut output, &request).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }
    for reply in [
        Reply::CancelAccepted { request_id: 0 },
        Reply::SnapshotAccepted { request_id: 0 },
        Reply::Busy { request_id: 0 },
        Reply::SnapshotBusy { request_id: 0 },
        Reply::Cancelled { request_id: 0 },
    ] {
        assert_eq!(
            write_reply(&mut output, &reply).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }
}

#[test]
fn snapshot_rejects_excess_visuals_and_nonfinite_components() {
    fn visual(id: u64) -> Visual {
        Visual {
            id,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [1.0; 3],
            color: [1.0; 3],
        }
    }
    fn snapshot(request_id: u64, visuals: Vec<Visual>) -> Request {
        Request::Snapshot {
            request_id,
            stamp: Stamp {
                epoch: 1,
                seconds: 0,
                nanoseconds: 0,
            },
            origin: [0.0; 3],
            visuals,
        }
    }
    assert!(!snapshot(0, vec![]).wire_valid());
    assert!(!snapshot(1, (1..=MAX_VISUALS as u64 + 1).map(visual).collect()).wire_valid());
    let mut invalid_position = visual(1);
    invalid_position.translation[1] = f64::INFINITY;
    assert!(!snapshot(1, vec![invalid_position]).wire_valid());
    let mut invalid_color = visual(1);
    invalid_color.color[0] = f32::NAN;
    assert!(!snapshot(1, vec![invalid_color]).wire_valid());
    assert!(snapshot(1, (1..=MAX_VISUALS as u64).map(visual).collect()).wire_valid());
}

#[test]
fn all_worker_failure_kinds_roundtrip() {
    for kind in [
        FailureKind::Startup,
        FailureKind::InvalidSnapshot,
        FailureKind::Capture,
        FailureKind::Readback,
        FailureKind::Device,
        FailureKind::Shader,
        FailureKind::Protocol,
        FailureKind::UnknownCapture,
        FailureKind::StaleRequest,
    ] {
        let reply = Reply::Error {
            kind,
            request_id: Some(7),
            message: "failure".into(),
        };
        let mut wire = Vec::new();
        write_reply(&mut wire, &reply).unwrap();
        assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
    }
}

#[test]
fn frame_rejects_zero_id_and_invalid_time_even_with_full_image() {
    for (request_id, nanoseconds) in [(0, 0), (1, 1_000_000_000)] {
        let frame = Reply::Frame {
            request_id,
            stamp: Stamp {
                epoch: 1,
                seconds: 0,
                nanoseconds,
            },
            rgba: vec![0; PIXELS],
        };
        assert_eq!(
            write_reply(&mut Vec::new(), &frame).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }
}

#[test]
fn calibrated_snapshot_roundtrips_and_rejects_invalid_wire_fields() {
    let mut request = Request::CalibratedSnapshot {
        request_id: 3,
        stamp: Stamp {
            epoch: 2,
            seconds: 7,
            nanoseconds: 9,
        },
        origin: [1e12, -1e12, 0.5],
        visuals: vec![],
        camera: Box::new(Camera {
            width: 64,
            height: 64,
            fx: 32.0,
            fy: 31.0,
            cx: 16.0,
            cy: 40.0,
            skew: 0.0,
            tx: 0.0,
            ty: 0.0,
            near: 0.1,
            far: 10.0,
            translation: [1e12 + 0.25, -1e12, 0.5],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
    };
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    if let Request::CalibratedSnapshot { ref mut camera, .. } = request {
        camera.fx = f64::NAN;
    }
    assert!(!request.wire_valid());
    assert!(write_request(&mut Vec::new(), &request).is_err());
}

fn depth_snapshot() -> Request {
    Request::CalibratedDepthSnapshot {
        request_id: 3,
        stamp: Stamp {
            epoch: 2,
            seconds: 7,
            nanoseconds: 9,
        },
        origin: [1e12, -1e12, 0.5],
        visuals: vec![Visual {
            id: 41,
            translation: [1e12 + 2.0, -1e12, 0.5],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [1.0; 3],
            color: [0.25, 0.5, 0.75],
        }],
        camera: Box::new(Camera {
            width: 64,
            height: 64,
            fx: 32.0,
            fy: 31.0,
            cx: 16.0,
            cy: 40.0,
            skew: 0.0,
            tx: 0.0,
            ty: 0.0,
            near: 0.1,
            far: 10.0,
            translation: [1e12 + 0.25, -1e12, 0.5],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
    }
}

fn depth_reply(metres_le: Vec<u8>) -> Reply {
    Reply::DepthFrame {
        request_id: 9,
        stamp: Stamp {
            epoch: u64::MAX,
            seconds: u64::MAX,
            nanoseconds: 999_999_999,
        },
        metres_le,
    }
}

fn reject_depth_reply(reply: &Reply) {
    let mut output = Vec::new();
    assert_eq!(
        write_reply(&mut output, reply).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    assert!(output.is_empty());
    encode(&mut output, reply).unwrap();
    output.extend(reply.planes().concat());
    assert_eq!(
        read_reply(&mut output.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
}

#[test]
fn calibrated_depth_snapshot_preserves_all_wire_fields_and_version_three() {
    // Historical test ID is retained; the version-nine handshake keeps this payload unchanged.
    assert_eq!(PROTOCOL_VERSION, 11);
    let request = depth_snapshot();
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let payload: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    assert!(payload.get("CalibratedDepthSnapshot").is_some());
    assert!(payload.get("CalibratedSnapshot").is_none());
}

#[test]
fn calibrated_depth_rejects_invalid_identity_time_scene_and_calibration_values() {
    for field in 0..9 {
        let mut request = depth_snapshot();
        if let Request::CalibratedDepthSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
        } = &mut request
        {
            match field {
                0 => *request_id = 0,
                1 => stamp.nanoseconds = 1_000_000_000,
                2 => origin[1] = f64::INFINITY,
                3 => visuals[0].id = 0,
                4 => visuals[0].size[2] = f64::NEG_INFINITY,
                5 => visuals[0].color[1] = f32::NAN,
                6 => camera.fx = f64::NAN,
                7 => camera.translation[0] = f64::INFINITY,
                8 => camera.rotation[3] = f64::NEG_INFINITY,
                _ => unreachable!(),
            }
        } else {
            unreachable!();
        }
        assert!(!request.wire_valid(), "field {field}");
        let mut wire = Vec::new();
        assert_eq!(
            write_request(&mut wire, &request).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
        assert!(wire.is_empty());
        encode(&mut wire, &request).unwrap();
        assert_eq!(
            read_request(&mut wire.as_slice()).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
    }
}

#[test]
fn calibrated_depth_reuses_visual_limit_and_leaves_semantic_camera_checks_to_renderer() {
    let mut request = depth_snapshot();
    if let Request::CalibratedDepthSnapshot {
        visuals, camera, ..
    } = &mut request
    {
        camera.width = 0;
        camera.fx = -1.0;
        camera.near = 2.0;
        camera.far = 1.0;
        while visuals.len() < MAX_VISUALS {
            visuals.push(Visual {
                id: visuals.len() as u64 + 1000,
                translation: [0.0; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
                size: [1.0; 3],
                color: [1.0; 3],
            });
        }
    }
    assert!(request.wire_valid());
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    if let Request::CalibratedDepthSnapshot { visuals, .. } = &mut request {
        visuals.push(Visual {
            id: 999,
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
            size: [1.0; 3],
            color: [1.0; 3],
        });
    }
    assert!(!request.wire_valid());
    assert!(write_request(&mut Vec::new(), &request).is_err());
    wire.clear();
    encode(&mut wire, &request).unwrap();
    assert!(read_request(&mut wire.as_slice()).is_err());
}

#[test]
fn depth_frame_roundtrip_preserves_positive_infinity_and_raw_float_words() {
    let words = [
        [0, 0, 128, 63],  // 1 metre
        [0, 0, 160, 63],  // 1.25 metres
        [0, 0, 128, 127], // +INF background
        f32::MIN_POSITIVE.to_le_bytes(),
        f32::from_bits(1).to_le_bytes(),
        f32::MAX.to_le_bytes(),
    ];
    let mut bytes = Vec::with_capacity(PIXELS);
    for pixel in 0..64 * 64 {
        bytes.extend_from_slice(&words[pixel % words.len()]);
    }
    let reply = depth_reply(bytes.clone());
    let mut wire = Vec::new();
    write_reply(&mut wire, &reply).unwrap();
    let length = u32::from_le_bytes(wire[..4].try_into().unwrap()) as usize;
    let (message, pixels) = wire[4..].split_at(length);
    let message: serde_json::Value = serde_json::from_slice(message).unwrap();
    assert_eq!(message["DepthFrame"]["metres_le"], PIXELS);
    assert_eq!(pixels, bytes);
    assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
}

#[test]
fn depth_word_validation_uses_little_endian_not_host_or_big_endian_sign() {
    let mut bytes = 1.0_f32.to_le_bytes().repeat(64 * 64);
    // Little-endian +1.0000153; the same bytes interpreted big-endian are negative.
    bytes[..4].copy_from_slice(&[0x80, 0x00, 0x80, 0x3f]);
    let reply = depth_reply(bytes.clone());
    let mut wire = Vec::new();
    write_reply(&mut wire, &reply).unwrap();
    assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
    bytes[..4].copy_from_slice(&[0x3f, 0x80, 0x00, 0x80]);
    reject_depth_reply(&depth_reply(bytes));
}

#[test]
fn depth_frame_rejects_nan_signed_zero_and_negative_at_every_position() {
    for bits in [
        0x0000_0000_u32,
        0x8000_0000,
        0xbf80_0000,
        0x8000_0001,
        0x7fc0_0000,
        0x7f80_0001,
        0xffc0_0000,
        0xff80_0001,
    ] {
        for pixel in [0, 2048, 4095] {
            let mut bytes = 1.0_f32.to_le_bytes().repeat(64 * 64);
            bytes[pixel * 4..pixel * 4 + 4].copy_from_slice(&bits.to_le_bytes());
            reject_depth_reply(&depth_reply(bytes));
        }
    }
}

#[test]
fn depth_frame_rejects_nonfixed_lengths_zero_id_and_invalid_stamp_both_directions() {
    for length in [0, PIXELS - 4, PIXELS - 1, PIXELS + 1, PIXELS + 4] {
        let mut bytes = 1.0_f32.to_le_bytes().repeat(64 * 64 + 1);
        bytes.truncate(length);
        reject_depth_reply(&depth_reply(bytes));
    }
    for (request_id, nanoseconds) in [(0, 0), (9, 1_000_000_000)] {
        reject_depth_reply(&Reply::DepthFrame {
            request_id,
            stamp: Stamp {
                epoch: 1,
                seconds: 0,
                nanoseconds,
            },
            metres_le: 1.0_f32.to_le_bytes().repeat(64 * 64),
        });
    }
}

#[test]
fn depth_and_rgb_keep_distinct_reply_tags_in_the_same_bounded_stream() {
    let rgb = Reply::Frame {
        request_id: 4,
        stamp: Stamp {
            epoch: 2,
            seconds: 7,
            nanoseconds: 8,
        },
        rgba: vec![0; PIXELS],
    };
    let depth = depth_reply(f32::INFINITY.to_le_bytes().repeat(64 * 64));
    let mut stream = Vec::new();
    write_reply(&mut stream, &rgb).unwrap();
    write_reply(&mut stream, &depth).unwrap();
    let mut input = stream.as_slice();
    assert_eq!(read_reply(&mut input).unwrap(), Some(rgb));
    assert_eq!(read_reply(&mut input).unwrap(), Some(depth));
    assert_eq!(read_reply(&mut input).unwrap(), None);
}

fn shape_snapshot() -> Request {
    let Request::CalibratedDepthSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
    } = depth_snapshot()
    else {
        unreachable!()
    };
    let mut visuals: Vec<_> = visuals
        .into_iter()
        .map(|v| ShapeVisual {
            id: v.id,
            translation: v.translation,
            rotation: v.rotation,
            geometry: Geometry::Box { size: v.size },
            color: v.color,
        })
        .collect();
    visuals.push(ShapeVisual {
        id: 42,
        translation: [1e12 + 4.0, -1e12, 0.5],
        rotation: [0.0, 0.0, 0.0, 1.0],
        geometry: Geometry::Cylinder {
            radius: 1.0,
            length: 2.0,
        },
        color: [1.0, 0.0, 0.0],
    });
    Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        lighting: None,
    }
}
#[test]
fn version_four_shapes_preserve_explicit_geometry_and_all_f64_fields() {
    assert_eq!(PROTOCOL_VERSION, 11);
    let request = shape_snapshot();
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    let value: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    let shapes = &value["CalibratedShapeSnapshot"]["visuals"];
    assert_eq!(
        shapes[0]["geometry"]["Box"]["size"],
        serde_json::json!([1.0, 1.0, 1.0])
    );
    assert_eq!(
        shapes[1]["geometry"],
        serde_json::json!({"Cylinder":{"radius":1.0,"length":2.0}})
    );
    let old = depth_snapshot();
    wire.clear();
    write_request(&mut wire, &old).unwrap();
    let old: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    assert!(
        old["CalibratedDepthSnapshot"]["visuals"][0]
            .get("geometry")
            .is_none()
    );
    assert_eq!(
        old["CalibratedDepthSnapshot"]["visuals"][0]["size"],
        serde_json::json!([1.0, 1.0, 1.0])
    );
}
fn reject_shape_json(value: serde_json::Value) {
    let data = serde_json::to_vec(&value).unwrap();
    let mut frame = (data.len() as u32).to_le_bytes().to_vec();
    frame.extend(data);
    assert_eq!(
        read_request(&mut frame.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
}
#[test]
fn shape_tags_and_version_four_legacy_records_reject_unknown_or_missing_fields() {
    let base = serde_json::to_value(shape_snapshot()).unwrap();
    for fault in 0..6 {
        let mut value = base.clone();
        let shape = &mut value["CalibratedShapeSnapshot"]["visuals"][1];
        match fault {
            0 => {
                shape.as_object_mut().unwrap().remove("geometry");
            }
            1 => {
                shape["geometry"] = serde_json::json!({"Capsule":{"radius":1.0,"length":2.0}});
            }
            2 => {
                shape["geometry"]["Cylinder"]["unexpected"] = serde_json::json!(true);
            }
            3 => {
                shape["geometry"]["Cylinder"]
                    .as_object_mut()
                    .unwrap()
                    .remove("length");
            }
            4 => {
                shape["size"] = serde_json::json!([2.0, 2.0, 2.0]);
            }
            _ => {
                value["CalibratedShapeSnapshot"]["depth"] = serde_json::json!(true);
            }
        }
        reject_shape_json(value);
    }
    let mut legacy = serde_json::to_value(depth_snapshot()).unwrap();
    legacy["CalibratedDepthSnapshot"]["visuals"][0]["geometry"] =
        serde_json::json!({"Cylinder":{"radius":1.0,"length":2.0}});
    reject_shape_json(legacy);
    let mut legacy = serde_json::to_value(depth_snapshot()).unwrap();
    legacy["CalibratedDepthSnapshot"]["shape_visuals"] = serde_json::json!([]);
    reject_shape_json(legacy);
    let data = serde_json::to_string(&base).unwrap();
    assert!(data.contains("\"radius\":1.0"));
    let data = data.replace("\"radius\":1.0", "\"radius\":1.0,\"radius\":2.0");
    let mut frame = (data.len() as u32).to_le_bytes().to_vec();
    frame.extend(data.bytes());
    assert!(
        read_request(&mut frame.as_slice()).is_err(),
        "duplicate geometry fields are not a fallback"
    );
}
#[test]
fn mixed_shape_wire_keeps_visual_count_and_all_finite_value_guards() {
    for fault in 0..10 {
        let mut request = shape_snapshot();
        let Request::CalibratedShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
            ..
        } = &mut request
        else {
            unreachable!()
        };
        match fault {
            0 => *request_id = 0,
            1 => stamp.nanoseconds = 1_000_000_000,
            2 => origin[1] = f64::INFINITY,
            3 => visuals[1].id = 0,
            4 => visuals[1].translation[0] = f64::NAN,
            5 => visuals[1].rotation[2] = f64::INFINITY,
            6 => visuals[1].color[1] = f32::NAN,
            7 => {
                visuals[1].geometry = Geometry::Cylinder {
                    radius: f64::INFINITY,
                    length: 2.0,
                }
            }
            8 => {
                visuals[0].geometry = Geometry::Box {
                    size: [f64::NAN; 3],
                }
            }
            _ => camera.fx = f64::NAN,
        }
        assert!(!request.wire_valid());
        let mut out = Vec::new();
        assert!(write_request(&mut out, &request).is_err());
        assert!(out.is_empty());
    }
    let mut request = shape_snapshot();
    let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request else {
        unreachable!()
    };
    let template = visuals[1].clone();
    *visuals = (1..=MAX_VISUALS as u64)
        .map(|id| ShapeVisual {
            id,
            ..template.clone()
        })
        .collect();
    assert!(request.wire_valid());
    let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request else {
        unreachable!()
    };
    visuals.push(ShapeVisual {
        id: MAX_VISUALS as u64 + 1,
        ..template
    });
    assert!(!request.wire_valid());
}

fn sphere_shape_snapshot() -> Request {
    let mut request = shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        visuals.push(ShapeVisual {
            id: 3,
            translation: [1e12 + 1.25, -1e12 + 0.5, 2.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
            geometry: Geometry::Sphere { radius: 1.25 },
            color: [0.0, 1.0, 0.0],
        });
    }
    request
}

#[test]
fn version_five_sphere_wire_preserves_mixed_shapes_and_exact_old_payloads() {
    assert_eq!(PROTOCOL_VERSION, 11);
    let request = sphere_shape_snapshot();
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let mixed: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    let old = serde_json::to_value(shape_snapshot()).unwrap();
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][0],
        old["CalibratedShapeSnapshot"]["visuals"][0]
    );
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][1],
        old["CalibratedShapeSnapshot"]["visuals"][1]
    );
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][2]["geometry"],
        serde_json::json!({"Sphere":{"radius":1.25}})
    );
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][2]["translation"],
        serde_json::json!([1e12 + 1.25, -1e12 + 0.5, 2.0])
    );
    let Request::CalibratedDepthSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        ..
    } = depth_snapshot()
    else {
        unreachable!()
    };
    let legacy_box = Request::Snapshot {
        request_id,
        stamp,
        origin,
        visuals,
    };
    for legacy in [legacy_box, depth_snapshot()] {
        let mut encoded = Vec::new();
        write_request(&mut encoded, &legacy).unwrap();
        assert_eq!(&encoded[4..], serde_json::to_vec(&legacy).unwrap());
        assert!(
            !std::str::from_utf8(&encoded[4..])
                .unwrap()
                .contains("geometry")
        );
    }
}

#[test]
fn sphere_wire_rejects_unknown_missing_duplicate_and_nonfinite_geometry() {
    let base = serde_json::to_value(sphere_shape_snapshot()).unwrap();
    for geometry in [
        serde_json::json!({"Sphere":{}}),
        serde_json::json!({"Sphere":{"radius":1.25,"length":2.0}}),
        serde_json::json!({"Sphere":{"radius":null}}),
        serde_json::json!({"Sphere":{"radius":"1.25"}}),
        serde_json::json!({"Capsule":{"radius":1.25}}),
        serde_json::json!({"Sphere":{"radius":1.25},"Box":{"size":[1.0,1.0,1.0]}}),
    ] {
        let mut value = base.clone();
        value["CalibratedShapeSnapshot"]["visuals"][2]["geometry"] = geometry;
        reject_shape_json(value);
    }
    let raw = serde_json::to_string(&base)
        .unwrap()
        .replace("\"radius\":1.25", "\"radius\":1.25,\"radius\":2.0");
    let mut frame = (raw.len() as u32).to_le_bytes().to_vec();
    frame.extend(raw.bytes());
    assert_eq!(
        read_request(&mut frame.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    for radius in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut request = sphere_shape_snapshot();
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[2].geometry = Geometry::Sphere { radius };
        }
        let mut bytes = Vec::new();
        assert!(!request.wire_valid());
        assert!(write_request(&mut bytes, &request).is_err());
        assert!(bytes.is_empty());
    }
}

#[test]
fn sphere_wire_shares_total_visual_cap_and_preserves_semantic_preflight_boundary() {
    let mut request = sphere_shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        let kinds = visuals.clone();
        *visuals = (1..=MAX_VISUALS as u64)
            .map(|id| ShapeVisual {
                id,
                ..kinds[(id as usize - 1) % 3].clone()
            })
            .collect();
    }
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        let extra = visuals[2].clone();
        visuals.push(ShapeVisual {
            id: MAX_VISUALS as u64 + 1,
            ..extra
        });
    }
    wire.clear();
    assert!(write_request(&mut wire, &request).is_err());
    assert!(wire.is_empty());
    // The wire checks finite numbers. Renderer preflight owns positive dimensions,
    // representable scaling, unique IDs and scene-state purity as before M66.
    for radius in [0.0, -1.0, 1e-100, f64::MAX] {
        let mut request = sphere_shape_snapshot();
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[2].geometry = Geometry::Sphere { radius };
        }
        assert!(request.wire_valid());
    }
}

fn ellipsoid_shape_snapshot() -> Request {
    let mut request = sphere_shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        visuals.push(ShapeVisual {
            id: 4,
            translation: [1e12 + 1.25, -1e12 + 0.5, 2.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
            geometry: Geometry::Ellipsoid {
                radii: [0.5, 1.5, 0.75],
            },
            color: [1.0, 0.0, 0.0],
        });
    }
    request
}

#[test]
fn version_six_ellipsoid_wire_preserves_semiaxes_and_every_old_shape_payload() {
    assert_eq!(PROTOCOL_VERSION, 11);
    let request = ellipsoid_shape_snapshot();
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let mixed: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    let old = serde_json::to_value(sphere_shape_snapshot()).unwrap();
    for index in 0..3 {
        assert_eq!(
            mixed["CalibratedShapeSnapshot"]["visuals"][index],
            old["CalibratedShapeSnapshot"]["visuals"][index]
        );
    }
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][3]["geometry"],
        serde_json::json!({"Ellipsoid":{"radii":[0.5,1.5,0.75]}})
    );
    assert_eq!(
        mixed["CalibratedShapeSnapshot"]["visuals"][3]["translation"],
        serde_json::json!([1e12 + 1.25, -1e12 + 0.5, 2.0])
    );
}

#[test]
fn planes_travel_with_a_finite_size() {
    let with = |size| {
        let mut request = ellipsoid_shape_snapshot();
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[3].geometry = Geometry::Plane { size };
        }
        request
    };
    let request = with([100.0, 0.5]);
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    assert!(!with([100.0, f64::INFINITY]).wire_valid());
}

#[test]
fn a_snapshot_holds_4096_visuals() {
    assert_eq!(MAX_VISUALS, 4096);
}

#[test]
fn lighting_travels_with_finite_values_and_a_bounded_number_of_lights() {
    let with = |lighting: Lighting| {
        let mut request = ellipsoid_shape_snapshot();
        if let Request::CalibratedShapeSnapshot { lighting: to, .. } = &mut request {
            *to = Some(Box::new(lighting));
        }
        request
    };
    let reach = Reach {
        range: 20.0,
        linear: 0.1,
        quadratic: 0.02,
    };
    let kinds = [
        LightKind::Directional {
            direction: [0.0, 0.0, -1.0],
            casts_shadows: true,
        },
        LightKind::Point {
            position: [1.0, 2.0, 3.0],
            reach,
        },
        LightKind::Spot {
            position: [1.0, 2.0, 3.0],
            reach,
            direction: [0.0, 1.0, 0.0],
            inner_angle: 0.3,
            outer_angle: 0.8,
            falloff: 2.0,
        },
    ];
    let light = |kind| Light {
        kind,
        diffuse: [0.8, 0.7, 0.6],
        specular: [0.1, 0.2, 0.3],
    };
    let lighting = Lighting {
        ambient: [0.4; 3],
        background: [0.7; 3],
        lights: kinds.map(light).into(),
        surfaces: vec![Surface {
            id: 4,
            specular: [0.5; 3],
            emissive: [0.0, 0.1, 0.2],
            roughness: 0.25,
            casts_shadows: false,
            visible: true,
        }],
    };
    let request = with(lighting.clone());
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));

    let refuses = |change: &dyn Fn(&mut Lighting)| {
        let mut changed = lighting.clone();
        change(&mut changed);
        assert!(!with(changed.clone()).wire_valid(), "{changed:?}");
    };
    refuses(&|to| to.ambient[1] = f32::NAN);
    refuses(&|to| to.background[2] = f32::INFINITY);
    refuses(&|to| to.lights = vec![to.lights[0].clone(); 17]);
    refuses(&|to| to.lights[0].diffuse[0] = f32::NAN);
    refuses(&|to| to.lights[1].specular[0] = f32::NAN);
    refuses(&|to| to.surfaces[0].emissive[0] = f32::NAN);
    refuses(&|to| to.surfaces[0].roughness = f32::NAN);
    refuses(&|to| to.surfaces = vec![to.surfaces[0].clone(); MAX_VISUALS + 1]);
    for (index, light) in lighting.lights.iter().enumerate() {
        let value = serde_json::to_value(light).unwrap();
        let fields = value["kind"].as_object().unwrap().values().next().unwrap();
        let mut numbers = 0;
        for field in fields.as_object().unwrap().keys() {
            if field == "casts_shadows" {
                continue;
            }
            numbers += 1;
            refuses(&|to| spoil(&mut to.lights[index].kind, field));
        }
        assert_eq!(numbers, [1, 2, 6][index]);
    }
}

fn spoil(kind: &mut LightKind, field: &str) {
    let value = match (kind, field) {
        (
            LightKind::Directional { direction, .. } | LightKind::Spot { direction, .. },
            "direction",
        ) => &mut direction[1],
        (LightKind::Point { position, .. } | LightKind::Spot { position, .. }, "position") => {
            &mut position[1]
        }
        (LightKind::Point { reach, .. } | LightKind::Spot { reach, .. }, "reach") => {
            &mut reach.linear
        }
        (LightKind::Spot { inner_angle, .. }, "inner_angle") => inner_angle,
        (LightKind::Spot { outer_angle, .. }, "outer_angle") => outer_angle,
        (LightKind::Spot { falloff, .. }, "falloff") => falloff,
        other => panic!("{other:?}"),
    };
    *value = f64::NAN;
}

#[test]
fn meshes_travel_as_a_bounded_path_and_a_finite_scale() {
    let with = |path: String, scale| {
        let mut request = ellipsoid_shape_snapshot();
        if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
            visuals[3].geometry = Geometry::Mesh {
                path,
                scale,
                own_materials: true,
            };
        }
        request
    };
    let request = with("/a b/\u{e9}.stl".to_owned(), [0.001, 1.0, 2.0]);
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    assert!(with("m".repeat(4096), [1.0; 3]).wire_valid());
    assert!(!with("m".repeat(4097), [1.0; 3]).wire_valid());
    assert!(!with("m".to_owned(), [1.0, f64::NAN, 1.0]).wire_valid());

    // As many visuals as a snapshot holds, each with a path as long as one can be.
    let mut full = with("m".repeat(4096), [0.1; 3]);
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut full {
        let mesh = visuals[3].clone();
        *visuals = (1..=MAX_VISUALS as u64)
            .map(|id| ShapeVisual { id, ..mesh.clone() })
            .collect();
    }
    let mut wire = Vec::new();
    write_request(&mut wire, &full).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(full));
}

#[test]
fn ellipsoid_wire_rejects_malformed_or_nonfinite_semiaxes_before_any_bytes() {
    let base = serde_json::to_value(ellipsoid_shape_snapshot()).unwrap();
    for geometry in [
        serde_json::json!({"Ellipsoid":{}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,1.5]}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,1.5,0.75,1.0]}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,null,0.75]}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,"1.5",0.75]}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,1.5,0.75],"radius":1.0}}),
        serde_json::json!({"Ellipsoid":{"radii":[0.5,1.5,0.75]},"Sphere":{"radius":1.0}}),
    ] {
        let mut value = base.clone();
        value["CalibratedShapeSnapshot"]["visuals"][3]["geometry"] = geometry;
        reject_shape_json(value);
    }
    let raw = serde_json::to_string(&base).unwrap().replace(
        "\"radii\":[0.5,1.5,0.75]",
        "\"radii\":[0.5,1.5,0.75],\"radii\":[1.0,1.0,1.0]",
    );
    let mut frame = (raw.len() as u32).to_le_bytes().to_vec();
    frame.extend(raw.bytes());
    assert_eq!(
        read_request(&mut frame.as_slice()).unwrap_err().kind(),
        io::ErrorKind::InvalidData
    );
    for axis in 0..3 {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut request = ellipsoid_shape_snapshot();
            if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
                let mut radii = [0.5, 1.5, 0.75];
                radii[axis] = value;
                visuals[3].geometry = Geometry::Ellipsoid { radii };
            }
            let mut wire = Vec::new();
            assert!(!request.wire_valid());
            assert!(write_request(&mut wire, &request).is_err());
            assert!(wire.is_empty());
        }
    }
}

#[test]
fn ellipsoid_wire_keeps_shared_total_cap_and_finite_only_admission_boundary() {
    let mut request = ellipsoid_shape_snapshot();
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        let kinds = visuals.clone();
        *visuals = (1..=MAX_VISUALS as u64)
            .map(|id| ShapeVisual {
                id,
                ..kinds[(id as usize - 1) % 4].clone()
            })
            .collect();
    }
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
        let extra = visuals[3].clone();
        visuals.push(ShapeVisual {
            id: MAX_VISUALS as u64 + 1,
            ..extra
        });
    }
    wire.clear();
    assert!(write_request(&mut wire, &request).is_err());
    assert!(wire.is_empty());
    // Positivity and f32 renderability are semantic renderer checks, not codec checks.
    for axis in 0..3 {
        for value in [0.0, -1.0, 1e-100, f64::MAX] {
            let mut request = ellipsoid_shape_snapshot();
            if let Request::CalibratedShapeSnapshot { visuals, .. } = &mut request {
                let mut radii = [0.5, 1.5, 0.75];
                radii[axis] = value;
                visuals[3].geometry = Geometry::Ellipsoid { radii };
            }
            assert!(request.wire_valid());
        }
    }
}

fn depth_shape_snapshot() -> Request {
    let Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        ..
    } = ellipsoid_shape_snapshot()
    else {
        unreachable!()
    };
    Request::CalibratedDepthShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
    }
}

#[test]
fn version_seven_depth_shapes_preserve_all_geometries_and_legacy_depth_bytes() {
    assert_eq!(PROTOCOL_VERSION, 11);
    let request = depth_shape_snapshot();
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let value: serde_json::Value = serde_json::from_slice(&wire[4..]).unwrap();
    let rgb = serde_json::to_value(ellipsoid_shape_snapshot()).unwrap();
    assert_eq!(
        value["CalibratedDepthShapeSnapshot"],
        rgb["CalibratedShapeSnapshot"]
    );
    let legacy = depth_snapshot();
    wire.clear();
    write_request(&mut wire, &legacy).unwrap();
    assert_eq!(&wire[4..], serde_json::to_vec(&legacy).unwrap());
    assert!(
        !std::str::from_utf8(&wire[4..])
            .unwrap()
            .contains("geometry")
    );
    let mut reply = Vec::new();
    let depth = Reply::DepthFrame {
        request_id: 1,
        stamp: Stamp {
            epoch: 2,
            seconds: 3,
            nanoseconds: 4,
        },
        metres_le: [1.25_f32.to_le_bytes(), f32::INFINITY.to_le_bytes()]
            .into_iter()
            .cycle()
            .take(64 * 64)
            .flatten()
            .collect(),
    };
    write_reply(&mut reply, &depth).unwrap();
    assert_eq!(read_reply(&mut reply.as_slice()).unwrap(), Some(depth));
}

#[test]
fn depth_shape_wire_rejects_malformed_and_nonfinite_inputs_before_writing() {
    let base = serde_json::to_value(depth_shape_snapshot()).unwrap();
    for fault in 0..7 {
        let mut value = base.clone();
        let body = value["CalibratedDepthShapeSnapshot"]
            .as_object_mut()
            .unwrap();
        match fault {
            0 => {
                body.remove("camera");
            }
            1 => {
                body.insert("unexpected".into(), serde_json::json!(true));
            }
            2 => {
                body.get_mut("visuals").unwrap()[3]["geometry"] =
                    serde_json::json!({"Ellipsoid":{"radii":[0.5,0.6]}})
            }
            3 => {
                body.get_mut("visuals").unwrap()[3]["geometry"] =
                    serde_json::json!({"Ellipsoid":{"radii":[0.5,0.6,null]}})
            }
            4 => {
                body.get_mut("visuals").unwrap()[1]["geometry"] =
                    serde_json::json!({"Cylinder":{"radius":0.5}})
            }
            5 => {
                body.get_mut("visuals").unwrap()[2]["geometry"] =
                    serde_json::json!({"Sphere":{"radius":0.5,"extra":0}})
            }
            _ => {
                body.remove("origin");
            }
        }
        reject_shape_json(value);
    }
    let json = serde_json::to_string(&base).unwrap();
    let request_id = base["CalibratedDepthShapeSnapshot"]["request_id"]
        .as_u64()
        .unwrap();
    let member = format!("\"request_id\":{request_id}");
    assert_eq!(json.matches(&member).count(), 1);
    let duplicate = json.replacen(&member, &format!("{member},{member}"), 1);
    assert_ne!(duplicate, json);
    let mut frame = (duplicate.len() as u32).to_le_bytes().to_vec();
    frame.extend(duplicate.bytes());
    assert!(read_request(&mut frame.as_slice()).is_err());
    for axis in 0..3 {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut request = depth_shape_snapshot();
            if let Request::CalibratedDepthShapeSnapshot { visuals, .. } = &mut request {
                let mut radii = [0.5, 0.6, 0.35];
                radii[axis] = value;
                visuals[3].geometry = Geometry::Ellipsoid { radii };
            }
            let mut bytes = Vec::new();
            assert!(!request.wire_valid());
            assert!(write_request(&mut bytes, &request).is_err());
            assert!(bytes.is_empty());
        }
    }
}

#[test]
fn depth_shapes_share_visual_cap_and_keep_finite_only_wire_admission() {
    let mut request = depth_shape_snapshot();
    if let Request::CalibratedDepthShapeSnapshot { visuals, .. } = &mut request {
        let kinds = visuals.clone();
        *visuals = (1..=MAX_VISUALS as u64)
            .map(|id| ShapeVisual {
                id,
                ..kinds[(id as usize - 1) % 4].clone()
            })
            .collect();
    }
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert_eq!(
        read_request(&mut wire.as_slice()).unwrap().as_ref(),
        Some(&request)
    );
    if let Request::CalibratedDepthShapeSnapshot { visuals, .. } = &mut request {
        let extra = visuals[3].clone();
        visuals.push(ShapeVisual {
            id: MAX_VISUALS as u64 + 1,
            ..extra
        });
    }
    wire.clear();
    assert!(write_request(&mut wire, &request).is_err());
    assert!(wire.is_empty());
    for axis in 0..3 {
        for value in [0.0, -1.0, 1e-100, f64::MAX] {
            let mut request = depth_shape_snapshot();
            if let Request::CalibratedDepthShapeSnapshot { visuals, .. } = &mut request {
                let mut radii = [0.5, 0.6, 0.35];
                radii[axis] = value;
                visuals[3].geometry = Geometry::Ellipsoid { radii };
            }
            assert!(
                request.wire_valid(),
                "renderer owns finite semantic dimension refusal"
            );
        }
    }
}

#[test]
fn replies_of_any_supported_size_cross_the_wire_with_valid_depth() {
    let stamp = Stamp {
        epoch: 7,
        seconds: 2,
        nanoseconds: 3,
    };
    for (depth, width, height) in [
        (false, 320, 240),
        (true, 320, 240),
        (false, 65, 1),
        (true, 1280, 800),
        (false, 4096, 976),
    ] {
        let size = width * height;
        let reply = if depth {
            Reply::SizedDepthFrame {
                request_id: 9,
                stamp,
                width,
                height,
                metres_le: [f32::INFINITY, f32::NEG_INFINITY]
                    .map(f32::to_le_bytes)
                    .concat()
                    .repeat(size as usize / 2),
            }
        } else {
            Reply::SizedFrame {
                request_id: 9,
                stamp,
                width,
                height,
                rgba: vec![255; size as usize * 4],
            }
        };
        let mut wire = Vec::new();
        write_reply(&mut wire, &reply).unwrap();
        // Pixels cost their own bytes and little more.
        assert!(wire.len() - size as usize * 4 < 300);
        assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
    }
    for (width, height, bytes) in [
        (640, 480, 0),
        (0, 0, 0),
        (4097, 1, 4097 * 4),
        (320, 240, 320 * 240 * 4 - 1),
        (320, 240, 320 * 240 * 4 + 1),
    ] {
        let reply = Reply::SizedFrame {
            request_id: 1,
            stamp,
            width,
            height,
            rgba: vec![0; bytes],
        };
        assert!(write_reply(&mut Vec::new(), &reply).is_err());
    }
    for value in [f32::NAN, 0.0, -1.0] {
        let reply = Reply::SizedDepthFrame {
            request_id: 1,
            stamp,
            width: 320,
            height: 240,
            metres_le: value.to_le_bytes().repeat(320 * 240),
        };
        assert!(write_reply(&mut Vec::new(), &reply).is_err());
    }
    assert!(read_request(&mut ((MAX_MESSAGE + 1) as u32).to_le_bytes().as_slice()).is_err());
}

#[test]
fn a_frame_that_ends_early_or_claims_too_many_pixels_is_an_error() {
    let mut wire = Vec::new();
    let reply = Reply::SizedFrame {
        request_id: 1,
        stamp: Stamp {
            epoch: 0,
            seconds: 0,
            nanoseconds: 0,
        },
        width: 5,
        height: 3,
        rgba: vec![7; 5 * 3 * 4],
    };
    write_reply(&mut wire, &reply).unwrap();
    assert_eq!(
        read_reply(&mut &wire[..wire.len() - 1]).unwrap_err().kind(),
        io::ErrorKind::UnexpectedEof
    );
    let message = String::from_utf8(wire[4..wire.len() - 60].to_vec()).unwrap();
    let claim = message.replace("\"rgba\":60", "\"rgba\":4294967295");
    assert_ne!(claim, message);
    let mut wire = (claim.len() as u32).to_le_bytes().to_vec();
    wire.extend(claim.into_bytes());
    let error = read_reply(&mut wire.as_slice()).unwrap_err();
    assert!(error.to_string().contains("too many pixels"), "{error}");
}

#[test]
fn every_snapshot_keeps_its_target_metadata_across_the_wire_and_controls_have_none() {
    let stamp = Stamp {
        epoch: 7,
        seconds: 2,
        nanoseconds: 3,
    };
    // Wire metadata remains observable even when renderer target admission will refuse it.
    for target in [[64, 64], [320, 240], [17, 9]] {
        let Request::CalibratedDepthSnapshot { mut camera, .. } = depth_snapshot() else {
            panic!("expected calibrated fixture");
        };
        camera.width = target[0];
        camera.height = target[1];
        let requests = [
            (
                Request::Snapshot {
                    request_id: 9,
                    stamp,
                    origin: [0.0; 3],
                    visuals: vec![],
                },
                [64, 64],
            ),
            (
                Request::CalibratedSnapshot {
                    request_id: 9,
                    stamp,
                    origin: [0.0; 3],
                    visuals: vec![],
                    camera: camera.clone(),
                },
                target,
            ),
            (
                Request::CalibratedDepthSnapshot {
                    request_id: 9,
                    stamp,
                    origin: [0.0; 3],
                    visuals: vec![],
                    camera: camera.clone(),
                },
                target,
            ),
            (
                Request::CalibratedShapeSnapshot {
                    request_id: 9,
                    stamp,
                    origin: [0.0; 3],
                    visuals: vec![],
                    camera: camera.clone(),
                    lighting: None,
                },
                target,
            ),
            (
                Request::CalibratedDepthShapeSnapshot {
                    request_id: 9,
                    stamp,
                    origin: [0.0; 3],
                    visuals: vec![],
                    camera,
                },
                target,
            ),
        ];
        for (request, expected) in requests {
            assert_eq!(request.dimensions(), Some(expected), "{request:?}");
            let mut wire = Vec::new();
            write_request(&mut wire, &request).unwrap();
            let decoded = read_request(&mut wire.as_slice()).unwrap().unwrap();
            assert_eq!(decoded.dimensions(), Some(expected), "{decoded:?}");
            assert_eq!(decoded, request);
        }
    }
    for request in [
        Request::Capture { request_id: 9 },
        Request::Cancel { request_id: 9 },
        Request::Shutdown,
    ] {
        assert_eq!(request.dimensions(), None, "{request:?}");
        let mut wire = Vec::new();
        write_request(&mut wire, &request).unwrap();
        let decoded = read_request(&mut wire.as_slice()).unwrap().unwrap();
        assert_eq!(decoded.dimensions(), None, "{decoded:?}");
        assert_eq!(decoded, request);
    }
}

#[test]
fn image_reply_dimensions_survive_the_wire_without_leaking_into_acknowledgments() {
    let stamp = Stamp {
        epoch: 7,
        seconds: 2,
        nanoseconds: 3,
    };
    for (reply, expected) in [
        (
            Reply::Frame {
                request_id: 9,
                stamp,
                rgba: vec![255; 64 * 64 * 4],
            },
            [64, 64],
        ),
        (
            Reply::DepthFrame {
                request_id: 9,
                stamp,
                metres_le: 1.25f32.to_le_bytes().repeat(64 * 64),
            },
            [64, 64],
        ),
        (
            Reply::SizedFrame {
                request_id: 9,
                stamp,
                width: 320,
                height: 240,
                rgba: vec![255; 320 * 240 * 4],
            },
            [320, 240],
        ),
        (
            Reply::SizedDepthFrame {
                request_id: 9,
                stamp,
                width: 320,
                height: 240,
                metres_le: 1.25f32.to_le_bytes().repeat(320 * 240),
            },
            [320, 240],
        ),
    ] {
        assert_eq!(reply.dimensions(), Some(expected));
        let mut wire = Vec::new();
        write_reply(&mut wire, &reply).unwrap();
        let decoded = read_reply(&mut wire.as_slice()).unwrap().unwrap();
        assert_eq!(decoded.dimensions(), Some(expected));
        assert_eq!(decoded, reply);
    }
    for reply in [
        Reply::Ready {
            version: PROTOCOL_VERSION,
        },
        Reply::CancelAccepted { request_id: 9 },
        Reply::SnapshotAccepted { request_id: 9 },
        Reply::Busy { request_id: 9 },
        Reply::SnapshotBusy { request_id: 9 },
        Reply::Cancelled { request_id: 9 },
        Reply::Error {
            kind: FailureKind::Capture,
            request_id: Some(9),
            message: "capture failed".into(),
        },
    ] {
        assert_eq!(reply.dimensions(), None, "{reply:?}");
        let mut wire = Vec::new();
        write_reply(&mut wire, &reply).unwrap();
        let decoded = read_reply(&mut wire.as_slice()).unwrap().unwrap();
        assert_eq!(decoded.dimensions(), None, "{decoded:?}");
        assert_eq!(decoded, reply);
    }
}

fn rgbd_snapshot() -> Request {
    let Request::CalibratedShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        ..
    } = shape_snapshot()
    else {
        unreachable!()
    };
    Request::CalibratedRgbdShapeSnapshot {
        request_id,
        stamp,
        origin,
        visuals,
        camera,
        lighting: None,
    }
}

#[test]
fn rgbd_v9_preserves_one_cut_and_both_complete_planes_within_existing_caps() {
    assert_eq!(PROTOCOL_VERSION, 11);
    let mut request = rgbd_snapshot();
    if let Request::CalibratedRgbdShapeSnapshot { visuals, .. } = &mut request {
        let original = visuals.clone();
        *visuals = (1..=MAX_VISUALS as u64)
            .map(|id| ShapeVisual {
                id,
                ..original[(id as usize - 1) % original.len()].clone()
            })
            .collect();
    }
    assert_eq!(request.dimensions(), Some([64, 64]));
    let mut wire = Vec::new();
    write_request(&mut wire, &request).unwrap();
    assert!(wire.len() <= MAX_MESSAGE + 4);
    assert_eq!(read_request(&mut wire.as_slice()).unwrap(), Some(request));
    let reply = Reply::RgbdFrame {
        request_id: u64::MAX,
        stamp: Stamp {
            epoch: u64::MAX,
            seconds: u64::MAX,
            nanoseconds: 999_999_999,
        },
        width: 101,
        height: 67,
        rgba: vec![255; 101 * 67 * 4],
        metres_le: f32::INFINITY.to_le_bytes().repeat(101 * 67),
    };
    wire.clear();
    write_reply(&mut wire, &reply).unwrap();
    assert!(wire.len() - 2 * 101 * 67 * 4 < 300);
    assert_eq!(reply.dimensions(), Some([101, 67]));
    assert_eq!(read_reply(&mut wire.as_slice()).unwrap(), Some(reply));
}

#[test]
fn rgbd_wire_rejects_skewed_offset_nonfinite_or_overfull_snapshots() {
    for case in 0..8 {
        let mut request = rgbd_snapshot();
        if let Request::CalibratedRgbdShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
            ..
        } = &mut request
        {
            match case {
                0 => *request_id = 0,
                1 => stamp.nanoseconds = 1_000_000_000,
                2 => origin[0] = f64::NAN,
                3 => camera.skew = 0.5,
                4 => camera.tx = 0.25,
                5 => camera.ty = -0.25,
                6 => camera.fx = f64::INFINITY,
                7 => *visuals = vec![visuals[0].clone(); MAX_VISUALS + 1],
                _ => unreachable!(),
            }
        }
        let mut wire = Vec::new();
        assert!(write_request(&mut wire, &request).is_err(), "case {case}");
        assert!(wire.is_empty());
    }
}

#[test]
fn rgbd_reply_rejects_every_partial_plane_invalid_depth_and_duplicate_field() {
    for case in 0..10 {
        let mut reply = Reply::RgbdFrame {
            request_id: 7,
            stamp: Stamp {
                epoch: 3,
                seconds: 2,
                nanoseconds: 1,
            },
            width: 64,
            height: 64,
            rgba: vec![255; PIXELS],
            metres_le: 1.25f32.to_le_bytes().repeat(64 * 64),
        };
        if let Reply::RgbdFrame {
            request_id,
            stamp,
            width,
            rgba,
            metres_le,
            ..
        } = &mut reply
        {
            match case {
                0 => *request_id = 0,
                1 => stamp.nanoseconds = 1_000_000_000,
                2 => {
                    rgba.pop();
                }
                3 => rgba.push(0),
                4 => {
                    metres_le.pop();
                }
                5 => metres_le.push(0),
                6..=8 => metres_le[..4]
                    .copy_from_slice(&[0.0f32, -1.0, f32::NAN][case - 6].to_le_bytes()),
                9 => *width = 63,
                _ => unreachable!(),
            }
        }
        let mut wire = Vec::new();
        assert!(write_reply(&mut wire, &reply).is_err(), "case {case}");
        assert!(wire.is_empty());
        // The decoder must enforce the same bound on an untrusted producer.
        let raw = serde_json::to_vec(&reply).unwrap();
        let mut raw_wire = (raw.len() as u32).to_le_bytes().to_vec();
        raw_wire.extend(raw);
        raw_wire.extend(reply.planes().concat());
        assert!(read_reply(&mut raw_wire.as_slice()).is_err());
    }
    let raw = br#"{"RgbdFrame":{"request_id":7,"stamp":{"epoch":0,"seconds":0,"nanoseconds":0},"width":0,"height":0,"rgba":0,"rgba":0,"metres_le":0}}"#;
    let mut wire = (raw.len() as u32).to_le_bytes().to_vec();
    wire.extend(raw);
    assert!(read_reply(&mut wire.as_slice()).is_err());
}
