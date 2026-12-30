// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_proto::prost::Message;

fn calibration() -> IntrinsicValues {
    IntrinsicValues {
        fx: 40.0,
        fy: 36.0,
        cx: 29.0,
        cy: 35.0,
    }
}

fn plane(value: f32) -> Vec<u8> {
    (0..4096).flat_map(|_| value.to_le_bytes()).collect()
}

fn point(packet: &PointCloudPacked, index: usize) -> [f32; 3] {
    std::array::from_fn(|axis| {
        let offset = index * 12 + axis * 4;
        f32::from_le_bytes(packet.data[offset..offset + 4].try_into().unwrap())
    })
}

#[test]
fn xyz_all_4096_points_match_an_independent_oblique_plane_and_pixel_rays() {
    // Authored sensor-local plane X + Y/5 - 3Z/20 = 4. Intersect each
    // calibrated ray independently, retaining its axial X as the input depth.
    let mut depths = Vec::new();
    let mut expected = Vec::new();
    for row in 0..64 {
        for column in 0..64 {
            let direction = [
                1.0,
                (29.0 - (f64::from(column) + 0.5)) / 40.0,
                (35.0 - (f64::from(row) + 0.5)) / 36.0,
            ];
            let distance = 4.0 / (direction[0] + direction[1] / 5.0 - 3.0 * direction[2] / 20.0);
            depths.extend_from_slice(&(distance as f32).to_le_bytes());
            expected.push(direction.map(|component| component * distance));
        }
    }
    let packet =
        xyz_cloud_packet(&depths, Duration::new(12, 34), "sensor", 17, calibration()).unwrap();
    assert_eq!(packet.data.len(), 49_152);
    assert!(packet.is_dense);
    for (index, expected) in expected.into_iter().enumerate() {
        let actual = point(&packet, index);
        assert_eq!(actual[0].to_le_bytes(), depths[index * 4..index * 4 + 4]);
        for axis in 0..3 {
            // One input-f32 rounding and one coordinate-f32 rounding; these
            // bounded rays and metre-scale points need less than four epsilons.
            let bound = 4.0 * f64::from(f32::EPSILON) * expected[axis].abs().max(1.0);
            assert!(
                (f64::from(actual[axis]) - expected[axis]).abs() <= bound,
                "point {index}, axis {axis}: {actual:?} versus {expected:?}"
            );
        }
    }
    let first = point(&packet, 0);
    let last = point(&packet, 4095);
    assert!(first[1] > 0.0 && first[2] > 0.0 && last[1] < 0.0 && last[2] < 0.0);
}

#[test]
fn xyz_has_exact_unpadded_fields_little_endian_axes_header_and_schema_bytes() {
    let intrinsics = IntrinsicValues {
        fx: 32.0,
        fy: 16.0,
        cx: 0.5,
        cy: 0.5,
    };
    let packet = xyz_cloud_packet(&plane(8.0), Duration::ZERO, "camera", 0, intrinsics).unwrap();
    assert_eq!(
        (
            packet.width,
            packet.height,
            packet.point_step,
            packet.row_step
        ),
        (64, 64, 12, 768)
    );
    assert!(!packet.is_bigendian);
    assert!(packet.is_dense);
    assert_eq!(
        packet
            .field
            .iter()
            .map(|f| (f.name.as_str(), f.offset, f.datatype, f.count))
            .collect::<Vec<_>>(),
        vec![("x", 0, 6, 1), ("y", 4, 6, 1), ("z", 8, 6, 1)]
    );
    for row in 0..64 {
        for column in 0..64 {
            let expected = [8.0_f32, -(column as f32) / 4.0, -(row as f32) / 2.0];
            let offset = (row * 64 + column) * 12;
            let bytes: Vec<_> = expected.into_iter().flat_map(f32::to_le_bytes).collect();
            assert_eq!(&packet.data[offset..offset + 12], bytes);
        }
    }
    assert_eq!(
        packet.header,
        Some(Header {
            stamp: Some(Time { sec: 0, nsec: 0 }),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec!["camera".into()]
                },
                Map {
                    key: "seq".into(),
                    value: vec!["0".into()]
                },
            ],
        })
    );
    // Literal canonical schema tags/varints, independent of generated enum
    // ordinals and Rust struct equality. No native-producer parity is implied.
    let mut expected = vec![0x0a, 32, 0x0a, 0, 0x12, 18, 0x0a, 8];
    expected.extend_from_slice(b"frame_id");
    expected.extend_from_slice(&[0x12, 6]);
    expected.extend_from_slice(b"camera");
    expected.extend_from_slice(&[0x12, 8, 0x0a, 3]);
    expected.extend_from_slice(b"seq");
    expected.extend_from_slice(&[0x12, 1, b'0']);
    expected.extend_from_slice(&[
        0x12, 7, 0x0a, 1, b'x', 0x18, 6, 0x20, 1, 0x12, 9, 0x0a, 1, b'y', 0x10, 4, 0x18, 6, 0x20,
        1, 0x12, 9, 0x0a, 1, b'z', 0x10, 8, 0x18, 6, 0x20, 1, 0x18, 64, 0x20, 64, 0x30, 12, 0x38,
        0x80, 6, 0x42, 0x80, 0x80, 3,
    ]);
    expected.extend_from_slice(&packet.data);
    expected.extend_from_slice(&[0x48, 1]);
    assert_eq!(packet.encode_to_vec(), expected);
    assert_eq!(
        PointCloudPacked::decode(expected.as_slice()).unwrap(),
        packet
    );
    assert!(packet.encoded_len() > 49_152 && packet.encoded_len() < 65_536);
}

#[test]
fn xyz_no_hit_slots_are_exact_infinity_triples_with_truthful_density() {
    let centered = IntrinsicValues {
        fx: 32.0,
        fy: 32.0,
        cx: 0.5,
        cy: 0.5,
    };
    let all =
        xyz_cloud_packet(&plane(f32::INFINITY), Duration::ZERO, "frame", 1, centered).unwrap();
    assert!(!all.is_dense);
    assert_eq!(all.data.len(), 49_152);
    for word in all.data.chunks_exact(4) {
        assert_eq!(word, [0, 0, 0x80, 0x7f]);
    }
    let near = f32::NEG_INFINITY;
    let packet = xyz_cloud_packet(&plane(near), Duration::ZERO, "frame", 1, centered).unwrap();
    assert!(!packet.is_dense);
    assert_eq!(point(&packet, 0), [near; 3]);
    let mut mixed = plane(2.0);
    for index in [0, 2048, 4095] {
        mixed[index * 4..index * 4 + 4].copy_from_slice(&f32::INFINITY.to_le_bytes());
    }
    let packet = xyz_cloud_packet(&mixed, Duration::ZERO, "frame", 2, centered).unwrap();
    assert!(!packet.is_dense);
    for index in 0..4096 {
        let actual = point(&packet, index);
        if [0, 2048, 4095].contains(&index) {
            assert!(
                actual
                    .into_iter()
                    .all(|value| value.to_bits() == 0x7f80_0000)
            );
        } else {
            assert!(actual.into_iter().all(f32::is_finite));
            assert_eq!(actual[0], 2.0);
        }
    }
}

#[test]
fn xyz_refuses_wrong_length_and_malformed_depth_at_early_middle_and_last_slots() {
    for length in [0, 1, 16_383, 16_385, 16_388] {
        assert_eq!(
            xyz_cloud_packet(&vec![0; length], Duration::ZERO, "frame", 0, calibration()),
            Err(CameraMessageError::InvalidDepthFrame)
        );
    }
    for value in [0.0, -0.0, -1.0, f32::NAN, f32::from_bits(0x7f80_0001)] {
        for index in [0, 2048, 4095] {
            let mut values = plane(1.0);
            values[index * 4..index * 4 + 4].copy_from_slice(&value.to_le_bytes());
            assert_eq!(
                xyz_cloud_packet(&values, Duration::ZERO, "frame", 0, calibration()),
                Err(CameraMessageError::InvalidDepthFrame),
                "value {value:?} at {index}"
            );
        }
    }
}

#[test]
fn xyz_refuses_invalid_intrinsics_even_when_the_depth_plane_has_only_no_hits() {
    let values = plane(f32::INFINITY);
    for axis in 0..4 {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut fields = [40.0, 36.0, 29.0, 35.0];
            fields[axis] = value;
            let [fx, fy, cx, cy] = fields;
            assert_eq!(
                xyz_cloud_packet(
                    &values,
                    Duration::ZERO,
                    "frame",
                    0,
                    IntrinsicValues { fx, fy, cx, cy }
                ),
                Err(CameraMessageError::InvalidIntrinsics)
            );
        }
    }
    for value in [0.0, -0.0, -1.0] {
        for axis in 0..2 {
            let mut fields = [40.0, 36.0, 29.0, 35.0];
            fields[axis] = value;
            let [fx, fy, cx, cy] = fields;
            assert_eq!(
                xyz_cloud_packet(
                    &values,
                    Duration::ZERO,
                    "frame",
                    0,
                    IntrinsicValues { fx, fy, cx, cy }
                ),
                Err(CameraMessageError::InvalidIntrinsics)
            );
        }
    }
}

#[test]
fn xyz_finite_hits_refuse_f64_arithmetic_and_f32_narrowing_overflow() {
    for intrinsics in [
        IntrinsicValues {
            fx: 1.0,
            fy: 1.0,
            cx: f64::MAX,
            cy: 0.5,
        },
        IntrinsicValues {
            fx: 1.0,
            fy: 1.0,
            cx: 0.5,
            cy: f64::MAX,
        },
        IntrinsicValues {
            fx: f64::MIN_POSITIVE,
            fy: 1.0,
            cx: 0.0,
            cy: 0.0,
        },
        IntrinsicValues {
            fx: 1.0,
            fy: f64::MIN_POSITIVE,
            cx: 0.0,
            cy: 0.0,
        },
    ] {
        assert_eq!(
            xyz_cloud_packet(&plane(2.0), Duration::ZERO, "frame", 0, intrinsics),
            Err(CameraMessageError::InvalidXyzPoint)
        );
    }
    let mut late = plane(1.0);
    late[4095 * 4..].copy_from_slice(&f32::MAX.to_le_bytes());
    assert_eq!(
        xyz_cloud_packet(
            &late,
            Duration::ZERO,
            "frame",
            0,
            IntrinsicValues {
                fx: 1.0,
                fy: 1.0,
                cx: 32.0,
                cy: 32.0
            },
        ),
        Err(CameraMessageError::InvalidXyzPoint)
    );
    // The sentinel branch is independent of ray multiplication, even with
    // extreme but finite intrinsics that cannot represent an actual hit.
    let packet = xyz_cloud_packet(
        &plane(f32::INFINITY),
        Duration::ZERO,
        "frame",
        0,
        IntrinsicValues {
            fx: f64::MIN_POSITIVE,
            fy: f64::MIN_POSITIVE,
            cx: f64::MAX,
            cy: f64::MAX,
        },
    )
    .unwrap();
    assert!(!packet.is_dense && point(&packet, 4095) == [f32::INFINITY; 3]);
}

#[test]
fn xyz_preserves_the_maximum_canonical_stamp_and_sequence_and_refuses_time_overflow() {
    let input = plane(1.0);
    let packet = xyz_cloud_packet(
        &input,
        Duration::new(i64::MAX as u64, 999_999_999),
        "frame",
        u64::MAX,
        calibration(),
    )
    .unwrap();
    let header = packet.header.as_ref().unwrap();
    assert_eq!(
        header.stamp,
        Some(Time {
            sec: i64::MAX,
            nsec: 999_999_999
        })
    );
    assert_eq!(
        header.data[0],
        Map {
            key: "frame_id".into(),
            value: vec!["frame".into()]
        }
    );
    assert_eq!(
        header.data[1],
        Map {
            key: "seq".into(),
            value: vec![u64::MAX.to_string()]
        }
    );
    assert_eq!(
        PointCloudPacked::decode(packet.encode_to_vec().as_slice()).unwrap(),
        packet
    );
    assert_eq!(
        xyz_cloud_packet(
            &input,
            Duration::from_secs(i64::MAX as u64 + 1),
            "frame",
            0,
            calibration()
        ),
        Err(CameraMessageError::TimeRange)
    );
}
