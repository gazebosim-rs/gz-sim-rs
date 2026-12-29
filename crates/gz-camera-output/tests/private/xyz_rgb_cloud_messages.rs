// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_proto::prost::Message;

fn k() -> IntrinsicValues {
    IntrinsicValues {
        fx: 40.,
        fy: 36.,
        cx: 29.,
        cy: 35.,
    }
}
fn depth(value: f32) -> Vec<u8> {
    (0..4096).flat_map(|_| value.to_le_bytes()).collect()
}
fn colors() -> Vec<u8> {
    (0..4096)
        .flat_map(|i| {
            [
                (i % 251) as u8,
                ((i * 7 + 31) % 256) as u8,
                ((i * 13 + 17) % 256) as u8,
                if i % 2 == 0 { 0 } else { 255 },
            ]
        })
        .collect()
}
fn build(rgba: &[u8], metres: &[u8]) -> Result<PointCloudPacked, CameraMessageError> {
    xyz_rgb_cloud_packet(rgba, metres, Duration::new(12, 34), "sensor", 17, k())
}

#[test]
fn xyz_rgb_all_pixels_preserve_exact_xyz_and_independent_oblique_geometry_and_color() {
    let rgba = colors();
    let mut metres = Vec::new();
    let mut expected = Vec::new();
    for row in 0..64 {
        for column in 0..64 {
            // Authored plane X + Y/5 - 3Z/20 = 4, independent ray intersection.
            let ray = [
                1.,
                (29. - (f64::from(column) + 0.5)) / 40.,
                (35. - (f64::from(row) + 0.5)) / 36.,
            ];
            let distance = 4. / (ray[0] + ray[1] / 5. - 3. * ray[2] / 20.);
            metres.extend_from_slice(&(distance as f32).to_le_bytes());
            expected.push(ray.map(|component| component * distance));
        }
    }
    let packet = build(&rgba, &metres).unwrap();
    let legacy = xyz_cloud_packet(&metres, Duration::new(12, 34), "sensor", 17, k()).unwrap();
    assert_eq!(legacy.point_step, 12);
    assert_eq!(legacy.data.len(), 49152);
    for (i, point) in packet.data.chunks_exact(15).enumerate() {
        assert_eq!(
            &point[..12],
            &legacy.data[i * 12..i * 12 + 12],
            "exact XYZ pixel {i}"
        );
        assert_eq!(
            &point[12..],
            &rgba[i * 4..i * 4 + 3],
            "actual RGB pixel {i}"
        );
        for axis in 0..3 {
            let actual = f32::from_le_bytes(point[axis * 4..axis * 4 + 4].try_into().unwrap());
            let bound = 4. * f64::from(f32::EPSILON) * expected[i][axis].abs().max(1.);
            assert!(
                (f64::from(actual) - expected[i][axis]).abs() <= bound,
                "pixel {i} axis {axis}: {actual} expected {:?}",
                expected[i]
            );
        }
    }
    assert_eq!(packet.header, legacy.header);
    assert!(packet.is_dense && !packet.is_bigendian);
}

#[test]
fn xyz_rgb_six_fields_and_unaligned_stride_have_literal_canonical_wire_values() {
    let packet = build(&colors(), &depth(2.)).unwrap();
    assert_eq!(
        (
            packet.width,
            packet.height,
            packet.point_step,
            packet.row_step,
            packet.data.len()
        ),
        (64, 64, 15, 960, 61440)
    );
    assert_eq!(
        packet
            .field
            .iter()
            .map(|f| (f.name.as_str(), f.offset, f.datatype, f.count))
            .collect::<Vec<_>>(),
        [
            ("x", 0, 6, 1),
            ("y", 4, 6, 1),
            ("z", 8, 6, 1),
            ("r", 12, 1, 1),
            ("g", 13, 1, 1),
            ("b", 14, 1, 1)
        ]
    );
    // Exact canonical Field varints: name, offset, UINT8=1, count. No ROS enum.
    assert_eq!(
        packet.field[3].encode_to_vec(),
        [10, 1, b'r', 16, 12, 24, 1, 32, 1]
    );
    let rgba = colors();
    for i in [0, 1, 63, 64, 65, 4095] {
        let base = i * 15;
        assert_eq!(&packet.data[base..base + 4], &2_f32.to_le_bytes());
        assert_eq!(&packet.data[base + 12..base + 15], &rgba[i * 4..i * 4 + 3]);
    }
    assert_eq!(
        packet.header.as_ref().unwrap().stamp,
        Some(Time { sec: 12, nsec: 34 })
    );
    assert_eq!(packet.header.as_ref().unwrap().data[0].key, "frame_id");
    assert_eq!(packet.header.as_ref().unwrap().data[0].value, ["sensor"]);
    assert_eq!(packet.header.as_ref().unwrap().data[1].value, ["17"]);
    assert_eq!(
        PointCloudPacked::decode(packet.encode_to_vec().as_slice()).unwrap(),
        packet
    );
}

#[test]
fn xyz_rgb_no_hit_keeps_captured_colors_and_alpha_never_changes_cloud_bytes() {
    let rgba = colors();
    for all_missing in [false, true] {
        let mut metres = depth(if all_missing { f32::INFINITY } else { 2. });
        for i in [0, 1, 63, 64, 2048, 4095] {
            metres[i * 4..i * 4 + 4].copy_from_slice(&f32::INFINITY.to_le_bytes());
        }
        let packet = build(&rgba, &metres).unwrap();
        assert!(!packet.is_dense);
        for (i, point) in packet.data.chunks_exact(15).enumerate() {
            assert_eq!(&point[12..], &rgba[i * 4..i * 4 + 3]);
            if metres[i * 4..i * 4 + 4] == f32::INFINITY.to_le_bytes() {
                for word in point[..12].chunks_exact(4) {
                    assert_eq!(word, [0, 0, 128, 127]);
                }
            }
        }
        let mut changed = rgba.clone();
        for alpha in changed.iter_mut().skip(3).step_by(4) {
            *alpha ^= 255;
        }
        assert_eq!(build(&changed, &metres).unwrap(), packet);
    }
}

#[test]
fn xyz_rgb_complete_plane_lengths_and_every_invalid_depth_position_refuse() {
    let rgba = colors();
    let metres = depth(2.);
    for length in [0, 16383, 16385] {
        assert_eq!(
            build(&vec![0; length], &metres),
            Err(CameraMessageError::InvalidFrame)
        );
        assert_eq!(
            build(&rgba, &vec![0; length]),
            Err(CameraMessageError::InvalidDepthFrame)
        );
    }
    for value in [f32::NAN, f32::NEG_INFINITY, 0., -0., -1.] {
        for i in [0, 2048, 4095] {
            let mut bad = metres.clone();
            bad[i * 4..i * 4 + 4].copy_from_slice(&value.to_le_bytes());
            assert_eq!(
                build(&rgba, &bad),
                Err(CameraMessageError::InvalidDepthFrame),
                "value {value} pixel {i}"
            );
        }
    }
}

#[test]
fn xyz_rgb_calibration_and_finite_overflow_refuse_even_at_final_or_no_hit_pixels() {
    let rgba = colors();
    for field in 0..4 {
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut values = [40., 36., 29., 35.];
            values[field] = value;
            let [fx, fy, cx, cy] = values;
            assert_eq!(
                xyz_rgb_cloud_packet(
                    &rgba,
                    &depth(f32::INFINITY),
                    Duration::ZERO,
                    "sensor",
                    0,
                    IntrinsicValues { fx, fy, cx, cy }
                ),
                Err(CameraMessageError::InvalidIntrinsics)
            );
        }
    }
    for value in [0., -1.] {
        for fx in [true, false] {
            let mut calibration = k();
            if fx {
                calibration.fx = value;
            } else {
                calibration.fy = value;
            }
            assert_eq!(
                xyz_rgb_cloud_packet(&rgba, &depth(2.), Duration::ZERO, "sensor", 0, calibration),
                Err(CameraMessageError::InvalidIntrinsics)
            );
        }
    }
    let mut metres = depth(f32::INFINITY);
    metres[4095 * 4..].copy_from_slice(&f32::MAX.to_le_bytes());
    for calibration in [
        IntrinsicValues {
            fx: f64::MIN_POSITIVE,
            ..k()
        },
        IntrinsicValues { fx: 1e-100, ..k() },
        IntrinsicValues {
            cx: f64::MAX,
            ..k()
        },
    ] {
        assert_eq!(
            xyz_rgb_cloud_packet(&rgba, &metres, Duration::ZERO, "sensor", 0, calibration),
            Err(CameraMessageError::InvalidXyzPoint)
        );
    }
}

#[test]
fn xyz_rgb_maximum_timestamp_sequence_and_dense_envelope_are_preserved() {
    let rgba = colors();
    let stamp = Duration::new(i64::MAX as u64, 999_999_999);
    let finite =
        xyz_rgb_cloud_packet(&rgba, &depth(2.), stamp, "loaded_sensor", u64::MAX, k()).unwrap();
    let missing = xyz_rgb_cloud_packet(
        &rgba,
        &depth(f32::INFINITY),
        stamp,
        "loaded_sensor",
        u64::MAX,
        k(),
    )
    .unwrap();
    assert_eq!(
        finite.header.as_ref().unwrap().stamp,
        Some(Time {
            sec: i64::MAX,
            nsec: 999_999_999
        })
    );
    assert_eq!(
        finite.header.as_ref().unwrap().data[1].value,
        [u64::MAX.to_string()]
    );
    assert_eq!(finite.encoded_len(), missing.encoded_len() + 2);
    assert!(finite.encoded_len() > 61440);
    assert_eq!(
        xyz_rgb_cloud_packet(
            &rgba,
            &depth(2.),
            Duration::new(i64::MAX as u64 + 1, 0),
            "loaded_sensor",
            u64::MAX,
            k()
        ),
        Err(CameraMessageError::TimeRange)
    );
}

#[test]
fn a_wide_image_keeps_its_rows_and_projects_through_its_own_center() {
    let size = [5, 3];
    let mut metres = 2.0f32.to_le_bytes().repeat(15);
    metres[14 * 4..].copy_from_slice(&4.0f32.to_le_bytes());
    let rgba: Vec<u8> = (0..60).collect();
    let k = IntrinsicValues {
        fx: 2.0,
        fy: 2.0,
        cx: 2.5,
        cy: 1.5,
    };
    let packet =
        xyz_rgb_cloud_packet_at_size(&rgba, &metres, Duration::ZERO, "sensor", 0, k, size).unwrap();
    assert_eq!((packet.width, packet.height), (5, 3));
    assert_eq!((packet.row_step, packet.data.len()), (75, 225));
    let point = |index: usize| {
        let bytes = &packet.data[index * 15..][..15];
        let axis = |i: usize| f32::from_le_bytes(bytes[i * 4..][..4].try_into().unwrap());
        (
            [axis(0), axis(1), axis(2)],
            [bytes[12], bytes[13], bytes[14]],
        )
    };
    // Up and left of the center, on it, and down and right of it.
    assert_eq!(point(0), ([2.0, 2.0, 1.0], [0, 1, 2]));
    assert_eq!(point(7), ([2.0, 0.0, 0.0], [28, 29, 30]));
    assert_eq!(point(14), ([4.0, -4.0, -2.0], [56, 57, 58]));
}
