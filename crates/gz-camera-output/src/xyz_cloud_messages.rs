// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! CPU-only organized XYZ messages for the explicit 64 by 64 cloud mode.

use crate::camera_messages::{CameraMessageError, IntrinsicValues};
use gz_sim_proto::msgs::{
    Header, PointCloudPacked, Time,
    header::Map,
    point_cloud_packed::{Field, field::DataType},
};
use std::time::Duration;

const WIDTH: u32 = 64;
const HEIGHT: u32 = 64;
const DEPTH_BYTES: usize = 64 * 64 * 4;
const XYZ_BYTES: usize = 64 * 64 * 12;

/// Convert one complete axial-depth plane to Gazebo sensor-local XYZ metres:
/// +X forward, +Y left, +Z up. Pixel centers use the acquisition's calibration.
/// Positive-infinity depth preserves a slot as three positive infinities;
/// malformed depth or an unrepresentable finite point rejects the whole packet.
///
/// The owner supplies the loaded frame, acquisition stamp and common sequence,
/// and checks the complete encoded publication budget before any put. This
/// function neither schedules nor performs IO, rendering or world transforms.
pub fn xyz_cloud_packet(
    metres_le: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
    intrinsics: IntrinsicValues,
) -> Result<PointCloudPacked, CameraMessageError> {
    if metres_le.len() != DEPTH_BYTES {
        return Err(CameraMessageError::InvalidDepthFrame);
    }
    let IntrinsicValues { fx, fy, cx, cy } = intrinsics;
    if ![fx, fy, cx, cy].iter().all(|value| value.is_finite()) || fx <= 0.0 || fy <= 0.0 {
        return Err(CameraMessageError::InvalidIntrinsics);
    }
    let stamp = Time {
        sec: i64::try_from(acquisition.as_secs()).map_err(|_| CameraMessageError::TimeRange)?,
        nsec: acquisition.subsec_nanos() as i32,
    };
    let mut data = Vec::with_capacity(XYZ_BYTES);
    let mut is_dense = true;
    for (index, word) in metres_le.chunks_exact(4).enumerate() {
        let depth = f32::from_le_bytes(word.try_into().expect("four-byte chunk"));
        if depth.is_nan() || depth <= 0.0 {
            return Err(CameraMessageError::InvalidDepthFrame);
        }
        if depth == f32::INFINITY {
            // Do not multiply infinity by a zero pixel-ray component.
            is_dense = false;
            for _ in 0..3 {
                data.extend_from_slice(&f32::INFINITY.to_le_bytes());
            }
            continue;
        }
        let depth = f64::from(depth);
        let column = (index % WIDTH as usize) as f64 + 0.5;
        let row = (index / WIDTH as usize) as f64 + 0.5;
        let point = [depth, -(column - cx) * depth / fx, -(row - cy) * depth / fy];
        for coordinate in point {
            let narrowed = coordinate as f32;
            if !coordinate.is_finite() || !narrowed.is_finite() {
                return Err(CameraMessageError::InvalidXyzPoint);
            }
            data.extend_from_slice(&narrowed.to_le_bytes());
        }
    }
    Ok(PointCloudPacked {
        header: Some(Header {
            stamp: Some(stamp),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![frame_id.into()],
                },
                Map {
                    key: "seq".into(),
                    value: vec![sequence.to_string()],
                },
            ],
        }),
        field: ["x", "y", "z"]
            .into_iter()
            .enumerate()
            .map(|(index, name)| Field {
                name: name.into(),
                offset: index as u32 * 4,
                datatype: DataType::Float32 as i32,
                count: 1,
            })
            .collect(),
        width: WIDTH,
        height: HEIGHT,
        is_bigendian: false,
        point_step: 12,
        row_step: 768,
        data,
        is_dense,
    })
}

/// Add actual same-cut RGB octets to the unchanged R12 XYZ projection.
/// Six explicit fields use an unpadded 15-byte stride; alpha is ignored,
/// including at no-hit pixels. No cast requires native float alignment.
pub fn xyz_rgb_cloud_packet(
    rgba: &[u8],
    metres_le: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
    intrinsics: IntrinsicValues,
) -> Result<PointCloudPacked, CameraMessageError> {
    if rgba.len() != DEPTH_BYTES {
        return Err(CameraMessageError::InvalidFrame);
    }
    let mut packet = xyz_cloud_packet(metres_le, acquisition, frame_id, sequence, intrinsics)?;
    let mut data = Vec::with_capacity(64 * 64 * 15);
    for (point, color) in packet.data.chunks_exact(12).zip(rgba.chunks_exact(4)) {
        data.extend_from_slice(point);
        data.extend_from_slice(&color[..3]);
    }
    for (index, name) in ["r", "g", "b"].into_iter().enumerate() {
        packet.field.push(Field {
            name: name.into(),
            offset: 12 + index as u32,
            datatype: DataType::Uint8 as i32,
            count: 1,
        });
    }
    packet.data = data;
    packet.point_step = 15;
    packet.row_step = 960;
    Ok(packet)
}

#[cfg(test)]
#[path = "../tests/private/xyz_cloud_messages.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/xyz_rgb_cloud_messages.rs"]
mod rgb_tests;
