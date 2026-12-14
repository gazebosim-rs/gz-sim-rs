// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! CPU-only messages for the bounded64×64/scalar320×240 RGB and metric-depth camera domain.
//!
//! These functions do not schedule sensors, create publishers or start a renderer.

use gz_sim_proto::msgs::{
    CameraInfo, Header, Image, PixelFormatType, Time,
    camera_info::{Distortion, Intrinsics, Projection, distortion::DistortionModelType},
    header::Map,
};
use std::time::Duration;

const WIDTH: u32 = 64;
const HEIGHT: u32 = 64;
const RGBA_BYTES: usize = 64 * 64 * 4;
const RGB_BYTES: usize = 64 * 64 * 3;

/// Validated by the caller's camera projection before use for rendering.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct IntrinsicValues {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum CameraMessageError {
    #[error("expected one admitted target with an exact RGBA byte count")]
    InvalidFrame,
    #[error(
        "expected one admitted little-endian f32 depth target with positive metres or positive infinity"
    )]
    InvalidDepthFrame,
    #[error("finite depth must produce finite f32 XYZ coordinates")]
    InvalidXyzPoint,
    #[error("camera intrinsics must be finite with positive focal lengths")]
    InvalidIntrinsics,
    #[error("camera projection must be finite with positive focal lengths")]
    InvalidProjection,
    #[error("acquisition timestamp exceeds protobuf seconds range")]
    TimeRange,
}

fn stamp(time: Duration) -> Result<Time, CameraMessageError> {
    Ok(Time {
        sec: i64::try_from(time.as_secs()).map_err(|_| CameraMessageError::TimeRange)?,
        nsec: time.subsec_nanos() as i32,
    })
}

fn header(stamp: Time, frame_id: &str, sequence: Option<u64>) -> Header {
    let mut data = vec![Map {
        key: "frame_id".into(),
        value: vec![frame_id.into()],
    }];
    if let Some(sequence) = sequence {
        data.push(Map {
            key: "seq".into(),
            value: vec![sequence.to_string()],
        });
    }
    Header {
        stamp: Some(stamp),
        data,
    }
}

/// Convert an acquired RGBA frame to RGB. The caller owns sequence advancement
/// and supplies the acquisition time, independently of readback completion.
pub fn image_packet(
    rgba: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
) -> Result<Image, CameraMessageError> {
    image_packet_at_size(rgba, acquisition, frame_id, sequence, [WIDTH, HEIGHT])
}

/// Dimension-aware scalar image; only the two admitted targets are accepted.
pub fn image_packet_at_size(
    rgba: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
    [width, height]: [u32; 2],
) -> Result<Image, CameraMessageError> {
    if !gz_render_protocol::supported_dimensions(width, height)
        || rgba.len()
            != if width == WIDTH {
                RGBA_BYTES
            } else {
                (width * height * 4) as usize
            }
    {
        return Err(CameraMessageError::InvalidFrame);
    }
    let stamp = stamp(acquisition)?;
    let mut data = Vec::with_capacity(if width == WIDTH {
        RGB_BYTES
    } else {
        (width * height * 3) as usize
    });
    for pixel in rgba.chunks_exact(4) {
        data.extend_from_slice(&pixel[..3]);
    }
    Ok(Image {
        header: Some(header(stamp, frame_id, Some(sequence))),
        width,
        height,
        step: width * 3,
        data,
        pixel_format_type: PixelFormatType::RgbInt8 as i32,
    })
}

/// Publish axial metres directly as canonical R_FLOAT32 pixels. Background and
/// far clipping are positive infinity; zero, negative and NaN samples are invalid.
pub fn depth_image_packet(
    metres_le: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
) -> Result<Image, CameraMessageError> {
    depth_image_packet_at_size(metres_le, acquisition, frame_id, sequence, [WIDTH, HEIGHT])
}

/// Dimension-aware scalar metric depth with the legacy value semantics.
pub fn depth_image_packet_at_size(
    metres_le: &[u8],
    acquisition: Duration,
    frame_id: &str,
    sequence: u64,
    [width, height]: [u32; 2],
) -> Result<Image, CameraMessageError> {
    if !gz_render_protocol::supported_dimensions(width, height)
        || metres_le.len() != (width * height * 4) as usize
        || metres_le.chunks_exact(4).any(|word| {
            let value = f32::from_le_bytes(word.try_into().expect("four-byte chunk"));
            value.is_nan() || value <= 0.0
        })
    {
        return Err(CameraMessageError::InvalidDepthFrame);
    }
    Ok(Image {
        header: Some(header(stamp(acquisition)?, frame_id, Some(sequence))),
        width,
        height,
        step: width * 4,
        data: metres_le.to_vec(),
        pixel_format_type: PixelFormatType::RFloat32 as i32,
    })
}

/// Produce native-shaped monocular camera information for the admitted
/// zero-distortion domain, with P derived from the selected intrinsics.
/// Pinned native CameraInfo keeps zero offdiagonals even when rendering uses skew.
/// No topic is advertised.
pub fn camera_info_packet(
    acquisition: Duration,
    frame_id: &str,
    intrinsics: IntrinsicValues,
) -> Result<CameraInfo, CameraMessageError> {
    camera_info_packet_with_projection(acquisition, frame_id, intrinsics, intrinsics)
}

/// Produce canonical monocular CameraInfo with separately selected K and P.
/// Published matrices have zero offdiagonals, matching the pinned native
/// CameraInfo omission of rendering skew. P has zero translation; no topic is advertised.
pub fn camera_info_packet_with_projection(
    acquisition: Duration,
    frame_id: &str,
    intrinsics: IntrinsicValues,
    projection: IntrinsicValues,
) -> Result<CameraInfo, CameraMessageError> {
    camera_info_packet_with_projection_offsets(
        acquisition,
        frame_id,
        intrinsics,
        projection,
        0.0,
        0.0,
    )
}

/// Produce canonical CameraInfo with separately selected K and full P metadata.
/// Finite tx and ty are published unchanged at P[3] and P[7]; they do not
/// configure rendering. Published matrices keep the pinned native zero skew.
/// No topic is advertised.
pub fn camera_info_packet_with_projection_offsets(
    acquisition: Duration,
    frame_id: &str,
    intrinsics: IntrinsicValues,
    projection: IntrinsicValues,
    tx: f64,
    ty: f64,
) -> Result<CameraInfo, CameraMessageError> {
    camera_info_packet_at_size(
        acquisition,
        frame_id,
        intrinsics,
        projection,
        tx,
        ty,
        [WIDTH, HEIGHT],
    )
}

/// Dimension-aware scalar CameraInfo, preserving K/P and native skew omissions.
pub fn camera_info_packet_at_size(
    acquisition: Duration,
    frame_id: &str,
    intrinsics: IntrinsicValues,
    projection: IntrinsicValues,
    tx: f64,
    ty: f64,
    [width, height]: [u32; 2],
) -> Result<CameraInfo, CameraMessageError> {
    if !gz_render_protocol::supported_dimensions(width, height) {
        return Err(CameraMessageError::InvalidFrame);
    }
    let IntrinsicValues { fx, fy, cx, cy } = intrinsics;
    if ![fx, fy, cx, cy].iter().all(|value| value.is_finite()) || fx <= 0.0 || fy <= 0.0 {
        return Err(CameraMessageError::InvalidIntrinsics);
    }
    let IntrinsicValues {
        fx: pfx,
        fy: pfy,
        cx: pcx,
        cy: pcy,
    } = projection;
    if ![pfx, pfy, pcx, pcy].iter().all(|value| value.is_finite()) || pfx <= 0.0 || pfy <= 0.0 {
        return Err(CameraMessageError::InvalidProjection);
    }
    if !tx.is_finite() || !ty.is_finite() {
        return Err(CameraMessageError::InvalidProjection);
    }
    let stamp = stamp(acquisition)?;
    Ok(CameraInfo {
        header: Some(header(stamp, frame_id, None)),
        width,
        height,
        distortion: Some(Distortion {
            model: DistortionModelType::PlumbBob as i32,
            k: vec![0.0; 5],
        }),
        intrinsics: Some(Intrinsics {
            k: vec![fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        }),
        projection: Some(Projection {
            p: vec![pfx, 0.0, pcx, tx, 0.0, pfy, pcy, ty, 0.0, 0.0, 1.0, 0.0],
        }),
        rectification_matrix: vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    })
}

#[cfg(test)]
#[path = "../tests/private/camera_messages.rs"]
mod tests;
