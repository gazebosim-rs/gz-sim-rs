// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use serde::{Deserialize, Serialize};
use std::io::{self, Read, Write};

pub const PROTOCOL_VERSION: u16 = 9;
const MAX_MESSAGE: usize = 131_072;
const MAX_REPLY: usize = 2 * 1024 * 1024;
const MAX_VISUALS: usize = 128;
const PIXELS: usize = 64 * 64 * 4;

#[derive(Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Visual {
    pub id: u64,
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
    pub size: [f64; 3],
    pub color: [f32; 3],
}
/// Required geometry in the version-seven calibrated RGB shape path.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Geometry {
    Box { size: [f64; 3] },
    Cylinder { radius: f64, length: f64 },
    Sphere { radius: f64 },
    Ellipsoid { radii: [f64; 3] },
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShapeVisual {
    pub id: u64,
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
    pub geometry: Geometry,
    pub color: [f32; 3],
}
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Stamp {
    pub epoch: u64,
    pub seconds: u64,
    pub nanoseconds: u32,
}
/// Pinhole calibration and Gazebo-frame world pose for one snapshot.
///
/// Pixels start at the upper left. The pose uses Gazebo's +X forward,
/// +Y left, +Z up camera axes. This worker supports64×64 and scalar320×240 output
/// with finite representable signed intrinsic skew; projection translation is rejected.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub skew: f64,
    pub tx: f64,
    pub ty: f64,
    pub near: f64,
    pub far: f64,
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
}
#[derive(Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum Request {
    Snapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<Visual>,
    },
    CalibratedSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<Visual>,
        camera: Box<Camera>,
    },
    CalibratedShapeSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<ShapeVisual>,
        camera: Box<Camera>,
    },
    CalibratedDepthSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<Visual>,
        camera: Box<Camera>,
    },
    CalibratedDepthShapeSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<ShapeVisual>,
        camera: Box<Camera>,
    },
    /// One coincident 64×64 color/depth cut; scalar and independent modes are unchanged.
    CalibratedRgbdShapeSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<ShapeVisual>,
        camera: Box<Camera>,
    },
    Capture {
        request_id: u64,
    },
    Cancel {
        request_id: u64,
    },
    Shutdown,
}
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub enum FailureKind {
    Startup,
    InvalidSnapshot,
    Capture,
    Readback,
    Device,
    Shader,
    Protocol,
    UnknownCapture,
    StaleRequest,
}
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub enum Reply {
    Ready {
        version: u16,
    },
    CancelAccepted {
        request_id: u64,
    },
    SnapshotAccepted {
        request_id: u64,
    },
    Busy {
        request_id: u64,
    },
    SnapshotBusy {
        request_id: u64,
    },
    Cancelled {
        request_id: u64,
    },
    Frame {
        request_id: u64,
        stamp: Stamp,
        rgba: Vec<u8>,
    },
    /// Fixed 64×64 axial metres as little-endian f32 words, including +INF background.
    DepthFrame {
        request_id: u64,
        stamp: Stamp,
        metres_le: Vec<u8>,
    },
    /// Both planes from one completed 64×64 render, never independent exposures.
    RgbdFrame {
        request_id: u64,
        stamp: Stamp,
        rgba: Vec<u8>,
        metres_le: Vec<u8>,
    },
    /// Explicit calibrated scalar target; legacy frames remain exactly 64 by 64.
    SizedFrame {
        request_id: u64,
        stamp: Stamp,
        width: u32,
        height: u32,
        rgba: Vec<u8>,
    },
    SizedDepthFrame {
        request_id: u64,
        stamp: Stamp,
        width: u32,
        height: u32,
        metres_le: Vec<u8>,
    },
    Error {
        kind: FailureKind,
        request_id: Option<u64>,
        message: String,
    },
}

fn invalid(message: &'static str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, message)
}
fn valid_stamp(stamp: &Stamp) -> bool {
    stamp.nanoseconds < 1_000_000_000
}
fn valid_snapshot(request_id: u64, stamp: &Stamp, origin: &[f64; 3], visuals: &[Visual]) -> bool {
    request_id != 0
        && valid_stamp(stamp)
        && origin.iter().all(|x| x.is_finite())
        && visuals.len() <= MAX_VISUALS
        && visuals.iter().all(|v| {
            v.id != 0
                && v.translation
                    .iter()
                    .chain(&v.rotation)
                    .chain(&v.size)
                    .all(|x| x.is_finite())
                && v.color.iter().all(|x| x.is_finite())
        })
}
fn valid_shape_snapshot(
    request_id: u64,
    stamp: &Stamp,
    origin: &[f64; 3],
    visuals: &[ShapeVisual],
) -> bool {
    request_id != 0
        && valid_stamp(stamp)
        && origin.iter().all(|v| v.is_finite())
        && visuals.len() <= MAX_VISUALS
        && visuals.iter().all(|v| {
            v.id != 0
                && v.translation
                    .iter()
                    .chain(&v.rotation)
                    .all(|x| x.is_finite())
                && v.color.iter().all(|x| x.is_finite())
                && match &v.geometry {
                    Geometry::Box { size } => size.iter().all(|x| x.is_finite()),
                    Geometry::Cylinder { radius, length } => {
                        radius.is_finite() && length.is_finite()
                    }
                    Geometry::Sphere { radius } => radius.is_finite(),
                    Geometry::Ellipsoid { radii } => radii.iter().all(|x| x.is_finite()),
                }
        })
}
fn valid_camera(camera: &Camera) -> bool {
    [
        camera.fx,
        camera.fy,
        camera.cx,
        camera.cy,
        camera.skew,
        camera.tx,
        camera.ty,
        camera.near,
        camera.far,
    ]
    .iter()
    .chain(&camera.translation)
    .chain(&camera.rotation)
    .all(|x| x.is_finite())
}
/// The two admitted scalar image targets. Paired owners retain 64 by 64.
pub fn supported_dimensions(width: u32, height: u32) -> bool {
    matches!((width, height), (64, 64) | (320, 240))
}
impl Request {
    /// Dimensions committed by a snapshot, before capture admission.
    pub fn dimensions(&self) -> Option<[u32; 2]> {
        match self {
            Self::Snapshot { .. } => Some([64, 64]),
            Self::CalibratedSnapshot { camera, .. }
            | Self::CalibratedDepthSnapshot { camera, .. }
            | Self::CalibratedShapeSnapshot { camera, .. }
            | Self::CalibratedDepthShapeSnapshot { camera, .. }
            | Self::CalibratedRgbdShapeSnapshot { camera, .. } => {
                Some([camera.width, camera.height])
            }
            _ => None,
        }
    }

    /// Checks wire bounds and finite values; the renderer validates scene semantics separately.
    pub fn wire_valid(&self) -> bool {
        match self {
            Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals,
            } => valid_snapshot(*request_id, stamp, origin, visuals),
            Self::CalibratedSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            }
            | Self::CalibratedDepthSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => valid_snapshot(*request_id, stamp, origin, visuals) && valid_camera(camera),
            Self::CalibratedShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            }
            | Self::CalibratedDepthShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => valid_shape_snapshot(*request_id, stamp, origin, visuals) && valid_camera(camera),
            Self::CalibratedRgbdShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => {
                valid_shape_snapshot(*request_id, stamp, origin, visuals)
                    && valid_camera(camera)
                    && (camera.width, camera.height) == (64, 64)
                    && camera.skew == 0.0
                    && camera.tx == 0.0
                    && camera.ty == 0.0
            }
            Self::Capture { request_id } | Self::Cancel { request_id } => *request_id != 0,
            Self::Shutdown => true,
        }
    }
}
impl Reply {
    pub fn dimensions(&self) -> Option<[u32; 2]> {
        match self {
            Self::Frame { .. } | Self::DepthFrame { .. } | Self::RgbdFrame { .. } => Some([64, 64]),
            Self::SizedFrame { width, height, .. }
            | Self::SizedDepthFrame { width, height, .. } => Some([*width, *height]),
            _ => None,
        }
    }
    fn valid(&self) -> bool {
        match self {
            Self::Frame {
                request_id,
                stamp,
                rgba,
            } => *request_id != 0 && valid_stamp(stamp) && rgba.len() == PIXELS,
            Self::DepthFrame {
                request_id,
                stamp,
                metres_le,
            } => {
                *request_id != 0
                    && valid_stamp(stamp)
                    && metres_le.len() == PIXELS
                    && metres_le
                        .chunks_exact(4)
                        .all(|word| f32::from_le_bytes([word[0], word[1], word[2], word[3]]) > 0.0)
            }
            Self::RgbdFrame {
                request_id,
                stamp,
                rgba,
                metres_le,
            } => {
                *request_id != 0
                    && valid_stamp(stamp)
                    && rgba.len() == PIXELS
                    && metres_le.len() == PIXELS
                    && metres_le
                        .chunks_exact(4)
                        .all(|word| f32::from_le_bytes([word[0], word[1], word[2], word[3]]) > 0.0)
            }
            Self::SizedFrame {
                request_id,
                stamp,
                width,
                height,
                rgba,
            } => {
                *request_id != 0
                    && valid_stamp(stamp)
                    && (*width, *height) == (320, 240)
                    && rgba.len() == (*width as usize) * (*height as usize) * 4
            }
            Self::SizedDepthFrame {
                request_id,
                stamp,
                width,
                height,
                metres_le,
            } => {
                *request_id != 0
                    && valid_stamp(stamp)
                    && (*width, *height) == (320, 240)
                    && metres_le.len() == (*width as usize) * (*height as usize) * 4
                    && metres_le
                        .chunks_exact(4)
                        .all(|word| f32::from_le_bytes([word[0], word[1], word[2], word[3]]) > 0.0)
            }
            Self::CancelAccepted { request_id }
            | Self::SnapshotAccepted { request_id }
            | Self::SnapshotBusy { request_id }
            | Self::Busy { request_id }
            | Self::Cancelled { request_id } => *request_id != 0,
            Self::Error { message, .. } => message.len() <= 1024,
            _ => true,
        }
    }
}
fn encode<T: Serialize>(output: &mut impl Write, message: &T) -> io::Result<()> {
    encode_bounded(output, message, MAX_MESSAGE)
}
fn encode_bounded<T: Serialize>(
    output: &mut impl Write,
    message: &T,
    limit: usize,
) -> io::Result<()> {
    let bytes = serde_json::to_vec(message).map_err(io::Error::other)?;
    if bytes.len() > limit {
        return Err(invalid("message too large"));
    }
    output.write_all(&(bytes.len() as u32).to_le_bytes())?;
    output.write_all(&bytes)
}
fn decode<T: for<'a> Deserialize<'a>>(input: &mut impl Read) -> io::Result<Option<T>> {
    decode_bounded(input, MAX_MESSAGE)
}
fn decode_bounded<T: for<'a> Deserialize<'a>>(
    input: &mut impl Read,
    limit: usize,
) -> io::Result<Option<T>> {
    let mut header = [0; 4];
    loop {
        match input.read(&mut header[..1]) {
            Ok(0) => return Ok(None),
            Ok(_) => break,
            Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
            Err(error) => return Err(error),
        }
    }
    input.read_exact(&mut header[1..])?;
    let size = u32::from_le_bytes(header) as usize;
    if size > limit {
        return Err(invalid("message too large"));
    }
    let mut bytes = vec![0; size];
    input.read_exact(&mut bytes)?;
    serde_json::from_slice(&bytes)
        .map(Some)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}
pub fn write_request(output: &mut impl Write, request: &Request) -> io::Result<()> {
    if !request.wire_valid() {
        return Err(invalid("invalid request"));
    }
    encode(output, request)
}
pub fn read_request(input: &mut impl Read) -> io::Result<Option<Request>> {
    let request: Option<Request> = decode(input)?;
    if request.as_ref().is_some_and(|r| !r.wire_valid()) {
        return Err(invalid("invalid request"));
    }
    Ok(request)
}
pub fn write_reply(output: &mut impl Write, reply: &Reply) -> io::Result<()> {
    if !reply.valid() {
        return Err(invalid("invalid reply"));
    }
    encode_bounded(output, reply, MAX_REPLY)
}
pub fn read_reply(input: &mut impl Read) -> io::Result<Option<Reply>> {
    let reply: Option<Reply> = decode_bounded(input, MAX_REPLY)?;
    if reply.as_ref().is_some_and(|r| !r.valid()) {
        return Err(invalid("invalid reply"));
    }
    Ok(reply)
}

#[cfg(test)]
#[path = "../tests/private/protocol.rs"]
mod tests;
