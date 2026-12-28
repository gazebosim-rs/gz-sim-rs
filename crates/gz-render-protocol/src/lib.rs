// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use serde::{Deserialize, Serialize};
use std::io::{self, Read, Write};

pub const PROTOCOL_VERSION: u16 = 11;
const MAX_MESSAGE: usize = 1 << 25;
/// Linux allows no longer path.
const MAX_PATH: usize = 4096;
/// The most visuals in a snapshot.
pub const MAX_VISUALS: usize = 4096;
/// The most lights in a snapshot, and of those the most that cast shadows.
pub const MAX_LIGHTS: usize = 16;
pub const MAX_SHADOW_LIGHTS: usize = 10;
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
    Box {
        size: [f64; 3],
    },
    Cylinder {
        radius: f64,
        length: f64,
    },
    Sphere {
        radius: f64,
    },
    Ellipsoid {
        radii: [f64; 3],
    },
    /// A rectangle that shows from +Z only.
    Plane {
        size: [f64; 2],
    },
    /// A glTF, STL or OBJ file, which the renderer reads once.
    Mesh {
        path: String,
        scale: [f64; 3],
        /// Of an OBJ file, instead of the color and the [`Surface`] of the visual.
        own_materials: bool,
    },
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
/// +Y left, +Z up camera axes. This worker supports the sizes of
/// [`gz_sensors::supports_image_size`], with finite representable signed
/// intrinsic skew; projection translation is rejected.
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
/// The roughness that Gazebo gives a material of SDF.
pub const SDF_ROUGHNESS: f32 = 0.5;

/// The lights of a scene and what its visuals do with them. Colors are linear.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lighting {
    pub ambient: [f32; 3],
    pub background: [f32; 3],
    pub lights: Vec<Light>,
    /// Of the visuals that have more than a diffuse color.
    pub surfaces: Vec<Surface>,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Surface {
    /// Of the visual.
    pub id: u64,
    pub specular: [f32; 3],
    pub emissive: [f32; 3],
    /// From 0 to 1.
    pub roughness: f32,
    pub casts_shadows: bool,
    /// Without it, the image shows only the shadow of the visual.
    pub visible: bool,
}
/// A light in Gazebo world axes. Colors include its intensity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Light {
    pub kind: LightKind,
    pub diffuse: [f32; 3],
    pub specular: [f32; 3],
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum LightKind {
    Directional {
        direction: [f64; 3],
        casts_shadows: bool,
    },
    Point {
        position: [f64; 3],
        reach: Reach,
    },
    Spot {
        position: [f64; 3],
        reach: Reach,
        direction: [f64; 3],
        /// Radians from side to side, up to half a turn, of the full light and of all light.
        inner_angle: f64,
        outer_angle: f64,
        falloff: f64,
    },
}
/// How light fades with distance.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Reach {
    pub range: f64,
    pub linear: f64,
    pub quadratic: f64,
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
        #[serde(default, skip_serializing_if = "Option::is_none")]
        lighting: Option<Box<Lighting>>,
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
    /// One coincident color/depth cut; scalar and independent modes are unchanged.
    CalibratedRgbdShapeSnapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: Vec<ShapeVisual>,
        camera: Box<Camera>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        lighting: Option<Box<Lighting>>,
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
        #[serde(with = "plane")]
        rgba: Vec<u8>,
    },
    /// Fixed 64×64 axial metres as little-endian f32 words, with +INF for the background
    /// and -INF for a surface before the near plane.
    DepthFrame {
        request_id: u64,
        stamp: Stamp,
        #[serde(with = "plane")]
        metres_le: Vec<u8>,
    },
    /// Both planes from one completed render, never independent exposures.
    RgbdFrame {
        request_id: u64,
        stamp: Stamp,
        width: u32,
        height: u32,
        #[serde(with = "plane")]
        rgba: Vec<u8>,
        #[serde(with = "plane")]
        metres_le: Vec<u8>,
    },
    /// An image of any other size than 64 by 64.
    SizedFrame {
        request_id: u64,
        stamp: Stamp,
        width: u32,
        height: u32,
        #[serde(with = "plane")]
        rgba: Vec<u8>,
    },
    SizedDepthFrame {
        request_id: u64,
        stamp: Stamp,
        width: u32,
        height: u32,
        #[serde(with = "plane")]
        metres_le: Vec<u8>,
    },
    Error {
        kind: FailureKind,
        request_id: Option<u64>,
        message: String,
    },
}

/// A plane of pixels stands in its message as its length. The bytes follow the message.
mod plane {
    use serde::{Deserialize, Deserializer, Serializer, de::Error};

    pub fn serialize<S: Serializer>(bytes: &[u8], serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_u64(bytes.len() as u64)
    }
    pub fn deserialize<'a, D: Deserializer<'a>>(deserializer: D) -> Result<Vec<u8>, D::Error> {
        let length = u32::deserialize(deserializer)?;
        if length > gz_sensors::MAX_IMAGE_PIXELS * 4 {
            return Err(D::Error::custom("too many pixels"));
        }
        Ok(vec![0; length as usize])
    }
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
                    Geometry::Plane { size } => size.iter().all(|x| x.is_finite()),
                    Geometry::Mesh { path, scale, .. } => {
                        path.len() <= MAX_PATH && scale.iter().all(|x| x.is_finite())
                    }
                }
        })
}
fn valid_lighting(lighting: &Lighting) -> bool {
    let color = |color: &[f32; 3]| color.iter().all(|x| x.is_finite());
    let light = |light: &Light| {
        let place = match &light.kind {
            LightKind::Directional { direction, .. } => direction.to_vec(),
            LightKind::Point { position, reach } => {
                [&position[..], &[reach.range, reach.linear, reach.quadratic]].concat()
            }
            LightKind::Spot {
                position,
                reach,
                direction,
                inner_angle,
                outer_angle,
                falloff,
            } => [
                &position[..],
                direction,
                &[reach.range, reach.linear, reach.quadratic],
                &[*inner_angle, *outer_angle, *falloff],
            ]
            .concat(),
        };
        place.iter().all(|x| x.is_finite()) && color(&light.diffuse) && color(&light.specular)
    };
    color(&lighting.ambient)
        && color(&lighting.background)
        && lighting.lights.len() <= MAX_LIGHTS
        && lighting.lights.iter().all(light)
        && lighting.surfaces.len() <= MAX_VISUALS
        && lighting.surfaces.iter().all(|surface| {
            color(&surface.specular) && color(&surface.emissive) && surface.roughness.is_finite()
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
fn valid_plane(bytes: &[u8], width: u32, height: u32) -> bool {
    gz_sensors::supports_image_size(width, height)
        && bytes.len() == width as usize * height as usize * 4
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
                lighting,
            } => {
                valid_shape_snapshot(*request_id, stamp, origin, visuals)
                    && valid_camera(camera)
                    && lighting.as_deref().is_none_or(valid_lighting)
            }
            Self::CalibratedDepthShapeSnapshot {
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
                lighting,
            } => {
                valid_shape_snapshot(*request_id, stamp, origin, visuals)
                    && valid_camera(camera)
                    && lighting.as_deref().is_none_or(valid_lighting)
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
            Self::Frame { .. } | Self::DepthFrame { .. } => Some([64, 64]),
            Self::SizedFrame { width, height, .. }
            | Self::SizedDepthFrame { width, height, .. }
            | Self::RgbdFrame { width, height, .. } => Some([*width, *height]),
            _ => None,
        }
    }
    /// The pixels, which follow the message as raw bytes.
    fn planes(&self) -> [&[u8]; 2] {
        match self {
            Self::Frame { rgba, .. } | Self::SizedFrame { rgba, .. } => [rgba, &[]],
            Self::DepthFrame { metres_le, .. } | Self::SizedDepthFrame { metres_le, .. } => {
                [&[], metres_le]
            }
            Self::RgbdFrame {
                rgba, metres_le, ..
            } => [rgba, metres_le],
            _ => [&[], &[]],
        }
    }
    fn planes_mut(&mut self) -> [&mut [u8]; 2] {
        match self {
            Self::Frame { rgba, .. } | Self::SizedFrame { rgba, .. } => [rgba, &mut []],
            Self::DepthFrame { metres_le, .. } | Self::SizedDepthFrame { metres_le, .. } => {
                [&mut [], metres_le]
            }
            Self::RgbdFrame {
                rgba, metres_le, ..
            } => [rgba, metres_le],
            _ => [&mut [], &mut []],
        }
    }
    fn valid_depth(&self) -> bool {
        self.planes()[1]
            .as_chunks()
            .0
            .iter()
            .map(|word| f32::from_le_bytes(*word))
            .all(|metres| metres > 0.0 || metres == f32::NEG_INFINITY)
    }
    /// Everything but the depths, which a reader does not have yet.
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
            } => *request_id != 0 && valid_stamp(stamp) && metres_le.len() == PIXELS,
            Self::RgbdFrame {
                request_id,
                stamp,
                width,
                height,
                rgba,
                metres_le,
            } => {
                *request_id != 0
                    && valid_stamp(stamp)
                    && valid_plane(rgba, *width, *height)
                    && valid_plane(metres_le, *width, *height)
            }
            Self::SizedFrame {
                request_id,
                stamp,
                width,
                height,
                rgba,
            } => *request_id != 0 && valid_stamp(stamp) && valid_plane(rgba, *width, *height),
            Self::SizedDepthFrame {
                request_id,
                stamp,
                width,
                height,
                metres_le,
            } => *request_id != 0 && valid_stamp(stamp) && valid_plane(metres_le, *width, *height),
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
    let bytes = serde_json::to_vec(message).map_err(io::Error::other)?;
    if bytes.len() > MAX_MESSAGE {
        return Err(invalid("message too large"));
    }
    output.write_all(&(bytes.len() as u32).to_le_bytes())?;
    output.write_all(&bytes)
}
fn decode<T: for<'a> Deserialize<'a>>(input: &mut impl Read) -> io::Result<Option<T>> {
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
    if size > MAX_MESSAGE {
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
    if !reply.valid() || !reply.valid_depth() {
        return Err(invalid("invalid reply"));
    }
    encode(output, reply)?;
    reply
        .planes()
        .into_iter()
        .try_for_each(|plane| output.write_all(plane))
}
pub fn read_reply(input: &mut impl Read) -> io::Result<Option<Reply>> {
    let Some(mut reply) = decode::<Reply>(input)? else {
        return Ok(None);
    };
    if !reply.valid() {
        return Err(invalid("invalid reply"));
    }
    for plane in reply.planes_mut() {
        input.read_exact(plane)?;
    }
    if !reply.valid_depth() {
        return Err(invalid("invalid reply"));
    }
    Ok(Some(reply))
}

#[cfg(test)]
#[path = "../tests/private/protocol.rs"]
mod tests;
