// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Explicit, single-camera output. Call only outside the simulation step.
//!
//! `CameraOutput` is manual: `request` captures committed state and `pump`
//! advances at most one nonblocking IPC operation. `ScheduledCameraOutput` adds
//! opt-in loaded-camera cadence outside stepping. Retirement and destruction
//! also belong outside the critical step: process teardown can wait.

mod application;
pub use application::{
    CameraCapture, CameraFrameProgress, CameraServer, CameraServerError, CameraServerOptions,
    CameraStep, XyzCloudOptions, XyzRgbCloudOptions,
};

pub mod camera_messages;
mod created;
mod scheduled;
pub mod xyz_cloud_messages;
pub use scheduled::ScheduledCameraOutput;
mod synchronized;

#[cfg(test)]
#[path = "../tests/support/isolated_camera.rs"]
mod test_isolation;

use crate::camera_messages::{
    CameraMessageError, IntrinsicValues, camera_info_packet_at_size, depth_image_packet_at_size,
    image_packet_at_size,
};
use gz_render_client::{Client, ClientError, SubmitError, TrustedWorker};
use gz_render_protocol::{FailureKind, Reply, Request, Stamp};
use gz_render_scene::{SnapshotError, camera_calibrations, extract_camera};
use gz_sim_core::{Simulation, entity_by_id};
use gz_sim_proto::prost::{Message, Name};
use gz_sim_scene::{CameraSensor, EntityKind, Name as SceneName};
use std::{
    collections::BTreeSet,
    num::NonZeroUsize,
    path::PathBuf,
    sync::{Arc, Mutex},
    time::Duration,
};
use zenoh::{Session, Wait, liveliness::LivelinessToken, pubsub::Publisher};

#[derive(Debug, thiserror::Error)]
pub enum CameraOutputError {
    #[error("scheduled output supports exactly one loaded camera")]
    MultipleCameras,
    #[error("a world can have at most {0} rendered cameras")]
    TooManyCameras(usize),
    #[error("pair output requires exactly two loaded RGB cameras")]
    PairCameraCount,
    #[error("mixed pair requires one configured world with exactly two loaded cameras")]
    MixedCameraCount,
    #[error("mixed pair requires exactly one RGB and one depth camera")]
    MixedCameraKinds,
    #[error("pair output requires a per-camera API")]
    PairMode,
    #[error("this operation requires the synchronized RGBD cohort API")]
    SynchronizedMode,
    #[error("this operation requires explicit XYZ cloud settings")]
    XyzCloudMode,
    #[error("live XYZ cloud settings cannot change before reset preparation")]
    CloudSettingsMismatch,
    #[error("camera cadence: {0}")]
    Schedule(#[from] gz_sim_scene::SensorScheduleError),
    #[error("camera snapshot: {0}")]
    Snapshot(#[from] SnapshotError),
    #[error("camera message: {0}")]
    Message(#[from] CameraMessageError),
    #[error("Zenoh: {0}")]
    Zenoh(#[from] zenoh::Error),
    #[error("Zenoh session is closed")]
    SessionClosed,
    #[error("camera topics must be distinct")]
    DuplicateTopics,
    #[error(
        "{0} would be published twice: give each camera its own <topic> and <camera_info_topic>"
    )]
    SharedTopic(String),
    #[error("camera publication key must be an exact native-qualified partition/topic")]
    InvalidPublicationKey,
    #[error("camera topic is already reserved in this writer scope")]
    AlreadyPublishing,
    #[error("camera writer scope is full")]
    WriterLimit,
    #[error("publication is {size} bytes, exceeding the configured {limit} bytes")]
    PublicationTooLarge { size: usize, limit: usize },
    #[error("renderer client: {0:?}")]
    Client(ClientError),
    #[error("renderer rejected the request or returned an unexpected reply")]
    Protocol,
    #[error("renderer failure {kind:?} for request {request_id:?}: {message}")]
    Worker {
        kind: FailureKind,
        request_id: Option<u64>,
        message: String,
    },
    #[error("request identifiers exhausted")]
    IdExhausted,
    #[error("frame ID must not be empty")]
    InvalidFrameId,
    #[error("camera acquisition already in progress")]
    Busy,
    #[error("retire the existing renderer before requesting another acquisition")]
    RetireRequired,
    #[error("camera owner is invalid; drop it before constructing a replacement")]
    OwnerInvalid,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Progress {
    NoDemand,
    InfoPublished,
    Pending,
    Backpressure,
    SnapshotAccepted,
    CaptureSubmitted,
    FrameReady,
    ImagePublished,
    /// Both validated RGBD images were submitted locally; network delivery is not atomic.
    RgbdImagesPublished,
    /// The validated XYZ cloud was submitted locally.
    XyzCloudPublished,
    /// All selected images and cloud were submitted locally; delivery is not atomic.
    RgbdImagesAndXyzCloudPublished,
    /// The validated six-field XYZ+RGB cloud was submitted locally.
    XyzRgbCloudPublished,
    /// Selected images and XYZ+RGB cloud were submitted locally; delivery is not atomic.
    RgbdImagesAndXyzRgbCloudPublished,
    RetireRequired,
}

struct Acquisition {
    stamp: Stamp,
    capture_id: u64,
    planes: Planes,
    phase: Phase,
}

/// The images a camera renders at once.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Planes {
    Rgb,
    Depth,
    Rgbd,
}

enum Phase {
    Submit(Request),
    SnapshotReply,
    CaptureReply,
    Publish {
        stamp: Stamp,
        rgba: Option<Vec<u8>>,
        metres_le: Option<Vec<u8>>,
    },
}

/// Focused, bounded admission for camera writers sharing one application owner.
/// Clones share reservations. Drop the final scope after the last camera to
/// release its allocation; this manual API alone does not install ECS demand.
#[derive(Clone)]
pub struct CameraWriterScope {
    entries: Arc<Mutex<WriterEntries>>,
    max_live_cameras: NonZeroUsize,
}

#[derive(Clone, Default)]
struct WriterEntries {
    keys: BTreeSet<(String, String)>,
    owners: usize,
}

#[cfg(test)]
impl WriterEntries {
    fn len(&self) -> usize {
        self.keys.len()
    }
    fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
}

impl CameraWriterScope {
    pub fn new(max_live_cameras: NonZeroUsize) -> Self {
        Self {
            entries: Arc::new(Mutex::new(WriterEntries::default())),
            max_live_cameras,
        }
    }

    fn reserve(
        &self,
        session: &Session,
        keys: [&str; 2],
    ) -> Result<WriterReservation, CameraOutputError> {
        self.reserve_keys(session, &keys)
    }

    // An RGBD camera's depth image or the optional cloud is a third key, not another camera.
    fn reserve_keys(
        &self,
        session: &Session,
        keys: &[&str],
    ) -> Result<WriterReservation, CameraOutputError> {
        if !(2..=3).contains(&keys.len()) {
            return Err(CameraOutputError::WriterLimit);
        }
        if keys.iter().copied().collect::<BTreeSet<_>>().len() != keys.len() {
            return Err(CameraOutputError::DuplicateTopics);
        }
        let zid = session.zid().to_string();
        let entries: Vec<_> = keys
            .iter()
            .map(|key| (zid.clone(), (*key).to_owned()))
            .collect();
        let mut held = self
            .entries
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        if entries.iter().any(|entry| held.keys.contains(entry)) {
            return Err(CameraOutputError::AlreadyPublishing);
        }
        if held.owners >= self.max_live_cameras.get() {
            return Err(CameraOutputError::WriterLimit);
        }
        held.keys.extend(entries.iter().cloned());
        held.owners += 1;
        Ok(WriterReservation {
            scope: self.clone(),
            entries,
        })
    }
}

struct WriterReservation {
    scope: CameraWriterScope,
    entries: Vec<(String, String)>,
}

impl Drop for WriterReservation {
    fn drop(&mut self) {
        let mut held = self
            .scope
            .entries
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        for entry in &self.entries {
            held.keys.remove(entry);
        }
        held.owners -= 1;
    }
}

/// Explicit application configuration; keys are already qualified native Zenoh
/// keys, e.g. `@/partition@/image`, with nonempty slash-prefixed partition
/// and topic and no wildcards. No environment or name resolver is installed.
pub struct CameraOutputConfig {
    pub origin: [f64; 3],
    pub frame_id: String,
    /// The camera's image: the color image of an RGBD camera.
    pub image_key: String,
    /// The depth image of an RGBD camera, and of no other.
    pub depth_key: Option<String>,
    pub info_key: String,
    pub worker_path: PathBuf,
    /// Encoded protobuf payload limit; Zenoh framing and attachment are separate.
    pub max_message_bytes: NonZeroUsize,
}

impl CameraOutputConfig {
    /// Explicitly derive the publication frame from a Scene-loaded camera.
    /// Native Gazebo removes the world scope from the sensor name before Load.
    /// Nonempty `frame_id` wins, then a present `gz_frame_id`, including empty.
    /// An empty result remains subject to `CameraOutput::new`'s existing refusal.
    ///
    /// This replaces only this configuration's frame ID; omit it to preserve an
    /// operator override. It performs no IO or camera admission. It does not
    /// model a native programmatic Sensor that has no parsed XML Element.
    pub fn with_loaded_frame_id(
        mut self,
        sim: &Simulation,
        sensor_id: u64,
    ) -> Result<Self, CameraOutputError> {
        let world = sim.world();
        let invalid = || SnapshotError::MissingCamera(sensor_id);
        let entity = entity_by_id(world, sensor_id).ok_or_else(invalid)?;
        if world.get::<EntityKind>(entity) != Some(&EntityKind::Sensor) {
            return Err(invalid().into());
        }
        let sensor = world.get::<CameraSensor>(entity).ok_or_else(invalid)?;
        let fallback = world
            .get::<SceneName>(entity)
            .and_then(|name| name.0.split_once("::"))
            .filter(|(world, name)| {
                !world.is_empty() && name.split("::").all(|part| !part.is_empty())
            })
            .map(|(_, name)| name)
            .ok_or_else(invalid)?;
        self.frame_id = if sensor.0.frame_id.is_empty() {
            sensor.0.gz_frame_id.as_deref().unwrap_or(fallback)
        } else {
            &sensor.0.frame_id
        }
        .to_owned();
        Ok(self)
    }
}

fn publisher_token(
    key: &str,
    session: &Session,
    node: &str,
    message: &str,
) -> Result<String, CameraOutputError> {
    publication_token(key, &session.zid().to_string(), node, message)
}

// Pure token/key validation shared by whole-set preflight and actual declarations.
fn publication_token(
    key: &str,
    process: &str,
    node: &str,
    message: &str,
) -> Result<String, CameraOutputError> {
    let Some((partition, topic)) = key.strip_prefix('@').and_then(|rest| rest.split_once('@'))
    else {
        return Err(CameraOutputError::InvalidPublicationKey);
    };
    // Empty partitions cannot form the native liveliness expression. Do not
    // silently substitute another partition or normalize caller-owned keys.
    // TopicUtils::{IsValidNamespace,FullyQualifiedName} at the pinned native
    // source rejects these bytes even when Zenoh accepts the expression.
    if !partition.starts_with('/')
        || !topic.starts_with('/')
        || key.len() > usize::from(u16::MAX)
        || [partition, topic].iter().any(|name| {
            *name == "/"
                || name.contains(['~', ' ', '@'])
                || name.contains("//")
                || name.contains(":=")
        })
    {
        return Err(CameraOutputError::InvalidPublicationKey);
    }
    let key = zenoh::key_expr::KeyExpr::try_from(key)
        .map_err(|_| CameraOutputError::InvalidPublicationKey)?;
    if key.is_wild() {
        return Err(CameraOutputError::InvalidPublicationKey);
    }
    // The native process-ID slot carries this owned session's zid; the node
    // UUID belongs to this output. This does not recreate native global Nodes.
    let token = format!(
        "@gz/{}/{}/{node}/{node}/MP/%/%/%/{}/{message}/%/%",
        partition.replace('/', "%"),
        process,
        topic.replace('/', "%")
    );
    zenoh::key_expr::KeyExpr::try_from(token.as_str())
        .map_err(|_| CameraOutputError::InvalidPublicationKey)?;
    Ok(token)
}

fn publish<M: Message + Name>(
    publisher: &Publisher<'_>,
    message: M,
    limit: NonZeroUsize,
) -> Result<(), CameraOutputError> {
    let size = message.encoded_len();
    if size > limit.get() {
        return Err(CameraOutputError::PublicationTooLarge {
            size,
            limit: limit.get(),
        });
    }
    publisher
        .put(message.encode_to_vec())
        .attachment(M::full_name())
        .wait()?;
    Ok(())
}

/// One explicitly constructed sensor output. The caller owns topic and frame
/// naming and trusted executable configuration; these are never read from SDF.
/// Dropping or retiring this owner can wait and must happen outside physics.
pub struct CameraOutput {
    sensor_id: u64,
    bound_entity: bevy_ecs::entity::Entity,
    bound_sensor: CameraSensor,
    origin: [f64; 3],
    frame_id: String,
    worker: TrustedWorker,
    image: Publisher<'static>,
    depth: Option<(Publisher<'static>, LivelinessToken)>,
    info: Publisher<'static>,
    _image_token: LivelinessToken,
    _info_token: LivelinessToken,
    max_message_bytes: NonZeroUsize,
    client: Option<Client>,
    acquisition: Option<Acquisition>,
    retiring: bool,
    invalidated: bool,
    next_id: u64,
    sequence: u64,
    session: Session,
    _reservation: WriterReservation,
}

impl CameraOutput {
    /// Return cached image and camera-info interest without a worker query.
    /// The values are advisory and do not acknowledge delivery.
    pub fn demand(&self) -> Result<(bool, bool), CameraOutputError> {
        if self.session.is_closed() {
            return Err(CameraOutputError::SessionClosed);
        }
        // Zenoh 1.8 resolves this ready value directly from local routing tables:
        // there is no network wait or async listener lag. Local drop/rebind is
        // visible immediately; remote discovery remains advisory.
        let [image, depth] = self.image_demand()?;
        Ok((
            image || depth,
            self.info.matching_status().wait()?.matching(),
        ))
    }

    /// Interest in the image and in an RGBD camera's depth image.
    fn image_demand(&self) -> Result<[bool; 2], CameraOutputError> {
        Ok([
            self.image.matching_status().wait()?.matching(),
            match &self.depth {
                Some((depth, _)) => depth.matching_status().wait()?.matching(),
                None => false,
            },
        ])
    }

    /// Validate the camera and worker before advertising its topics.
    pub fn new(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        sensor_id: u64,
        config: CameraOutputConfig,
    ) -> Result<Self, CameraOutputError> {
        let CameraOutputConfig {
            origin,
            frame_id,
            image_key,
            depth_key,
            info_key,
            worker_path,
            max_message_bytes,
        } = config;
        extract_camera(sim, sensor_id, 1, origin)?;
        let bound_entity =
            entity_by_id(sim.world(), sensor_id).ok_or(SnapshotError::MissingCamera(sensor_id))?;
        let bound_sensor = sim
            .world()
            .get::<CameraSensor>(bound_entity)
            .ok_or(SnapshotError::MissingCamera(sensor_id))?
            .clone();
        let rgbd = bound_sensor
            .0
            .effective_type()
            .is_some_and(|kind| kind.as_str() == "rgbd_camera");
        if rgbd != depth_key.is_some() {
            return Err(CameraOutputError::InvalidPublicationKey);
        }
        if frame_id.is_empty() {
            return Err(CameraOutputError::InvalidFrameId);
        }
        let worker =
            TrustedWorker::from_operator_config(worker_path).map_err(CameraOutputError::Client)?;
        if session.is_closed() {
            return Err(CameraOutputError::SessionClosed);
        }
        let node = uuid::Uuid::new_v4().to_string();
        let image_token = publisher_token(
            &image_key,
            session,
            &node,
            &gz_sim_proto::msgs::Image::full_name(),
        )?;
        let info_token = publisher_token(
            &info_key,
            session,
            &node,
            &gz_sim_proto::msgs::CameraInfo::full_name(),
        )?;
        let depth_token = depth_key
            .as_ref()
            .map(|key| {
                publisher_token(key, session, &node, &gz_sim_proto::msgs::Image::full_name())
            })
            .transpose()?;
        let keys: Vec<&str> = [&image_key, &info_key]
            .into_iter()
            .chain(&depth_key)
            .map(String::as_str)
            .collect();
        let reservation = scope.reserve_keys(session, &keys)?;
        let publisher = |key| {
            session
                .declare_publisher(key)
                .congestion_control(zenoh::qos::CongestionControl::Drop)
                .priority(zenoh::qos::Priority::DataLow)
                .wait()
        };
        let image = publisher(image_key)?;
        let depth = match depth_key.zip(depth_token) {
            Some((key, token)) => Some((
                publisher(key)?,
                session.liveliness().declare_token(token).wait()?,
            )),
            None => None,
        };
        let info = publisher(info_key)?;
        let image_token = session.liveliness().declare_token(image_token).wait()?;
        let info_token = session.liveliness().declare_token(info_token).wait()?;
        Ok(Self {
            sensor_id,
            bound_entity,
            bound_sensor,
            origin,
            frame_id,
            worker,
            image,
            depth,
            info,
            _image_token: image_token,
            _info_token: info_token,
            max_message_bytes,
            session: session.clone(),
            _reservation: reservation,
            client: None,
            acquisition: None,
            retiring: false,
            invalidated: false,
            next_id: 1,
            sequence: 0,
        })
    }

    /// Request one sample at the current committed simulation time. Cached
    /// interest is advisory and does not guarantee delivery.
    pub fn request(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
        if !self.binding_valid(sim) {
            self.invalidated = true;
            self.acquisition = None;
            self.retiring = self.client.is_some();
            return Err(CameraOutputError::OwnerInvalid);
        }
        if self.retiring {
            return Err(CameraOutputError::RetireRequired);
        }
        if self.acquisition.is_some() {
            return Err(CameraOutputError::Busy);
        }
        let (image_demand, info_demand) = self.demand()?;
        if !image_demand && self.client.is_some() {
            self.retiring = true;
            return Ok(Progress::RetireRequired);
        }
        if !image_demand && !info_demand {
            return Ok(Progress::NoDemand);
        }
        let snapshot_id = self.next_id;
        let capture_id = snapshot_id
            .checked_add(1)
            .ok_or(CameraOutputError::IdExhausted)?;
        let next = capture_id
            .checked_add(1)
            .ok_or(CameraOutputError::IdExhausted)?;
        let request = extract_camera(sim, self.sensor_id, snapshot_id, self.origin)?;
        let (stamp, camera, planes) = match &request {
            Request::CalibratedSnapshot { stamp, camera, .. }
            | Request::CalibratedShapeSnapshot { stamp, camera, .. } => {
                (*stamp, camera, Planes::Rgb)
            }
            Request::CalibratedDepthSnapshot { stamp, camera, .. }
            | Request::CalibratedDepthShapeSnapshot { stamp, camera, .. } => {
                (*stamp, camera, Planes::Depth)
            }
            Request::CalibratedRgbdShapeSnapshot { stamp, camera, .. } => {
                (*stamp, camera, Planes::Rgbd)
            }
            _ => unreachable!(),
        };
        let acquisition = Duration::new(stamp.seconds, stamp.nanoseconds);
        let calibrations = camera_calibrations(&self.bound_sensor.0, self.sensor_id)?;
        let intrinsics = calibrations.intrinsics.config();
        let info = camera_info_packet_at_size(
            acquisition,
            &self.frame_id,
            IntrinsicValues {
                fx: intrinsics.fx,
                fy: intrinsics.fy,
                cx: intrinsics.cx,
                cy: intrinsics.cy,
            },
            IntrinsicValues {
                fx: camera.fx,
                fy: camera.fy,
                cx: camera.cx,
                cy: camera.cy,
            },
            calibrations.projection_offsets[0],
            calibrations.projection_offsets[1],
            [camera.width, camera.height],
        )?;
        if info_demand {
            publish(&self.info, info, self.max_message_bytes)?;
        }
        if !image_demand {
            return Ok(Progress::InfoPublished);
        }
        if self.client.is_none() {
            self.client =
                Some(Client::start(self.worker.clone()).map_err(CameraOutputError::Client)?);
        }
        self.next_id = next;
        self.acquisition = Some(Acquisition {
            stamp,
            capture_id,
            planes,
            phase: Phase::Submit(request),
        });
        Ok(Progress::Pending)
    }

    /// Advance one IPC transition. No renderer startup, waiting or teardown is
    /// performed here. Reset, removal, fault or lost image demand invalidate the
    /// acquisition before any frame can be published.
    pub fn pump(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
        if !self.binding_valid(sim) {
            self.invalidated = true;
            self.acquisition = None;
            if self.client.is_some() {
                self.retiring = true;
                return Ok(Progress::RetireRequired);
            }
            return Err(CameraOutputError::OwnerInvalid);
        }
        if self.retiring {
            return Ok(Progress::RetireRequired);
        }
        if self.client.is_some()
            && (!self.demand()?.0
                || self
                    .acquisition
                    .as_ref()
                    .is_some_and(|a| a.stamp.epoch != sim.epoch()))
        {
            self.acquisition = None;
            self.retiring = true;
            return Ok(Progress::RetireRequired);
        }
        let Some(mut acquisition) = self.acquisition.take() else {
            return Ok(Progress::NoDemand);
        };
        let client = self.client.as_ref().ok_or(CameraOutputError::Protocol)?;
        let snapshot_phase = matches!(
            &acquisition.phase,
            Phase::Submit(
                Request::CalibratedSnapshot { .. }
                    | Request::CalibratedShapeSnapshot { .. }
                    | Request::CalibratedDepthSnapshot { .. }
                    | Request::CalibratedDepthShapeSnapshot { .. }
                    | Request::CalibratedRgbdShapeSnapshot { .. }
            ) | Phase::SnapshotReply
        );
        match acquisition.phase {
            Phase::Submit(request) => match client.try_send(request) {
                Ok(()) => {
                    acquisition.phase = if snapshot_phase {
                        Phase::SnapshotReply
                    } else {
                        Phase::CaptureReply
                    };
                    if !snapshot_phase {
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::CaptureSubmitted);
                    }
                }
                Err(SubmitError::Busy(request) | SubmitError::NotReady(request)) => {
                    acquisition.phase = Phase::Submit(request);
                    self.acquisition = Some(acquisition);
                    return Ok(Progress::Backpressure);
                }
                Err(SubmitError::Closed(_)) => {
                    self.retiring = true;
                    return match client.try_reply() {
                        Err(error) => Err(CameraOutputError::Client(error)),
                        Ok(Some(Reply::Error {
                            kind,
                            request_id,
                            message,
                        })) => Err(CameraOutputError::Worker {
                            kind,
                            request_id,
                            message,
                        }),
                        _ => Err(CameraOutputError::Client(ClientError::Closed)),
                    };
                }
                Err(_) => {
                    self.retiring = true;
                    return Err(CameraOutputError::Protocol);
                }
            },
            Phase::SnapshotReply | Phase::CaptureReply => {
                let reply = match client.try_reply() {
                    Ok(reply) => reply,
                    Err(error) => {
                        self.retiring = true;
                        return Err(CameraOutputError::Client(error));
                    }
                };
                match reply {
                    None | Some(Reply::Ready { .. }) => {
                        acquisition.phase = if snapshot_phase {
                            Phase::SnapshotReply
                        } else {
                            Phase::CaptureReply
                        };
                    }
                    Some(Reply::SnapshotAccepted { request_id })
                        if snapshot_phase
                            && request_id.checked_add(1) == Some(acquisition.capture_id) =>
                    {
                        acquisition.phase = Phase::Submit(Request::Capture {
                            request_id: acquisition.capture_id,
                        });
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::SnapshotAccepted);
                    }
                    Some(
                        Reply::Frame {
                            request_id,
                            stamp,
                            rgba,
                        }
                        | Reply::SizedFrame {
                            request_id,
                            stamp,
                            rgba,
                            ..
                        },
                    ) if !snapshot_phase
                        && acquisition.planes == Planes::Rgb
                        && request_id == acquisition.capture_id
                        && stamp == acquisition.stamp =>
                    {
                        acquisition.phase = Phase::Publish {
                            stamp,
                            rgba: Some(rgba),
                            metres_le: None,
                        };
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::FrameReady);
                    }
                    Some(
                        Reply::DepthFrame {
                            request_id,
                            stamp,
                            metres_le,
                        }
                        | Reply::SizedDepthFrame {
                            request_id,
                            stamp,
                            metres_le,
                            ..
                        },
                    ) if !snapshot_phase
                        && acquisition.planes == Planes::Depth
                        && request_id == acquisition.capture_id
                        && stamp == acquisition.stamp =>
                    {
                        acquisition.phase = Phase::Publish {
                            stamp,
                            rgba: None,
                            metres_le: Some(metres_le),
                        };
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::FrameReady);
                    }
                    Some(Reply::RgbdFrame {
                        request_id,
                        stamp,
                        rgba,
                        metres_le,
                        ..
                    }) if !snapshot_phase
                        && acquisition.planes == Planes::Rgbd
                        && request_id == acquisition.capture_id
                        && stamp == acquisition.stamp =>
                    {
                        acquisition.phase = Phase::Publish {
                            stamp,
                            rgba: Some(rgba),
                            metres_le: Some(metres_le),
                        };
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::FrameReady);
                    }
                    Some(Reply::Error {
                        kind,
                        request_id,
                        message,
                    }) => {
                        self.retiring = true;
                        return Err(CameraOutputError::Worker {
                            kind,
                            request_id,
                            message,
                        });
                    }
                    Some(Reply::Busy { .. } | Reply::SnapshotBusy { .. }) => {
                        self.retiring = true;
                        return Err(CameraOutputError::Busy);
                    }
                    Some(_) => {
                        self.retiring = true;
                        return Err(CameraOutputError::Protocol);
                    }
                }
            }
            Phase::Publish {
                stamp,
                rgba,
                metres_le,
            } => {
                let stamp = Duration::new(stamp.seconds, stamp.nanoseconds);
                let size = self.bound_dimensions();
                let sequence = self.sequence;
                // An RGBD camera sends only the image somebody wants.
                let wanted = match &self.depth {
                    Some(_) => self.image_demand()?,
                    None => [true; 2],
                };
                let color = match rgba.filter(|_| wanted[0]) {
                    Some(rgba) => Some(image_packet_at_size(
                        &rgba,
                        stamp,
                        &self.frame_id,
                        sequence,
                        size,
                    )?),
                    None => None,
                };
                let depth = match metres_le.filter(|_| wanted[1]) {
                    Some(mut metres_le) => {
                        self.clip_depth(&mut metres_le);
                        Some(depth_image_packet_at_size(
                            &metres_le,
                            stamp,
                            &self.frame_id,
                            sequence,
                            size,
                        )?)
                    }
                    None => None,
                };
                self.sequence = sequence.wrapping_add(1);
                if let Some(color) = color {
                    publish(&self.image, color, self.max_message_bytes)?;
                }
                if let Some(depth) = depth {
                    let publisher = self.depth.as_ref().map_or(&self.image, |(depth, _)| depth);
                    publish(publisher, depth, self.max_message_bytes)?;
                }
                return Ok(Progress::ImagePublished);
            }
        }
        self.acquisition = Some(acquisition);
        Ok(Progress::Pending)
    }

    fn bound_dimensions(&self) -> [u32; 2] {
        let camera = self
            .bound_sensor
            .0
            .camera()
            .expect("bound supported camera");
        [camera.image_width, camera.image_height]
    }

    /// Put the depths outside an RGBD camera's `<depth_camera><clip>` at infinity. A
    /// depth camera has only its `<clip>`, as upstream.
    fn clip_depth(&self, metres_le: &mut [u8]) {
        let camera = self
            .bound_sensor
            .0
            .camera()
            .expect("bound supported camera");
        let near = camera.has_depth_near_clip.then_some(camera.depth_near_clip);
        let far = camera.has_depth_far_clip.then_some(camera.depth_far_clip);
        if self.depth.is_none() || (near, far) == (None, None) {
            return;
        }
        for word in metres_le.chunks_exact_mut(4) {
            let depth = f64::from(f32::from_le_bytes((&*word).try_into().expect("four bytes")));
            if far.is_some_and(|far| depth > far) {
                word.copy_from_slice(&f32::INFINITY.to_le_bytes());
            } else if near.is_some_and(|near| depth < near) {
                word.copy_from_slice(&f32::NEG_INFINITY.to_le_bytes());
            }
        }
    }

    /// Ask the worker to exit without waiting for it; [`Self::retire`] waits.
    pub(crate) fn begin_retire(&mut self) {
        if let Some(client) = &mut self.client {
            client.request_shutdown();
        }
    }

    /// Retire the worker outside a latency-sensitive step. A hard kernel stall
    /// may delay the client join indefinitely.
    pub fn retire(&mut self) {
        self.acquisition = None;
        drop(self.client.take());
        self.retiring = false;
    }

    fn binding_valid(&self, sim: &Simulation) -> bool {
        !self.invalidated
            && !sim.is_faulted()
            && entity_by_id(sim.world(), self.sensor_id) == Some(self.bound_entity)
            && sim
                .world()
                .get::<CameraSensor>(self.bound_entity)
                .is_some_and(|current| std::sync::Arc::ptr_eq(&current.0, &self.bound_sensor.0))
    }
}

#[cfg(test)]
#[path = "../tests/private/camera_output.rs"]
mod tests;
