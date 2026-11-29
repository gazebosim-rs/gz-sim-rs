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
    CameraStep,
};

pub mod camera_messages;
mod scheduled;
pub use scheduled::ScheduledCameraOutput;

use crate::camera_messages::{
    CameraMessageError, IntrinsicValues, camera_info_packet_with_projection_offsets,
    depth_image_packet, image_packet,
};
use gz_render_client::{Client, ClientError, SubmitError, TrustedWorker};
use gz_render_protocol::{FailureKind, Reply, Request, Stamp};
use gz_render_scene::{
    SnapshotError, camera_calibrations, extract_camera, extract_triggered_depth_camera,
    extract_triggered_rgb_camera, triggered_depth_camera_calibrations,
    triggered_rgb_camera_calibrations,
};
use gz_sim_core::{Simulation, entity_by_id};
use gz_sim_proto::prost::{Message, Name};
use gz_sim_scene::{CameraSensor, EntityKind, Name as SceneName};
use std::{
    collections::BTreeSet,
    num::NonZeroUsize,
    path::PathBuf,
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicUsize, Ordering},
    },
    time::Duration,
};
use zenoh::{
    Session, Wait,
    liveliness::LivelinessToken,
    pubsub::{Publisher, Subscriber},
};

/// Authored metadata and the current owner-local periodic RGB or depth cadence.
/// The authored value remains raw; only runtime setter requests clamp negatives.
#[derive(Debug, Clone, Copy)]
pub struct CameraRateInfo {
    pub authored_rate_hz: f64,
    pub effective_rate_hz: f64,
}

#[derive(Debug, thiserror::Error)]
pub enum CameraRateError {
    #[error("no live camera output owner")]
    NoCamera,
    #[error("rate control requires one periodic camera matching the selected RGB or depth mode")]
    UnsupportedMode,
    #[error("camera rate ID {0} is outside the original pair")]
    UnknownCamera(u64),
    #[error("camera rate owner binding is invalid")]
    OwnerInvalid,
    #[error("rate has no representable native sampling period")]
    InvalidPeriod,
    #[error(transparent)]
    Clock(#[from] gz_sim_core::StepError),
}

#[derive(Debug, thiserror::Error)]
pub enum CameraOutputError {
    #[error("scheduled output supports exactly one loaded camera")]
    MultipleCameras,
    #[error("pair output requires exactly two loaded RGB cameras")]
    PairCameraCount,
    #[error("RGB family requires exactly three or four loaded RGB cameras")]
    RgbFamilyCount,
    #[error("mixed pair requires one configured world with exactly two loaded cameras")]
    MixedCameraCount,
    #[error("mixed pair requires exactly one RGB and one depth camera")]
    MixedCameraKinds,
    #[error("pair output requires a per-camera API")]
    PairMode,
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
    RetireRequired,
}

struct Acquisition {
    stamp: Stamp,
    capture_id: u64,
    depth: bool,
    phase: Phase,
}

enum Phase {
    Submit(Request),
    SnapshotReply,
    CaptureReply,
    PublishFrame { stamp: Stamp, rgba: Vec<u8> },
    PublishDepthFrame { stamp: Stamp, metres_le: Vec<u8> },
}

/// Focused, bounded admission for camera writers sharing one application owner.
/// Clones share reservations. Drop the final scope after the last camera to
/// release its allocation; this manual API alone does not install ECS demand.
#[derive(Clone)]
pub struct CameraWriterScope {
    entries: Arc<Mutex<BTreeSet<(String, String)>>>,
    max_live_cameras: NonZeroUsize,
    owners: Arc<AtomicUsize>,
}

impl CameraWriterScope {
    pub fn new(max_live_cameras: NonZeroUsize) -> Self {
        Self {
            entries: Arc::new(Mutex::new(BTreeSet::new())),
            max_live_cameras,
            owners: Arc::new(AtomicUsize::new(0)),
        }
    }

    fn reserve(
        &self,
        session: &Session,
        keys: [&str; 2],
    ) -> Result<WriterReservation, CameraOutputError> {
        self.reserve_keys(session, &keys)
    }

    fn reserve_keys(
        &self,
        session: &Session,
        keys: &[&str],
    ) -> Result<WriterReservation, CameraOutputError> {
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
        if entries.iter().any(|entry| held.contains(entry)) {
            return Err(CameraOutputError::AlreadyPublishing);
        }
        // Capacity counts owners, independently of their two or three keys.
        if self.owners.load(Ordering::Relaxed) >= self.max_live_cameras.get() {
            return Err(CameraOutputError::WriterLimit);
        }
        held.extend(entries.iter().cloned());
        self.owners.fetch_add(1, Ordering::Relaxed);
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
            held.remove(entry);
        }
        self.scope.owners.fetch_sub(1, Ordering::Relaxed);
    }
}

/// Explicit application configuration; keys are already qualified native Zenoh
/// keys, e.g. `@/partition@/image`, with nonempty slash-prefixed partition
/// and topic and no wildcards. No environment or name resolver is installed.
pub struct CameraOutputConfig {
    pub origin: [f64; 3],
    pub frame_id: String,
    pub image_key: String,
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
    presence_token(key, process, node, message, "MP")
}

fn presence_token(
    key: &str,
    process: &str,
    node: &str,
    message: &str,
    role: &str,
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
        "@gz/{}/{}/{node}/{node}/{role}/%/%/%/{}/{message}/%/%",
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

const MAX_TRIGGER_BYTES: usize = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TriggeredKind {
    Rgb,
    Depth,
}

impl TriggeredKind {
    fn supports(self, sensor: &CameraSensor) -> bool {
        match self {
            Self::Rgb => gz_sim_scene::supports_triggered_rgb_camera_sensor(&sensor.0),
            Self::Depth => gz_sim_scene::supports_triggered_depth_camera_sensor(&sensor.0),
        }
    }

    fn extract(
        self,
        sim: &Simulation,
        id: u64,
        request: u64,
        origin: [f64; 3],
    ) -> Result<Request, SnapshotError> {
        match self {
            Self::Rgb => extract_triggered_rgb_camera(sim, id, request, origin),
            Self::Depth => extract_triggered_depth_camera(sim, id, request, origin),
        }
    }

    fn calibrations(
        self,
        sensor: &CameraSensor,
        id: u64,
    ) -> Result<gz_render_scene::CameraCalibrations, SnapshotError> {
        match self {
            Self::Rgb => triggered_rgb_camera_calibrations(&sensor.0, id),
            Self::Depth => triggered_depth_camera_calibrations(&sensor.0, id),
        }
    }
}

struct TriggerState {
    active: AtomicBool,
    pending: AtomicBool,
    limit: usize,
    _reservation: Arc<WriterReservation>,
}

impl TriggerState {
    fn receive(&self, sample: zenoh::sample::Sample) {
        if !self.active.load(Ordering::Acquire)
            || sample.payload().len() > self.limit
            || !sample.attachment().is_some_and(|a| {
                a.len() == gz_sim_proto::msgs::Boolean::full_name().len()
                    && a.to_bytes().as_ref() == gz_sim_proto::msgs::Boolean::full_name().as_bytes()
            })
        {
            return;
        }
        if gz_sim_proto::msgs::Boolean::decode(sample.payload().to_bytes().as_ref()).is_ok()
            && self.active.load(Ordering::Acquire)
        {
            // A Boolean is an event; false/default messages trigger too.
            self.pending.store(true, Ordering::Release);
            if !self.active.load(Ordering::Acquire) {
                self.pending.store(false, Ordering::Release);
            }
        }
    }

    fn disable(&self) {
        self.active.store(false, Ordering::Release);
        self.pending.store(false, Ordering::Release);
    }
}

struct TriggerInput {
    kind: TriggeredKind,
    state: Arc<TriggerState>,
    subscriber: Option<Subscriber<()>>,
    presence: Option<LivelinessToken>,
    last_attempt: Option<Duration>,
    epoch: u64,
}

impl TriggerInput {
    fn new(
        session: &Session,
        key: String,
        token: String,
        limit: usize,
        reservation: Arc<WriterReservation>,
        epoch: u64,
        kind: TriggeredKind,
    ) -> Result<Self, CameraOutputError> {
        let mut input = Self {
            kind,
            state: Arc::new(TriggerState {
                active: AtomicBool::new(true),
                pending: AtomicBool::new(false),
                limit: limit.min(MAX_TRIGGER_BYTES),
                _reservation: reservation,
            }),
            subscriber: None,
            presence: None,
            last_attempt: None,
            epoch,
        };
        let state = Arc::clone(&input.state);
        input.subscriber = Some(
            session
                .declare_subscriber(key)
                .callback(move |sample| state.receive(sample))
                .wait()?,
        );
        input.presence = Some(session.liveliness().declare_token(token).wait()?);
        if session.is_closed() {
            return Err(CameraOutputError::SessionClosed);
        }
        Ok(input)
    }
}

impl Drop for TriggerInput {
    fn drop(&mut self) {
        self.state.disable();
        self.subscriber = None;
        self.presence = None;
        // In-flight callback captures keep their reservation until they leave.
    }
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
    _reservation: Arc<WriterReservation>,
    trigger: Option<TriggerInput>,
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
        Ok((
            self.image.matching_status().wait()?.matching(),
            self.info.matching_status().wait()?.matching(),
        ))
    }

    /// Validate the camera and worker before advertising the (image, info) topics.
    pub fn new(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        sensor_id: u64,
        config: CameraOutputConfig,
    ) -> Result<Self, CameraOutputError> {
        Self::new_selected(sim, session, scope, sensor_id, config, None)
    }

    /// Explicit triggered RGB owner; direct requests also obey the pending latch
    /// and committed-step gate. The supplied key is already native-qualified.
    pub(crate) fn new_triggered_rgb(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        sensor_id: u64,
        config: CameraOutputConfig,
        trigger_key: String,
    ) -> Result<Self, CameraOutputError> {
        Self::new_selected(
            sim,
            session,
            scope,
            sensor_id,
            config,
            Some((TriggeredKind::Rgb, trigger_key)),
        )
    }

    /// Explicit triggered depth owner; it shares the event and lifetime kernel,
    /// while retaining the calibrated-depth snapshot and publication domain.
    pub(crate) fn new_triggered_depth(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        sensor_id: u64,
        config: CameraOutputConfig,
        trigger_key: String,
    ) -> Result<Self, CameraOutputError> {
        Self::new_selected(
            sim,
            session,
            scope,
            sensor_id,
            config,
            Some((TriggeredKind::Depth, trigger_key)),
        )
    }

    fn new_selected(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        sensor_id: u64,
        config: CameraOutputConfig,
        selected_trigger: Option<(TriggeredKind, String)>,
    ) -> Result<Self, CameraOutputError> {
        let CameraOutputConfig {
            origin,
            frame_id,
            image_key,
            info_key,
            worker_path,
            max_message_bytes,
        } = config;
        let trigger_kind = selected_trigger.as_ref().map(|(kind, _)| *kind);
        let trigger_key = selected_trigger.map(|(_, key)| key);
        if let Some(kind) = trigger_kind {
            kind.extract(sim, sensor_id, 1, origin)?;
        } else {
            extract_camera(sim, sensor_id, 1, origin)?;
        }
        let bound_entity =
            entity_by_id(sim.world(), sensor_id).ok_or(SnapshotError::MissingCamera(sensor_id))?;
        let bound_sensor = sim
            .world()
            .get::<CameraSensor>(bound_entity)
            .ok_or(SnapshotError::MissingCamera(sensor_id))?
            .clone();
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
        let trigger_token = trigger_key
            .as_ref()
            .map(|key| {
                presence_token(
                    key,
                    &session.zid().to_string(),
                    &node,
                    &gz_sim_proto::msgs::Boolean::full_name(),
                    "MS",
                )
            })
            .transpose()?;
        let reservation = Arc::new(if let Some(key) = &trigger_key {
            scope.reserve_keys(session, &[&image_key, &info_key, key])?
        } else {
            scope.reserve(session, [&image_key, &info_key])?
        });
        let image = session
            .declare_publisher(image_key)
            .congestion_control(zenoh::qos::CongestionControl::Drop)
            .wait()?;
        let info = session
            .declare_publisher(info_key)
            .congestion_control(zenoh::qos::CongestionControl::Drop)
            .wait()?;
        let image_token = session.liveliness().declare_token(image_token).wait()?;
        let info_token = session.liveliness().declare_token(info_token).wait()?;
        let trigger = trigger_key
            .zip(trigger_token)
            .map(|(key, token)| {
                TriggerInput::new(
                    session,
                    key,
                    token,
                    max_message_bytes.get(),
                    Arc::clone(&reservation),
                    sim.epoch(),
                    trigger_kind.expect("trigger key has an explicit kind"),
                )
            })
            .transpose()?;
        Ok(Self {
            sensor_id,
            bound_entity,
            bound_sensor,
            origin,
            frame_id,
            worker,
            image,
            info,
            _image_token: image_token,
            _info_token: info_token,
            max_message_bytes,
            session: session.clone(),
            _reservation: reservation,
            trigger,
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
        if self.trigger.is_some() && self.session.is_closed() {
            self.disable_trigger();
            self.acquisition = None;
            self.retiring |= self.client.is_some();
            return Err(CameraOutputError::SessionClosed);
        }
        let result = self.request_inner(sim);
        if result.as_ref().is_err_and(|error| {
            !matches!(
                error,
                CameraOutputError::Busy | CameraOutputError::RetireRequired
            )
        }) {
            self.disable_trigger();
        }
        result
    }

    fn request_inner(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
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
            return if self.trigger.is_some() {
                Ok(Progress::NoDemand)
            } else {
                Err(CameraOutputError::Busy)
            };
        }
        if let Some(trigger) = &mut self.trigger {
            let time = sim.world().resource::<gz_sim_core::UpdateInfo>();
            if time.paused
                || time.dt.is_zero()
                || trigger.last_attempt == Some(sim.elapsed())
                || !trigger.state.active.load(Ordering::Acquire)
                || !trigger.state.pending.swap(false, Ordering::AcqRel)
            {
                return Ok(Progress::NoDemand);
            }
            trigger.last_attempt = Some(sim.elapsed());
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
        let request = if let Some(trigger) = &self.trigger {
            trigger
                .kind
                .extract(sim, self.sensor_id, snapshot_id, self.origin)?
        } else {
            extract_camera(sim, self.sensor_id, snapshot_id, self.origin)?
        };
        let (stamp, camera, depth) = match &request {
            Request::CalibratedSnapshot { stamp, camera, .. }
            | Request::CalibratedShapeSnapshot { stamp, camera, .. } => (*stamp, camera, false),
            Request::CalibratedDepthSnapshot { stamp, camera, .. }
            | Request::CalibratedDepthShapeSnapshot { stamp, camera, .. } => (*stamp, camera, true),
            _ => unreachable!(),
        };
        let acquisition = Duration::new(stamp.seconds, stamp.nanoseconds);
        let calibrations = if let Some(trigger) = &self.trigger {
            trigger
                .kind
                .calibrations(&self.bound_sensor, self.sensor_id)?
        } else {
            camera_calibrations(&self.bound_sensor.0, self.sensor_id)?
        };
        let intrinsics = calibrations.intrinsics.config();
        let info = camera_info_packet_with_projection_offsets(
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
            depth,
            phase: Phase::Submit(request),
        });
        Ok(Progress::Pending)
    }

    /// Advance one IPC transition. No renderer startup, waiting or teardown is
    /// performed here. Reset, removal, fault or lost image demand invalidate the
    /// acquisition before any frame can be published.
    pub fn pump(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
        if self.trigger.is_some() && self.session.is_closed() {
            self.disable_trigger();
            self.acquisition = None;
            self.retiring |= self.client.is_some();
            return Err(CameraOutputError::SessionClosed);
        }
        let result = self.pump_inner(sim);
        if result.is_err() {
            self.disable_trigger();
        }
        result
    }

    fn pump_inner(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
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
                    Some(Reply::Frame {
                        request_id,
                        stamp,
                        rgba,
                    }) if !snapshot_phase
                        && !acquisition.depth
                        && request_id == acquisition.capture_id
                        && stamp == acquisition.stamp =>
                    {
                        acquisition.phase = Phase::PublishFrame { stamp, rgba };
                        self.acquisition = Some(acquisition);
                        return Ok(Progress::FrameReady);
                    }
                    Some(Reply::DepthFrame {
                        request_id,
                        stamp,
                        metres_le,
                    }) if !snapshot_phase
                        && acquisition.depth
                        && request_id == acquisition.capture_id
                        && stamp == acquisition.stamp =>
                    {
                        acquisition.phase = Phase::PublishDepthFrame { stamp, metres_le };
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
            Phase::PublishDepthFrame { stamp, metres_le } => {
                let image = depth_image_packet(
                    &metres_le,
                    Duration::new(stamp.seconds, stamp.nanoseconds),
                    &self.frame_id,
                    self.sequence,
                )?;
                self.sequence = self.sequence.wrapping_add(1);
                publish(&self.image, image, self.max_message_bytes)?;
                return Ok(Progress::ImagePublished);
            }
            Phase::PublishFrame { stamp, rgba } => {
                let image = image_packet(
                    &rgba,
                    Duration::new(stamp.seconds, stamp.nanoseconds),
                    &self.frame_id,
                    self.sequence,
                )?;
                self.sequence = self.sequence.wrapping_add(1);
                publish(&self.image, image, self.max_message_bytes)?;
                return Ok(Progress::ImagePublished);
            }
        }
        self.acquisition = Some(acquisition);
        Ok(Progress::Pending)
    }

    /// Retire the worker outside a latency-sensitive step. A hard kernel stall
    /// may delay the client join indefinitely.
    pub fn retire(&mut self) {
        self.clear_trigger();
        self.acquisition = None;
        drop(self.client.take());
        self.retiring = false;
    }

    fn clear_trigger(&self) {
        if let Some(trigger) = &self.trigger {
            trigger.state.pending.store(false, Ordering::Release);
        }
    }

    fn disable_trigger(&self) {
        if let Some(trigger) = &self.trigger {
            trigger.state.disable();
        }
    }

    fn trigger_pending(&self) -> bool {
        self.trigger.as_ref().is_some_and(|trigger| {
            trigger.state.active.load(Ordering::Acquire)
                && trigger.state.pending.load(Ordering::Acquire)
        })
    }

    fn binding_valid(&self, sim: &Simulation) -> bool {
        !self.invalidated
            && self.trigger.as_ref().is_none_or(|trigger| {
                trigger.state.active.load(Ordering::Acquire)
                    && trigger.epoch == sim.epoch()
                    && !self.session.is_closed()
            })
            && !sim.is_faulted()
            && entity_by_id(sim.world(), self.sensor_id) == Some(self.bound_entity)
            && sim
                .world()
                .get::<CameraSensor>(self.bound_entity)
                .is_some_and(|current| std::sync::Arc::ptr_eq(&current.0, &self.bound_sensor.0))
    }
}

impl Drop for CameraOutput {
    fn drop(&mut self) {
        self.disable_trigger();
    }
}

#[cfg(test)]
#[path = "../tests/support/isolated_camera.rs"]
mod camera_test_isolation;

#[cfg(test)]
#[path = "../tests/private/camera_output.rs"]
mod tests;
