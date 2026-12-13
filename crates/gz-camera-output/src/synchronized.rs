// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One schedule, client and capture slot for the explicit synchronized pair.
use super::*;
use bevy_ecs::{entity::Entity, hierarchy::ChildOf};
use gz_sim_core::UpdateInfo;
use gz_sim_scene::{LocalPose, SensorSchedule};

/// Return the complete pair in RGB, depth order, without IO or scene mutation.
pub(crate) fn synchronized_rgbd_ids(sim: &Simulation) -> Result<[u64; 2], SnapshotError> {
    if sim.is_faulted() {
        return Err(SnapshotError::Faulted);
    }
    let cameras: Vec<_> = sim
        .world()
        .iter_entities()
        .filter(|e| e.contains::<CameraSensor>())
        .take(3)
        .collect();
    if cameras.len() != 2 {
        return Err(SnapshotError::InvalidCamera(0));
    }
    let mut ids = [0; 2];
    let mut common = None;
    for entity in cameras {
        let id = entity
            .get::<gz_sim_core::EntityId>()
            .ok_or(SnapshotError::InvalidIdentity)?
            .get();
        let invalid = || SnapshotError::InvalidCamera(id);
        if id == 0
            || entity_by_id(sim.world(), id) != Some(entity.id())
            || entity.get::<EntityKind>() != Some(&EntityKind::Sensor)
        {
            return Err(invalid());
        }
        let sensor = &entity.get::<CameraSensor>().ok_or_else(invalid)?.0;
        let slot = usize::from(
            sensor
                .effective_type()
                .is_some_and(|kind| kind.as_str() == "depth_camera"),
        );
        if ids[slot] != 0 {
            return Err(invalid());
        }
        ids[slot] = id;
        let parent = entity.get::<ChildOf>().ok_or_else(invalid)?.parent();
        if sim.world().get::<EntityKind>(parent) != Some(&EntityKind::Link) {
            return Err(invalid());
        }
        let local = entity.get::<LocalPose>().ok_or_else(invalid)?.0;
        let world = *entity
            .get::<gz_sim_scene::WorldPose>()
            .ok_or_else(invalid)?;
        if !local
            .translation
            .into_iter()
            .chain(local.rotation)
            .chain(world.translation)
            .chain(world.rotation)
            .all(f64::is_finite)
            || !sensor.update_rate.is_finite()
        {
            return Err(invalid());
        }
        let camera = sensor.camera().ok_or_else(invalid)?;
        let calibration = camera_calibrations(sensor, id)?;
        let k = calibration.intrinsics.config();
        let p = calibration.projection.config();
        let name = entity.get::<gz_sim_scene::Name>().ok_or_else(invalid)?;
        let fallback = name
            .0
            .split_once("::")
            .map(|(_, name)| name)
            .ok_or_else(invalid)?;
        let frame = if sensor.frame_id.is_empty() {
            sensor.gz_frame_id.as_deref().unwrap_or(fallback)
        } else {
            &sensor.frame_id
        };
        if k != p
            || k.width != 64
            || k.height != 64
            || k.skew != 0.0
            || p.skew != 0.0
            || calibration.projection_offsets != [0.0; 2]
            || frame.is_empty()
        {
            return Err(invalid());
        }
        let value = (
            parent,
            local.translation,
            local.rotation,
            world.translation,
            world.rotation,
            sensor.update_rate,
            camera.visibility_mask,
            k,
            frame.to_owned(),
        );
        if common.as_ref().is_some_and(|old| old != &value) {
            return Err(invalid());
        }
        common = Some(value);
    }
    if ids.contains(&0) {
        return Err(SnapshotError::InvalidCamera(0));
    }
    Ok(ids)
}

/// Snapshot exactly one scene/camera cut; the worker renders both attachments once.
fn extract_synchronized_rgbd(
    sim: &Simulation,
    ids: [u64; 2],
    request_id: u64,
    origin: [f64; 3],
) -> Result<Request, SnapshotError> {
    if synchronized_rgbd_ids(sim)? != ids {
        return Err(SnapshotError::InvalidCamera(0));
    }
    match extract_camera(sim, ids[0], request_id, origin)? {
        Request::CalibratedShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
        } => Ok(Request::CalibratedRgbdShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
        }),
        Request::CalibratedSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
        } => Ok(Request::CalibratedRgbdShapeSnapshot {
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
        }),
        _ => Err(SnapshotError::InvalidCamera(ids[0])),
    }
}

/// Admit complete message budgets and all four keys before any world/camera IO.
pub(crate) fn preflight(
    sim: &Simulation,
    ids: [u64; 2],
    configs: [&CameraOutputConfig; 2],
) -> Result<(), CameraOutputError> {
    extract_synchronized_rgbd(sim, ids, 1, configs[0].origin)?;
    if configs[0].origin != configs[1].origin
        || configs[0].worker_path != configs[1].worker_path
        || configs[0].frame_id.is_empty()
        || configs[0].frame_id != configs[1].frame_id
    {
        return Err(CameraOutputError::OwnerInvalid);
    }
    TrustedWorker::from_operator_config(configs[0].worker_path.clone())
        .map_err(CameraOutputError::Client)?;
    let mut keys = BTreeSet::new();
    // Maximum supported protobuf seconds/ns and sequence envelope, not a
    // fabricated acquisition. All payload lengths are fixed for this mode.
    let time = Duration::new(i64::MAX as u64, 999_999_999);
    let rgba = vec![0; 64 * 64 * 4];
    let depth: Vec<_> = (0..64 * 64)
        .flat_map(|_| f32::INFINITY.to_le_bytes())
        .collect();
    for (index, config) in configs.into_iter().enumerate() {
        for (key, message) in [
            (&config.image_key, gz_sim_proto::msgs::Image::full_name()),
            (
                &config.info_key,
                gz_sim_proto::msgs::CameraInfo::full_name(),
            ),
        ] {
            if !keys.insert(key) {
                return Err(CameraOutputError::DuplicateTopics);
            }
            publication_token(
                key,
                "00000000000000000000000000000001",
                "preflight",
                &message,
            )?;
        }
        let entity =
            entity_by_id(sim.world(), ids[index]).ok_or(CameraOutputError::OwnerInvalid)?;
        let sensor = sim
            .world()
            .get::<CameraSensor>(entity)
            .ok_or(CameraOutputError::OwnerInvalid)?;
        SensorSchedule::new(sensor.0.update_rate)?;
        let c = camera_calibrations(&sensor.0, ids[index])?
            .intrinsics
            .config();
        let k = IntrinsicValues {
            fx: c.fx,
            fy: c.fy,
            cx: c.cx,
            cy: c.cy,
        };
        let info = camera_info_packet_at_size(time, &config.frame_id, k, k, 0.0, 0.0, [64, 64])?;
        let image = if index == 0 {
            image_packet_at_size(&rgba, time, &config.frame_id, u64::MAX, [64, 64])?
        } else {
            depth_image_packet_at_size(&depth, time, &config.frame_id, u64::MAX, [64, 64])?
        };
        for size in [info.encoded_len(), image.encoded_len()] {
            if size > config.max_message_bytes.get() {
                return Err(CameraOutputError::PublicationTooLarge {
                    size,
                    limit: config.max_message_bytes.get(),
                });
            }
        }
    }
    Ok(())
}

struct Bound {
    entity: Entity,
    sensor: CameraSensor,
    parent: Entity,
    local: gz_sim_scene::WorldPose,
}
struct Endpoint {
    image: Publisher<'static>,
    info: Publisher<'static>,
    _tokens: [LivelinessToken; 2],
    _reservation: WriterReservation,
    frame: String,
    limit: NonZeroUsize,
}
enum PairPhase {
    Submit(Request),
    SnapshotReply,
    CaptureReply,
    Publish { rgba: Vec<u8>, metres_le: Vec<u8> },
}
struct PairAcquisition {
    stamp: Stamp,
    capture_id: u64,
    phase: PairPhase,
}

pub(crate) struct SynchronizedRgbdOutput {
    ids: [u64; 2],
    bound: [Bound; 2],
    endpoints: [Endpoint; 2],
    session: Session,
    worker: TrustedWorker,
    origin: [f64; 3],
    schedule: SensorSchedule,
    epoch: u64,
    last_attempt: Option<Duration>,
    next_id: u64,
    sequence: u64,
    client: Option<Client>,
    acquisition: Option<PairAcquisition>,
    retiring: bool,
    invalidated: bool,
}

impl SynchronizedRgbdOutput {
    pub(crate) fn new(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        ids: [u64; 2],
        configs: [CameraOutputConfig; 2],
    ) -> Result<Self, CameraOutputError> {
        preflight(sim, ids, [&configs[0], &configs[1]])?;
        let worker = TrustedWorker::from_operator_config(configs[0].worker_path.clone())
            .map_err(CameraOutputError::Client)?;
        let bound: Vec<_> = ids
            .into_iter()
            .map(|id| {
                let entity =
                    entity_by_id(sim.world(), id).ok_or(CameraOutputError::OwnerInvalid)?;
                Ok(Bound {
                    entity,
                    sensor: sim
                        .world()
                        .get::<CameraSensor>(entity)
                        .ok_or(CameraOutputError::OwnerInvalid)?
                        .clone(),
                    parent: sim
                        .world()
                        .get::<ChildOf>(entity)
                        .ok_or(CameraOutputError::OwnerInvalid)?
                        .parent(),
                    local: sim
                        .world()
                        .get::<LocalPose>(entity)
                        .ok_or(CameraOutputError::OwnerInvalid)?
                        .0,
                })
            })
            .collect::<Result<_, CameraOutputError>>()?;
        let bound: [Bound; 2] = bound
            .try_into()
            .map_err(|_| CameraOutputError::OwnerInvalid)?;
        let schedule = SensorSchedule::new(bound[0].sensor.0.update_rate)?;
        // Both reservations are acquired before declaring any publisher. Failure
        // of the second unwinds the first; the complete four-key set was checked.
        let reservations = [
            scope.reserve(session, [&configs[0].image_key, &configs[0].info_key])?,
            scope.reserve(session, [&configs[1].image_key, &configs[1].info_key])?,
        ];
        if session.is_closed() {
            return Err(CameraOutputError::SessionClosed);
        }
        let origin = configs[0].origin;
        let mut endpoints = Vec::with_capacity(2);
        for (config, reservation) in configs.into_iter().zip(reservations) {
            let node = uuid::Uuid::new_v4().to_string();
            let image_token = publisher_token(
                &config.image_key,
                session,
                &node,
                &gz_sim_proto::msgs::Image::full_name(),
            )?;
            let info_token = publisher_token(
                &config.info_key,
                session,
                &node,
                &gz_sim_proto::msgs::CameraInfo::full_name(),
            )?;
            let image = session
                .declare_publisher(config.image_key)
                .congestion_control(zenoh::qos::CongestionControl::Drop)
                .wait()?;
            let info = session
                .declare_publisher(config.info_key)
                .congestion_control(zenoh::qos::CongestionControl::Drop)
                .wait()?;
            endpoints.push(Endpoint {
                image,
                info,
                _tokens: [
                    session.liveliness().declare_token(image_token).wait()?,
                    session.liveliness().declare_token(info_token).wait()?,
                ],
                _reservation: reservation,
                frame: config.frame_id,
                limit: config.max_message_bytes,
            });
        }
        Ok(Self {
            ids,
            bound,
            endpoints: endpoints
                .try_into()
                .map_err(|_| CameraOutputError::OwnerInvalid)?,
            session: session.clone(),
            worker,
            origin,
            schedule,
            epoch: sim.epoch(),
            last_attempt: None,
            next_id: 1,
            sequence: 0,
            client: None,
            acquisition: None,
            retiring: false,
            invalidated: false,
        })
    }

    pub(crate) fn binding_valid(&self, sim: &Simulation) -> bool {
        !self.invalidated
            && !sim.is_faulted()
            && self.epoch == sim.epoch()
            && synchronized_rgbd_ids(sim).is_ok_and(|ids| ids == self.ids)
            && self.ids.into_iter().zip(&self.bound).all(|(id, old)| {
                entity_by_id(sim.world(), id) == Some(old.entity)
                    && sim
                        .world()
                        .get::<CameraSensor>(old.entity)
                        .is_some_and(|s| Arc::ptr_eq(&s.0, &old.sensor.0))
                    && sim.world().get::<ChildOf>(old.entity).map(ChildOf::parent)
                        == Some(old.parent)
                    && sim.world().get::<LocalPose>(old.entity).is_some_and(|p| {
                        p.0.translation == old.local.translation
                            && p.0.rotation == old.local.rotation
                    })
            })
    }
    fn validate(&mut self, sim: &Simulation) -> Result<(), CameraOutputError> {
        if !self.binding_valid(sim) {
            self.invalidated = true;
            self.acquisition = None;
            self.retiring |= self.client.is_some();
            return Err(CameraOutputError::OwnerInvalid);
        }
        if self.session.is_closed() {
            self.acquisition = None;
            self.retiring |= self.client.is_some();
            return Err(CameraOutputError::SessionClosed);
        }
        Ok(())
    }
    pub(crate) fn demand(&self, sim: &Simulation) -> Result<[(bool, bool); 2], CameraOutputError> {
        if !self.binding_valid(sim) {
            return Err(CameraOutputError::OwnerInvalid);
        }
        if self.session.is_closed() {
            return Err(CameraOutputError::SessionClosed);
        }
        let mut result = [(false, false); 2];
        for (row, e) in result.iter_mut().zip(&self.endpoints) {
            *row = (
                e.image.matching_status().wait()?.matching(),
                e.info.matching_status().wait()?.matching(),
            );
        }
        Ok(result)
    }
    pub(crate) fn diagnostics(&self) -> Option<(Option<u32>, gz_render_client::ClientLifetime)> {
        self.client
            .as_ref()
            .map(|c| (c.worker_pid(), c.diagnostic_lifetime()))
    }
    pub(crate) fn request_due(
        &mut self,
        sim: &Simulation,
    ) -> Result<Option<Progress>, CameraOutputError> {
        self.validate(sim)?;
        if self.retiring {
            return Err(CameraOutputError::RetireRequired);
        }
        // Demand-loss retirement precedes pause/cadence, even after a completed pair.
        let demand = self.demand(sim)?;
        let images = demand.iter().all(|d| d.0);
        if !images && self.client.is_some() {
            self.acquisition = None;
            self.retiring = true;
            return Ok(Some(Progress::RetireRequired));
        }
        let time = sim.world().resource::<UpdateInfo>();
        if time.paused
            || time.dt.is_zero()
            || self.last_attempt == Some(sim.elapsed())
            || !self.schedule.is_due(sim.elapsed())
        {
            return Ok(None);
        }
        if self.acquisition.is_some() {
            return Err(CameraOutputError::Busy);
        }
        if !images && !demand.iter().any(|d| d.1) {
            return Ok(Some(Progress::NoDemand));
        }
        self.schedule.take_sample(sim.elapsed(), false)?;
        self.last_attempt = Some(sim.elapsed());
        let result = self.request_observed(sim, demand);
        if result.is_err() {
            self.acquisition = None;
            self.retiring |= self.client.is_some();
        }
        result.map(Some)
    }
    fn request_observed(
        &mut self,
        sim: &Simulation,
        demand: [(bool, bool); 2],
    ) -> Result<Progress, CameraOutputError> {
        let request = extract_synchronized_rgbd(sim, self.ids, self.next_id, self.origin)?;
        let Request::CalibratedRgbdShapeSnapshot { stamp, .. } = &request else {
            return Err(CameraOutputError::Protocol);
        };
        let stamp = *stamp;
        let info: Vec<_> = self
            .bound
            .iter()
            .zip(&self.endpoints)
            .map(|(bound, e)| {
                let c = camera_calibrations(&bound.sensor.0, self.ids[0])?
                    .intrinsics
                    .config();
                let k = IntrinsicValues {
                    fx: c.fx,
                    fy: c.fy,
                    cx: c.cx,
                    cy: c.cy,
                };
                let packet = camera_info_packet_at_size(
                    Duration::new(stamp.seconds, stamp.nanoseconds),
                    &e.frame,
                    k,
                    k,
                    0.0,
                    0.0,
                    [64, 64],
                )?;
                if packet.encoded_len() > e.limit.get() {
                    return Err(CameraOutputError::PublicationTooLarge {
                        size: packet.encoded_len(),
                        limit: e.limit.get(),
                    });
                }
                Ok(packet)
            })
            .collect::<Result<_, CameraOutputError>>()?;
        let images = demand.iter().all(|d| d.0);
        let capture_ids = if images {
            let capture_id = self
                .next_id
                .checked_add(1)
                .ok_or(CameraOutputError::IdExhausted)?;
            Some((
                capture_id,
                capture_id
                    .checked_add(1)
                    .ok_or(CameraOutputError::IdExhausted)?,
            ))
        } else {
            None
        };
        for ((packet, e), d) in info.into_iter().zip(&self.endpoints).zip(demand) {
            if d.1 {
                publish(&e.info, packet, e.limit)?;
            }
        }
        let Some((capture_id, next)) = capture_ids else {
            return Ok(Progress::InfoPublished);
        };
        if self.client.is_none() {
            self.client =
                Some(Client::start(self.worker.clone()).map_err(CameraOutputError::Client)?);
        }
        self.next_id = next;
        self.acquisition = Some(PairAcquisition {
            stamp,
            capture_id,
            phase: PairPhase::Submit(request),
        });
        Ok(Progress::Pending)
    }
    pub(crate) fn pump(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
        self.validate(sim)?;
        if self.retiring {
            return Ok(Progress::RetireRequired);
        }
        if self.client.is_some() && !self.demand(sim)?.iter().all(|d| d.0) {
            self.acquisition = None;
            self.retiring = true;
            return Ok(Progress::RetireRequired);
        }
        let Some(mut a) = self.acquisition.take() else {
            return Ok(Progress::NoDemand);
        };
        let snapshot = matches!(
            &a.phase,
            PairPhase::Submit(Request::CalibratedRgbdShapeSnapshot { .. })
                | PairPhase::SnapshotReply
        );
        let result = (|| {
            let client = self.client.as_ref().ok_or(CameraOutputError::Protocol)?;
            match a.phase {
                PairPhase::Submit(request) => match client.try_send(request) {
                    Ok(()) => {
                        a.phase = if snapshot {
                            PairPhase::SnapshotReply
                        } else {
                            PairPhase::CaptureReply
                        };
                        if !snapshot {
                            self.acquisition = Some(a);
                            return Ok(Progress::CaptureSubmitted);
                        }
                    }
                    Err(SubmitError::Busy(request) | SubmitError::NotReady(request)) => {
                        a.phase = PairPhase::Submit(request);
                        self.acquisition = Some(a);
                        return Ok(Progress::Backpressure);
                    }
                    Err(SubmitError::Closed(_)) => {
                        return Err(CameraOutputError::Client(ClientError::Closed));
                    }
                    Err(_) => return Err(CameraOutputError::Protocol),
                },
                PairPhase::SnapshotReply | PairPhase::CaptureReply => {
                    match client.try_reply().map_err(CameraOutputError::Client)? {
                        None | Some(Reply::Ready { .. }) => {
                            a.phase = if snapshot {
                                PairPhase::SnapshotReply
                            } else {
                                PairPhase::CaptureReply
                            };
                        }
                        Some(Reply::SnapshotAccepted { request_id })
                            if snapshot && request_id.checked_add(1) == Some(a.capture_id) =>
                        {
                            a.phase = PairPhase::Submit(Request::Capture {
                                request_id: a.capture_id,
                            });
                            self.acquisition = Some(a);
                            return Ok(Progress::SnapshotAccepted);
                        }
                        Some(Reply::RgbdFrame {
                            request_id,
                            stamp,
                            rgba,
                            metres_le,
                        }) if !snapshot && request_id == a.capture_id && stamp == a.stamp => {
                            a.phase = PairPhase::Publish { rgba, metres_le };
                            self.acquisition = Some(a);
                            return Ok(Progress::FrameReady);
                        }
                        Some(Reply::Error {
                            kind,
                            request_id,
                            message,
                        }) => {
                            return Err(CameraOutputError::Worker {
                                kind,
                                request_id,
                                message,
                            });
                        }
                        Some(Reply::Busy { .. } | Reply::SnapshotBusy { .. }) => {
                            return Err(CameraOutputError::Busy);
                        }
                        Some(_) => return Err(CameraOutputError::Protocol),
                    }
                }
                PairPhase::Publish { rgba, metres_le } => {
                    self.publish_planes(a.stamp, &rgba, &metres_le)?;
                    return Ok(Progress::RgbdImagesPublished);
                }
            }
            self.acquisition = Some(a);
            Ok(Progress::Pending)
        })();
        if result.is_err() {
            self.acquisition = None;
            self.retiring = true;
        }
        result
    }
    fn publish_planes(
        &mut self,
        stamp: Stamp,
        rgba: &[u8],
        metres_le: &[u8],
    ) -> Result<(), CameraOutputError> {
        let time = Duration::new(stamp.seconds, stamp.nanoseconds);
        let rgb = image_packet_at_size(
            rgba,
            time,
            &self.endpoints[0].frame,
            self.sequence,
            [64, 64],
        )?;
        let depth = depth_image_packet_at_size(
            metres_le,
            time,
            &self.endpoints[1].frame,
            self.sequence,
            [64, 64],
        )?;
        for (packet, e) in [&rgb, &depth].into_iter().zip(&self.endpoints) {
            if packet.encoded_len() > e.limit.get() {
                return Err(CameraOutputError::PublicationTooLarge {
                    size: packet.encoded_len(),
                    limit: e.limit.get(),
                });
            }
        }
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or(CameraOutputError::IdExhausted)?;
        // Two local puts cannot promise atomic multi-topic network delivery.
        publish(&self.endpoints[0].image, rgb, self.endpoints[0].limit)?;
        publish(&self.endpoints[1].image, depth, self.endpoints[1].limit)?;
        Ok(())
    }
    pub(crate) fn retire(&mut self) {
        self.acquisition = None;
        drop(self.client.take());
        self.retiring = false;
    }
}
impl Drop for SynchronizedRgbdOutput {
    fn drop(&mut self) {
        self.retire();
    }
}

#[cfg(test)]
#[path = "../tests/private/synchronized.rs"]
mod tests;
