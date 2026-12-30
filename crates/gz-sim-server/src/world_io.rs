// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Direct Zenoh ownership for this world's clock, poses and control endpoints.
use gz_sim_proto::{
    msgs::{Boolean, Clock, PoseV},
    prost::{Message, Name},
};
use std::{
    env,
    error::Error,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU64, Ordering},
        mpsc,
    },
    thread,
    time::{Duration, Instant},
};
use zenoh::{
    Wait,
    liveliness::LivelinessToken,
    pubsub::Publisher,
    qos::CongestionControl,
    query::{Query, Queryable},
};

type Result<T> = std::result::Result<T, Box<dyn Error + Send + Sync>>;
pub(super) use crate::air_pressure_io::AirPressureOutput;
pub(super) use crate::air_speed_io::AirSpeedOutput;
pub(super) use crate::altimeter_io::AltimeterOutput;
pub(super) use crate::contact_io::ContactOutput;
pub(super) use crate::force_torque_io::ForceTorqueOutput;
pub(super) use crate::imu_io::ImuOutput;
pub(super) use crate::joint_state_io::JointStateOutput;
pub(super) use crate::lidar_io::LidarOutput;
pub(super) use crate::logical_camera_io::{LogicalCameraChannel, LogicalCameraOutput};
pub(super) use crate::magnetometer_io::MagnetometerOutput;
pub(super) use crate::odometry_publisher_io::{
    GroundTruthOdometryChannel, GroundTruthOdometryOutput,
};
pub(super) use crate::pose_publisher_io::{PoseMessage, PosePublisherOutput};

const TCP_PROFILE: [(&str, u64); 5] = [
    ("transport/link/tx/lease", 1000),
    ("transport/link/tx/keep_alive", 4),
    (
        "transport/link/tx/queue/congestion_control/block/wait_before_close",
        100_000,
    ),
    (
        "transport/link/tx/queue/congestion_control/drop/wait_before_drop",
        0,
    ),
    (
        "transport/link/tx/queue/congestion_control/drop/max_wait_before_drop_fragments",
        1000,
    ),
];

/// What differs when camera output shares the session: a message larger than the
/// queue is lost unless its fragments may wait for the ones before them.
const CAMERA_WAITS: [(&str, u64); 2] = [(TCP_PROFILE[3].0, 1000), (TCP_PROFILE[4].0, 50_000)];

fn configure_tcp_profile(config: &mut zenoh::Config, cameras: bool) -> Result<()> {
    let defaults = zenoh::Config::default();
    let camera_waits = if cameras { &CAMERA_WAITS[..] } else { &[] };
    // The later value of a path wins.
    let profile = std::collections::BTreeMap::from_iter(
        TCP_PROFILE.into_iter().chain(camera_waits.iter().copied()),
    );
    for (path, expected) in profile {
        let value = config.get_json(path)?;
        // Native defaults favor graceful delivery over bounded simulator shutdown.
        if value.trim() == "null" || value == defaults.get_json(path)? {
            config.insert_json5(path, &expected.to_string())?;
        } else if value.trim().parse::<u64>() != Ok(expected) {
            return Err(format!("unsupported TCP setting {path}: expected {expected}").into());
        }
    }
    Ok(())
}

struct ControlResponse {
    bytes: Vec<u8>,
    failures: Arc<AtomicU64>,
    accounted: bool,
}

impl Drop for ControlResponse {
    fn drop(&mut self) {
        if !self.accounted {
            self.failures.fetch_add(1, Ordering::Relaxed);
        }
    }
}

pub(super) struct ControlRequest {
    /// The place of its service among those of its queue.
    pub(super) service: usize,
    pub(super) payload: Vec<u8>,
    response: mpsc::SyncSender<ControlResponse>,
    reply_failures: Arc<AtomicU64>,
}

impl ControlRequest {
    /// The next request that waits, if any.
    pub(super) fn next(
        requests: &mpsc::Receiver<Self>,
    ) -> std::result::Result<Option<Self>, crate::Error> {
        match requests.try_recv() {
            Ok(request) => Ok(Some(request)),
            Err(mpsc::TryRecvError::Empty) => Ok(None),
            Err(mpsc::TryRecvError::Disconnected) => Err(crate::Error::WorldClosed),
        }
    }

    pub(super) fn reply(self, bytes: Vec<u8>) -> Result<()> {
        match self.response.try_send(ControlResponse {
            bytes,
            failures: self.reply_failures,
            accounted: false,
        }) {
            Ok(()) => Ok(()),
            Err(error) => {
                let (mut response, reason) = match error {
                    mpsc::TrySendError::Full(response) => (response, "control reply full"),
                    mpsc::TrySendError::Disconnected(response) => {
                        (response, "control reply closed")
                    }
                };
                // The CPU caller counts failed admission; only admitted replies
                // need the IO-side discard guard.
                response.accounted = true;
                Err(reason.into())
            }
        }
    }
}

struct PendingControl {
    query: Query,
    response: mpsc::Receiver<ControlResponse>,
}

pub(super) enum ControlWork {
    World(Query),
    #[cfg(feature = "gpu-batch")]
    GpuRequest(Query, mpsc::SyncSender<ControlRequest>),
    Service(usize, Query),
    InstallServices {
        services: Vec<Service>,
        receipt: mpsc::SyncSender<std::result::Result<(), String>>,
    },
    Rate(crate::rates::RateRequest),
    Stop,
}

pub(super) struct Service {
    key: String,
    /// The type of its requests.
    message: &'static str,
    input: ServiceInput,
}

/// A service's queue, and its place among the services of that queue.
type ServiceInput = (mpsc::SyncSender<ControlRequest>, usize);

struct ServiceDeclarations {
    _queries: Vec<Queryable<()>>,
    _presence: Vec<LivelinessToken>,
    inputs: Vec<ServiceInput>,
}

fn queue_request(
    query: Query,
    commands: &mpsc::SyncSender<ControlRequest>,
    service: usize,
    pending: &mut Vec<PendingControl>,
    failures: &Arc<AtomicU64>,
) -> std::result::Result<(), mpsc::TrySendError<ControlRequest>> {
    let (response, replies) = mpsc::sync_channel(1);
    let payload = query
        .payload()
        .map(|value| value.to_bytes().into_owned())
        .unwrap_or_default();
    commands.try_send(ControlRequest {
        service,
        payload,
        response,
        reply_failures: Arc::clone(failures),
    })?;
    pending.push(PendingControl {
        query,
        response: replies,
    });
    Ok(())
}

pub(super) const CONTACT_FAILURE_INDEX: usize = 17;
pub(super) const FORCE_TORQUE_FAILURE_INDEX: usize = 18;
pub(super) const AIR_PRESSURE_FAILURE_INDEX: usize = 7;
pub(super) const MAGNETOMETER_FAILURE_INDEX: usize = 8;
pub(super) const JOINT_STATE_FAILURE_INDEX: usize = 9;
pub(super) const AIR_SPEED_FAILURE_INDEX: usize = 10;
pub(super) const POSE_PUBLISHER_FAILURE_INDEX: usize = 11;
pub(super) const LOGICAL_CAMERA_IMAGE_FAILURE_INDEX: usize = 12;
pub(super) const LOGICAL_CAMERA_FRUSTUM_FAILURE_INDEX: usize = 13;
pub(super) const GROUND_TRUTH_ODOMETRY_FAILURE_INDEX: usize = 14;
pub(super) const GROUND_TRUTH_ODOMETRY_COVARIANCE_FAILURE_INDEX: usize = 15;
pub(super) const GROUND_TRUTH_ODOMETRY_TF_FAILURE_INDEX: usize = 16;

enum WorldWork {
    Clock(u64, Vec<u8>),
    Poses(u64, Vec<u8>),
    Imu(u64, crate::imu_io::ImuJob),
    Lidar(u64, crate::lidar_io::LidarJob),
    Altimeter(u64, crate::altimeter_io::AltimeterJob),
    Contact(u64, crate::contact_io::ContactJob),
    ForceTorque(u64, crate::force_torque_io::ForceTorqueJob),
    AirPressure(u64, crate::air_pressure_io::AirPressureJob),
    AirSpeed(u64, crate::air_speed_io::AirSpeedJob),
    LogicalCamera(u64, crate::logical_camera_io::LogicalCameraJob),
    GroundTruthOdometry(u64, crate::odometry_publisher_io::GroundTruthOdometryJob),
    JointState(u64, crate::joint_state_io::JointStateJob),
    PosePublisher(u64, crate::pose_publisher_io::PosePublisherJob),
    Magnetometer(u64, crate::magnetometer_io::MagnetometerJob),
    Odometry(u64, crate::diff_drive_io::Job),
    InstallDrive(crate::diff_drive_io::Setup, crate::diff_drive_io::Receipt),
    InstallJointControllers(
        crate::joint_controller_io::Setup,
        crate::joint_controller_io::Receipt,
    ),
    InstallLidar(
        String,
        mpsc::SyncSender<std::result::Result<Arc<LidarOutput>, String>>,
    ),
    InstallImu(
        String,
        mpsc::SyncSender<std::result::Result<Arc<ImuOutput>, String>>,
    ),
    InstallAltimeter(
        String,
        mpsc::SyncSender<std::result::Result<Arc<AltimeterOutput>, String>>,
    ),
    InstallContact(
        String,
        mpsc::SyncSender<std::result::Result<Arc<ContactOutput>, String>>,
    ),
    InstallForceTorque(
        String,
        mpsc::SyncSender<std::result::Result<Arc<ForceTorqueOutput>, String>>,
    ),
    InstallAirPressure(
        String,
        mpsc::SyncSender<std::result::Result<Arc<AirPressureOutput>, String>>,
    ),
    InstallLogicalCamera(
        String,
        LogicalCameraChannel,
        mpsc::SyncSender<std::result::Result<Arc<LogicalCameraOutput>, String>>,
    ),
    InstallGroundTruthOdometry(
        String,
        GroundTruthOdometryChannel,
        mpsc::SyncSender<std::result::Result<Arc<GroundTruthOdometryOutput>, String>>,
    ),
    InstallWrenches(
        crate::apply_link_wrench_io::WrenchSetup,
        mpsc::SyncSender<std::result::Result<(), String>>,
    ),
    InstallAirSpeed(
        String,
        mpsc::SyncSender<std::result::Result<Arc<AirSpeedOutput>, String>>,
    ),
    InstallJointState(
        String,
        mpsc::SyncSender<std::result::Result<Arc<JointStateOutput>, String>>,
    ),
    InstallPosePublisher(
        String,
        PoseMessage,
        mpsc::SyncSender<std::result::Result<Arc<PosePublisherOutput>, String>>,
    ),
    InstallMagnetometer(
        String,
        mpsc::SyncSender<std::result::Result<Arc<MagnetometerOutput>, String>>,
    ),
    RootClock(u64, Arc<Publisher<'static>>, Vec<u8>),
    InstallRates(
        crate::rates::RateSetup,
        mpsc::SyncSender<std::result::Result<(), String>>,
    ),
    InstallForces(
        crate::force_io::ForceSetup,
        mpsc::SyncSender<std::result::Result<(), String>>,
    ),
    Stop,
}

fn reply_controls(pending: &mut Vec<PendingControl>, session: &zenoh::Session, failed: &AtomicU64) {
    let mut index = 0;
    while index < pending.len() {
        let response = match pending[index].response.try_recv() {
            Ok(bytes) => Some(Some(bytes)),
            Err(mpsc::TryRecvError::Disconnected) => Some(None),
            Err(mpsc::TryRecvError::Empty) => None,
        };
        let Some(response) = response else {
            index += 1;
            continue;
        };
        let request = pending.swap_remove(index);
        if let Some(mut response) = response {
            let bytes = std::mem::take(&mut response.bytes);
            response.accounted = true;
            if session.is_closed()
                || request
                    .query
                    .reply(request.query.key_expr().clone(), bytes)
                    .wait()
                    .is_err()
            {
                failed.fetch_add(1, Ordering::Relaxed);
            }
        }
        // Query finalization can send a blocking protocol message. Keep it here.
        drop(request);
    }
}

pub(super) struct RootClock {
    pub(super) publisher: Arc<Publisher<'static>>,
    _presence: LivelinessToken,
}

pub(super) struct WorldIo {
    _presence: [LivelinessToken; 2],
    pub(super) clock: Arc<Publisher<'static>>,
    pub(super) poses: Arc<Publisher<'static>>,
    pub(super) controls: mpsc::Receiver<ControlRequest>,
    pub(super) rejected: Arc<AtomicU64>,
    pub(super) ingress_drops: Arc<AtomicU64>,
    pub(super) reply_failures: Arc<AtomicU64>,
    pub(super) publication_failures: Arc<[AtomicU64; 19]>,
    pub(super) epoch: Arc<AtomicU64>,
    pub(super) max_message_bytes: usize,
    capacity: usize,
    control_key: String,
    pub(super) service_keys: std::sync::OnceLock<Vec<String>>,
    #[cfg(feature = "gpu-batch")]
    gpu_keys: std::sync::OnceLock<[String; 2]>,
    pub(super) session: zenoh::Session,
    process: String,
    node: String,
    stop: Arc<AtomicBool>,
    incoming: crossbeam_channel::Sender<WorldWork>,
    control_worker: Option<thread::JoinHandle<()>>,
    publication_worker: Option<thread::JoinHandle<()>>,
    control_incoming: mpsc::SyncSender<ControlWork>,
}

impl WorldIo {
    pub(super) fn new(
        clock_key: String,
        control_key: String,
        poses_key: String,
        capacity: usize,
        max_bytes: usize,
    ) -> Result<Self> {
        let config = match env::var_os("ZENOH_CONFIG") {
            Some(path) => zenoh::Config::from_file(path)?,
            None => zenoh::Config::default(),
        };
        Self::new_with_config(
            clock_key,
            control_key,
            poses_key,
            capacity,
            max_bytes,
            config,
        )
    }

    pub(super) fn new_with_config(
        clock_key: String,
        control_key: String,
        poses_key: String,
        capacity: usize,
        max_bytes: usize,
        config: zenoh::Config,
    ) -> Result<Self> {
        Self::open(
            [clock_key, control_key, poses_key],
            capacity,
            max_bytes,
            config,
            false,
        )
    }

    /// `cameras`: whether camera output shares this session.
    pub(super) fn open(
        [clock_key, control_key, poses_key]: [String; 3],
        capacity: usize,
        max_bytes: usize,
        mut config: zenoh::Config,
        cameras: bool,
    ) -> Result<Self> {
        if capacity == 0 || max_bytes == 0 {
            return Err("invalid world ingress bounds".into());
        }
        if clock_key == poses_key {
            return Err("world clock and pose publisher keys collide".into());
        }
        configure_tcp_profile(&mut config, cameras)?;
        let session = zenoh::open(config).wait()?;
        let process = uuid::Uuid::new_v4().to_string();
        let node = uuid::Uuid::new_v4().to_string();
        let clock = Arc::new(
            session
                .declare_publisher(clock_key.clone())
                .congestion_control(CongestionControl::Drop)
                .wait()?,
        );
        let poses = Arc::new(
            session
                .declare_publisher(poses_key.clone())
                .congestion_control(CongestionControl::Drop)
                .wait()?,
        );
        let rejected = Arc::new(AtomicU64::new(0));
        let ingress_drops = Arc::new(AtomicU64::new(0));
        let dropped = Arc::clone(&rejected);
        let ingress_lost = Arc::clone(&ingress_drops);
        let (control_incoming, queries) = mpsc::sync_channel(capacity);
        let tx = control_incoming.clone();
        let endpoint = session
            .declare_queryable(control_key.clone())
            .callback(move |query: Query| {
                if query
                    .payload()
                    .is_some_and(|payload| payload.len() > max_bytes)
                {
                    dropped.fetch_add(1, Ordering::Relaxed);
                    return;
                }
                match tx.try_send(ControlWork::World(query)) {
                    Ok(()) => {}
                    Err(mpsc::TrySendError::Full(_)) => {
                        dropped.fetch_add(1, Ordering::Relaxed);
                        ingress_lost.fetch_add(1, Ordering::Relaxed);
                    }
                    Err(mpsc::TrySendError::Disconnected(_)) => {
                        dropped.fetch_add(1, Ordering::Relaxed);
                    }
                }
            })
            .wait()?;
        let clock_presence = session
            .liveliness()
            .declare_token(presence(
                &clock_key,
                &process,
                &node,
                "MP",
                &Clock::full_name(),
            )?)
            .wait()?;
        let control_presence = session
            .liveliness()
            .declare_token(presence(
                &control_key,
                &process,
                &node,
                "SS",
                "gz.msgs.WorldControl&gz.msgs.Boolean",
            )?)
            .wait()?;
        let poses_presence = session
            .liveliness()
            .declare_token(presence(
                &poses_key,
                &process,
                &node,
                "MP",
                &PoseV::full_name(),
            )?)
            .wait()?;
        let (commands, controls) = mpsc::sync_channel(capacity);
        let stop = Arc::new(AtomicBool::new(false));
        let worker_stop = Arc::clone(&stop);
        let reply_failures = Arc::new(AtomicU64::new(0));
        let failed = Arc::clone(&reply_failures);
        let worker_rejected = Arc::clone(&rejected);
        let worker_ingress_lost = Arc::clone(&ingress_drops);
        let worker_session = session.clone();
        let service_ingress = control_incoming.clone();
        let service_process = process.clone();
        let service_node = node.clone();
        let worker_clock = Arc::clone(&clock);
        let worker_poses = Arc::clone(&poses);
        let epoch = Arc::new(AtomicU64::new(0));
        let worker_epoch = Arc::clone(&epoch);
        let publication_failures: Arc<[AtomicU64; 19]> =
            Arc::new(std::array::from_fn(|_| AtomicU64::new(0)));
        let failures = Arc::clone(&publication_failures);
        let control_worker =
            thread::Builder::new()
                .name("world-controls".into())
                .spawn(move || {
                    let _declarations = (endpoint, control_presence);
                    let mut services: Option<ServiceDeclarations> = None;
                    let mut pending = Vec::with_capacity(capacity);
                    while !worker_stop.load(Ordering::Acquire) {
                        reply_controls(&mut pending, &worker_session, &failed);
                        let incoming = if pending.is_empty() {
                            queries
                                .recv()
                                .map_err(|_| mpsc::RecvTimeoutError::Disconnected)
                        } else {
                            queries.recv_timeout(Duration::from_millis(1))
                        };
                        match incoming {
                            Ok(ControlWork::World(query)) if pending.len() < capacity => {
                                if let Err(error) =
                                    queue_request(query, &commands, 0, &mut pending, &failed)
                                {
                                    worker_rejected.fetch_add(1, Ordering::Relaxed);
                                    if matches!(error, mpsc::TrySendError::Full(_)) {
                                        worker_ingress_lost.fetch_add(1, Ordering::Relaxed);
                                    }
                                }
                            }
                            Ok(ControlWork::World(_)) => {
                                worker_rejected.fetch_add(1, Ordering::Relaxed);
                                worker_ingress_lost.fetch_add(1, Ordering::Relaxed);
                            }
                            #[cfg(feature = "gpu-batch")]
                            Ok(ControlWork::GpuRequest(query, commands)) => {
                                if pending.len() >= capacity
                                    || queue_request(query, &commands, 0, &mut pending, &failed)
                                        .is_err()
                                {
                                    worker_rejected.fetch_add(1, Ordering::Relaxed);
                                    worker_ingress_lost.fetch_add(1, Ordering::Relaxed);
                                }
                            }
                            Ok(ControlWork::Rate(request)) => {
                                if request.execute().is_err() {
                                    failed.fetch_add(1, Ordering::Relaxed);
                                }
                            }
                            Ok(ControlWork::Service(index, query)) => {
                                let input = services
                                    .as_ref()
                                    .and_then(|declarations| declarations.inputs.get(index));
                                if pending.len() >= capacity {
                                    worker_ingress_lost.fetch_add(1, Ordering::Relaxed);
                                } else if let Some((input, service)) = input
                                    && matches!(
                                        queue_request(
                                            query,
                                            input,
                                            *service,
                                            &mut pending,
                                            &failed
                                        ),
                                        Err(mpsc::TrySendError::Full(_))
                                    )
                                {
                                    worker_ingress_lost.fetch_add(1, Ordering::Relaxed);
                                }
                            }
                            Ok(ControlWork::InstallServices {
                                services: declared,
                                receipt,
                            }) => {
                                let result = (|| -> Result<ServiceDeclarations> {
                                    if services.is_some() {
                                        return Err("world services already installed".into());
                                    }
                                    let mut queries = Vec::with_capacity(declared.len());
                                    let mut presence_tokens = Vec::with_capacity(declared.len());
                                    let mut inputs = Vec::with_capacity(declared.len());
                                    for (index, service) in declared.into_iter().enumerate() {
                                        let Service {
                                            key,
                                            message,
                                            input,
                                        } = service;
                                        inputs.push(input);
                                        let sender = service_ingress.clone();
                                        let drops = Arc::clone(&worker_ingress_lost);
                                        queries.push(
                                            worker_session
                                                .declare_queryable(key.clone())
                                                .callback(move |query: Query| {
                                                    if query.payload().is_some_and(|payload| {
                                                        payload.len() > max_bytes
                                                    }) {
                                                        return;
                                                    }
                                                    if matches!(
                                                        sender.try_send(ControlWork::Service(
                                                            index, query
                                                        )),
                                                        Err(mpsc::TrySendError::Full(_))
                                                    ) {
                                                        drops.fetch_add(1, Ordering::Relaxed);
                                                    }
                                                })
                                                .wait()?,
                                        );
                                        presence_tokens.push(
                                            worker_session
                                                .liveliness()
                                                .declare_token(presence(
                                                    &key,
                                                    &service_process,
                                                    &service_node,
                                                    "SS",
                                                    &format!("{message}&gz.msgs.Boolean"),
                                                )?)
                                                .wait()?,
                                        );
                                    }
                                    Ok(ServiceDeclarations {
                                        _queries: queries,
                                        _presence: presence_tokens,
                                        inputs,
                                    })
                                })();
                                match result {
                                    Ok(declarations) => {
                                        if receipt.try_send(Ok(())).is_ok() {
                                            services = Some(declarations);
                                        }
                                    }
                                    Err(error) => {
                                        let _ = receipt.try_send(Err(error.to_string()));
                                    }
                                }
                            }
                            Ok(ControlWork::Stop) | Err(mpsc::RecvTimeoutError::Disconnected) => {
                                break;
                            }
                            Err(mpsc::RecvTimeoutError::Timeout) => {}
                        }
                    }
                    // Both the pending and ingress Query values are destroyed on this IO thread.
                    drop(pending);
                    drop(queries);
                })?;
        let (incoming, publications) = crossbeam_channel::bounded(capacity);
        let publication_stop = Arc::clone(&stop);
        let publication_session = session.clone();
        let rate_ingress = control_incoming.clone();
        let publication_process = process.clone();
        let publication_node = node.clone();
        let publication_worker = match thread::Builder::new()
            .name("world-publications".into())
            .spawn(move || {
                let mut rates: Option<crate::rates::RateDeclarations> = None;
                let mut forces: Option<crate::force_io::ForceDeclarations> = None;
                let mut drive: Option<crate::diff_drive_io::Declarations> = None;
                let mut controllers: Option<crate::joint_controller_io::Declarations> = None;
                let mut controller_install: Option<(
                    crate::joint_controller_io::Setup,
                    crate::joint_controller_io::Receipt,
                )> = None;
                let mut drive_install: Option<(
                    crate::diff_drive_io::Setup,
                    crate::diff_drive_io::Receipt,
                )> = None;
                let mut imus: Option<crate::imu_io::ImuDeclarations> = None;
                let mut lidars: Option<crate::lidar_io::LidarDeclarations> = None;
                let mut altimeters: Option<crate::altimeter_io::AltimeterDeclarations> = None;
                let mut altimeter_retirement: Option<(
                    mpsc::SyncSender<crate::altimeter_io::AltimeterId>,
                    mpsc::Receiver<crate::altimeter_io::AltimeterId>,
                )> = None;
                let mut contacts: Option<crate::contact_io::ContactDeclarations> = None;
                let mut contact_retirement: Option<(
                    mpsc::SyncSender<crate::contact_io::ContactId>,
                    mpsc::Receiver<crate::contact_io::ContactId>,
                )> = None;
                let mut force_torques: Option<crate::force_torque_io::ForceTorqueDeclarations> =
                    None;
                let mut force_torque_retirement: Option<(
                    mpsc::SyncSender<crate::force_torque_io::ForceTorqueId>,
                    mpsc::Receiver<crate::force_torque_io::ForceTorqueId>,
                )> = None;
                let mut air_pressures: Option<crate::air_pressure_io::AirPressureDeclarations> =
                    None;
                let mut air_pressure_retirement: Option<(
                    mpsc::SyncSender<crate::air_pressure_io::AirPressureId>,
                    mpsc::Receiver<crate::air_pressure_io::AirPressureId>,
                )> = None;
                let mut air_speeds: Option<crate::air_speed_io::AirSpeedDeclarations> = None;
                let mut air_speed_retirement: Option<(
                    mpsc::SyncSender<crate::air_speed_io::AirSpeedId>,
                    mpsc::Receiver<crate::air_speed_io::AirSpeedId>,
                )> = None;
                let mut logical_cameras: Option<
                    crate::logical_camera_io::LogicalCameraDeclarations,
                > = None;
                let mut logical_camera_retirement: Option<(
                    mpsc::SyncSender<crate::logical_camera_io::LogicalCameraId>,
                    mpsc::Receiver<crate::logical_camera_io::LogicalCameraId>,
                )> = None;
                let mut ground_truth_odometries: Option<
                    crate::odometry_publisher_io::GroundTruthOdometryDeclarations,
                > = None;
                let mut ground_truth_odometry_retirement: Option<(
                    mpsc::SyncSender<crate::odometry_publisher_io::GroundTruthOdometryId>,
                    mpsc::Receiver<crate::odometry_publisher_io::GroundTruthOdometryId>,
                )> = None;
                let mut joint_states: Option<crate::joint_state_io::JointStateDeclarations> = None;
                let mut joint_state_retirement: Option<(
                    mpsc::SyncSender<crate::joint_state_io::JointStateId>,
                    mpsc::Receiver<crate::joint_state_io::JointStateId>,
                )> = None;
                let mut pose_publishers: Option<
                    crate::pose_publisher_io::PosePublisherDeclarations,
                > = None;
                let mut pose_publisher_retirement: Option<(
                    mpsc::SyncSender<crate::pose_publisher_io::PosePublisherId>,
                    mpsc::Receiver<crate::pose_publisher_io::PosePublisherId>,
                )> = None;
                let mut magnetometers: Option<crate::magnetometer_io::MagnetometerDeclarations> =
                    None;
                let mut magnetometer_retirement: Option<(
                    mpsc::SyncSender<crate::magnetometer_io::MagnetometerId>,
                    mpsc::Receiver<crate::magnetometer_io::MagnetometerId>,
                )> = None;
                let mut lidar_retirement: Option<(
                    mpsc::SyncSender<crate::lidar_io::LidarId>,
                    mpsc::Receiver<crate::lidar_io::LidarId>,
                )> = None;
                let mut imu_retirement: Option<(
                    mpsc::SyncSender<crate::imu_io::ImuId>,
                    mpsc::Receiver<crate::imu_io::ImuId>,
                )> = None;
                let mut install: Option<(
                    crate::rates::RateSetup,
                    mpsc::SyncSender<std::result::Result<(), String>>,
                )> = None;
                let mut wrenches: Option<crate::apply_link_wrench_io::WrenchDeclarations> = None;
                let mut wrench_install: Option<(
                    crate::apply_link_wrench_io::WrenchSetup,
                    mpsc::SyncSender<std::result::Result<(), String>>,
                )> = None;
                let mut force_install: Option<(
                    crate::force_io::ForceSetup,
                    mpsc::SyncSender<std::result::Result<(), String>>,
                )> = None;
                while !publication_stop.load(Ordering::Acquire) {
                    if let Some((_, retired)) = &imu_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut imus {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            imus = None;
                            imu_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &lidar_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut lidars {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            lidars = None;
                            lidar_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &altimeter_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut altimeters {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            altimeters = None;
                            altimeter_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &contact_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut contacts {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            contacts = None;
                            contact_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &force_torque_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut force_torques {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            force_torques = None;
                            force_torque_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &air_pressure_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut air_pressures {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            air_pressures = None;
                            air_pressure_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &air_speed_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut air_speeds {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            air_speeds = None;
                            air_speed_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &logical_camera_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut logical_cameras {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            logical_cameras = None;
                            logical_camera_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &ground_truth_odometry_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut ground_truth_odometries {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            ground_truth_odometries = None;
                            ground_truth_odometry_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &joint_state_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut joint_states {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            joint_states = None;
                            joint_state_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &pose_publisher_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut pose_publishers {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            pose_publishers = None;
                            pose_publisher_retirement = None;
                        }
                    }
                    if let Some((_, retired)) = &magnetometer_retirement {
                        while retired.try_recv().is_ok() {}
                    }
                    if let Some(declarations) = &mut magnetometers {
                        declarations.reconcile(publication_session.is_closed());
                        if declarations.is_empty() {
                            magnetometers = None;
                            magnetometer_retirement = None;
                        }
                    }
                    if let Some(declarations) = &mut rates {
                        declarations.reconcile();
                        if declarations.is_empty() {
                            rates = None;
                        }
                    }
                    if let Some(declarations) = &mut wrenches {
                        declarations.reconcile();
                        if declarations.is_empty() {
                            wrenches = None;
                        }
                    }
                    if let Some(declarations) = &mut forces {
                        declarations.reconcile();
                        if declarations.is_empty() {
                            forces = None;
                        }
                    }
                    if drive.as_mut().is_some_and(|declarations| {
                        declarations.reconcile(publication_session.is_closed())
                    }) {
                        drive = None;
                    }
                    if controllers.as_mut().is_some_and(|declarations| {
                        declarations.reconcile(publication_session.is_closed())
                    }) {
                        controllers = None;
                    }
                    if controllers.is_none()
                        && let Some((setup, receipt)) = controller_install.take()
                    {
                        match crate::joint_controller_io::Declarations::new(
                            &publication_session,
                            setup,
                            &publication_process,
                            &publication_node,
                        ) {
                            Ok((declarations, leases)) => {
                                let _ = receipt.try_send(Ok(leases));
                                controllers = Some(declarations);
                            }
                            Err(error) => {
                                let _ = receipt.try_send(Err(error.to_string()));
                            }
                        }
                    }
                    if drive.is_none()
                        && let Some((setup, receipt)) = drive_install.take()
                    {
                        match crate::diff_drive_io::Declarations::new(
                            &publication_session,
                            setup,
                            &publication_process,
                            &publication_node,
                        ) {
                            Ok((declarations, output)) => {
                                let _ = receipt.try_send(Ok(output));
                                drive = Some(declarations);
                            }
                            Err(error) => {
                                let _ = receipt.try_send(Err(error.to_string()));
                            }
                        }
                    }
                    if rates.is_none()
                        && let Some((setup, receipt)) = install.take()
                    {
                        match crate::rates::RateDeclarations::new(
                            &publication_session,
                            setup,
                            rate_ingress.clone(),
                        ) {
                            Ok(declarations) => {
                                if receipt.try_send(Ok(())).is_err() {
                                    declarations.begin_shutdown();
                                }
                                rates = Some(declarations);
                            }
                            Err(error) => {
                                let _ = receipt.try_send(Err(error.to_string()));
                            }
                        }
                    }
                    if forces.is_none()
                        && let Some((setup, receipt)) = force_install.take()
                    {
                        match crate::force_io::ForceDeclarations::new(&publication_session, setup) {
                            Ok(declarations) => {
                                if receipt.try_send(Ok(())).is_err() {
                                    declarations.begin_shutdown();
                                }
                                forces = Some(declarations);
                            }
                            Err(error) => {
                                let _ = receipt.try_send(Err(error.to_string()));
                            }
                        }
                    }
                    if wrenches.is_none()
                        && let Some((setup, receipt)) = wrench_install.take()
                    {
                        match crate::apply_link_wrench_io::WrenchDeclarations::new(
                            &publication_session,
                            setup,
                        ) {
                            Ok(declarations) => {
                                if receipt.try_send(Ok(())).is_err() {
                                    declarations.begin_shutdown();
                                }
                                wrenches = Some(declarations);
                            }
                            Err(error) => {
                                let _ = receipt.try_send(Err(error.to_string()));
                            }
                        }
                    }
                    let incoming = if drive.is_some()
                        || controllers.is_some()
                        || controller_install.is_some()
                        || drive_install.is_some()
                        || install.is_some()
                        || rates.is_some()
                        || imus.is_some()
                        || lidars.is_some()
                        || altimeters.is_some()
                        || contacts.is_some()
                        || force_torques.is_some()
                        || air_pressures.is_some()
                        || air_speeds.is_some()
                        || logical_cameras.is_some()
                        || ground_truth_odometries.is_some()
                        || wrenches.is_some()
                        || wrench_install.is_some()
                        || joint_states.is_some()
                        || pose_publishers.is_some()
                        || magnetometers.is_some()
                        || forces.is_some()
                        || force_install.is_some()
                    {
                        publications.recv_timeout(Duration::from_millis(1))
                    } else {
                        publications
                            .recv()
                            .map_err(|_| crossbeam_channel::RecvTimeoutError::Disconnected)
                    };
                    match incoming {
                        Ok(WorldWork::Clock(generation, bytes)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && worker_clock
                                    .put(bytes)
                                    .attachment(Clock::full_name())
                                    .wait()
                                    .is_err()
                            {
                                failures[0].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::Poses(generation, bytes)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && worker_poses
                                    .put(bytes)
                                    .attachment(PoseV::full_name())
                                    .wait()
                                    .is_err()
                            {
                                failures[1].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::Imu(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && imus
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[2].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallImu(key, receipt)) => {
                            let declarations =
                                imus.get_or_insert_with(crate::imu_io::ImuDeclarations::new);
                            let (retired, _) =
                                imu_retirement.get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::Lidar(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && lidars
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[4].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallLidar(key, receipt)) => {
                            let declarations =
                                lidars.get_or_insert_with(crate::lidar_io::LidarDeclarations::new);
                            let (retired, _) = lidar_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::Altimeter(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && altimeters
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[6].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallAltimeter(key, receipt)) => {
                            let declarations = altimeters.get_or_insert_with(
                                crate::altimeter_io::AltimeterDeclarations::new,
                            );
                            let (retired, _) = altimeter_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::Contact(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && contacts
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[CONTACT_FAILURE_INDEX].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallContact(key, receipt)) => {
                            let declarations = contacts
                                .get_or_insert_with(crate::contact_io::ContactDeclarations::new);
                            let (retired, _) = contact_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::ForceTorque(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && force_torques
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[FORCE_TORQUE_FAILURE_INDEX]
                                    .fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallForceTorque(key, receipt)) => {
                            let declarations = force_torques.get_or_insert_with(
                                crate::force_torque_io::ForceTorqueDeclarations::new,
                            );
                            let (retired, _) = force_torque_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::AirPressure(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && air_pressures
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[AIR_PRESSURE_FAILURE_INDEX]
                                    .fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallAirPressure(key, receipt)) => {
                            let declarations = air_pressures.get_or_insert_with(
                                crate::air_pressure_io::AirPressureDeclarations::new,
                            );
                            let (retired, _) = air_pressure_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::AirSpeed(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && air_speeds
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[AIR_SPEED_FAILURE_INDEX].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallAirSpeed(key, receipt)) => {
                            let declarations = air_speeds
                                .get_or_insert_with(crate::air_speed_io::AirSpeedDeclarations::new);
                            let (retired, _) = air_speed_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::LogicalCamera(generation, job)) => {
                            let index = match job.channel {
                                LogicalCameraChannel::Image => LOGICAL_CAMERA_IMAGE_FAILURE_INDEX,
                                LogicalCameraChannel::Frustum => {
                                    LOGICAL_CAMERA_FRUSTUM_FAILURE_INDEX
                                }
                            };
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && logical_cameras
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[index].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallLogicalCamera(key, channel, receipt)) => {
                            let declarations = logical_cameras.get_or_insert_with(
                                crate::logical_camera_io::LogicalCameraDeclarations::new,
                            );
                            let (retired, _) = logical_camera_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    channel,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::GroundTruthOdometry(generation, job)) => {
                            let index = match job.channel {
                                GroundTruthOdometryChannel::Odometry => {
                                    GROUND_TRUTH_ODOMETRY_FAILURE_INDEX
                                }
                                GroundTruthOdometryChannel::Covariance => {
                                    GROUND_TRUTH_ODOMETRY_COVARIANCE_FAILURE_INDEX
                                }
                                GroundTruthOdometryChannel::Transform => {
                                    GROUND_TRUTH_ODOMETRY_TF_FAILURE_INDEX
                                }
                            };
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && ground_truth_odometries
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[index].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallGroundTruthOdometry(key, channel, receipt)) => {
                            let declarations = ground_truth_odometries.get_or_insert_with(
                                crate::odometry_publisher_io::GroundTruthOdometryDeclarations::new,
                            );
                            let (retired, _) = ground_truth_odometry_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    channel,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::Magnetometer(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && magnetometers
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[MAGNETOMETER_FAILURE_INDEX]
                                    .fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallMagnetometer(key, receipt)) => {
                            let declarations = magnetometers.get_or_insert_with(
                                crate::magnetometer_io::MagnetometerDeclarations::new,
                            );
                            let (retired, _) = magnetometer_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::JointState(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && joint_states
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[JOINT_STATE_FAILURE_INDEX].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallJointState(key, receipt)) => {
                            let declarations = joint_states.get_or_insert_with(
                                crate::joint_state_io::JointStateDeclarations::new,
                            );
                            let (retired, _) = joint_state_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::PosePublisher(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && pose_publishers
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[POSE_PUBLISHER_FAILURE_INDEX]
                                    .fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallPosePublisher(key, message, receipt)) => {
                            let declarations = pose_publishers.get_or_insert_with(
                                crate::pose_publisher_io::PosePublisherDeclarations::new,
                            );
                            let (retired, _) = pose_publisher_retirement
                                .get_or_insert_with(|| mpsc::sync_channel(capacity));
                            let result = declarations
                                .get_or_create(
                                    &publication_session,
                                    key,
                                    message,
                                    &publication_process,
                                    &publication_node,
                                    retired.clone(),
                                )
                                .map_err(|error| error.to_string());
                            let _ = receipt.try_send(result);
                        }
                        Ok(WorldWork::Odometry(generation, job)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && drive
                                    .as_ref()
                                    .is_some_and(|declarations| declarations.publish(job).is_err())
                            {
                                failures[5].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallDrive(setup, receipt)) => {
                            if drive_install.is_none() {
                                drive_install = Some((setup, receipt));
                            } else {
                                let _ =
                                    receipt.try_send(Err("drive setup is already pending".into()));
                            }
                        }
                        Ok(WorldWork::InstallJointControllers(setup, receipt)) => {
                            if controller_install.is_none() {
                                controller_install = Some((setup, receipt));
                            } else {
                                let _ = receipt.try_send(Err(
                                    "joint controller setup is already pending".into(),
                                ));
                            }
                        }
                        Ok(WorldWork::RootClock(generation, publisher, bytes)) => {
                            if generation == worker_epoch.load(Ordering::Acquire)
                                && publisher
                                    .put(bytes)
                                    .attachment(Clock::full_name())
                                    .wait()
                                    .is_err()
                            {
                                failures[3].fetch_add(1, Ordering::Relaxed);
                            }
                        }
                        Ok(WorldWork::InstallRates(setup, receipt)) => {
                            if install.is_none() {
                                install = Some((setup, receipt));
                            } else {
                                let _ =
                                    receipt.try_send(Err("rate setup is already pending".into()));
                            }
                        }
                        Ok(WorldWork::InstallForces(setup, receipt)) => {
                            if force_install.is_none() {
                                force_install = Some((setup, receipt));
                            } else {
                                let _ =
                                    receipt.try_send(Err("force setup is already pending".into()));
                            }
                        }
                        Ok(WorldWork::InstallWrenches(setup, receipt)) => {
                            if wrench_install.is_none() {
                                wrench_install = Some((setup, receipt));
                            } else {
                                let _ =
                                    receipt.try_send(Err("wrench setup is already pending".into()));
                            }
                        }
                        Ok(WorldWork::Stop)
                        | Err(crossbeam_channel::RecvTimeoutError::Disconnected) => break,
                        Err(crossbeam_channel::RecvTimeoutError::Timeout) => {}
                    }
                }
                if let Some(declarations) = &rates {
                    declarations.begin_shutdown();
                }
                if let Some(declarations) = &wrenches {
                    declarations.begin_shutdown();
                }
                if let Some(declarations) = &forces {
                    declarations.begin_shutdown();
                }
                if let Some(declarations) = &drive {
                    declarations.begin_shutdown();
                }
                if let Some(declarations) = &controllers {
                    declarations.begin_shutdown();
                }
                // Undeclaring an endpoint does not join an in-flight callback.
                // Keep its capture witness on this IO owner until it is released.
                loop {
                    let rates_done = rates.as_mut().is_none_or(|declarations| {
                        declarations.reconcile();
                        declarations.is_empty()
                    });
                    let wrenches_done = wrenches.as_mut().is_none_or(|declarations| {
                        declarations.reconcile();
                        declarations.is_empty()
                    });
                    let forces_done = forces.as_mut().is_none_or(|declarations| {
                        declarations.reconcile();
                        declarations.is_empty()
                    });
                    let drive_done = drive
                        .as_mut()
                        .is_none_or(|declarations| declarations.reconcile(true));
                    let controllers_done = controllers
                        .as_mut()
                        .is_none_or(|declarations| declarations.reconcile(true));
                    if rates_done && forces_done && wrenches_done && drive_done && controllers_done
                    {
                        break;
                    }
                    thread::sleep(Duration::from_millis(1));
                }
            }) {
            Ok(worker) => worker,
            Err(error) => {
                stop.store(true, Ordering::Release);
                let _ = control_incoming.try_send(ControlWork::Stop);
                let _ = session.close().wait();
                let _ = control_worker.join();
                return Err(error.into());
            }
        };
        Ok(Self {
            _presence: [clock_presence, poses_presence],
            clock,
            poses,
            controls,
            rejected,
            ingress_drops,
            reply_failures,
            publication_failures,
            epoch,
            max_message_bytes: max_bytes,
            capacity,
            control_key,
            service_keys: std::sync::OnceLock::new(),
            #[cfg(feature = "gpu-batch")]
            gpu_keys: std::sync::OnceLock::new(),
            session,
            process,
            node,
            stop,
            incoming,
            control_worker: Some(control_worker),
            publication_worker: Some(publication_worker),
            control_incoming,
        })
    }

    pub(super) fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Release);
        let _ = self.incoming.try_send(WorldWork::Stop);
        let _ = self.control_incoming.try_send(ControlWork::Stop);
        let _ = self.session.close().wait();
        if let Some(worker) = self.control_worker.take() {
            let _ = worker.join();
        }
        if let Some(worker) = self.publication_worker.take() {
            let _ = worker.join();
        }
    }

    /// Serve each key, whose request is the message named with it and whose reply
    /// is a `Boolean`. The keys given together share the receiver at their place,
    /// where their requests are in the order they came.
    pub(super) fn service_inputs<const N: usize>(
        &self,
        queues: [Vec<(String, &'static str)>; N],
    ) -> std::result::Result<[mpsc::Receiver<ControlRequest>; N], crate::Error> {
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        let mut services = Vec::new();
        let receivers = queues.map(|queue| {
            let (input, receiver) = mpsc::sync_channel(self.capacity);
            for (index, (key, message)) in queue.into_iter().enumerate() {
                let input = (input.clone(), index);
                services.push(Service {
                    key,
                    message,
                    input,
                });
            }
            receiver
        });
        let keys: Vec<_> = services.iter().map(|service| service.key.clone()).collect();
        let distinct: std::collections::BTreeSet<_> = keys.iter().collect();
        if distinct.len() != keys.len() || keys.contains(&self.control_key) {
            return Err(crate::Error::WorldNetwork(
                "world service keys collide".into(),
            ));
        }
        let (receipt, ready) = mpsc::sync_channel(1);
        self.control_incoming
            .try_send(ControlWork::InstallServices { services, receipt })
            .map_err(|_| {
                crate::Error::WorldNetwork("world control setup queue unavailable".into())
            })?;
        let result = ready.recv_timeout(Duration::from_secs(5));
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        result
            .map_err(|error| crate::Error::WorldNetwork(error.to_string()))?
            .map_err(crate::Error::WorldNetwork)?;
        let _ = self.service_keys.set(keys);
        Ok(receivers)
    }

    pub(super) fn reply_boolean(
        &self,
        request: ControlRequest,
        accepted: bool,
    ) -> std::result::Result<(), crate::Error> {
        self.reply(
            request,
            &Boolean {
                data: accepted,
                ..Default::default()
            },
        )
    }

    pub(super) fn reply(
        &self,
        request: ControlRequest,
        answer: &Boolean,
    ) -> std::result::Result<(), crate::Error> {
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        let bytes = answer.encode_to_vec();
        if bytes.len() > self.max_message_bytes {
            return Err(crate::Error::WorldNetwork(
                "Boolean exceeds message limit".into(),
            ));
        }
        request
            .reply(bytes)
            .map_err(|error| crate::Error::WorldNetwork(error.to_string()))
    }

    pub(super) fn imu_output(&self, key: String) -> Result<Arc<ImuOutput>> {
        if key == self.clock.key_expr().as_str() || key == self.poses.key_expr().as_str() {
            return Err("IMU key collides with world publication".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallImu(key, receipt), deadline)
            .map_err(|error| format!("IMU setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn lidar_output(&self, key: String) -> Result<Arc<LidarOutput>> {
        if key == self.clock.key_expr().as_str() || key == self.poses.key_expr().as_str() {
            return Err("lidar key collides with world publication".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallLidar(key, receipt), deadline)
            .map_err(|error| format!("lidar setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    /// The three original world keys used by legacy setup error precedence.
    pub(super) fn fixed_keys(&self) -> std::collections::BTreeSet<String> {
        std::collections::BTreeSet::from([
            self.clock.key_expr().as_str().to_owned(),
            self.poses.key_expr().as_str().to_owned(),
            self.control_key.clone(),
        ])
    }

    /// Actual world publication/query keys, including world services once installed.
    pub(super) fn reserved_keys(&self) -> std::collections::BTreeSet<String> {
        let mut keys = self.fixed_keys();
        #[cfg(feature = "gpu-batch")]
        if let Some(names) = self.gpu_keys.get() {
            keys.extend(names.iter().cloned());
        }
        if let Some(services) = self.service_keys.get() {
            keys.extend(services.iter().cloned());
        }
        keys
    }

    #[cfg(feature = "gpu-batch")]
    pub(super) fn gpu_inputs(&self, keys: [String; 2]) -> Result<crate::gpu_control::Ingress> {
        use crate::gpu_control::{
            Endpoint, Ingress, MAX_REQUEST_BYTES, REPLY_TYPE, REQUEST_TYPE, placement,
        };
        if keys[0] == keys[1]
            || keys.iter().any(|k| self.reserved_keys().contains(k))
            || self.gpu_keys.get().is_some()
        {
            return Err("GPU control endpoint conflicts with another world operation".into());
        }
        let setup =
            |key: &str, request_type: &str, reply_type: &str, limit: usize| -> Result<Endpoint> {
                let (commands, requests) = mpsc::sync_channel(self.capacity);
                let incoming = self.control_incoming.clone();
                let rejected = Arc::clone(&self.rejected);
                let dropped = Arc::clone(&self.ingress_drops);
                let max = self.max_message_bytes.min(limit);
                let queryable = self
                    .session
                    .declare_queryable(key.to_owned())
                    .callback(move |query: Query| {
                        if query.payload().is_some_and(|p| p.len() > max) {
                            rejected.fetch_add(1, Ordering::Relaxed);
                            return;
                        }
                        if incoming
                            .try_send(ControlWork::GpuRequest(query, commands.clone()))
                            .is_err()
                        {
                            rejected.fetch_add(1, Ordering::Relaxed);
                            dropped.fetch_add(1, Ordering::Relaxed);
                        }
                    })
                    .wait()?;
                let token = self
                    .session
                    .liveliness()
                    .declare_token(presence(
                        key,
                        &self.process,
                        &self.node,
                        "SS",
                        &format!("{request_type}&{reply_type}"),
                    )?)
                    .wait()?;
                Ok(Endpoint::new(requests, queryable, token))
            };
        let impulse = setup(&keys[0], REQUEST_TYPE, REPLY_TYPE, MAX_REQUEST_BYTES)?;
        let execution = setup(
            &keys[1],
            placement::REQUEST_TYPE,
            placement::REPLY_TYPE,
            placement::MAX_REQUEST_BYTES,
        )?;
        self.gpu_keys
            .set(keys)
            .map_err(|_| "GPU control services already registered")?;
        Ok(Ingress::new(impulse, execution))
    }

    pub(super) fn altimeter_output(&self, key: String) -> Result<Arc<AltimeterOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("altimeter key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallAltimeter(key, receipt), deadline)
            .map_err(|error| format!("altimeter setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn contact_output(&self, key: String) -> Result<Arc<ContactOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("contact key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallContact(key, receipt), deadline)
            .map_err(|error| format!("contact setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn force_torque_output(&self, key: String) -> Result<Arc<ForceTorqueOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("force_torque key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallForceTorque(key, receipt), deadline)
            .map_err(|error| format!("force_torque setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn air_pressure_output(&self, key: String) -> Result<Arc<AirPressureOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("air-pressure key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallAirPressure(key, receipt), deadline)
            .map_err(|error| format!("air-pressure setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn air_speed_output(&self, key: String) -> Result<Arc<AirSpeedOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("air-speed key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallAirSpeed(key, receipt), deadline)
            .map_err(|error| format!("air-speed setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn logical_camera_output(
        &self,
        key: String,
        channel: LogicalCameraChannel,
    ) -> Result<Arc<LogicalCameraOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("logical-camera key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(
                WorldWork::InstallLogicalCamera(key, channel, receipt),
                deadline,
            )
            .map_err(|error| format!("logical-camera setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn ground_truth_odometry_output(
        &self,
        key: String,
        channel: GroundTruthOdometryChannel,
    ) -> Result<Arc<GroundTruthOdometryOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err(
                "ground-truth-odometry key collides with world publication or service".into(),
            );
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(
                WorldWork::InstallGroundTruthOdometry(key, channel, receipt),
                deadline,
            )
            .map_err(|error| format!("ground-truth-odometry setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn magnetometer_output(&self, key: String) -> Result<Arc<MagnetometerOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("magnetometer key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallMagnetometer(key, receipt), deadline)
            .map_err(|error| format!("magnetometer setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn joint_state_output(&self, key: String) -> Result<Arc<JointStateOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("joint-state key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallJointState(key, receipt), deadline)
            .map_err(|error| format!("joint-state setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn pose_publisher_output(
        &self,
        key: String,
        message: PoseMessage,
    ) -> Result<Arc<PosePublisherOutput>> {
        if self.reserved_keys().contains(&key) {
            return Err("pose-publisher key collides with world publication or service".into());
        }
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(
                WorldWork::InstallPosePublisher(key, message, receipt),
                deadline,
            )
            .map_err(|error| format!("pose-publisher setup admission failed: {error}"))?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))?
            .map_err(Into::into)
    }

    pub(super) fn joint_controller_inputs(
        &self,
        setup: crate::joint_controller_io::Setup,
    ) -> std::result::Result<Vec<Arc<crate::joint_controller_io::Lease>>, crate::Error> {
        if setup.endpoints.iter().any(|endpoint| {
            endpoint.key == self.clock.key_expr().as_str()
                || endpoint.key == self.poses.key_expr().as_str()
                || endpoint.key == self.control_key
                || self
                    .service_keys
                    .get()
                    .is_some_and(|keys| keys.contains(&endpoint.key))
        }) {
            return Err(crate::Error::JointControllerIdentity);
        }
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallJointControllers(setup, receipt), deadline)
            .map_err(|error| {
                crate::Error::WorldNetwork(format!(
                    "joint controller setup admission failed: {error}"
                ))
            })?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .map_err(|error| {
                crate::Error::WorldNetwork(format!(
                    "joint controller setup receipt failed: {error}"
                ))
            })?
            .map_err(crate::Error::WorldNetwork)
    }

    // Initial construction can wait here. Reset needs a separate readiness phase.
    pub(super) fn diff_drive_outputs(
        &self,
        setup: crate::diff_drive_io::Setup,
    ) -> std::result::Result<crate::diff_drive_io::Installed, crate::Error> {
        let reserved = self.reserved_keys();
        if setup.endpoints.iter().any(|endpoint| {
            reserved.contains(&endpoint.command_key) || reserved.contains(&endpoint.odometry_key)
        }) {
            return Err(crate::Error::DiffDriveIdentity);
        }
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        self.incoming
            .send_deadline(WorldWork::InstallDrive(setup, receipt), deadline)
            .map_err(|error| {
                crate::Error::WorldNetwork(format!("drive setup admission failed: {error}"))
            })?;
        ready
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
            .map_err(|error| {
                crate::Error::WorldNetwork(format!("drive setup receipt failed: {error}"))
            })?
            .map_err(crate::Error::WorldNetwork)
    }

    pub(super) fn install_rates(
        &self,
        setup: crate::rates::RateSetup,
    ) -> std::result::Result<(), crate::Error> {
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        if setup.is_empty() {
            return Ok(());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        let admission = self
            .incoming
            .send_deadline(WorldWork::InstallRates(setup, receipt), deadline);
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        admission.map_err(|error| {
            crate::Error::WorldNetwork(format!("rates setup admission failed: {error}"))
        })?;
        let result = ready.recv_timeout(deadline.saturating_duration_since(Instant::now()));
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        result
            .map_err(|error| crate::Error::WorldNetwork(error.to_string()))?
            .map_err(crate::Error::WorldNetwork)
    }

    pub(super) fn install_forces(
        &self,
        setup: crate::force_io::ForceSetup,
    ) -> std::result::Result<(), crate::Error> {
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        if setup.is_empty() {
            return Ok(());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        let admission = self
            .incoming
            .send_deadline(WorldWork::InstallForces(setup, receipt), deadline);
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        admission.map_err(|error| {
            crate::Error::WorldNetwork(format!("forces setup admission failed: {error}"))
        })?;
        let result = ready.recv_timeout(deadline.saturating_duration_since(Instant::now()));
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        result
            .map_err(|error| crate::Error::WorldNetwork(error.to_string()))?
            .map_err(crate::Error::WorldNetwork)
    }

    pub(super) fn install_wrenches(
        &self,
        setup: crate::apply_link_wrench_io::WrenchSetup,
    ) -> std::result::Result<(), crate::Error> {
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        if setup.is_empty() {
            return Ok(());
        }
        let deadline = Instant::now() + Duration::from_secs(5);
        let (receipt, ready) = mpsc::sync_channel(1);
        let admission = self
            .incoming
            .send_deadline(WorldWork::InstallWrenches(setup, receipt), deadline);
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        admission.map_err(|error| {
            crate::Error::WorldNetwork(format!("wrenches setup admission failed: {error}"))
        })?;
        let result = ready.recv_timeout(deadline.saturating_duration_since(Instant::now()));
        if self.session.is_closed() {
            return Err(crate::Error::WorldClosed);
        }
        result
            .map_err(|error| crate::Error::WorldNetwork(error.to_string()))?
            .map_err(crate::Error::WorldNetwork)
    }

    // Called only while preparing a run, outside ticking and stepping.
    pub(super) fn prepare_root_clock(
        &self,
        key: String,
        timeout: Duration,
    ) -> Result<Option<RootClock>> {
        if self.session.is_closed() || timeout.is_zero() {
            return Err("root clock preparation unavailable".into());
        }
        let (partition, topic) = key
            .strip_prefix('@')
            .and_then(|value| value.split_once('@'))
            .ok_or("invalid qualified root clock key")?;
        let selector = format!(
            "@gz/{}/*/*/*/MP/%/%/%/{}/*/%/%",
            partition.replace('/', "%"),
            topic.replace('/', "%")
        );
        let replies = self
            .session
            .liveliness()
            .get(selector)
            .timeout(timeout)
            .wait()?;
        if let Ok(reply) = replies.recv() {
            if reply.result().is_ok() {
                return Ok(None);
            }
            return Err("root clock discovery failed".into());
        }
        let publisher = Arc::new(
            self.session
                .declare_publisher(key.clone())
                .congestion_control(CongestionControl::Drop)
                .wait()?,
        );
        let token = self
            .session
            .liveliness()
            .declare_token(presence(
                &key,
                &self.process,
                &self.node,
                "MP",
                &Clock::full_name(),
            )?)
            .wait()?;
        Ok(Some(RootClock {
            publisher,
            _presence: token,
        }))
    }

    pub(super) fn publish_root_clock(&self, output: &RootClock, bytes: Vec<u8>) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid root clock publication".into());
        }
        self.incoming
            .try_send(WorldWork::RootClock(
                self.epoch.load(Ordering::Acquire),
                Arc::clone(&output.publisher),
                bytes,
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_clock(&self, bytes: Vec<u8>) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("world clock exceeds message limit".into());
        }
        self.incoming
            .try_send(WorldWork::Clock(self.epoch.load(Ordering::Acquire), bytes))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_poses(&self, bytes: Vec<u8>) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid world pose publication".into());
        }
        self.incoming
            .try_send(WorldWork::Poses(self.epoch.load(Ordering::Acquire), bytes))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_imu(&self, output: &Arc<ImuOutput>, bytes: Vec<u8>) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid IMU publication".into());
        }
        self.incoming
            .try_send(WorldWork::Imu(
                self.epoch.load(Ordering::Acquire),
                crate::imu_io::ImuJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_lidar(&self, output: &Arc<LidarOutput>, bytes: Vec<u8>) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid lidar publication".into());
        }
        self.incoming
            .try_send(WorldWork::Lidar(
                self.epoch.load(Ordering::Acquire),
                crate::lidar_io::LidarJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_altimeter(
        &self,
        output: &Arc<AltimeterOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid altimeter publication".into());
        }
        self.incoming
            .try_send(WorldWork::Altimeter(
                self.epoch.load(Ordering::Acquire),
                crate::altimeter_io::AltimeterJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_contact(
        &self,
        output: &Arc<ContactOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid contact publication".into());
        }
        self.incoming
            .try_send(WorldWork::Contact(
                self.epoch.load(Ordering::Acquire),
                crate::contact_io::ContactJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_force_torque(
        &self,
        output: &Arc<ForceTorqueOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid force_torque publication".into());
        }
        self.incoming
            .try_send(WorldWork::ForceTorque(
                self.epoch.load(Ordering::Acquire),
                crate::force_torque_io::ForceTorqueJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_air_pressure(
        &self,
        output: &Arc<AirPressureOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid air-pressure publication".into());
        }
        self.incoming
            .try_send(WorldWork::AirPressure(
                self.epoch.load(Ordering::Acquire),
                crate::air_pressure_io::AirPressureJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_air_speed(
        &self,
        output: &Arc<AirSpeedOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid air-speed publication".into());
        }
        self.incoming
            .try_send(WorldWork::AirSpeed(
                self.epoch.load(Ordering::Acquire),
                crate::air_speed_io::AirSpeedJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_logical_camera(
        &self,
        output: &Arc<LogicalCameraOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid logical-camera publication".into());
        }
        self.incoming
            .try_send(WorldWork::LogicalCamera(
                self.epoch.load(Ordering::Acquire),
                crate::logical_camera_io::LogicalCameraJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_magnetometer(
        &self,
        output: &Arc<MagnetometerOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid magnetometer publication".into());
        }
        self.incoming
            .try_send(WorldWork::Magnetometer(
                self.epoch.load(Ordering::Acquire),
                crate::magnetometer_io::MagnetometerJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_joint_state(
        &self,
        output: &Arc<JointStateOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid joint-state publication".into());
        }
        self.incoming
            .try_send(WorldWork::JointState(
                self.epoch.load(Ordering::Acquire),
                crate::joint_state_io::JointStateJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_pose_publisher(
        &self,
        output: &Arc<PosePublisherOutput>,
        messages: Vec<Vec<u8>>,
    ) -> Result<()> {
        let too_long = |message: &Vec<u8>| message.len() > self.max_message_bytes;
        if messages.iter().any(too_long) || self.session.is_closed() {
            return Err("invalid pose-publisher publication".into());
        }
        self.incoming
            .try_send(WorldWork::PosePublisher(
                self.epoch.load(Ordering::Acquire),
                crate::pose_publisher_io::PosePublisherJob::new(output, messages),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_ground_truth_odometry(
        &self,
        output: &Arc<GroundTruthOdometryOutput>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid ground-truth-odometry publication".into());
        }
        self.incoming
            .try_send(WorldWork::GroundTruthOdometry(
                self.epoch.load(Ordering::Acquire),
                crate::odometry_publisher_io::GroundTruthOdometryJob::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn publish_odometry(
        &self,
        output: &Arc<crate::diff_drive_io::Output>,
        bytes: Vec<u8>,
    ) -> Result<()> {
        if bytes.len() > self.max_message_bytes || self.session.is_closed() {
            return Err("invalid odometry publication".into());
        }
        self.incoming
            .try_send(WorldWork::Odometry(
                self.epoch.load(Ordering::Acquire),
                crate::diff_drive_io::Job::new(output, bytes),
            ))
            .map_err(|_| "world publication queue unavailable".into())
    }

    pub(super) fn clock_interest(&self) -> Result<bool> {
        if self.session.is_closed() {
            return Err("world session is closed".into());
        }
        // Stable Zenoh1.8 resolves this from its local routing table, not a peer wait.
        Ok(self.clock.matching_status().wait()?.matching())
    }
}

impl Drop for WorldIo {
    fn drop(&mut self) {
        self.shutdown();
    }
}

pub(super) fn presence(
    key: &str,
    process: &str,
    node: &str,
    kind: &str,
    types: &str,
) -> Result<String> {
    let (partition, topic) = key
        .strip_prefix('@')
        .and_then(|key| key.split_once('@'))
        .ok_or("invalid qualified world key")?;
    // Native token parsing requires nonempty path segments. The first profile
    // uses an explicit nonempty partition; empty-partition discovery is unqualified.
    if partition.is_empty() || !topic.starts_with('/') {
        return Err("unsupported world key".into());
    }
    Ok(format!(
        "@gz/{}/{process}/{node}/{node}/{kind}/%/%/%/{}/{types}/%/%",
        partition.replace('/', "%"),
        topic.replace('/', "%")
    ))
}

#[cfg(test)]
#[path = "../tests/private/world_io.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/altimeter_world_io.rs"]
mod altimeter_tests;

#[cfg(test)]
#[path = "../tests/private/air_pressure_world_io.rs"]
mod air_pressure_tests;

#[cfg(test)]
#[path = "../tests/private/magnetometer_world_io.rs"]
mod magnetometer_tests;

#[cfg(test)]
#[path = "../tests/private/joint_state_world_io.rs"]
mod joint_state_tests;

#[cfg(test)]
#[path = "../tests/private/air_speed_world_io.rs"]
mod air_speed_tests;

#[cfg(test)]
#[path = "../tests/private/pose_world_io.rs"]
mod pose_publisher_tests;

#[cfg(test)]
#[path = "../tests/private/logical_camera_world_io.rs"]
mod logical_camera_tests;

#[cfg(test)]
#[path = "../tests/private/ground_truth_odometry_world_io.rs"]
mod ground_truth_odometry_tests;
