// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Atomic construction of a supported SDF world and its Bevy simulation systems.

mod apply_link_wrench;
mod joint_controller;
mod joint_state_publisher;
mod odometry_publisher;
mod pose_publisher;
pub use apply_link_wrench::{
    APPLY_LINK_WRENCH_CAPACITY, ApplyLinkWrenchConfiguration, ApplyLinkWrenchError,
    ApplyLinkWrenchMode, apply_link_wrench_active, clear_apply_link_wrench,
    discard_apply_link_wrenches, queue_apply_link_wrench,
};
pub use joint_controller::{
    JointControllerCommandError, JointControllerConfiguration, JointControllerMode,
    joint_controller_binding_matches, joint_controller_binding_matches_configuration,
    set_joint_controller_command,
};
pub use joint_state_publisher::{
    JointStateJointPublication, JointStatePublication, JointStateSample, JointStateValue,
};
pub use odometry_publisher::{
    GroundTruthOdometryDimensions, GroundTruthOdometryError, GroundTruthOdometryNoise,
    GroundTruthOdometryOffsets, GroundTruthOdometryPublication, GroundTruthOdometrySample,
    GroundTruthOdometryScheduleFault,
};
pub use pose_publisher::{
    PoseFramePublication, PoseFrameValue, PosePublication, PoseSample, StaticPosePublication,
    StaticPoseSample,
};
mod velocity_control;
pub use velocity_control::{
    VelocityControlCommandError, VelocityControlConfiguration, set_velocity_control_command,
    velocity_control_binding_matches, velocity_control_binding_matches_configuration,
};
mod diff_drive;
pub use diff_drive::{
    DiffDriveCommandError, DiffDriveConfiguration, DiffDriveSample, diff_drive_binding_matches,
    diff_drive_binding_matches_configuration, set_diff_drive_command,
};
mod joint_forces;
mod producer_guard;
mod world_systems;
pub use joint_forces::JointForceConfiguration;

mod joints;
mod noise;
pub use joints::{JointDefinition, JointHandle, JointSample};

mod inputs;
pub use inputs::{
    InputError, JointForceCommand, queue_joint_effort, queue_link_world_velocity,
    queue_link_world_wrench, set_joint_force,
};

mod schedule;
use schedule::{SampleSchedule, ScheduleError};
pub use schedule::{SampleSchedule as SensorSchedule, ScheduleError as SensorScheduleError};

mod rates;
pub use rates::{ImuRateError, ImuRateInfo, RateChange, imu_rate, set_imu_rate};

mod activation;
pub use activation::{ImuActivationError, imu_active, set_imu_active};

mod tpe;
pub use tpe::PhysicsEngine;

mod lifecycle;
pub use lifecycle::{RemoveError, remove_model};
mod world_edit;
pub use world_edit::{ModelState, WorldEditError, model_state, model_visual_pose, set_model_state};
mod world_spawn;
pub use world_spawn::{ModelTemplate, prepare_model_template, spawn_model_template};
mod imu_lifecycle;
mod imu_reference;
mod lidar;
pub use lidar::{
    LidarPublication, LidarRateError, LidarRateInfo, LidarSample, clear_lidar_interest, lidar_rate,
    set_lidar_interest, set_lidar_rate,
};
mod logical_camera;
pub use logical_camera::{
    LogicalCameraPublication, LogicalCameraSample, clear_logical_camera_interest,
    set_logical_camera_interest,
};
mod air_speed;
pub use air_speed::{
    AirSpeedPublication, AirSpeedSample, AirSpeedSampleError, clear_air_speed_interest,
    set_air_speed_interest,
};
mod air_pressure;
pub use air_pressure::{
    AirPressurePublication, AirPressureSample, AirPressureSampleError, clear_air_pressure_interest,
    set_air_pressure_interest,
};
mod altimeter;
pub use altimeter::{
    AltimeterPublication, AltimeterSample, AltimeterSampleError, clear_altimeter_interest,
    set_altimeter_interest,
};
mod magnetometer;
pub use magnetometer::{
    MagnetometerPublication, MagnetometerSample, MagnetometerSampleError,
    clear_magnetometer_interest, set_magnetometer_interest,
};
mod initial;
mod joint_force_lifecycle;
mod joint_lifecycle;
pub use initial::{
    InitialCameraOutputIdentity, InitialDiffDriveIdentity, InitialJointControllerIdentity,
    InitialVelocityControlIdentity, PendingResetRemoval, SceneResetError, SceneResetInfo,
    initial_air_pressure_publications, initial_air_pressure_publications_with_identity,
    initial_air_speed_publications, initial_air_speed_publications_with_identity,
    initial_altimeter_publications, initial_altimeter_publications_with_identity,
    initial_apply_link_wrench_configuration, initial_camera_output_identities,
    initial_diff_drive_configurations, initial_diff_drive_configurations_with_identity,
    initial_ground_truth_odometry_publications,
    initial_ground_truth_odometry_publications_with_identity, initial_imu_publications,
    initial_joint_controller_configurations, initial_joint_controller_configurations_with_identity,
    initial_joint_force_configurations, initial_joint_state_publications,
    initial_joint_state_publications_with_identity, initial_lidar_publications,
    initial_lidar_publications_with_identity, initial_logical_camera_identities,
    initial_logical_camera_publications, initial_magnetometer_publications,
    initial_magnetometer_publications_with_identity, initial_pose_publications,
    initial_pose_publications_with_identity, initial_velocity_control_configurations,
    initial_velocity_control_configurations_with_identity, reset_loaded_world,
};

use bevy_ecs::prelude::*;
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, CollisionSpec, CompoundBodySpec, Inertia, MeshBodySpec, PhysicsBackend,
    PhysicsError, PhysicsReset, PlaneSpec, PosedBoxBodySpec, PosedCapsuleBodySpec,
    PosedCylinderBodySpec, PosedSphereBodySpec, RotationSpec, Shape,
};
use gz_physics_rapier::RapierBackend;
use gz_sensors::{ImuInput, ImuReading, InvalidImuInput};
use gz_sim_core::{
    EntityId, EntityLookup, IdentityError, Phase, Simulation, StepError, StepFault, UpdateInfo,
    assign_id,
};
use sdformat::{Geometry, Model, ResourceResolver, Sdf, Transform};
use std::{collections::BTreeMap, sync::Arc, time::Duration};

// Semantic frame composition introduces rounding even for coincident frames.
const POSE_TOLERANCE: f64 = 1e-12;

fn centered(translation: [f64; 3]) -> bool {
    translation.into_iter().all(|v| v.abs() <= POSE_TOLERANCE)
}

fn identity(pose: Transform) -> bool {
    centered(pose.translation)
        && centered([pose.rotation[0], pose.rotation[1], pose.rotation[2]])
        && (pose.rotation[3].abs() - 1.0).abs() <= POSE_TOLERANCE
}

#[derive(Component, Debug)]
pub struct Name(pub String);

/// The ownership hierarchy uses Bevy ChildOf/Children, separately from SDF frames.
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    World,
    Model,
    Link,
    Collision,
    Visual,
    Sensor,
    Joint,
    Light,
    /// Native Light child identity; it has no renderable geometry.
    LightVisual,
}

/// Loaded profiles and the caller's explicit step override. Exact stepping is unpaced.
/// Editing this metadata does not reconfigure the running backend or clock.
#[derive(Resource, Debug, Clone)]
pub struct WorldPhysics {
    pub profiles: Vec<sdformat::Physics>,
    pub step_override: Option<Duration>,
}

impl WorldPhysics {
    /// Gazebo's runner uses the first declaration, independently of the DOM default flag.
    pub fn selected(&self) -> Option<&sdformat::Physics> {
        self.profiles.first()
    }
}

/// Owned visual/lidar metadata. Rendering and lidar effects are separate systems.
#[derive(Component, Debug, Clone)]
pub struct VisualProperties(pub sdformat::VisualProperties);

/// Owned material data; rendering and resource loading are separate systems.
#[derive(Component, Debug, Clone)]
pub struct VisualMaterial(pub Box<sdformat::Material>);

/// Explicit collision density in kg/m³; absence means omitted source metadata.
/// Editing it does not recompute inertia or reconfigure the installed backend.
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct CollisionDensity(pub f64);

/// Complete owned world-light construction metadata, including raw pose and source.
/// Editing it does not activate rendering or issue native light commands.
#[derive(Component, Debug, Clone, PartialEq)]
pub struct WorldLight(pub Box<sdformat::Light>);

/// Parsed visual geometry, shared with the reset blueprint; not a collision shape.
/// Editing this metadata does not reconfigure physics or load rendering assets.
#[derive(Component, Debug, Clone)]
pub struct VisualGeometry(pub Arc<Geometry>);

/// Complete parsed camera sensor metadata, shared with the reset blueprint.
/// This component does not activate sampling, rendering, or publication.
#[derive(Component, Debug, Clone)]
pub struct CameraSensor(pub Arc<sdformat::Sensor>);

/// Recognized bare world Sensors intent. Metadata alone installs no callbacks,
/// rendering resources or workers; an explicit camera application consumes it.
#[derive(Component, Clone, Copy, Debug)]
#[component(immutable)]
pub struct RenderingSensorsConfiguration;

/// User visibility bits supported by bounded RGB/depth snapshots, including the
/// original all-visible default. Backend-reserved high bits remain unsupported.
pub fn supports_camera_visibility_bits(value: u32) -> bool {
    value == u32::MAX || value & !0x0FFF_FFFF == 0
}

/// Whether RGB/depth metadata is in the bounded 64×64 calibrated camera domain.
/// This admits metadata only and does not schedule or publish sensor samples.
pub fn supports_camera_sensor(sensor: &sdformat::Sensor) -> bool {
    supports_camera_sensor_mode(sensor, None)
}

/// Explicit admission for the bounded triggered RGB output path. This does not
/// activate a camera or admit triggered metadata through the legacy helpers.
pub fn supports_triggered_rgb_camera_sensor(sensor: &sdformat::Sensor) -> bool {
    supports_camera_sensor_mode(sensor, Some(sdformat::SensorType::Camera))
}

/// Explicit admission for one triggered depth output. Loading this metadata
/// does not create an output owner or widen the legacy/RGB-only domains.
pub fn supports_triggered_depth_camera_sensor(sensor: &sdformat::Sensor) -> bool {
    supports_camera_sensor_mode(sensor, Some(sdformat::SensorType::DepthCamera))
}

fn supports_camera_sensor_mode(
    sensor: &sdformat::Sensor,
    triggered_kind: Option<sdformat::SensorType>,
) -> bool {
    let Some(camera) = sensor.camera() else {
        return false;
    };
    matches!(
        sensor.effective_type(),
        Some(sdformat::SensorType::Camera | sdformat::SensorType::DepthCamera)
    ) && !sensor.visualize
        && !sensor.enable_metrics
        && sensor.plugins.is_empty()
        && sensor.extensions.is_empty()
        && camera.image_width == 64
        && camera.image_height == 64
        && camera.pixel_format == sdformat::CameraPixelFormat::RgbInt8
        && camera.anti_aliasing == 4
        && (match triggered_kind {
            Some(kind) => sensor.effective_type() == Some(kind) && camera.triggered,
            None => !camera.triggered,
        })
        && !camera.save_frames
        && camera.image_noise == sdformat::Noise::default()
        && camera.distortion == sdformat::CameraDistortion::default()
        && camera.pose == sdformat::Pose::default()
        && supports_camera_visibility_bits(camera.visibility_mask)
        && !camera.has_depth_near_clip
        && !camera.has_depth_far_clip
        && !camera.has_segmentation_type
        && !camera.has_bounding_box_type
        && (!camera.lens.has_intrinsics || {
            let k = &camera.lens.intrinsics;
            [k.fx, k.fy, k.cx, k.cy, k.skew]
                .iter()
                .all(|value| value.is_finite())
                && k.fx > 0.0
                && k.fy > 0.0
        })
        && (!camera.lens.has_projection || {
            let p = &camera.lens.projection;
            [p.fx, p.fy, p.cx, p.cy, p.tx, p.ty]
                .iter()
                .all(|value| value.is_finite())
                && p.fx > 0.0
                && p.fy > 0.0
        })
        && camera.horizontal_fov.is_finite()
        && (0.001..std::f64::consts::PI).contains(&camera.horizontal_fov)
        && camera.near_clip.is_finite()
        && camera.far_clip.is_finite()
        && camera.near_clip > 0.0
        && camera.far_clip > camera.near_clip
}

/// Construction metadata. Editing it does not reconfigure an installed backend.
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkProperties(pub sdformat::LinkProperties);

#[derive(Component, Debug)]
pub struct LocalName(pub String);

#[derive(Component, Debug, Clone, Copy)]
pub struct LocalPose(pub WorldPose);

#[derive(Component, Debug, Clone, Copy)]
pub struct WorldPose {
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
}

impl From<Transform> for WorldPose {
    fn from(value: Transform) -> Self {
        Self {
            translation: value.translation,
            rotation: value.rotation,
        }
    }
}

impl WorldPose {
    fn compose(self, child: Self) -> Self {
        let rotation = DQuat::from_array(self.rotation);
        Self {
            translation: (DVec3::from_array(self.translation)
                + rotation * DVec3::from_array(child.translation))
            .to_array(),
            rotation: (rotation * DQuat::from_array(child.rotation)).to_array(),
        }
    }

    fn inverse(self) -> Self {
        let rotation = DQuat::from_array(self.rotation).conjugate();
        Self {
            translation: (rotation * -DVec3::from_array(self.translation)).to_array(),
            rotation: rotation.to_array(),
        }
    }
}

#[derive(Component, Clone)]
struct ModelAnchor {
    link: u64,
    link_to_model: WorldPose,
}

#[derive(Component)]
struct AttachedPose;

/// World-axis velocity at the link origin for dynamic backends.
/// TPE retains its model-motion proxy.
#[derive(Component, Debug, Clone, Copy)]
pub struct Velocity {
    pub linear: [f64; 3],
    pub angular: [f64; 3],
}

#[derive(Component, Debug, Clone, Copy)]
struct LinkCenterOfMass([f64; 3]);

impl LinkCenterOfMass {
    fn velocity_shift(self, orientation: [f64; 4], angular: [f64; 3]) -> DVec3 {
        let arm = DQuat::from_array(orientation) * DVec3::from_array(self.0);
        DVec3::from_array(angular).cross(arm)
    }
}

#[derive(Component)]
pub struct BodyHandle(BodyId);

impl BodyHandle {
    pub fn id(&self) -> BodyId {
        self.0
    }
}

#[derive(Component, Clone)]
struct Imu {
    link: u64,
    rotation: DQuat,
    reference: DQuat,
    previous_velocity: DVec3,
    schedule: SampleSchedule,
    sdf_rate_hz: f64,
    rate_hz: f64,
    active: bool,
    noise: Option<Box<noise::ImuNoise>>,
}

#[derive(Component, Debug)]
pub struct ImuSample {
    pub time: Duration,
    pub epoch: u64,
    pub reading: Result<ImuReading, InvalidImuInput>,
}

#[derive(Component, Debug, Clone)]
pub struct ImuPublication {
    /// Include the orientation field; covariances and motion channels remain present.
    pub enable_orientation: bool,
    pub entity_name: String,
    pub frame_id: String,
    /// Requested topic; the transport boundary applies Gazebo name repair.
    pub topic: String,
}

struct SceneContext<'a> {
    world: &'a str,
    spherical_coordinates: Option<sdformat::SphericalCoordinates>,
    links: BTreeMap<String, u64>,
    visuals: Vec<Entity>,
    cameras: Vec<Entity>,
    noise_seed: [u8; 32],
    field_world: [f64; 3],
    wind_world: [f64; 3],
}

struct ParentModel {
    entity: Entity,
    is_static: bool,
    topic: String,
}

#[derive(Resource, Default)]
struct ImuInterest(Vec<u64>);

/// Selects transport interest for this world's loaded IMUs. Any due connected
/// sensor enables all due sensors, matching native Imu::PostUpdate.
/// Handles are scoped to this simulation; despawned or identity-less handles
/// contribute no interest. Its public IDs preserve the selection across reset.
pub fn set_imu_interest(sim: &mut Simulation, connected: impl IntoIterator<Item = Entity>) {
    let world = sim.world_mut();
    if !world.contains_resource::<imu_lifecycle::Installed>() {
        world.remove_resource::<ImuInterest>();
        return;
    }
    world.init_resource::<ImuInterest>();
    world.resource_scope(|world, mut interest: Mut<ImuInterest>| {
        interest.0.clear();
        let connected = connected.into_iter();
        if let Some(limit) = connected.size_hint().1 {
            interest.0.reserve(limit);
        }
        interest.0.extend(
            connected.filter_map(|entity| world.get::<EntityId>(entity).map(EntityId::get)),
        );
        interest.0.sort_unstable();
        interest.0.dedup();
    });
}

/// Restores local acquisition independent of transport subscribers.
pub fn clear_imu_interest(sim: &mut Simulation) {
    sim.world_mut().remove_resource::<ImuInterest>();
}

#[derive(Resource)]
struct Gravity([f64; 3]);

#[derive(Debug, thiserror::Error)]
pub enum LoadError {
    #[error("{0}")]
    Sdf(#[from] sdformat::Diagnostic),
    #[error("world {0} was not found")]
    MissingWorld(String),
    #[error("{entity}: unsupported {feature}")]
    Unsupported {
        entity: String,
        feature: &'static str,
    },
    #[error("{entity}: mesh collision: {source}")]
    Mesh {
        entity: String,
        source: gz_assets::mesh::MeshError,
    },
    #[error(transparent)]
    Physics(#[from] PhysicsError),
    #[error(transparent)]
    Clock(#[from] StepError),
    #[error(transparent)]
    Identity(#[from] IdentityError),
    #[error(transparent)]
    Tpe(#[from] gz_physics_tpe::MotionError),
    #[error(transparent)]
    TpeInstall(#[from] gz_physics_tpe::InstallError),
    #[error(transparent)]
    TpeContact(#[from] gz_physics_tpe::ContactError),
}

fn require(supported: bool, entity: &str, feature: &'static str) -> Result<(), LoadError> {
    if supported {
        Ok(())
    } else {
        Err(LoadError::Unsupported {
            entity: entity.into(),
            feature,
        })
    }
}

/// Creates a fresh world or returns an error without changing any existing simulation.
/// Loads one centered sphere, box or Z-axis cylinder per link.
/// Capability guards reject unsupported geometry and joint configurations.
pub fn load_world(
    xml: &str,
    source: &str,
    world_name: &str,
    step: Duration,
    resolver: &dyn ResourceResolver,
) -> Result<Simulation, LoadError> {
    load_world_with_engine(
        xml,
        source,
        world_name,
        step,
        resolver,
        PhysicsEngine::Rapier,
    )
}

/// Selects one physics engine at construction; see each backend's supported scope.
pub fn load_world_with_engine(
    xml: &str,
    source: &str,
    world_name: &str,
    step: Duration,
    resolver: &dyn ResourceResolver,
    engine: PhysicsEngine,
) -> Result<Simulation, LoadError> {
    load_world_configured(
        xml,
        source,
        world_name,
        Some(step),
        resolver,
        engine,
        [0; 32],
    )
}

/// Uses the first SDF physics profile's step without adding wall-clock pacing.
/// Nondefault contact limits require a backend capability not yet implemented.
pub fn load_world_with_sdf_step(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    engine: PhysicsEngine,
) -> Result<Simulation, LoadError> {
    load_world_configured(xml, source, world_name, None, resolver, engine, [0; 32])
}

/// Uses independent deterministic streams keyed by public sensor identity.
/// Reset repeats each initial stream; omitted step uses the first SDF profile.
/// Existing loader entry points use an all-zero noise seed.
pub fn load_world_seeded(
    xml: &str,
    source: &str,
    world_name: &str,
    step: Option<Duration>,
    resolver: &dyn ResourceResolver,
    engine: PhysicsEngine,
    seed: [u8; 32],
) -> Result<Simulation, LoadError> {
    load_world_configured(xml, source, world_name, step, resolver, engine, seed)
}

fn load_world_configured(
    xml: &str,
    source: &str,
    world_name: &str,
    step_override: Option<Duration>,
    resolver: &dyn ResourceResolver,
    engine: PhysicsEngine,
    noise_seed: [u8; 32],
) -> Result<Simulation, LoadError> {
    let mut sdf = sdformat::load_str(xml, source, resolver)?;
    sdf.validate_non_frame_poses()?;
    let world_index = sdf
        .worlds
        .iter()
        .position(|world| world.name == world_name)
        .ok_or_else(|| LoadError::MissingWorld(world_name.into()))?;
    let world = &sdf.worlds[world_index];
    let magnetic_consumer = magnetometer::preflight(&sdf, world, engine)?;
    let air_speed_consumer = air_speed::preflight(&sdf, world, engine)?;
    logical_camera::preflight(&sdf, world, engine)?;
    producer_guard::validate(world, magnetic_consumer, air_speed_consumer)?;
    let wrench_plan = apply_link_wrench::parse(world)?;
    if let Some(plan) = &wrench_plan {
        plan.validate(world, engine)?;
    }
    let rendering_sensors = world_systems::validate(world)?;
    // The pinned parser supplies an implicit profile when none is declared.
    let profile = world
        .physics
        .first()
        .expect("SDF supplies a physics profile");
    let profile_name = format!("{world_name}::physics::{}", profile.name);
    require(
        profile.max_contacts == 20,
        &profile_name,
        "physics maximum contacts",
    )?;
    let step = match step_override {
        Some(step) => step,
        None => {
            let nanoseconds = profile.max_step_size * 1_000_000_000.0;
            require(
                nanoseconds.is_finite() && nanoseconds >= 1.0 && nanoseconds < i64::MAX as f64,
                &profile_name,
                "unrepresentable physics step",
            )?;
            Duration::from_nanos(nanoseconds as u64)
        }
    };
    let mut sim = Simulation::new(step)?;
    sim.world_mut().insert_resource(WorldPhysics {
        profiles: world.physics.clone(),
        step_override,
    });
    let mut backend = match engine {
        PhysicsEngine::Rapier => Some(RapierBackend::new(world.gravity)?.into()),
        PhysicsEngine::Tpe => None,
    };
    let mut context = SceneContext {
        world: world_name,
        spherical_coordinates: world.spherical_coordinates.clone(),
        links: BTreeMap::new(),
        visuals: Vec::new(),
        cameras: Vec::new(),
        noise_seed,
        field_world: world.magnetic_field,
        wind_world: world.wind_linear_velocity,
    };
    let world_entity = spawn_node(
        &mut sim,
        None,
        world_name,
        EntityKind::World,
        Transform::default(),
        Transform::default(),
    )?;
    if rendering_sensors {
        sim.world_mut()
            .entity_mut(world_entity)
            .insert(RenderingSensorsConfiguration);
    }
    let parent = ParentModel {
        entity: world_entity,
        is_static: false,
        topic: format!("/world/{world_name}"),
    };
    for model in &world.models {
        build_model(&sdf, model, &mut context, &parent, &mut sim, &mut backend)?;
    }
    let parent = Some(world_entity);
    for light in &world.lights {
        let pose = sdf.resolve_pose(&light.pose, world_name, world_name, world_name)?;
        let name = format!("{world_name}::{}", light.name);
        let entity = spawn_node(&mut sim, parent, &name, EntityKind::Light, pose, pose)?;
        sim.world_mut()
            .entity_mut(entity)
            .insert(WorldLight(Box::new(light.clone())));
        let visual_name = format!("{name}::{}Visual", light.name);
        let kind = EntityKind::LightVisual;
        let local = Transform::default();
        let visual = spawn_node(&mut sim, Some(entity), &visual_name, kind, local, pose)?;
        sim.world_mut().entity_mut(visual).insert((
            AttachedPose,
            VisualProperties(sdformat::VisualProperties {
                cast_shadows: false,
                transparency: 0.0,
                ..Default::default()
            }),
        ));
    }
    sim.world_mut().insert_resource(Gravity(world.gravity));
    let mut visuals = context.visuals.into_iter();
    retain_visual_geometry(
        &mut sdf.worlds[world_index].models,
        &mut visuals,
        sim.world_mut(),
    );
    debug_assert!(visuals.next().is_none());
    let mut cameras = context.cameras.into_iter();
    retain_camera_sensors(
        &mut sdf.worlds[world_index].models,
        &mut cameras,
        sim.world_mut(),
    );
    debug_assert!(cameras.next().is_none());
    inputs::install(&mut sim);
    match backend {
        Some(backend) => {
            gz_physics::install(&mut sim, backend)?;
            sim.add_systems(Phase::PhysicsCommit, sync_bodies.before(sync_models));
            sim.add_systems(
                Phase::Reset,
                sync_bodies.after(PhysicsReset).before(sync_models),
            );
        }
        None => tpe::install(&mut sim)?,
    }
    sim.add_systems(
        Phase::PhysicsCommit,
        (sync_models, sync_local_poses, sync_attached_poses).chain(),
    );
    sim.add_systems(
        Phase::Reset,
        (sync_models, sync_local_poses, sync_attached_poses)
            .chain()
            .after(PhysicsReset),
    );
    imu_lifecycle::install(&mut sim);
    lidar::install(&mut sim);
    altimeter::install(&mut sim);
    air_pressure::install(&mut sim);
    air_speed::install(&mut sim);
    logical_camera::install(&mut sim);
    magnetometer::install(&mut sim);
    joint_lifecycle::install(&mut sim);
    joint_force_lifecycle::install(&mut sim);
    diff_drive::install(&mut sim);
    joint_controller::install(&mut sim);
    joint_state_publisher::install(&mut sim);
    pose_publisher::install(&mut sim);
    odometry_publisher::install(&mut sim);
    if let Some(plan) = wrench_plan {
        apply_link_wrench::build(plan, &mut sim, world_entity)?;
    }
    velocity_control::install(&mut sim);
    initial::capture(&mut sim);
    apply_link_wrench::install(&mut sim);
    Ok(sim)
}

fn retain_camera_sensors(
    models: &mut [Model],
    cameras: &mut impl Iterator<Item = Entity>,
    world: &mut World,
) {
    for model in models {
        for link in &mut model.links {
            for sensor in &mut link.sensors {
                if sensor.camera().is_some() {
                    let entity = cameras
                        .next()
                        .expect("camera was constructed from this SDF");
                    world
                        .entity_mut(entity)
                        .insert(CameraSensor(Arc::new(std::mem::take(sensor))));
                }
            }
        }
        retain_camera_sensors(&mut model.models, cameras, world);
    }
}

#[cfg(test)]
#[path = "../tests/private/camera_binding.rs"]
mod camera_binding_tests;

fn retain_visual_geometry(
    models: &mut [Model],
    visuals: &mut impl Iterator<Item = Entity>,
    world: &mut World,
) {
    // Frame resolution borrows the DOM. Move geometry afterward, in build_model order.
    for model in models {
        for link in &mut model.links {
            for visual in &mut link.visuals {
                let entity = visuals
                    .next()
                    .expect("visual was constructed from this SDF");
                if let Some(geometry) = visual.geometry.take() {
                    world
                        .entity_mut(entity)
                        .insert(VisualGeometry(Arc::new(geometry)));
                }
            }
        }
        retain_visual_geometry(&mut model.models, visuals, world);
    }
}

fn build_model(
    sdf: &Sdf,
    model: &Model,
    context: &mut SceneContext<'_>,
    parent: &ParentModel,
    sim: &mut Simulation,
    backend: &mut Option<PhysicsBackend>,
) -> Result<(), LoadError> {
    if backend.is_none() {
        require(
            model.models.is_empty(),
            &model.scoped_name,
            "TPE nested models",
        )?;
    }
    let top_level = sim.world().get::<EntityKind>(parent.entity) == Some(&EntityKind::World);
    let velocity_plan = velocity_control::parse(model)?;
    if let Some(plan) = &velocity_plan {
        plan.validate(
            sdf,
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
            sdf.pose_of(&model.scoped_name, context.world)?,
        )?;
    }
    let controller_plan = joint_controller::parse(model)?;
    if let Some(plan) = &controller_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let ground_truth_plan = odometry_publisher::parse(model)?;
    if let Some(plan) = &ground_truth_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let pose_plan = pose_publisher::parse(model)?;
    if let Some(plan) = &pose_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let joint_state_plan = joint_state_publisher::parse(model)?;
    if let Some(plan) = &joint_state_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let drive_plan = diff_drive::parse(model)?;
    let drive_pose = sdf.pose_of(&model.scoped_name, context.world)?;
    if let Some(plan) = &drive_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
            drive_pose,
        )?;
    }
    let actuated: Vec<_> = drive_plan
        .as_ref()
        .into_iter()
        .flat_map(|plan| plan.names())
        .chain(
            controller_plan
                .as_ref()
                .into_iter()
                .flat_map(|plan| plan.names()),
        )
        .collect();
    require(
        actuated
            .iter()
            .copied()
            .collect::<std::collections::BTreeSet<_>>()
            .len()
            == actuated.len(),
        &model.scoped_name,
        "conflicting joint actuator ownership",
    )?;
    joints::validate_model(
        sdf,
        model,
        context.world,
        top_level,
        backend.as_ref().map(|backend| backend.engine()),
        parent.is_static || model.is_static,
        &actuated,
    )?;
    let force_configurations = joint_forces::parse(model)?;
    require(
        force_configurations
            .iter()
            .all(|configuration| !actuated.contains(&configuration.joint_name())),
        &model.scoped_name,
        if drive_plan.is_some() {
            "conflicting wheel actuator ownership"
        } else {
            "conflicting joint actuator ownership"
        },
    )?;
    let is_static = parent.is_static || model.is_static;
    let model_topic = format!("{}/model/{}", parent.topic, model.name);
    let parent_name = &sim
        .world()
        .get::<Name>(parent.entity)
        .expect("scene owns hierarchy")
        .0;
    let local = sdf.pose_of(&model.scoped_name, parent_name)?;
    let pose = sdf.pose_of(&model.scoped_name, context.world)?;
    let model_entity = spawn_node(
        sim,
        Some(parent.entity),
        &model.scoped_name,
        EntityKind::Model,
        local,
        pose,
    )?;
    if backend.is_none() {
        tpe::add_model(sim, model_entity, pose, is_static)?;
    }
    let parent = ParentModel {
        entity: model_entity,
        is_static,
        topic: model_topic.clone(),
    };
    for link in &model.links {
        let name = &link.scoped_name;
        require(link.plugins.is_empty(), name, "link plugins")?;
        require(!link.properties.enable_wind, name, "link wind")?;
        require(
            link.properties.enable_gravity,
            name,
            "disabled link gravity",
        )?;
        require(!link.properties.kinematic, name, "kinematic links")?;
        require(!link.properties.self_collide, name, "link self collision")?;
        require(
            link.visuals.iter().all(|visual| visual.plugins.is_empty()),
            name,
            "visual plugins",
        )?;
        let compound = (2..=16).contains(&link.collisions.len());
        require(
            link.collisions.len() == 1
                || (compound
                    && (backend.is_none()
                        || backend.as_ref().is_some_and(|b| b.engine() == "rapier"))),
            name,
            "collision count (expected one)",
        )?;
        if compound {
            require(
                drive_plan.as_ref().is_none_or(|plan| {
                    model.canonical_link_and_relative_name().1 == link.name
                        || plan.names().any(|configured| {
                            model
                                .joints
                                .iter()
                                .any(|joint| joint.name == configured && joint.child == link.name)
                        })
                }),
                name,
                "compound joint actuators",
            )?;
            require(
                link.collisions.iter().all(|collision| {
                    matches!(
                        collision.geometry,
                        Geometry::Box { .. }
                            | Geometry::Cylinder { .. }
                            | Geometry::Capsule { .. }
                            | Geometry::Sphere { .. }
                    )
                }),
                name,
                "compound collision geometry",
            )?;
        }
        require(
            link.inertial.fluid_added_mass.is_none(),
            name,
            "fluid added mass",
        )?;
        let mut solids = Vec::with_capacity(link.collisions.len());
        let mut plane = None;
        let mut mesh_collision = None;
        for collision in &link.collisions {
            require(
                collision.surface.source.is_none(),
                name,
                "collision surface parameters",
            )?;
            if matches!(&collision.geometry, Geometry::Mesh(_)) {
                require(
                    backend.as_ref().is_some_and(|b| b.engine() == "rapier"),
                    name,
                    "collision geometry",
                )?;
            }
            let local = sdf.resolve_pose(&collision.pose, &model.scoped_name, name, name)?;
            require(
                identity(local)
                    || (matches!(
                        &collision.geometry,
                        Geometry::Mesh(_)
                            | Geometry::Box { .. }
                            | Geometry::Cylinder { .. }
                            | Geometry::Capsule { .. }
                            | Geometry::Sphere { .. }
                    ) && (backend.is_none()
                        || backend.as_ref().is_some_and(|b| b.engine() == "rapier"))),
                name,
                "offset collision pose",
            )?;
            if let Geometry::Mesh(mesh) = &collision.geometry {
                require(link.collisions.len() == 1, name, "compound mesh collision")?;
                let geometry = gz_assets::mesh::load(mesh).map_err(|source| LoadError::Mesh {
                    entity: name.clone(),
                    source,
                })?;
                mesh_collision = Some((geometry, local));
                continue;
            }
            let shape = match collision.geometry {
                Geometry::Sphere { radius } => Shape::Sphere { radius },
                Geometry::Cylinder { radius, length } => Shape::Cylinder {
                    radius,
                    half_height: length * 0.5,
                },
                Geometry::Capsule { radius, length } => Shape::Capsule {
                    radius,
                    half_length: length * 0.5,
                },
                Geometry::Box { size } => Shape::Box {
                    half_extents: size.map(|v| v * 0.5),
                },
                Geometry::Plane { normal, size } => {
                    plane = Some((normal, size));
                    continue;
                }
                _ => {
                    return Err(LoadError::Unsupported {
                        entity: name.clone(),
                        feature: "collision geometry",
                    });
                }
            };
            solids.push(CollisionSpec {
                shape,
                position: local.translation,
                orientation: local.rotation,
            });
        }
        let pose = sdf.pose_of(name, context.world)?;
        let inertial_pose =
            sdf.resolve_pose(&link.inertial.pose, &model.scoped_name, name, name)?;
        // Preserve the mature centered/tiny-COM route. Ordinary translated COM
        // is a passive Rapier primitive domain, using existing validated native
        // constructors; it does not authorize Mesh, planes or actuator models.
        let translated_com = !centered(inertial_pose.translation);
        if translated_com {
            require(
                backend.as_ref().is_some_and(|b| b.engine() == "rapier")
                    && plane.is_none()
                    && mesh_collision.is_none()
                    && model.joints.is_empty()
                    && velocity_plan.is_none()
                    && drive_plan.is_none()
                    && controller_plan.is_none()
                    && force_configurations.is_empty()
                    && inertial_pose.rotation == [0.0, 0.0, 0.0, 1.0],
                name,
                "offset center of mass",
            )?;
        }
        let (id, tpe_link) = match plane {
            Some((normal, size)) => {
                require(is_static, name, "dynamic plane collision geometry")?;
                require(
                    normal == [0.0, 0.0, 1.0],
                    name,
                    "plane normal (expected local +Z)",
                )?;
                require(
                    link.inertial.mass == 1.0
                        && link.inertial.inertia == [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]
                        && identity(inertial_pose),
                    name,
                    "custom plane inertia",
                )?;
                let backend = backend.as_mut().ok_or_else(|| LoadError::Unsupported {
                    entity: name.clone(),
                    feature: "TPE plane collision",
                })?;
                let id = backend.spawn_static_plane(PlaneSpec {
                    position: pose.translation,
                    orientation: pose.rotation,
                    size,
                })?;
                (Some(id), None)
            }
            None if mesh_collision.is_some() => {
                let (geometry, local) = mesh_collision.as_ref().expect("matched mesh collision");
                let backend = backend
                    .as_mut()
                    .expect("mesh backend admitted before asset IO");
                let id = backend.spawn_mesh_link(
                    MeshBodySpec {
                        vertices: &geometry.vertices,
                        triangles: &geometry.triangles,
                        collision_position: local.translation,
                        collision_orientation: local.rotation,
                        position: pose.translation,
                        velocity: [0.0; 3],
                        mass: (!is_static).then_some(link.inertial.mass),
                    },
                    RotationSpec {
                        orientation: pose.rotation,
                        ..Default::default()
                    },
                    Some(Inertia {
                        center: inertial_pose.translation,
                        orientation: inertial_pose.rotation,
                        tensor: link.inertial.inertia,
                    }),
                )?;
                if !model.joints.is_empty() || (top_level && model.links.len() > 1) {
                    let group = sim
                        .world()
                        .get::<EntityId>(model_entity)
                        .expect("loader constructed model")
                        .get();
                    backend.set_self_collision_group(id, Some(group))?;
                }
                (Some(id), None)
            }
            None => {
                let spec = BodySpec {
                    shape: solids[0].shape,
                    position: pose.translation,
                    velocity: [0.0; 3],
                    mass: (!is_static).then_some(link.inertial.mass),
                };
                if let Some(backend) = backend {
                    let rotation = RotationSpec {
                        orientation: pose.rotation,
                        ..Default::default()
                    };
                    let inertia = Inertia {
                        center: inertial_pose.translation,
                        orientation: inertial_pose.rotation,
                        tensor: link.inertial.inertia,
                    };
                    let id = if compound {
                        backend.spawn_compound_link(
                            CompoundBodySpec {
                                collisions: &solids,
                                position: spec.position,
                                velocity: spec.velocity,
                                mass: spec.mass,
                            },
                            rotation,
                            Some(inertia),
                        )?
                    } else if let Shape::Box { half_extents } = spec.shape
                        && (translated_com
                            || !identity(Transform {
                                translation: solids[0].position,
                                rotation: solids[0].orientation,
                            }))
                    {
                        backend.spawn_posed_box_link(
                            PosedBoxBodySpec {
                                half_extents,
                                collision_position: solids[0].position,
                                collision_orientation: solids[0].orientation,
                                position: spec.position,
                                velocity: spec.velocity,
                                mass: spec.mass,
                            },
                            rotation,
                            Some(inertia),
                        )?
                    } else if let Shape::Cylinder {
                        radius,
                        half_height,
                    } = spec.shape
                        && (translated_com
                            || !identity(Transform {
                                translation: solids[0].position,
                                rotation: solids[0].orientation,
                            }))
                    {
                        backend.spawn_posed_cylinder_link(
                            PosedCylinderBodySpec {
                                radius,
                                half_height,
                                collision_position: solids[0].position,
                                collision_orientation: solids[0].orientation,
                                position: spec.position,
                                velocity: spec.velocity,
                                mass: spec.mass,
                            },
                            rotation,
                            Some(inertia),
                        )?
                    } else if let Shape::Capsule {
                        radius,
                        half_length,
                    } = spec.shape
                        && (translated_com
                            || !identity(Transform {
                                translation: solids[0].position,
                                rotation: solids[0].orientation,
                            }))
                    {
                        backend.spawn_posed_capsule_link(
                            PosedCapsuleBodySpec {
                                radius,
                                half_length,
                                collision_position: solids[0].position,
                                collision_orientation: solids[0].orientation,
                                position: spec.position,
                                velocity: spec.velocity,
                                mass: spec.mass,
                            },
                            rotation,
                            Some(inertia),
                        )?
                    } else if let Shape::Sphere { radius } = spec.shape
                        && (translated_com
                            || !identity(Transform {
                                translation: solids[0].position,
                                rotation: solids[0].orientation,
                            }))
                    {
                        backend.spawn_posed_sphere_link(
                            PosedSphereBodySpec {
                                radius,
                                collision_position: solids[0].position,
                                collision_orientation: solids[0].orientation,
                                position: spec.position,
                                velocity: spec.velocity,
                                mass: spec.mass,
                            },
                            rotation,
                            Some(inertia),
                        )?
                    } else {
                        backend.spawn_link(spec, rotation, Some(inertia))?
                    };
                    if !model.joints.is_empty() || (top_level && model.links.len() > 1) {
                        let group = sim
                            .world()
                            .get::<EntityId>(model_entity)
                            .expect("loader constructed model")
                            .get();
                        backend.set_self_collision_group(id, Some(group))?;
                    }
                    (Some(id), None)
                } else {
                    (None, Some(tpe::validate_collisions(&solids, pose)?))
                }
            }
        };
        let local = sdf.pose_of(name, &model.scoped_name)?;
        let link_entity = spawn_node(sim, Some(model_entity), name, EntityKind::Link, local, pose)?;
        sim.world_mut()
            .entity_mut(link_entity)
            .insert(LinkProperties(link.properties));
        sim.world_mut().entity_mut(link_entity).insert((Velocity {
            linear: [0.0; 3],
            angular: [0.0; 3],
        },));
        if let Some(id) = id {
            sim.world_mut()
                .entity_mut(link_entity)
                .insert(BodyHandle(id));
            if plane.is_none() && inertial_pose.translation != [0.; 3] {
                sim.world_mut()
                    .entity_mut(link_entity)
                    .insert(LinkCenterOfMass(inertial_pose.translation));
            }
        } else if let Some(link) = tpe_link {
            sim.world_mut().entity_mut(link_entity).insert(link);
        }
        let link_id = sim
            .world()
            .get::<EntityId>(link_entity)
            .expect("loader assigned the link identity")
            .get();
        context.links.insert(name.clone(), link_id);
        for (child_name, child_pose, kind, visual, density) in link
            .collisions
            .iter()
            .map(|child| {
                (
                    &child.name,
                    &child.pose,
                    EntityKind::Collision,
                    None,
                    child.density,
                )
            })
            .chain(link.visuals.iter().map(|child| {
                (
                    &child.name,
                    &child.pose,
                    EntityKind::Visual,
                    Some(child),
                    None,
                )
            }))
        {
            let local = sdf.resolve_pose(child_pose, &model.scoped_name, name, name)?;
            let world = sdf.resolve_pose(child_pose, &model.scoped_name, name, context.world)?;
            let entity = spawn_node(
                sim,
                Some(link_entity),
                &format!("{name}::{child_name}"),
                kind,
                local,
                world,
            )?;
            sim.world_mut().entity_mut(entity).insert(AttachedPose);
            if let Some(density) = density {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(CollisionDensity(density));
            }
            if let Some(visual) = visual {
                context.visuals.push(entity);
                let mut entity = sim.world_mut().entity_mut(entity);
                entity.insert(VisualProperties(visual.properties.clone()));
                if let Some(material) = &visual.material {
                    entity.insert(VisualMaterial(material.clone()));
                }
            }
        }
        for sensor in &link.sensors {
            let name = format!("{}::{}", link.scoped_name, sensor.name);
            require(!sensor.enable_metrics, &name, "sensor metrics")?;
            if sensor.camera().is_some() {
                let local = sdf.resolve_pose(
                    &sensor.pose,
                    &model.scoped_name,
                    &link.scoped_name,
                    &link.scoped_name,
                )?;
                let world = sdf.resolve_pose(
                    &sensor.pose,
                    &model.scoped_name,
                    &link.scoped_name,
                    context.world,
                )?;
                let entity = spawn_node(
                    sim,
                    Some(link_entity),
                    &name,
                    EntityKind::Sensor,
                    local,
                    world,
                )?;
                sim.world_mut().entity_mut(entity).insert(AttachedPose);
                context.cameras.push(entity);
                continue;
            }
            if sensor.lidar().is_some() {
                lidar::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    lidar::Parent {
                        link,
                        entity: link_entity,
                        id: link_id,
                        topic: &model_topic,
                    },
                )?;
                continue;
            }
            if sensor.effective_type() == Some(sdformat::SensorType::LogicalCamera) {
                logical_camera::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    logical_camera::Parent {
                        link,
                        entity: link_entity,
                        id: link_id,
                        topic: &model_topic,
                    },
                )?;
                continue;
            }
            if sensor.air_speed().is_some() {
                air_speed::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    air_speed::Parent {
                        link,
                        entity: link_entity,
                        id: link_id,
                        topic: &model_topic,
                    },
                )?;
                continue;
            }
            if sensor.air_pressure().is_some() {
                air_pressure::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    air_pressure::Parent {
                        link,
                        entity: link_entity,
                        topic: &model_topic,
                    },
                )?;
                continue;
            }
            if sensor.magnetometer().is_some() {
                magnetometer::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    magnetometer::Parent {
                        link,
                        entity: link_entity,
                        topic: &model_topic,
                        field_world: context.field_world,
                    },
                )?;
                continue;
            }
            if sensor.altimeter().is_some() {
                altimeter::spawn(
                    sdf,
                    model,
                    sensor,
                    context,
                    sim,
                    backend.as_ref(),
                    altimeter::Parent {
                        link,
                        entity: link_entity,
                        id: link_id,
                        topic: &model_topic,
                    },
                )?;
                continue;
            }
            let config = sensor.imu().ok_or_else(|| LoadError::Unsupported {
                entity: name.clone(),
                feature: "non-IMU sensors",
            })?;
            let reference_frame =
                imu_reference::validate(config, context.spherical_coordinates.as_ref(), &name)?;
            let schedule =
                SampleSchedule::new(sensor.update_rate).map_err(|_| LoadError::Unsupported {
                    entity: name.clone(),
                    feature: "unrepresentable sensor rate",
                })?;
            let local = sdf.resolve_pose(
                &sensor.pose,
                &model.scoped_name,
                &link.scoped_name,
                &link.scoped_name,
            )?;
            require(centered(local.translation), &name, "offset IMU position")?;
            let entity_name = name
                .strip_prefix(&format!("{}::", context.world))
                .expect("scene names include their world scope")
                .to_owned();
            let topic = if sensor.topic.is_empty() {
                format!(
                    "{model_topic}/link/{}/sensor/{}/imu",
                    link.name, sensor.name
                )
            } else {
                sensor.topic.clone()
            };
            let world = sdf.resolve_pose(
                &sensor.pose,
                &model.scoped_name,
                &link.scoped_name,
                context.world,
            )?;
            let sensor_entity = spawn_node(
                sim,
                Some(link_entity),
                &name,
                EntityKind::Sensor,
                local,
                world,
            )?;
            let identity = sim
                .world()
                .get::<EntityId>(sensor_entity)
                .expect("spawned scene nodes own public identities")
                .get();
            let noise =
                noise::ImuNoise::new(config, context.noise_seed, identity).map_err(|_| {
                    LoadError::Unsupported {
                        entity: name.clone(),
                        feature: "unrepresentable IMU noise",
                    }
                })?;
            sim.world_mut().entity_mut(sensor_entity).insert((
                AttachedPose,
                ImuPublication {
                    enable_orientation: config.enable_orientation,
                    frame_id: if sensor.frame_id.is_empty() {
                        sensor
                            .gz_frame_id
                            .clone()
                            .unwrap_or_else(|| entity_name.clone())
                    } else {
                        sensor.frame_id.clone()
                    },
                    entity_name,
                    topic,
                },
                Imu {
                    link: link_id,
                    rotation: DQuat::from_array(local.rotation),
                    reference: imu_reference::reference(
                        reference_frame,
                        DQuat::from_array(pose.rotation) * DQuat::from_array(local.rotation),
                    ),
                    previous_velocity: DVec3::ZERO,
                    schedule,
                    sdf_rate_hz: sensor.update_rate,
                    rate_hz: sensor.update_rate,
                    active: true,
                    noise,
                },
            ));
        }
    }
    if let Some(backend) = backend {
        joints::build(
            sdf,
            model,
            context,
            model_entity,
            sim,
            backend,
            controller_plan.is_some(),
        )?;
        if let Some(plan) = &ground_truth_plan {
            odometry_publisher::build(
                sdf,
                sim,
                model,
                model_entity,
                backend,
                plan,
                context.noise_seed,
            )?;
        }
        if let Some(plan) = &pose_plan {
            pose_publisher::build(sdf, sim, model, model_entity, backend, plan)?;
        }
        if let Some(plan) = &joint_state_plan {
            joint_state_publisher::build(sdf, sim, model, model_entity, backend, plan)?;
        }
        joint_forces::install(sim, model, model_entity, backend, &force_configurations)?;
        if let Some(plan) = &drive_plan {
            diff_drive::build(sim, model, model_entity, backend, plan)?;
        }
        if let Some(plan) = &controller_plan {
            joint_controller::build(sim, model, model_entity, backend, plan)?;
        }
    }
    if let Some(plan) = &velocity_plan {
        velocity_control::build(sim, model, model_entity, plan)?;
    }
    for child in &model.models {
        build_model(sdf, child, context, &parent, sim, backend)?;
    }
    if backend.is_none() {
        tpe::add_bounds(sim, model_entity, is_static)?;
    }
    if !is_static && backend.is_some() {
        let (canonical, _) = model.canonical_link_and_relative_name();
        let canonical = canonical.ok_or_else(|| LoadError::Unsupported {
            entity: model.scoped_name.clone(),
            feature: "dynamic model without a canonical link",
        })?;
        let link = context
            .links
            .get(&canonical.scoped_name)
            .copied()
            .expect("scene constructs every canonical link before its model anchor");
        let model_to_link =
            WorldPose::from(sdf.pose_of(&canonical.scoped_name, &model.scoped_name)?);
        sim.world_mut()
            .entity_mut(model_entity)
            .insert(ModelAnchor {
                link,
                link_to_model: model_to_link.inverse(),
            });
    }
    Ok(())
}

fn spawn_node(
    sim: &mut Simulation,
    parent: Option<Entity>,
    name: &str,
    kind: EntityKind,
    local: Transform,
    world: Transform,
) -> Result<Entity, LoadError> {
    let entity = sim
        .world_mut()
        .spawn((
            Name(name.into()),
            LocalName(
                name.rsplit("::")
                    .next()
                    .expect("name contains at least one segment")
                    .into(),
            ),
            kind,
            LocalPose(local.into()),
            WorldPose::from(world),
        ))
        .id();
    if let Some(parent) = parent {
        sim.world_mut().entity_mut(entity).insert(ChildOf(parent));
    }
    assign_id(sim.world_mut(), entity)?;
    Ok(entity)
}

fn sync_models(
    identities: EntityLookup,
    links: Query<&WorldPose, Without<ModelAnchor>>,
    mut models: Query<(&ModelAnchor, &mut WorldPose)>,
) {
    for (anchor, mut pose) in &mut models {
        let entity = identities
            .get(anchor.link)
            .expect("scene owns canonical link identity");
        *pose = links
            .get(entity)
            .expect("scene owns canonical link pose")
            .compose(anchor.link_to_model);
    }
}

type PoseUpdateFilter = (
    Without<AttachedPose>,
    Without<PendingResetRemoval>,
    Without<tpe::TpeLink>,
);

fn sync_local_poses(
    parents: Query<&WorldPose>,
    mut nodes: Query<(&ChildOf, &WorldPose, &mut LocalPose), PoseUpdateFilter>,
) {
    for (parent, world, mut local) in &mut nodes {
        local.0 = parents
            .get(parent.parent())
            .expect("scene owns hierarchy")
            .inverse()
            .compose(*world);
    }
}

fn sync_attached_poses(
    parents: Query<&WorldPose, Without<AttachedPose>>,
    mut nodes: Query<(&ChildOf, &LocalPose, &mut WorldPose), With<AttachedPose>>,
) {
    for (parent, local, mut world) in &mut nodes {
        *world = parents
            .get(parent.parent())
            .expect("attached poses have link parents")
            .compose(local.0);
    }
}

fn sync_bodies(
    backend: Res<PhysicsBackend>,
    mut bodies: Query<(
        &BodyHandle,
        Option<&LinkCenterOfMass>,
        &mut WorldPose,
        &mut Velocity,
    )>,
) {
    for (body, center, mut pose, mut velocity) in &mut bodies {
        let state = backend.state(body.0).expect("scene owns body lifecycle");
        pose.translation = state.position;
        pose.rotation = state.orientation;
        velocity.linear = center.map_or(state.velocity, |center| {
            (DVec3::from_array(state.velocity)
                - center.velocity_shift(state.orientation, state.angular_velocity))
            .to_array()
        });
        velocity.angular = state.angular_velocity;
    }
}

#[derive(Debug, thiserror::Error)]
#[error("IMU {entity:?}: {source}")]
struct SensorScheduleFault {
    entity: Entity,
    source: ScheduleError,
}

#[derive(Debug, thiserror::Error)]
#[error("IMU noise {entity:?}: {source}")]
struct SensorNoiseFault {
    entity: Entity,
    source: gz_sensors::InvalidNoise,
}

fn sample_imus(
    (time, interest): (Res<UpdateInfo>, Option<Res<ImuInterest>>),
    fault: Res<StepFault>,
    gravity: Res<Gravity>,
    identities: EntityLookup,
    bodies: Query<(&WorldPose, &Velocity)>,
    mut sensors: Query<(Entity, Option<&EntityId>, &mut Imu)>,
    mut commands: Commands,
) {
    if time.dt.is_zero() {
        return;
    }
    let needed = sensors.iter().any(|(_, id, sensor)| {
        let connected = interest.as_ref().is_none_or(|interest| {
            id.is_some_and(|id| interest.0.binary_search(&id.get()).is_ok())
        });
        connected && sensor.schedule.is_due(time.sim_time)
    });
    for (entity, _, mut sensor) in &mut sensors {
        let body = identities
            .get(sensor.link)
            .expect("scene owns IMU link identity");
        let (pose, body_velocity) = bodies.get(body).expect("scene owns IMU link state");
        let velocity = DVec3::from_array(body_velocity.linear);
        let acceleration = (velocity - sensor.previous_velocity) / time.dt.as_secs_f64();
        sensor.previous_velocity = velocity;
        if !needed || !sensor.active {
            continue;
        }
        match sensor.schedule.take_sample(time.sim_time, false) {
            Ok(true) => {}
            Ok(false) => continue,
            Err(source) => {
                fault.report(SensorScheduleFault { entity, source });
                return;
            }
        }
        let rotation = DQuat::from_array(pose.rotation) * sensor.rotation;
        let mut reading = gz_sensors::imu(ImuInput {
            world_orientation: rotation.to_array(),
            reference_orientation: sensor.reference.to_array(),
            acceleration_sensor: (rotation.inverse() * acceleration).to_array(),
            angular_velocity_sensor: (rotation.inverse()
                * DVec3::from_array(body_velocity.angular))
            .to_array(),
            gravity_world: gravity.0,
        });
        if let Ok(reading) = &mut reading
            && let Some(noise) = &mut sensor.noise
            && let Err(source) = noise.apply(reading, time.sim_time)
        {
            fault.report(SensorNoiseFault { entity, source });
            return;
        }
        commands.entity(entity).insert(ImuSample {
            time: time.sim_time,
            epoch: time.epoch,
            reading,
        });
    }
}

fn reset_imus(mut sensors: Query<(Entity, &mut Imu)>, mut commands: Commands) {
    for (entity, mut sensor) in &mut sensors {
        sensor.previous_velocity = DVec3::ZERO;
        sensor.schedule.reset();
        if let Some(noise) = &mut sensor.noise {
            noise.reset();
        }
        commands.entity(entity).remove::<ImuSample>();
    }
}

#[cfg(test)]
#[path = "../tests/private/observations.rs"]
mod observation_tests;

#[cfg(test)]
mod loaded_offset_com_ownership_tests {
    use super::*;
    use gz_sim_core::{entity_by_id, next_entity_id};

    #[test]
    fn loaded_translated_compound_requires_exact_original_optional_com_and_preserves_pending_repair()
     {
        let xml = "<sdf version='1.12'><world name='w'><gravity>0 0 0</gravity><physics name='p' type='ode'><max_step_size>0.001</max_step_size></physics><model name='body'><pose>0 0 10 0 0 0</pose><link name='link'><inertial><pose>0.25 -0.125 0.5 0 0 0</pose><mass>2</mass><inertia><ixx>2</ixx><iyy>2</iyy><izz>2</izz></inertia></inertial><collision name='a'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision><collision name='b'><pose>4 0 0 0 0 0</pose><geometry><box><size>1 1 1</size></box></geometry></collision><visual name='v'><geometry><box><size>1 1 1</size></box></geometry></visual></link></model></world></sdf>";
        let load = || {
            let mut sim = load_world_with_sdf_step(
                xml,
                "loaded-stamp",
                "w",
                &sdformat::NoResources,
                PhysicsEngine::Rapier,
            )
            .unwrap();
            sim.initialize_schedules().unwrap();
            sim
        };
        let mut sim = load();
        let mut healthy = load();
        let sdf = sdformat::load_str(xml, "loaded-stamp", &sdformat::NoResources).unwrap();
        let model = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "w::body"))
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        let link = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "w::body::link"))
            .unwrap()
            .id();
        let link_id = sim.world().get::<EntityId>(link).unwrap().get();
        let body = sim.world().get::<BodyHandle>(link).unwrap().id();
        let original = *sim.world().get::<LinkCenterOfMass>(link).unwrap();
        assert!(initial::matches_compound_world_edit(sim.world(), model));
        let request = model_state(&sim, model).unwrap();
        for target in [&mut sim, &mut healthy] {
            queue_link_world_wrench(target, link_id, [2., 0., 0.], [0.; 3]).unwrap();
        }
        let before = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(body)
            .unwrap();
        let next = next_entity_id(sim.world()).unwrap();
        let entities = sim.world().iter_entities().count();
        let time = (sim.epoch(), sim.elapsed());
        for fault in 0..3 {
            if fault == 0 {
                sim.world_mut()
                    .entity_mut(link)
                    .remove::<LinkCenterOfMass>();
            } else {
                let mut changed = original;
                if fault == 1 {
                    changed.0 = [0.; 3];
                } else {
                    changed.0[0] += 1e-13;
                }
                sim.world_mut().entity_mut(link).insert(changed);
            }
            assert!(!initial::matches_compound_world_edit(sim.world(), model));
            assert!(matches!(
                model_state(&sim, model),
                Err(WorldEditError::UnsupportedModel)
            ));
            assert!(matches!(
                set_model_state(&mut sim, model, request),
                Err(WorldEditError::UnsupportedModel)
            ));
            assert!(matches!(
                prepare_model_template(&sim, &sdf, &sdf.worlds[0].models[0]),
                Err(WorldEditError::UnsupportedModel)
            ));
            assert_eq!(
                sim.world()
                    .resource::<PhysicsBackend>()
                    .state(body)
                    .unwrap(),
                before
            );
            assert_eq!(next_entity_id(sim.world()).unwrap(), next);
            assert_eq!(sim.world().iter_entities().count(), entities);
            assert_eq!((sim.epoch(), sim.elapsed()), time);
            assert_eq!(entity_by_id(sim.world(), link_id), Some(link));
            sim.world_mut().entity_mut(link).insert(original);
            assert!(initial::matches_compound_world_edit(sim.world(), model));
        }
        // These were read-only preflight refusals: no bad tick and no fault-resource clearing.
        assert!(!sim.is_faulted());
        sim.step_exact(1).unwrap();
        healthy.step_exact(1).unwrap();
        assert_eq!(
            sim.world().resource::<PhysicsBackend>().state(body),
            healthy.world().resource::<PhysicsBackend>().state(body)
        );
        assert!(
            (sim.world()
                .resource::<PhysicsBackend>()
                .state(body)
                .unwrap()
                .velocity[0]
                - 0.001)
                .abs()
                < 1e-11
        );
    }
}
