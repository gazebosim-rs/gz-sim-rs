// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Atomic construction of a supported SDF world and its Bevy simulation systems.

mod apply_link_wrench;
// Callers pass this crate's resolver and DOM types without pinning sdformat themselves.
pub use sdformat;
pub mod articulated_contact;
mod articulation;
pub mod contact_promotion;
mod contact_promotion_sdf;
mod continuous_collision;
pub mod damped_sole;
pub mod deformable;
pub mod fidelity_zone;
mod flat_publication;
mod free_rotation;
mod grasp_fleet_sdf;
pub mod grasp_guard;
mod mounted_guide;
pub mod sole_episodes;
pub mod support_loss_promotion;
pub use articulation::{
    ArticulationTier, FidelityError, articulation_root_pose, begin_model_free_coast,
    model_fidelity, set_model_fidelity, validate_model_demotion,
};
mod faults;
pub use faults::{
    FaultError, SensorFault, drive_stalled, sensor_fault, set_drive_stalled, set_sensor_fault,
};
mod force_torque;
pub use force_torque::{
    ForceTorquePublication, ForceTorqueSample, clear_force_torque_interest,
    set_force_torque_interest,
};
mod contact_sensor;
pub use contact_sensor::{
    ContactIdentity, ContactPublication, ContactReading, ContactSample, MAX_CONTACT_POINTS,
    clear_contact_interest, set_contact_interest,
};
mod contact_material;
mod joint_controller;
pub mod joint_posture;
mod joint_state_publisher;
mod linear_battery;
pub use linear_battery::{
    BatteryError, BatteryReading, BatteryStatus, battery_state, set_battery_charge,
    set_battery_draining, set_battery_power_load, set_battery_recharging,
};
mod motion_columns;
mod occupancy_map;
mod odometry_publisher;
mod pose_publisher;
mod prescribed_motion;
pub mod primary_contact;
pub mod receiving_support;
mod scheduled_link_force;
pub use apply_link_wrench::{
    APPLY_LINK_WRENCH_CAPACITY, ApplyLinkWrenchConfiguration, ApplyLinkWrenchError,
    ApplyLinkWrenchMode, apply_link_wrench_active, clear_apply_link_wrench,
    discard_apply_link_wrenches, drop_persistent_link_wrenches, pending_link_wrench_clears,
    queue_apply_link_wrench,
};
pub use joint_controller::{
    JointControllerCommandError, JointControllerConfiguration, JointControllerMode,
    MAX_CONTROLLER_INPUTS, MAX_CONTROLLER_OWNERS, MAX_MODEL_CONTROLLERS,
    held_joint_controller_target, joint_controller_binding_matches,
    joint_controller_binding_matches_configuration, set_joint_controller_command,
    set_joint_position_drives_enabled, set_joint_position_response_period,
};
pub use joint_state_publisher::{
    JointStateJointPublication, JointStateKind, JointStatePublication, JointStateSample,
    JointStateValue,
};
pub use motion_columns::MotionColumns;
pub use occupancy_map::{MAX_MAP_CELLS, MapSlice, OccupancyMap, OccupancyMapError, occupancy_map};
pub use odometry_publisher::{
    GroundTruthOdometryDimensions, GroundTruthOdometryError, GroundTruthOdometryNoise,
    GroundTruthOdometryOffsets, GroundTruthOdometryPublication, GroundTruthOdometrySample,
    GroundTruthOdometryScheduleFault, MAX_ODOMETRY_PUBLISHERS,
};
pub use pose_publisher::{
    PoseFramePublication, PoseFrameValue, PosePublication, PoseSample, StaticPosePublication,
    StaticPoseSample,
};
mod diff_drive;
pub use diff_drive::{
    DiffDriveCommandError, DiffDriveConfiguration, DiffDriveSample, MAX_DIFF_DRIVES,
    diff_drive_binding_matches, diff_drive_binding_matches_configuration, set_diff_drive_command,
};
mod joint_forces;
mod plugin_claims;
mod producer_guard;
mod world_systems;
pub use joint_forces::JointForceConfiguration;
pub use plugin_claims::{
    ClaimedPlugin, ClaimedPlugins, PluginClaims, PluginScope, ReservedPluginName,
};

mod joints;
mod local_replay;
mod noise;
mod urdf;
mod visual_rays;
pub use joints::{
    BallJointSample, JointDefinition, JointHandle, JointSample, UniversalJointSample,
};
pub use local_replay::{load_local_replay_world, load_local_replay_world_with_runtime};
pub use urdf::{load_urdf_world, load_urdf_world_with_runtime};

mod inputs;
pub use inputs::{
    InputError, JointForceCommand, joint_gravity_load, locked_subtree_inertia,
    pending_free_link_wrench, pending_link_world_wrench, queue_ball_joint_drive,
    queue_ball_joint_effort, queue_joint_effort, queue_link_force_at_point,
    queue_link_world_velocity, queue_link_world_wrench, queue_universal_joint_effort,
    set_joint_force, subtree_momentum_about,
};

mod schedule;
use schedule::{SampleSchedule, ScheduleError};
pub use schedule::{SampleSchedule as SensorSchedule, ScheduleError as SensorScheduleError};

mod rates;
pub use rates::{ImuRateError, ImuRateInfo, RateChange, imu_rate, set_imu_rate};

mod activation;
mod actor_script;
pub use activation::{ImuActivationError, imu_active, set_imu_active};
pub use actor_script::{
    ActorError, ActorScript, Waypoint, actor_waypoint, clear_actor_script, set_actor_script,
};

mod tpe;
pub use tpe::PhysicsEngine;

mod lifecycle;
pub use lifecycle::{RemoveError, remove_model};
mod mobile_base;
pub use mobile_base::{BaseCommand, BaseError, base_command, command_base, release_base};
mod payload_carry;
mod weld;
mod world_edit;
pub use payload_carry::{CarryError, attach_payload, detach_payload, payload_carrier};
pub use weld::{WeldError, links_welded, release_weld, touching_links, weld_links};
pub use world_edit::{
    ModelState, WorldEditError, admit_model_removal, model_state, model_visual_pose,
    set_model_state,
};
mod state_log;
pub use state_log::{StateDifference, first_state_difference, state_hash, write_state};
mod world_create;
mod world_spawn;
pub use world_create::{CreateError, ModelSource, create_model};
pub use world_spawn::{ModelTemplate, prepare_model_template, spawn_model_template};
mod imu_lifecycle;
mod imu_reference;
mod lidar;
pub use gz_sensors::lidar::MAX_PLANAR_BEAMS;
pub use lidar::{
    LidarPublication, LidarSample, MAX_PLANAR_LIDARS, clear_lidar_interest, set_lidar_interest,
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
#[cfg(feature = "gpu-batch")]
pub mod gpu_scene;
mod initial;
mod joint_force_lifecycle;
mod joint_lifecycle;
pub use initial::{
    InitialDiffDriveIdentity, InitialJointControllerIdentity, PendingResetRemoval, SceneResetError,
    SceneResetInfo, initial_air_pressure_publications,
    initial_air_pressure_publications_with_identity, initial_air_speed_publications,
    initial_air_speed_publications_with_identity, initial_altimeter_publications,
    initial_altimeter_publications_with_identity, initial_apply_link_wrench_configuration,
    initial_contact_publications, initial_contact_publications_with_identity,
    initial_diff_drive_configurations, initial_diff_drive_configurations_with_identity,
    initial_force_torque_publications, initial_force_torque_publications_with_identity,
    initial_ground_truth_odometry_publications,
    initial_ground_truth_odometry_publications_with_identity, initial_imu_publications,
    initial_joint_controller_configurations, initial_joint_controller_configurations_with_identity,
    initial_joint_force_configurations, initial_joint_state_publications,
    initial_joint_state_publications_with_identity, initial_lidar_publications,
    initial_lidar_publications_with_identity, initial_logical_camera_identities,
    initial_logical_camera_publications, initial_magnetometer_publications,
    initial_magnetometer_publications_with_identity, initial_pose_publications,
    initial_pose_publications_with_identity, reset_loaded_world,
};

use bevy_ecs::prelude::*;
use glam::{DQuat, DVec3};
use gz_physics::{
    BodyId, BodySpec, CollisionPart, Inertia, MeshBodySpec, PartGeometry, PhysicsBackend,
    PhysicsError, PhysicsReset, PlaneSpec, RotationSpec, Shape,
};
use gz_physics_multifidelity::{IsotropicFriction, MaterialLinkMotion, MultiFidelityBackend};
use gz_physics_rapier::RapierBackend;
use gz_sensors::{ImuInput, ImuReading, InvalidImuInput};
use gz_sim_core::{
    EntityId, EntityLookup, IdentityError, Phase, Simulation, StepError, StepFault, UpdateInfo,
    assign_id,
};
use sdformat::{Geometry, Model, ResourceResolver, Sdf, Transform};
use std::{
    collections::{BTreeMap, btree_map::Entry},
    sync::Arc,
    time::Duration,
};

// Semantic frame composition introduces rounding even for coincident frames.
const POSE_TOLERANCE: f64 = 1e-12;

fn centered(translation: [f64; 3]) -> bool {
    translation.into_iter().all(|v| v.abs() <= POSE_TOLERANCE)
}

fn identity(pose: impl Into<WorldPose>) -> bool {
    let pose = pose.into();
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

/// The real-time factor a loaded world's physics profile declares, or 1 without one.
pub fn declared_real_time_factor(sim: &Simulation) -> f64 {
    sim.world()
        .get_resource::<WorldPhysics>()
        .and_then(WorldPhysics::selected)
        .map_or(1.0, |physics| physics.real_time_factor)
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

/// The `<scene>` of the loaded world, or its defaults.
#[derive(Resource, Debug, Clone)]
pub struct WorldScene(pub sdformat::Scene);

/// The shape a collision declares, shared with the reset blueprint. Editing it
/// does not reconfigure the installed backend. One that can touch nothing has none.
#[derive(Component, Debug, Clone)]
pub struct CollisionGeometry(pub Arc<Geometry>);

/// Parsed visual geometry, shared with the reset blueprint; not a collision shape.
/// Editing this metadata does not reconfigure physics or load rendering assets.
#[derive(Component, Debug, Clone)]
pub struct VisualGeometry(pub Arc<Geometry>);

/// Complete parsed camera sensor metadata, shared with the reset blueprint.
/// This component does not activate sampling, rendering, or publication.
#[derive(Component, Debug, Clone)]
pub struct CameraSensor(pub Arc<sdformat::Sensor>);

/// Recognized bare Sensors intent, of the world or a model. Metadata alone installs no callbacks,
/// rendering resources or workers; an explicit camera application consumes it.
#[derive(Component, Clone, Copy, Debug)]
#[component(immutable)]
pub struct RenderingSensorsConfiguration;

/// User visibility bits supported by bounded RGB/depth snapshots, including the
/// original all-visible default. Backend-reserved high bits remain unsupported.
pub fn supports_camera_visibility_bits(value: u32) -> bool {
    value == u32::MAX || value & !0x0FFF_FFFF == 0
}

/// Whether an RGB, depth or RGBD camera can be rendered.
/// This admits metadata only and does not schedule or publish sensor samples.
pub fn supports_camera_sensor(sensor: &sdformat::Sensor) -> bool {
    let Some(camera) = sensor.camera() else {
        return false;
    };
    matches!(
        sensor.effective_type(),
        Some(
            sdformat::SensorType::Camera
                | sdformat::SensorType::DepthCamera
                | sdformat::SensorType::RgbdCamera
        )
    ) && !sensor.visualize
        && !sensor.enable_metrics
        && sensor.plugins.is_empty()
        && sensor.extensions.is_empty()
        && gz_sensors::supports_image_size(camera.image_width, camera.image_height)
        && camera.pixel_format == sdformat::CameraPixelFormat::RgbInt8
        && camera.anti_aliasing == 4
        && !camera.triggered
        && !camera.save_frames
        && has_no_noise(&camera.image_noise)
        && camera.distortion == sdformat::CameraDistortion::default()
        && camera.pose == sdformat::Pose::default()
        && supports_camera_visibility_bits(camera.visibility_mask)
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

/// Images take only the mean and deviation of Gaussian noise, as upstream.
fn has_no_noise(noise: &sdformat::Noise) -> bool {
    match noise.kind {
        sdformat::NoiseKind::Gaussian => noise.mean == 0.0 && noise.stddev == 0.0,
        _ => *noise == sdformat::Noise::default(),
    }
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
    /// Compose this parent-to-world pose with a child-to-parent pose.
    ///
    /// Rotations use XYZW quaternion order. Inputs must contain finite,
    /// representable translations and unit rotations, as admitted scene poses do.
    /// This arithmetic helper does not validate or repair arbitrary input poses.
    pub fn compose(self, child: Self) -> Self {
        // Translating model, link and visual frames are common in large fleets.
        // Their composed translation requires no quaternion arithmetic.
        if self.rotation == [0., 0., 0., 1.] && child.rotation == [0., 0., 0., 1.] {
            return Self {
                translation: (DVec3::from_array(self.translation)
                    + DVec3::from_array(child.translation))
                .to_array(),
                rotation: [0., 0., 0., 1.],
            };
        }
        let rotation = DQuat::from_array(self.rotation);
        let child_rotation = DQuat::from_array(child.rotation);
        let mut composed = rotation * child_rotation;
        // Two valid near-unit rotations can yield an out-of-budget derived
        // frame, e.g. relative link motion on resuming an older native cut.
        // Preserve exact native body observations and ordinary products.
        if (composed.to_array().iter().map(|v| v * v).sum::<f64>() - 1.).abs() > 1e-12
            && (rotation.length_squared() - 1.).abs() <= 1e-12
            && (child_rotation.length_squared() - 1.).abs() <= 1e-12
        {
            composed = composed.normalize();
        }
        Self {
            translation: (DVec3::from_array(self.translation)
                + rotation * DVec3::from_array(child.translation))
            .to_array(),
            rotation: composed.to_array(),
        }
    }

    /// Return the reverse rigid transform using the rotation's conjugate.
    ///
    /// Requires a finite, representable translation and a unit XYZW rotation.
    /// This does not compute an inverse for a scaled or invalid quaternion.
    pub fn inverse(self) -> Self {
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
    initial_velocity: DVec3,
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

/// What a mesh's hull or surface depends on: its document, URI, scale, submesh and whether that is
/// centered, and whether it asks for a decomposition.
type MeshKey = (String, String, [u64; 3], String, bool, bool);

fn mesh_key(mesh: &sdformat::Mesh) -> MeshKey {
    (
        mesh.source.uri.clone(),
        mesh.uri.clone(),
        mesh.scale.map(f64::to_bits),
        mesh.submesh.clone(),
        mesh.center_submesh,
        mesh.optimization == sdformat::MeshOptimization::ConvexDecomposition,
    )
}

struct SceneContext<'a> {
    gpu_tool_scene: bool,
    sole_observers: bool,
    contact_compounds: bool,
    convex_hulls: bool,
    /// The vertices of meshes by file and scale.
    hull_points: BTreeMap<MeshKey, Arc<[[f64; 3]]>>,
    world: &'a str,
    engine: PhysicsEngine,
    spherical_coordinates: Option<sdformat::SphericalCoordinates>,
    links: BTreeMap<String, u64>,
    visuals: Vec<Entity>,
    cameras: Vec<Entity>,
    named_imu_streams: bool,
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
#[non_exhaustive]
pub enum LoadError {
    #[error("translation trajectory for {entity}: {reason}")]
    TranslationPath { entity: String, reason: String },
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
    /// Only a world with a `gpu_lidar` reads the meshes of its visuals.
    #[error("{entity}: mesh visual that a gpu_lidar sees: {source}")]
    VisualMesh {
        entity: String,
        source: gz_assets::mesh::MeshError,
    },
    #[error("{entity}: joint posture configuration: {reason}")]
    JointPosture { entity: String, reason: String },
    #[error("scheduled link force on {entity}: {reason}")]
    ScheduledLinkForce { entity: String, reason: String },
    #[error("{entity}: contact promotion configuration: {reason}")]
    ContactPromotion { entity: String, reason: String },
    #[error("{entity}: primary contact refinement configuration: {reason}")]
    PrimaryContactRefinement { entity: String, reason: String },
    #[error("{world}: damped sole configuration: {reason}")]
    DampedSole { world: String, reason: String },
    #[error("{world}: deformable configuration: {reason}")]
    Deformable { world: String, reason: String },
    #[cfg(feature = "gpu-batch")]
    #[error("{entity}: GPU batch configuration: {reason}")]
    GpuScene { entity: String, reason: String },
    #[cfg(feature = "gpu-batch")]
    #[error(transparent)]
    Gpu(#[from] gz_physics_gpu::GpuError),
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
    load_world_seeded(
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
    load_world_seeded(xml, source, world_name, None, resolver, engine, [0; 32])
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
    load_world_configured(
        xml,
        source,
        world_name,
        resolver,
        WorldLoadOptions {
            step,
            engine,
            noise_seed: seed,
            gpu_worker: None,
        },
    )
}

/// Runtime settings supplied by the application. SDF cannot select an executable.
#[derive(Clone, Copy, Debug, Default)]
pub struct WorldLoadOptions<'a> {
    pub engine: PhysicsEngine,
    /// An omitted override uses the first SDF physics profile.
    pub step: Option<Duration>,
    pub noise_seed: [u8; 32],
    /// Trusted resident GPU process. Defaults to the sibling `gz_pair_worker` executable.
    pub gpu_worker: Option<&'a std::path::Path>,
}

/// Loads the complete SDF scene and initializes its selected backend before returning.
pub fn load_world_configured(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
) -> Result<Simulation, LoadError> {
    load_world_on_adapter(xml, source, world_name, resolver, options, None)
}
/// Load the same SDF world with an explicitly selected hardware adapter for GPU batches.
/// CPU engines reject any GPU selector.
pub fn load_world_on_adapter(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
    gpu_adapter: Option<&str>,
) -> Result<Simulation, LoadError> {
    load_world_with_runtime(
        xml,
        source,
        world_name,
        resolver,
        options,
        WorldRuntimeOptions {
            gpu_adapter,
            ..Default::default()
        },
    )
}

/// Application-selected execution policies. Omitted policies retain the engine defaults.
#[derive(Clone, Copy, Debug, Default)]
pub struct WorldRuntimeOptions<'a> {
    /// Publish native link, model and relative poses together in local flat fleets.
    pub fused_fleet_publication: bool,
    /// Select one Coulomb constraint per rigid contact point in local Rapier or local multi-fidelity.
    pub rapier_per_point_friction: bool,
    /// Resolve cold, fully supported free cylinder cap impacts with a centered native row.
    pub rapier_axial_cap_impact: bool,
    /// Use the 120 Hz fixed-body contact response in local multi-fidelity physics.
    pub stiff_static_contacts: bool,
    /// Apply the SDFormat friction coefficient when an inline collision omits its surface.
    pub sdf_default_friction: bool,
    /// Collide with the convex hull of each mesh of a moving link in local multi-fidelity,
    /// as if it stated `optimization="convex_hull"`. Such a mesh is refused otherwise.
    pub convex_hulls: bool,
    /// Optional explicit adapter for GPU batches.
    pub gpu_adapter: Option<&'a str>,
    /// Where to find meshes with a `model://` or `package://` URI. The resolver finds only
    /// included models.
    pub mesh_resources: Option<&'a gz_assets::LocalResources>,
    /// SDF plugins the application implements; they load instead of failing admission.
    pub plugin_claims: Option<&'a PluginClaims>,
}

/// Load an SDF scene with application-selected execution policies.
pub fn load_world_with_runtime(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
    runtime: WorldRuntimeOptions<'_>,
) -> Result<Simulation, LoadError> {
    load_world_at_clock(xml, source, world_name, resolver, options, runtime, None)
}

fn load_world_at_clock(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
    runtime: WorldRuntimeOptions<'_>,
    clock: Option<(UpdateInfo, bool)>,
) -> Result<Simulation, LoadError> {
    load_world_with_automatic_owner(
        xml, source, world_name, resolver, options, runtime, clock, false,
    )
}
#[allow(clippy::too_many_arguments)]
fn load_world_with_automatic_owner(
    xml: &str,
    source: &str,
    world_name: &str,
    resolver: &dyn ResourceResolver,
    options: WorldLoadOptions<'_>,
    runtime: WorldRuntimeOptions<'_>,
    clock: Option<(UpdateInfo, bool)>,
    named_imu_streams: bool,
) -> Result<Simulation, LoadError> {
    require(
        !runtime.sdf_default_friction || options.engine == PhysicsEngine::MultiFidelity,
        world_name,
        "SDF default friction requires local multi-fidelity physics",
    )?;
    require(
        !runtime.stiff_static_contacts || options.engine == PhysicsEngine::MultiFidelity,
        world_name,
        "stiff static contacts require local multi-fidelity physics",
    )?;
    require(
        !runtime.convex_hulls || options.engine == PhysicsEngine::MultiFidelity,
        world_name,
        "convex hulls require local multi-fidelity physics",
    )?;
    require(
        !runtime.rapier_axial_cap_impact
            || matches!(
                options.engine,
                PhysicsEngine::Rapier | PhysicsEngine::MultiFidelity
            ),
        world_name,
        "axial-cap impacts require local Rapier or multi-fidelity physics",
    )?;
    require(
        !runtime.rapier_per_point_friction || options.engine.supports_per_point_friction(),
        world_name,
        "per-point Coulomb friction requires local Rapier or local multi-fidelity",
    )?;
    let sdf = sdformat::load_str(xml, source, resolver)?;
    let (sim, _) = load_parsed_world(sdf, world_name, options, runtime, clock, named_imu_streams)?;
    Ok(sim)
}

/// Returns the document too. The options must be ones that the callers admit.
fn load_parsed_world(
    mut sdf: Sdf,
    world_name: &str,
    options: WorldLoadOptions<'_>,
    runtime: WorldRuntimeOptions<'_>,
    clock: Option<(UpdateInfo, bool)>,
    named_imu_streams: bool,
) -> Result<(Simulation, Sdf), LoadError> {
    let gpu_adapter = runtime.gpu_adapter;
    let WorldLoadOptions {
        step: step_override,
        engine,
        noise_seed,
        gpu_worker,
    } = options;
    require(
        gpu_worker.is_none() || engine == PhysicsEngine::GpuBatch,
        world_name,
        "explicit physics worker requires a resident GPU world",
    )?;
    require(
        gpu_adapter.is_none() || engine == PhysicsEngine::GpuBatch,
        world_name,
        "GPU adapter requires the gpu-batch engine",
    )?;
    #[cfg(not(feature = "gpu-batch"))]
    require(
        engine != PhysicsEngine::GpuBatch,
        world_name,
        "gpu-batch engine requires the gpu-batch Cargo feature",
    )?;
    sdf.validate_non_frame_poses()?;
    let world_index = sdf
        .worlds
        .iter()
        .position(|world| world.name == world_name)
        .ok_or_else(|| LoadError::MissingWorld(world_name.into()))?;
    joints::forget_inert_metadata(&mut sdf.worlds[world_index].models);
    if let Some(resources) = runtime.mesh_resources {
        resources.locate_meshes(&mut sdf.worlds[world_index].models);
    }
    let claimed_plugins = runtime
        .plugin_claims
        .map(|claims| plugin_claims::take(&mut sdf.worlds[world_index], claims));
    world_systems::lift_sensors(&mut sdf.worlds[world_index]);
    let world = &sdf.worlds[world_index];
    if named_imu_streams {
        local_replay::validate(world)?;
    }
    require(
        engine == PhysicsEngine::GpuBatch
            || !world.plugins.iter().any(|p| {
                p.name == "gz::sim::systems::GpuBatch" || p.filename == "gz-sim-gpu-batch-system"
            }),
        world_name,
        "GpuBatch plugin requires the gpu-batch engine",
    )?;
    let magnetic_consumer = magnetometer::preflight(&sdf, world, engine)?;
    let air_speed_consumer = air_speed::preflight(&sdf, world, engine)?;
    logical_camera::preflight(&sdf, world, engine)?;
    let contact_compounds = contact_sensor::preflight(&sdf, world, engine)?;
    let force_torque_consumer = force_torque::preflight(&sdf, world, engine)?;
    producer_guard::validate_for_engine(
        world,
        magnetic_consumer,
        air_speed_consumer,
        engine == PhysicsEngine::MultiFidelity,
        force_torque_consumer,
    )?;
    let contact_policy = contact_promotion_sdf::parse(world, engine)?;
    let primary_contact_plan = primary_contact::sdf::parse(&sdf, world, engine)?;
    if named_imu_streams {
        require(
            primary_contact_plan
                .as_ref()
                .is_none_or(primary_contact::sdf::Plan::incoming_faces_only),
            world_name,
            "local-cpu-v1 supports incoming-face and screw-stop contact refinement",
        )?;
    }
    let sole_plan = damped_sole::parse(&sdf, world, engine)?;
    let joint_postures = joint_posture::parse(&sdf, world, engine)?;
    let force_schedule = scheduled_link_force::parse(world, engine)?;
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
            // Preserve a step authored as an exact integral nanosecond. Its
            // correctly rounded seconds can multiply back to 59.99999999999999
            // for 60 ns. Keep truncation for representable fractional inputs.
            let integral = nanoseconds.round();
            let clock_ns = if profile.max_step_size == integral / 1_000_000_000.0 {
                integral
            } else {
                nanoseconds
            };
            Duration::from_nanos(clock_ns as u64)
        }
    };
    #[cfg(feature = "gpu-batch")]
    let gpu_plan = if engine == PhysicsEngine::GpuBatch {
        let plan = gpu_scene::LoadedPlan::load(&sdf, world, step, gpu_adapter)?;
        require(
            gpu_worker.is_none() || plan.uses_processes(),
            world_name,
            "explicit GPU worker requires resident_block workers",
        )?;
        Some(plan)
    } else {
        None
    };
    let mut sim = match clock {
        Some((info, paused)) => Simulation::from_committed_clock(step, info, paused)?,
        None => Simulation::new(step)?,
    };
    if let Some(claimed) = claimed_plugins {
        sim.world_mut().insert_resource(claimed);
    }
    if runtime.sdf_default_friction {
        sim.world_mut().insert_resource(SdfDefaultFriction);
    }
    sim.world_mut().insert_resource(WorldPhysics {
        profiles: world.physics.clone(),
        step_override,
    });
    let mut backend = match engine {
        PhysicsEngine::Rapier => Some(
            if runtime.rapier_per_point_friction {
                RapierBackend::new_per_point_coulomb(world.gravity)?
            } else {
                RapierBackend::new(world.gravity)?
            }
            .into(),
        ),
        PhysicsEngine::Tpe | PhysicsEngine::GpuBatch => None,
        PhysicsEngine::MultiFidelity => {
            let mut local = if runtime.rapier_per_point_friction {
                MultiFidelityBackend::new_per_point_coulomb(world.gravity)?
            } else {
                MultiFidelityBackend::new(world.gravity)?
            };
            if runtime.stiff_static_contacts {
                local.use_stiff_static_contacts();
            }
            Some(local.into())
        }
    };
    if runtime.rapier_axial_cap_impact
        && let Some(native) = backend.as_mut()
    {
        let native: &mut PhysicsBackend = native;
        if let Some(r) = native.downcast_mut::<RapierBackend>() {
            r.set_axial_cap_impact(true);
        }
        if let Some(r) = native.downcast_mut::<MultiFidelityBackend>() {
            r.set_axial_cap_impact(true);
        }
    }
    #[cfg(feature = "gpu-batch")]
    let gpu_tool_scene = matches!(
        gpu_plan,
        Some(gpu_scene::LoadedPlan::Tool(_) | gpu_scene::LoadedPlan::Gripper(_))
    );
    #[cfg(not(feature = "gpu-batch"))]
    let gpu_tool_scene = false;
    let mut context = SceneContext {
        gpu_tool_scene,
        sole_observers: sole_plan.is_some(),
        contact_compounds,
        convex_hulls: runtime.convex_hulls,
        hull_points: BTreeMap::new(),
        world: world_name,
        engine,
        spherical_coordinates: world.spherical_coordinates.clone(),
        links: BTreeMap::new(),
        visuals: Vec::new(),
        cameras: Vec::new(),
        named_imu_streams,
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
    let dense_local_fleet =
        engine == PhysicsEngine::MultiFidelity && world.models.len() >= PARALLEL_POSE_ROWS;
    for model in &world.models {
        build_model(&sdf, model, &mut context, &parent, &mut sim, &mut backend)?;
    }
    if world.models.len() == 2
        && articulation::moving_contact_profile(world)
        && let Some(native) = backend
            .as_mut()
            .and_then(|b| b.downcast_mut::<MultiFidelityBackend>())
    {
        for body in sim
            .world()
            .iter_entities()
            .filter_map(|e| e.get::<BodyHandle>())
        {
            native.configure_moving_body(body.id())?;
        }
    }
    continuous_collision::install(&sim, world, &context.links, backend.as_mut())?;
    mounted_guide::install(
        &sim,
        world,
        backend
            .as_mut()
            .filter(|_| engine == PhysicsEngine::MultiFidelity),
    )?;
    free_rotation::install(&sim, world, &context.links, backend.as_mut())?;
    deformable::install(&mut sim, world, &context.links, backend.as_ref())?;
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
    sim.world_mut()
        .insert_resource(WorldScene(world.scene.clone()));
    #[cfg(feature = "gpu-batch")]
    if let Some(plan) = gpu_plan {
        gpu_scene::install_loaded(&mut sim, plan, &context.links, gpu_worker)?;
        if gpu_tool_scene {
            for model in &world.models {
                if let Some(plan) = joint_state_publisher::parse(model)? {
                    let member = context.links[&model.links[0].scoped_name];
                    let entity =
                        gz_sim_core::entity_by_id(sim.world(), member).expect("loaded GPU link");
                    let model_entity = sim
                        .world()
                        .get::<ChildOf>(entity)
                        .expect("loaded GPU model")
                        .parent();
                    let engine = if gpu_scene::parallel_gripper::registered(sim.world()) {
                        "gpu-gripper"
                    } else {
                        "gpu-planar"
                    };
                    plan.validate(model, &sim, Some(engine), (true, model.is_static))?;
                    joint_state_publisher::build(&sdf, &mut sim, model, model_entity, None, &plan)?;
                }
            }
        }
    }
    let mut visuals = context.visuals.into_iter();
    retain_visual_geometry(
        &mut sdf.worlds[world_index].models,
        &mut visuals,
        sim.world_mut(),
    );
    debug_assert!(visuals.next().is_none());
    if lidar::sees_visuals(sim.world()) {
        visual_rays::prepare(&mut sim)?;
    }
    let mut cameras = context.cameras.into_iter();
    retain_camera_sensors(
        &mut sdf.worlds[world_index].models,
        &mut cameras,
        sim.world_mut(),
    );
    debug_assert!(cameras.next().is_none());
    inputs::install(&mut sim);
    let fused_fleet = runtime.fused_fleet_publication
        && engine == PhysicsEngine::MultiFidelity
        && !deformable::installed(sim.world())
        && backend.is_some();
    match backend {
        Some(backend) => {
            if let Some(plan) = sole_plan {
                if deformable::installed(sim.world()) || primary_contact_plan.is_some() {
                    return Err(damped_sole::invalid(
                        world_name,
                        "requires exclusive local PhysicsStep ownership",
                    ));
                }
                damped_sole::install(&mut sim, backend, &context.links, plan)?;
            } else if let Some(plan) = primary_contact_plan {
                if deformable::installed(sim.world()) {
                    return Err(primary_contact::invalid(
                        world_name,
                        "requires the local rigid PhysicsStep owner; remove managed workers or deformable coupling",
                    ));
                }
                primary_contact::install(&mut sim, backend, plan)?;
            } else if deformable::exchange::enabled(sim.world()) {
                gz_physics::install_with_step(&mut sim, backend, deformable::exchange::step)?;
            } else if deformable::automatic_impact(sim.world()) {
                gz_physics::install_with_step(
                    &mut sim,
                    backend,
                    deformable::articulated_impact::automatic::advance,
                )?;
            } else {
                gz_physics::install(&mut sim, backend)?;
            }
            if !fused_fleet {
                sim.add_systems(Phase::PhysicsCommit, sync_bodies.before(sync_models));
                sim.add_systems(
                    Phase::Reset,
                    sync_bodies.after(PhysicsReset).before(sync_models),
                );
            }
        }
        None if engine == PhysicsEngine::Tpe => tpe::install(&mut sim)?,
        None => {}
    }
    if fused_fleet {
        flat_publication::fused::install(&mut sim);
    } else if dense_local_fleet {
        flat_publication::install(&mut sim);
    } else {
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
    }
    imu_lifecycle::install(&mut sim);
    lidar::install(&mut sim);
    altimeter::install(&mut sim);
    air_pressure::install(&mut sim);
    air_speed::install(&mut sim);
    logical_camera::install(&mut sim);
    contact_sensor::install(&mut sim);
    force_torque::install(&mut sim);
    magnetometer::install(&mut sim);
    joint_lifecycle::install(&mut sim);
    joint_force_lifecycle::install(&mut sim);
    diff_drive::install(&mut sim);
    joint_controller::install(&mut sim);
    joint_state_publisher::install(&mut sim);
    pose_publisher::install(&mut sim);
    odometry_publisher::install(&mut sim);
    linear_battery::install(&mut sim);
    if let Some(plan) = wrench_plan {
        apply_link_wrench::build(plan, &mut sim, world_entity)?;
    }
    initial::capture(&mut sim);
    contact_promotion_sdf::install(&mut sim, contact_policy)?;
    joint_posture::install(&mut sim, joint_postures, &sdf, &sdf.worlds[world_index])?;
    scheduled_link_force::install(&mut sim, force_schedule)?;
    apply_link_wrench::install(&mut sim);
    Ok((sim, sdf))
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

/// An explicitly authored isotropic ODE friction law. Other friction models
/// and collision filtering need separate native mappings.
#[derive(Resource)]
struct SdfDefaultFriction;

/// Whether a surface states no bounce. Its threshold is the speed below which
/// a bounce is ignored, so with no bounce it says nothing.
fn bounceless(surface: &sdformat::Surface) -> bool {
    let bounce = surface.bounce.as_ref();
    bounce.is_none_or(|bounce| bounce.restitution_coefficient == 0.)
}

/// Whether a surface keeps the masks of an omitted `<contact>`.
fn default_masks(surface: &sdformat::Surface) -> bool {
    let default = sdformat::Contact::default().collide_bitmask;
    let contact = &surface.contact;
    contact.collide_bitmask == default
        && contact.category_bitmask.is_none_or(|mask| mask == default)
}

/// Whether a surface states nothing besides its ODE friction. Zero torsional
/// friction says what every engine already does, since none models it.
fn only_ode_friction(surface: &sdformat::Surface) -> bool {
    let law = &surface.friction;
    bounceless(surface)
        && default_masks(surface)
        && law.bullet.is_none()
        && law.torsional.as_ref().is_none_or(|t| t.coefficient == 0.)
}

/// Whether a collision states surface parameters an engine must honour. A
/// surface that only zeroes torsional friction loads as an omitted one.
fn explicit_surface(surface: &sdformat::Surface) -> bool {
    let law = &surface.friction;
    let zero_torsion_only =
        only_ode_friction(surface) && law.ode.source.is_none() && law.torsional.is_some();
    surface.source.is_some() && !zero_torsion_only
}

/// No mask bits, so the shape collides with no other.
fn touches_nothing(surface: &sdformat::Surface) -> bool {
    let contact = &surface.contact;
    contact.collide_bitmask == 0 && contact.category_bitmask.unwrap_or(0) == 0
}

fn surface_coefficient(surface: &sdformat::Surface, use_sdf_default: bool) -> Option<f64> {
    (explicit_surface(surface) || use_sdf_default).then_some(surface.friction.ode.mu)
}

fn local_isotropic_friction(surface: &sdformat::Surface) -> Option<IsotropicFriction> {
    let ode = &surface.friction.ode;
    (ode.source.is_some()
        && only_ode_friction(surface)
        && ode.mu == ode.mu2
        && ode.fdir1 == [0.; 3]
        && ode.slip1 == 0.
        && ode.slip2 == 0.)
        .then(|| IsotropicFriction::new(ode.mu).ok())
        .flatten()
}

/// The SDF surface is immutable construction data, including when a server
/// clones a previously loaded model after simulation has started.
fn spawn_surface_link(
    backend: &mut PhysicsBackend,
    spec: BodySpec,
    rotation: RotationSpec,
    inertia: Inertia,
    prescribed: bool,
    friction: Option<f64>,
) -> Result<BodyId, PhysicsError> {
    if let Some(mu) = friction
        && let Some(native) = backend.downcast_mut::<MultiFidelityBackend>()
    {
        let motion = if prescribed {
            MaterialLinkMotion::Prescribed
        } else {
            MaterialLinkMotion::Ordinary
        };
        return native.spawn_material_link(
            spec,
            rotation,
            Some(inertia),
            motion,
            IsotropicFriction::new(mu)?,
        );
    }
    if prescribed {
        backend.spawn_kinematic_link(spec, rotation, Some(inertia))
    } else {
        backend.spawn_link(spec, rotation, Some(inertia))
    }
}

/// As `<allow_auto_disable>false` asks.
fn keep_body_awake(backend: &mut PhysicsBackend, body: BodyId) -> Result<(), PhysicsError> {
    if let Some(native) = backend.downcast_mut::<MultiFidelityBackend>() {
        native.keep_body_awake(body)?;
    } else if let Some(native) = backend.downcast_mut::<RapierBackend>() {
        native.keep_body_awake(body)?;
    }
    Ok(())
}

fn build_model(
    sdf: &Sdf,
    model: &Model,
    context: &mut SceneContext<'_>,
    parent: &ParentModel,
    sim: &mut Simulation,
    backend: &mut Option<PhysicsBackend>,
) -> Result<(), LoadError> {
    if context.engine == PhysicsEngine::Tpe {
        require(
            model.models.is_empty(),
            &model.scoped_name,
            "TPE nested models",
        )?;
    }
    let materials = contact_material::parse(model, context.engine)?;
    let mut pad_stiffness = Vec::new();
    let top_level = sim.world().get::<EntityKind>(parent.entity) == Some(&EntityKind::World);
    let prescribed = prescribed_motion::parse(model, context.engine, top_level)?;
    // The DampedSole loader has admitted at most one moving tree. All other
    // registered panels and static observers are jointless.
    let coated_tree = context.sole_observers && !model.joints.is_empty();
    let initial_velocity =
        prescribed_motion::initial_velocity(model, context.engine, top_level, coated_tree)?;
    let motion = initial_velocity
        .or_else(|| prescribed.as_ref().map(|p| p.twist))
        .unwrap_or_default();
    let assembly_center = if initial_velocity.is_some() && !model.joints.is_empty() {
        Some(prescribed_motion::assembly_center(
            sdf,
            model,
            context.world,
        )?)
    } else {
        None
    };
    let gpu_arm = context.gpu_tool_scene && !model.joints.is_empty();
    let controller_plan = if gpu_arm {
        None
    } else {
        joint_controller::parse(model, context.engine)?
    };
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
    let battery_plan = linear_battery::parse(model)?;
    if let Some(plan) = &pose_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let joint_state_plan = if gpu_arm {
        None
    } else {
        joint_state_publisher::parse(model)?
    };
    if let Some(plan) = &joint_state_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let drive_plan = diff_drive::parse(model, context.engine == PhysicsEngine::MultiFidelity)?;
    if let Some(plan) = &drive_plan {
        plan.validate(
            model,
            sim,
            backend.as_ref().map(|backend| backend.engine()),
            (top_level, parent.is_static || model.is_static),
        )?;
    }
    let drive_wheels: Vec<_> = drive_plan
        .as_ref()
        .into_iter()
        .flat_map(|plan| plan.names())
        .collect();
    let actuated: Vec<_> = drive_wheels
        .iter()
        .copied()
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
    let force_driven = controller_plan
        .as_ref()
        .is_some_and(joint_controller::Plan::force_driven);
    // GPU tool admission validates the complete joint graph and both axes before scene construction.
    let reduced_plan = if gpu_arm {
        None
    } else {
        joints::validate_model(
            sdf,
            model,
            context.world,
            top_level,
            backend.as_ref().map(|backend| backend.engine()),
            parent.is_static || model.is_static,
            &actuated,
            force_driven,
            coated_tree,
        )?
    };
    let construction = match &reduced_plan {
        Some(plan) => joints::JointConstruction::Reduced(plan),
        None if controller_plan.is_some() && !force_driven => joints::JointConstruction::Controller,
        None => joints::JointConstruction::Impulse,
    };
    // Impulse hinges use link-frame anchors. Rapier applies the inertia at its
    // resolved center, including when several colliders share the link.
    let impulse_joint_model = context.engine == PhysicsEngine::MultiFidelity
        && !model.joints.is_empty()
        && matches!(construction, joints::JointConstruction::Impulse);
    let force_configurations = joint_forces::parse(model)?;
    if reduced_plan.as_ref().is_some_and(|p| p.scalar_robot) {
        require(
            force_configurations.iter().all(|config| {
                model.joints.iter().any(|j| {
                    j.name == config.joint_name() && j.kind == sdformat::JointKind::Prismatic
                })
            }),
            &model.scoped_name,
            "ReducedScalarJoints ApplyJointForce requires a prismatic slider",
        )?;
    }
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
    if context.engine == PhysicsEngine::Tpe {
        tpe::add_model(sim, model_entity, pose, is_static)?;
    }
    let parent = ParentModel {
        entity: model_entity,
        is_static,
        topic: model_topic.clone(),
    };
    let observer = context.sole_observers && top_level && damped_sole::observer_model(model);
    let use_sdf_default = sim.world().contains_resource::<SdfDefaultFriction>();
    for link in &model.links {
        let name = &link.scoped_name;
        require(link.plugins.is_empty(), name, "link plugins")?;
        require(!link.properties.enable_wind, name, "link wind")?;
        require(
            link.properties.enable_gravity,
            name,
            "disabled link gravity",
        )?;
        require(
            !link.properties.kinematic || prescribed.is_some(),
            name,
            "kinematic links",
        )?;
        require(!link.properties.self_collide, name, "link self collision")?;
        require(
            link.visuals.iter().all(|visual| visual.plugins.is_empty()),
            name,
            "visual plugins",
        )?;
        let local_engine = matches!(
            context.engine,
            PhysicsEngine::Rapier | PhysicsEngine::MultiFidelity
        );
        // The body leaves out what can touch nothing. A contact plan names shapes by
        // their place among the link's collisions, so there they all stay.
        let solid = |c: &sdformat::Collision| {
            !local_engine || context.contact_compounds || !touches_nothing(&c.surface)
        };
        let collisions: Vec<_> = link.collisions.iter().filter(|c| solid(c)).collect();
        // Scenery such as a floor marking: it shows, and nothing can touch it.
        let scenery = is_static && local_engine && collisions.is_empty() && link.sensors.is_empty();
        // A jointed link moves with its robot, whether or not anything can touch it.
        // The tiers and the reduced solver of an articulation look at its colliders.
        let untouchable = context.engine == PhysicsEngine::MultiFidelity
            && !is_static
            && prescribed.is_none()
            && collisions.is_empty()
            && model.joints.iter().any(|joint| {
                [&joint.parent, &joint.child].into_iter().any(|end| {
                    sdf.resolve_name(&model.scoped_name, end)
                        .is_ok_and(|end| end == *name)
                })
            })
            && !reduced_plan
                .as_ref()
                .is_some_and(joints::ReducedPlan::needs_uniform_links);
        require(
            observer
                || scenery
                || untouchable
                || (gpu_arm && collisions.is_empty())
                || collisions.len() == 1
                || (context.contact_compounds && (1..=2).contains(&collisions.len()))
                || (context.engine == PhysicsEngine::MultiFidelity && !collisions.is_empty()),
            name,
            "collision count (expected one)",
        )?;
        require(
            link.inertial.fluid_added_mass.is_none(),
            name,
            "fluid added mass",
        )?;
        let mut solids = Vec::with_capacity(collisions.len());
        let mut plane = None;
        let mut mesh_collision = None;
        let mut frictions = Vec::with_capacity(collisions.len());
        for &collision in &collisions {
            if context.engine == PhysicsEngine::MultiFidelity || context.gpu_tool_scene {
                let material = if use_sdf_default && !explicit_surface(&collision.surface) {
                    Some(IsotropicFriction::new(collision.surface.friction.ode.mu)?)
                } else {
                    local_isotropic_friction(&collision.surface)
                };
                frictions.push(material);
            }
            require(
                !explicit_surface(&collision.surface)
                    || frictions.last().is_some_and(Option::is_some),
                name,
                "collision surface parameters",
            )?;
            let local = sdf.resolve_pose(&collision.pose, &model.scoped_name, name, name)?;
            require(
                identity(local)
                    || (gpu_arm && matches!(collision.geometry, Geometry::Sphere { .. }))
                    || ((context.engine == PhysicsEngine::MultiFidelity
                        || context.contact_compounds)
                        && matches!(
                            collision.geometry,
                            Geometry::Sphere { .. }
                                | Geometry::Box { .. }
                                | Geometry::Cylinder { .. }
                                | Geometry::Capsule { .. }
                        ))
                    || matches!(&collision.geometry, Geometry::Mesh(_)),
                name,
                "offset collision pose",
            )?;
            if let Geometry::Mesh(mesh) = &collision.geometry {
                let local_engine = context.engine == PhysicsEngine::MultiFidelity;
                require(
                    local_engine || backend.as_ref().is_some_and(|b| b.engine() == "rapier"),
                    name,
                    "collision geometry",
                )?;
                let mesh_error = |source| LoadError::Mesh {
                    entity: name.clone(),
                    source,
                };
                let hull = mesh.optimization == sdformat::MeshOptimization::ConvexHull
                    || context.convex_hulls && !is_static;
                if local_engine && hull {
                    // A fleet of one robot reads its files once.
                    let points = match context.hull_points.entry(mesh_key(mesh)) {
                        Entry::Occupied(points) => points.get().clone(),
                        Entry::Vacant(slot) => {
                            let points = gz_assets::mesh::load_hull_points(mesh);
                            slot.insert(points.map_err(mesh_error)?.into()).clone()
                        }
                    };
                    solids.push(CollisionPart {
                        geometry: PartGeometry::ConvexHull(points),
                        position: local.translation,
                        orientation: local.rotation,
                    });
                    continue;
                }
                require(
                    !local_engine || is_static,
                    name,
                    "mesh collision on a moving link without the convex_hull optimization",
                )?;
                require(collisions.len() == 1, name, "compound mesh collision")?;
                let geometry = gz_assets::mesh::load(mesh).map_err(mesh_error)?;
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
                    require(collisions.len() == 1, name, "plane in compound collision")?;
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
            solids.push(CollisionPart {
                geometry: PartGeometry::Primitive(shape),
                position: local.translation,
                orientation: local.rotation,
            });
        }
        let mixed_friction = frictions.iter().any(|friction| *friction != frictions[0]);
        require(
            !mixed_friction
                || context.engine == PhysicsEngine::MultiFidelity
                    && !reduced_plan
                        .as_ref()
                        .is_some_and(joints::ReducedPlan::needs_uniform_links),
            name,
            "mixed materials on one compound collider",
        )?;
        let local_friction = frictions.first().copied().flatten();
        let pose = sdf.pose_of(name, context.world)?;
        let inertial_pose =
            sdf.resolve_pose(&link.inertial.pose, &model.scoped_name, name, name)?;
        // A GPU tool plan validates its free payload inertia before this shared link builder.
        let primitive_mass_offset = (context.engine == PhysicsEngine::MultiFidelity
            || context.gpu_tool_scene)
            && top_level
            && !is_static
            && ((model.links.len() == 1 && model.joints.is_empty()) || impulse_joint_model)
            && model.models.is_empty()
            && prescribed.is_none()
            && plane.is_none()
            && mesh_collision.is_none();
        require(
            centered(inertial_pose.translation)
                || gpu_arm
                || ((reduced_plan.is_some() || primitive_mass_offset)
                    && inertial_pose.translation.into_iter().all(f64::is_finite)),
            name,
            "offset center of mass",
        )?;
        let mut velocity = motion;
        if let Some(center) = assembly_center {
            let link_com = DVec3::from(pose.translation)
                + DQuat::from_array(pose.rotation) * DVec3::from(inertial_pose.translation);
            let linear = DVec3::from(motion.linear_at_com)
                + DVec3::from(motion.angular).cross(link_com - center);
            require(
                linear.is_finite(),
                name,
                "unrepresentable initial assembly twist",
            )?;
            velocity.linear_at_com = linear.to_array();
        }
        // The directive supplies world COM velocity; ECS observations use the link origin.
        let origin_velocity = if (prescribed.is_some() || initial_velocity.is_some())
            && inertial_pose.translation != [0.0; 3]
        {
            let linear = DVec3::from_array(velocity.linear_at_com)
                - LinkCenterOfMass(inertial_pose.translation)
                    .velocity_shift(pose.rotation, velocity.angular);
            require(
                linear.is_finite(),
                name,
                "unrepresentable prescribed link velocity",
            )?;
            linear
        } else {
            DVec3::from_array(velocity.linear_at_com)
        };
        let (id, tpe_link) = match plane {
            _ if observer || scenery => (None, None),
            _ if context.engine == PhysicsEngine::GpuBatch => (None, None),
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
                let plane = PlaneSpec {
                    position: pose.translation,
                    orientation: pose.rotation,
                    size,
                };
                let id = match local_friction {
                    Some(mu) => backend
                        .downcast_mut::<MultiFidelityBackend>()
                        .expect("local material backend")
                        .spawn_material_plane(plane, mu)?,
                    None => backend.spawn_static_plane(plane)?,
                };
                (Some(id), None)
            }
            None if mesh_collision.is_some() => {
                let (geometry, local) = mesh_collision.as_ref().expect("matched mesh collision");
                let backend = backend
                    .as_mut()
                    .expect("mesh backend admitted before asset IO");
                let spec = MeshBodySpec {
                    vertices: &geometry.vertices,
                    triangles: &geometry.triangles,
                    collision_position: local.translation,
                    collision_orientation: local.rotation,
                    position: pose.translation,
                    velocity: [0.0; 3],
                    mass: (!is_static).then_some(link.inertial.mass),
                };
                let rotation = RotationSpec {
                    orientation: pose.rotation,
                    ..Default::default()
                };
                let inertia = Some(Inertia {
                    center: inertial_pose.translation,
                    orientation: inertial_pose.rotation,
                    tensor: link.inertial.inertia,
                });
                let id = match backend.downcast_mut::<MultiFidelityBackend>() {
                    Some(local) => {
                        local.spawn_material_mesh_link(spec, rotation, inertia, local_friction)?
                    }
                    None => backend.spawn_mesh_link(spec, rotation, inertia)?,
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
            }
            None => {
                let spec = BodySpec {
                    shape: match solids.first().map(|part| &part.geometry) {
                        Some(&PartGeometry::Primitive(shape)) => shape,
                        // The parts give a link with a hull its shape, and none has any
                        // where nothing touches the link.
                        Some(PartGeometry::ConvexHull(_)) | None => Shape::Sphere { radius: 1. },
                    },
                    position: pose.translation,
                    velocity: velocity.linear_at_com,
                    mass: (!is_static).then_some(link.inertial.mass),
                };
                if let Some(backend) = backend {
                    let rotation = RotationSpec {
                        orientation: pose.rotation,
                        angular_velocity: velocity.angular,
                    };
                    let inertia = Inertia {
                        center: inertial_pose.translation,
                        orientation: inertial_pose.rotation,
                        tensor: link.inertial.inertia,
                    };
                    if prescribed.is_some() {
                        backend.validate_kinematic_velocity(
                            spec.velocity,
                            rotation.angular_velocity,
                            sim.step_duration(),
                        )?;
                    }
                    let compound = solids.len() > 1
                        || solids.first().is_some_and(|part| {
                            matches!(part.geometry, PartGeometry::ConvexHull(_))
                                || !identity(Transform {
                                    translation: part.position,
                                    rotation: part.orientation,
                                })
                        });
                    let id = if untouchable {
                        backend
                            .downcast_mut::<MultiFidelityBackend>()
                            .expect("robot joints need the multi-fidelity engine")
                            .spawn_untouchable_link(
                                spec,
                                rotation,
                                inertia,
                                reduced_plan.is_some(),
                            )?
                    } else if compound && context.contact_compounds {
                        backend
                            .downcast_mut::<gz_physics_rapier::RapierBackend>()
                            .expect("validated Rapier contact plan")
                            .spawn_link_of_parts(
                                &solids,
                                spec,
                                rotation,
                                inertia,
                                MaterialLinkMotion::Ordinary,
                                None,
                            )?
                    } else if compound {
                        let native =
                            backend
                                .downcast_mut::<MultiFidelityBackend>()
                                .ok_or_else(|| LoadError::Unsupported {
                                    entity: name.clone(),
                                    feature: "compound collision on this backend",
                                })?;
                        let motion = if prescribed.is_some() {
                            MaterialLinkMotion::Prescribed
                        } else if reduced_plan.is_some() {
                            MaterialLinkMotion::Articulation
                        } else {
                            MaterialLinkMotion::Ordinary
                        };
                        if mixed_friction {
                            native.spawn_mixed_friction_link(
                                &solids, spec, rotation, inertia, motion, &frictions,
                            )?
                        } else {
                            native.spawn_link_of_parts(
                                &solids,
                                spec,
                                rotation,
                                inertia,
                                motion,
                                local_friction,
                            )?
                        }
                    } else if reduced_plan.is_some() && prescribed.is_none() {
                        let native = backend
                            .downcast_mut::<MultiFidelityBackend>()
                            .expect("selected reduced model uses the multi-fidelity engine");
                        if let Some(mu) = local_friction {
                            native.spawn_material_link(
                                spec,
                                rotation,
                                Some(inertia),
                                MaterialLinkMotion::Articulation,
                                mu,
                            )?
                        } else {
                            native.spawn_articulation_link(spec, rotation, Some(inertia))?
                        }
                    } else {
                        spawn_surface_link(
                            backend,
                            spec,
                            rotation,
                            inertia,
                            prescribed.is_some(),
                            surface_coefficient(&collisions[0].surface, use_sdf_default),
                        )?
                    };
                    if let Some(path) = prescribed.as_ref().and_then(|p| p.path.as_ref()) {
                        backend
                            .downcast_mut::<MultiFidelityBackend>()
                            .expect("validated trajectory backend")
                            .set_initial_translation_path(id, path.clone())
                            .map_err(|e| LoadError::TranslationPath {
                                entity: name.clone(),
                                reason: e.to_string(),
                            })?;
                    }
                    if !model.allow_auto_disable
                        && model.joints.is_empty()
                        && backend.is_dynamic(id) == Some(true)
                    {
                        keep_body_awake(backend, id)?;
                    }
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
                    (None, Some(tpe::validate_link(spec, pose)?))
                }
            }
        };
        if let Some(material) = materials.get(&link.name) {
            let body = id.ok_or_else(|| LoadError::Unsupported {
                entity: name.clone(),
                feature: "contact material requires a physical link",
            })?;
            if let Some(value) = material.restitution {
                backend
                    .as_mut()
                    .and_then(|b| b.downcast_mut::<MultiFidelityBackend>())
                    .expect("validated ContactMaterial engine")
                    .set_initial_restitution(body, value)?;
            }
            if let Some(stiffness) = material.normal_stiffness {
                pad_stiffness.push((body, stiffness));
            }
        }
        let local = sdf.pose_of(name, &model.scoped_name)?;
        let link_entity = spawn_node(sim, Some(model_entity), name, EntityKind::Link, local, pose)?;
        sim.world_mut()
            .entity_mut(link_entity)
            .insert(LinkProperties(link.properties));
        if let Some(retros) = lidar::LaserRetros::of(collisions) {
            sim.world_mut().entity_mut(link_entity).insert(retros);
        }
        sim.world_mut().entity_mut(link_entity).insert(Velocity {
            linear: origin_velocity.to_array(),
            angular: velocity.angular,
        });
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
        for (child_name, child_pose, kind, visual, density, collision) in link
            .collisions
            .iter()
            .enumerate()
            .map(|(part, child)| {
                (
                    &child.name,
                    &child.pose,
                    EntityKind::Collision,
                    None,
                    child.density,
                    Some((part as u32, solid(child).then_some(&child.geometry))),
                )
            })
            .chain(link.visuals.iter().map(|child| {
                (
                    &child.name,
                    &child.pose,
                    EntityKind::Visual,
                    Some(child),
                    None,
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
            if let Some((_, Some(geometry))) = collision {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(CollisionGeometry(Arc::new(geometry.clone())));
            }
            if context.contact_compounds
                && let Some((part, _)) = collision
            {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(contact_sensor::CollisionBinding {
                        link: link_id,
                        body: id.expect("contact plan has native bodies"),
                        part,
                    });
            }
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
            if sensor.contact().is_some() {
                contact_sensor::spawn(sdf, model, sensor, context, sim, link, link_entity)?;
                continue;
            }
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
            let noise = noise::ImuNoise::new(
                config,
                context.noise_seed,
                identity,
                context.named_imu_streams.then_some(name.as_str()),
            )
            .map_err(|_| LoadError::Unsupported {
                entity: name.clone(),
                feature: "unrepresentable IMU noise",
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
                    initial_velocity: origin_velocity,
                    previous_velocity: origin_velocity,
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
            construction,
            &drive_wheels,
        )?;
        force_torque::spawn(sdf, model, context, sim, backend)?;
        for (pad, stiffness) in pad_stiffness {
            // A pad is bound to its own reduced slider after the graph exists.
            backend
                .downcast_mut::<MultiFidelityBackend>()
                .expect("validated ContactMaterial engine")
                .set_initial_pad_stiffness(pad, stiffness)?;
        }
        if let Some(root_index) = reduced_plan.as_ref().and_then(|plan| plan.switchable_root) {
            let root = context.links[&model.links[root_index].scoped_name];
            let plan = reduced_plan.as_ref().expect("constructed switchable root");
            if plan.exact_revolute_locks || plan.additional_pgs_iterations.is_some() {
                let entity = gz_sim_core::entity_by_id(sim.world(), root)
                    .expect("constructed switchable root");
                let body = sim
                    .world()
                    .get::<BodyHandle>(entity)
                    .expect("constructed root body")
                    .id();
                let local = backend
                    .downcast_mut::<MultiFidelityBackend>()
                    .expect("validated switchable articulation engine");
                if let Some(iterations) = plan.additional_pgs_iterations {
                    local.set_robot_root_iterations(body, iterations)?;
                }
                if plan.exact_revolute_locks {
                    local.enable_exact_revolute_locks(body)?;
                }
            }
            articulation::bind(sim, model_entity, root);
        }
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
        if let Some(plan) = &battery_plan {
            linear_battery::build(sim, model_entity, plan);
        }
        if let Some(plan) = &joint_state_plan {
            joint_state_publisher::build(sdf, sim, model, model_entity, Some(backend), plan)?;
        }
        joint_forces::install(sim, model, model_entity, backend, &force_configurations)?;
        if let Some(plan) = &drive_plan {
            diff_drive::build(sim, model, model_entity, backend, plan)?;
        }
        if let Some(plan) = &controller_plan {
            joint_controller::build(sim, model, model_entity, backend, plan)?;
        }
    }
    for child in &model.models {
        build_model(sdf, child, context, &parent, sim, backend)?;
    }
    if context.engine == PhysicsEngine::Tpe {
        tpe::add_bounds(sim, model_entity, is_static)?;
    }
    if !is_static && context.engine != PhysicsEngine::Tpe {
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

// These queries have only archetypal filters. Counting their matching tables
// avoids starting a task pool or dispatching small scenes on worker threads.
const PARALLEL_POSE_ROWS: usize = 8192;

fn parallel_pose_updates(rows: usize) -> bool {
    rows >= PARALLEL_POSE_ROWS
        && bevy_tasks::ComputeTaskPool::get_or_init(bevy_tasks::TaskPool::new).thread_num() > 1
}

fn pose_batch_rows(rows: usize) -> usize {
    rows.div_ceil(bevy_tasks::ComputeTaskPool::get().thread_num())
        .max(2048)
}

fn sync_models(
    identities: EntityLookup,
    links: Query<(&EntityId, &WorldPose), Without<ModelAnchor>>,
    mut models: Query<(&ModelAnchor, &mut WorldPose)>,
) {
    if parallel_pose_updates(models.count())
        && let (Ok(link_tables), Ok(model_chunks)) =
            (links.contiguous_iter(), models.contiguous_iter_mut())
    {
        let tables: Vec<_> = link_tables.collect();
        // Fetch whole Bevy tables before splitting their disjoint rows. This keeps
        // each pose slice paired with the entity rows that produced it.
        let tables = &tables;
        let identities = &identities;
        let links = &links;
        bevy_tasks::ComputeTaskPool::get().scope(|scope| {
            for (anchors, poses) in model_chunks {
                let batch_rows = pose_batch_rows(anchors.len());
                let (poses, _) = bevy_ecs::change_detection::ContiguousMut::split(poses);
                for (anchors, poses) in anchors.chunks(batch_rows).zip(poses.chunks_mut(batch_rows))
                {
                    scope.spawn(async move {
                        let mut resolve = identities.reader();
                        for (anchors, poses) in anchors.chunks(64).zip(poses.chunks_mut(64)) {
                            // Both tables often retain construction order. Seek once per
                            // small block; swap-removes and restored IDs can break a run.
                            let source = tables.iter().find_map(|(ids, values)| {
                                let start = ids.partition_point(|id| id.get() < anchors[0].link);
                                (ids.get(start)?.get() == anchors[0].link)
                                    .then(|| (&ids[start..], &values[start..]))
                            });
                            for (i, (anchor, pose)) in
                                anchors.iter().zip(poses.iter_mut()).enumerate()
                            {
                                let adjacent = source.and_then(|(ids, values)| {
                                    (ids.get(i)?.get() == anchor.link).then(|| &values[i])
                                });
                                let link = adjacent.unwrap_or_else(|| {
                                    let entity = resolve(anchor.link)
                                        .expect("scene owns canonical link identity");
                                    links.get(entity).expect("scene owns canonical link pose").1
                                });
                                *pose = link.compose(anchor.link_to_model);
                            }
                        }
                    });
                }
            }
        });
        return;
    }
    let mut resolve = identities.reader();
    for (anchor, mut pose) in &mut models {
        let entity = resolve(anchor.link).expect("scene owns canonical link identity");
        let (_, link) = links.get(entity).expect("scene owns canonical link pose");
        *pose = link.compose(anchor.link_to_model);
    }
}

type PoseUpdateFilter = (
    Without<AttachedPose>,
    Without<PendingResetRemoval>,
    Without<tpe::TpeLink>,
);

// Use the parent entities from the same Bevy table as their poses. A restored,
// moved or out-of-order parent always falls back to the current ECS relation.
fn publish_parent_tables<'w, S: Sync + 'w, T: Send + 'w>(
    parents: Vec<(&[Entity], &[WorldPose])>,
    nodes: impl Iterator<
        Item = (
            &'w [ChildOf],
            &'w [S],
            bevy_ecs::change_detection::ContiguousMut<'w, T>,
        ),
    >,
    lookup: impl Fn(Entity) -> WorldPose + Sync,
    compose: impl Fn(WorldPose, &S) -> T + Sync,
) {
    let parents = &parents;
    let lookup = &lookup;
    let compose = &compose;
    bevy_tasks::ComputeTaskPool::get().scope(|scope| {
        for (children, sources, targets) in nodes {
            let size = pose_batch_rows(children.len());
            let (targets, _) = bevy_ecs::change_detection::ContiguousMut::split(targets);
            for ((children, sources), targets) in children
                .chunks(size)
                .zip(sources.chunks(size))
                .zip(targets.chunks_mut(size))
            {
                scope.spawn(async move {
                    publish_parented(children, sources, targets, parents, lookup, compose);
                });
            }
        }
    });
}

fn publish_parented<S, T>(
    children: &[ChildOf],
    sources: &[S],
    targets: &mut [T],
    parents: &[(&[Entity], &[WorldPose])],
    lookup: impl Fn(Entity) -> WorldPose,
    compose: impl Fn(WorldPose, &S) -> T,
) {
    for ((children, sources), targets) in children
        .chunks(64)
        .zip(sources.chunks(64))
        .zip(targets.chunks_mut(64))
    {
        let first = children[0].parent();
        let run = parents.iter().find_map(|(ids, poses)| {
            let start = ids.partition_point(|entity| entity.index_u32() < first.index_u32());
            (ids.get(start) == Some(&first)).then(|| (&ids[start..], &poses[start..]))
        });
        for (i, ((child, source), target)) in children.iter().zip(sources).zip(targets).enumerate()
        {
            let id = child.parent();
            let pose = run
                .and_then(|(ids, poses)| {
                    if id == first {
                        Some(poses[0])
                    } else {
                        (ids.get(i) == Some(&id)).then(|| poses[i])
                    }
                })
                .unwrap_or_else(|| lookup(id));
            *target = compose(pose, source);
        }
    }
}

fn local_from_world(parent: WorldPose, world: &WorldPose) -> LocalPose {
    LocalPose(
        if parent.rotation == [0., 0., 0., 1.] && world.rotation == [0., 0., 0., 1.] {
            WorldPose {
                translation: (DVec3::from_array(world.translation)
                    - DVec3::from_array(parent.translation))
                .to_array(),
                rotation: [0., 0., 0., 1.],
            }
        } else {
            parent.inverse().compose(*world)
        },
    )
}

fn sync_local_poses(
    parents: Query<(Entity, &WorldPose)>,
    mut nodes: Query<(&ChildOf, &WorldPose, &mut LocalPose), PoseUpdateFilter>,
) {
    let lookup = |id| *parents.get(id).expect("scene owns hierarchy").1;
    if parallel_pose_updates(nodes.count())
        && let (Ok(parents), Ok(nodes)) = (parents.contiguous_iter(), nodes.contiguous_iter_mut())
    {
        publish_parent_tables(parents.collect(), nodes, lookup, local_from_world);
    } else {
        for (child, world, mut local) in &mut nodes {
            *local = local_from_world(lookup(child.parent()), world);
        }
    }
}

type AttachedPoseUpdateFilter = (
    With<AttachedPose>,
    Without<force_torque::ForceTorqueAttachment>,
);

fn sync_attached_poses(
    parents: Query<(Entity, &WorldPose), Without<AttachedPose>>,
    mut nodes: Query<(&ChildOf, &LocalPose, &mut WorldPose), AttachedPoseUpdateFilter>,
) {
    let lookup = |id| *parents.get(id).expect("attached poses have link parents").1;
    let compose = |parent: WorldPose, local: &LocalPose| parent.compose(local.0);
    if parallel_pose_updates(nodes.count())
        && let (Ok(parents), Ok(nodes)) = (parents.contiguous_iter(), nodes.contiguous_iter_mut())
    {
        publish_parent_tables(parents.collect(), nodes, lookup, compose);
    } else {
        for (child, local, mut world) in &mut nodes {
            *world = compose(lookup(child.parent()), local);
        }
    }
}

fn publish_body(
    state: gz_physics::BodyState,
    center: Option<&LinkCenterOfMass>,
    pose: &mut WorldPose,
    velocity: &mut Velocity,
) {
    pose.translation = state.position;
    pose.rotation = state.orientation;
    velocity.linear = center.map_or(state.velocity, |center| {
        (DVec3::from_array(state.velocity)
            - center.velocity_shift(state.orientation, state.angular_velocity))
        .to_array()
    });
    velocity.angular = state.angular_velocity;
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
    if parallel_pose_updates(bodies.count())
        && let Ok(tables) = bodies.contiguous_iter_mut()
    {
        let backend = &*backend;
        bevy_tasks::ComputeTaskPool::get().scope(|scope| {
            for (handles, centers, poses, velocities) in tables {
                let batch_rows = pose_batch_rows(handles.len());
                let (poses, _) = bevy_ecs::change_detection::ContiguousMut::split(poses);
                let (velocities, _) = bevy_ecs::change_detection::ContiguousMut::split(velocities);
                for (batch, ((handles, poses), velocities)) in handles
                    .chunks(batch_rows)
                    .zip(poses.chunks_mut(batch_rows))
                    .zip(velocities.chunks_mut(batch_rows))
                    .enumerate()
                {
                    let start = batch * batch_rows;
                    let centers = centers.map(|all| &all[start..start + handles.len()]);
                    scope.spawn(async move {
                        // Each task owns contiguous ECS writes and a scoped native cursor.
                        // A missing/repeated/out-of-order ID has the scalar read semantics.
                        backend.read_states(&mut |states| {
                            for (i, ((handle, pose), velocity)) in handles
                                .iter()
                                .zip(poses.iter_mut())
                                .zip(velocities.iter_mut())
                                .enumerate()
                            {
                                let state =
                                    states.state(handle.0).expect("scene owns body lifecycle");
                                publish_body(state, centers.map(|s| &s[i]), pose, velocity);
                            }
                        });
                    });
                }
            }
        });
        return;
    }
    backend.read_states(&mut |states| {
        for (body, center, mut pose, mut velocity) in &mut bodies {
            publish_body(
                states.state(body.0).expect("scene owns body lifecycle"),
                center,
                &mut pose,
                &mut velocity,
            );
        }
    });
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
            && let Err(source) = noise.apply(reading, time.sim_time, time.iteration)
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
        sensor.previous_velocity = sensor.initial_velocity;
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
#[path = "../tests/private/canonical_publication.rs"]
mod canonical_publication_tests;

/// Conservative controller for the documented narrow forward lidar wheel course.
pub mod wheel_guard;
