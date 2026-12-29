// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::resource::IsResource;
use bevy_ecs::{observer::Observer, system::SystemIdMarker};
use gz_physics::{InitialPhysicsState, PhysicsBackend, RestoredPhysics};
use gz_sim_core::{EntityId, ReservedId, entity_by_id, reserve_id, restore_id};
use std::{collections::BTreeSet, sync::Arc};

/// Runtime additions remain observable during reset, then retire after observation.
#[derive(Component)]
pub struct PendingResetRemoval;

#[derive(Resource, Debug)]
pub struct SceneResetInfo {
    pub previous_time: Duration,
    pub epoch: u64,
    pub restored_ids: Vec<u64>,
    pub removed_ids: Vec<u64>,
}

#[derive(Debug, thiserror::Error)]
pub enum SceneResetError {
    #[error("world has no loaded-scene initial state")]
    MissingInitialState,
    #[error("scene physics backend is missing")]
    MissingPhysics,
    #[error("a reset handler failed after scene reconstruction; the run is invalid")]
    CommittedReset,
    #[error("runtime physics bindings cannot be restored by this loader")]
    RuntimePhysics,
    #[error("resources and Bevy infrastructure must not belong to the scene hierarchy")]
    InfrastructureOwnership,
    #[error("initial scene belongs to a different physics backend")]
    ForeignPhysics,
    #[error(transparent)]
    Identity(#[from] IdentityError),
    #[error(transparent)]
    Physics(#[from] PhysicsError),
    #[error(transparent)]
    Clock(#[from] StepError),
}

struct Node {
    id: ReservedId,
    parent: Option<u64>,
    name: String,
    local_name: String,
    kind: EntityKind,
    local: LocalPose,
    pose: WorldPose,
    body: Option<BodyId>,
    joint: Option<JointHandle>,
    joint_definition: Option<JointDefinition>,
    joint_force: Option<JointForceConfiguration>,
    drive: Option<crate::diff_drive::Drive>,
    controller: Option<crate::joint_controller::Controller>,
    controller_configuration: Option<JointControllerConfiguration>,
    drive_configuration: Option<DiffDriveConfiguration>,
    joint_sample: Option<JointSample>,
    ball_joint_sample: Option<BallJointSample>,
    universal_joint_sample: Option<UniversalJointSample>,
    motion: Option<gz_physics_tpe::Motion>,
    tpe_link: Option<tpe::TpeLink>,
    tpe_bounds: Option<gz_physics_tpe::ModelBounds>,
    velocity: Option<Velocity>,
    center: Option<LinkCenterOfMass>,
    anchor: Option<ModelAnchor>,
    attached: bool,
    imu: Option<Imu>,
    lidar: Option<crate::lidar::Lidar>,
    lidar_publication: Option<LidarPublication>,
    altimeter: Option<crate::altimeter::Altimeter>,
    altimeter_publication: Option<AltimeterPublication>,
    air_speed: Option<crate::air_speed::AirSpeed>,
    air_speed_publication: Option<AirSpeedPublication>,
    force_torque_attachment: bool,
    force_torque_sensor: Option<crate::force_torque::ForceTorqueSensor>,
    force_torque_publication: Option<ForceTorquePublication>,
    contact_sensor: Option<crate::contact_sensor::ContactSensor>,
    contact_publication: Option<ContactPublication>,
    contact_collision: Option<crate::contact_sensor::CollisionBinding>,
    logical_camera: Option<crate::logical_camera::LogicalCamera>,
    logical_camera_publication: Option<LogicalCameraPublication>,
    pose_publisher: Option<crate::pose_publisher::Publisher>,
    battery: Option<crate::linear_battery::Battery>,
    pose_publication: Option<PosePublication>,
    ground_truth_odometry_publisher: Option<crate::odometry_publisher::Publisher>,
    ground_truth_odometry_publication: Option<GroundTruthOdometryPublication>,
    apply_link_wrench_configuration: Option<ApplyLinkWrenchConfiguration>,
    air_pressure: Option<crate::air_pressure::AirPressure>,
    air_pressure_publication: Option<AirPressurePublication>,
    magnetometer: Option<crate::magnetometer::Magnetometer>,
    magnetometer_publication: Option<MagnetometerPublication>,
    joint_state_publisher: Option<crate::joint_state_publisher::Publisher>,
    joint_state_publication: Option<JointStatePublication>,
    publication: Option<ImuPublication>,
    visual: Option<VisualProperties>,
    material: Option<VisualMaterial>,
    visual_geometry: Option<VisualGeometry>,
    link_properties: Option<LinkProperties>,
    laser_retros: Option<crate::lidar::LaserRetros>,
    surface: Option<crate::visual_rays::Surface>,
    collision_density: Option<CollisionDensity>,
    collision_geometry: Option<CollisionGeometry>,
    rendering_sensors: bool,
    world_light: Option<WorldLight>,
}

enum InitialPhysics {
    Dynamic(InitialPhysicsState),
    Tpe(Arc<()>),
    #[cfg(feature = "gpu-batch")]
    Gpu(gz_physics_gpu::MixedBatchOwner),
}

struct Blueprint {
    /// Sorted by id.
    nodes: Vec<Node>,
    /// Index into `nodes` of each joint, by its parent model's id and handle,
    /// so per-step drive checks stay linear in the fleet.
    joints_by_owner: std::collections::BTreeMap<(u64, gz_physics::JointId), usize>,
    cameras: Vec<(u64, CameraSensor)>,
    articulations: Vec<(u64, articulation::SwitchableArticulation)>,
    physics: InitialPhysics,
    gravity: [f64; 3],
    world_physics: Option<crate::WorldPhysics>,
}

fn drive_identity(node: &Node) -> Option<InitialDiffDriveIdentity<'_>> {
    node.drive_configuration
        .as_ref()
        .map(|configuration| InitialDiffDriveIdentity {
            id: node.id.get(),
            kind: node.kind,
            name: node.name.as_str(),
            parent: node.parent,
            configuration,
        })
}

#[derive(Resource)]
pub(super) struct InitialScene(Arc<Blueprint>);
impl InitialScene {
    pub(super) fn owns_backend(&self, backend: &PhysicsBackend) -> bool {
        matches!(&self.0.physics, InitialPhysics::Dynamic(initial) if backend.owns_initial_state(initial))
    }

    fn node(&self, id: u64) -> Option<&Node> {
        let nodes = &self.0.nodes;
        nodes
            .binary_search_by_key(&id, |node| node.id.get())
            .ok()
            .map(|index| &nodes[index])
    }

    pub(super) fn diff_drive_identities(
        &self,
    ) -> impl Iterator<Item = InitialDiffDriveIdentity<'_>> {
        self.0.nodes.iter().filter_map(drive_identity)
    }

    pub(super) fn diff_drive_identity(&self, id: u64) -> Option<InitialDiffDriveIdentity<'_>> {
        drive_identity(self.node(id)?)
    }

    pub(super) fn diff_drive_blueprint(&self, id: u64) -> Option<&crate::diff_drive::Drive> {
        self.node(id)?.drive.as_ref()
    }

    pub(super) fn diff_drive_wheel_identity(
        &self,
        model: u64,
        joint: gz_physics::JointId,
    ) -> Option<InitialDiffDriveWheelIdentity<'_>> {
        let node = &self.0.nodes[*self.0.joints_by_owner.get(&(model, joint))?];
        Some(InitialDiffDriveWheelIdentity {
            id: node.id.get(),
            kind: node.kind,
            name: node.name.as_str(),
            parent: node.parent,
            handle: node.joint?,
            definition: node.joint_definition.as_ref()?,
        })
    }

    pub(super) fn joint_controller_identities(
        &self,
    ) -> impl Iterator<Item = InitialJointControllerIdentity<'_>> {
        self.0.nodes.iter().filter_map(|node| {
            node.controller_configuration.as_ref().map(|configuration| {
                InitialJointControllerIdentity {
                    id: node.id.get(),
                    kind: node.kind,
                    name: node.name.as_str(),
                    parent: node.parent,
                    configuration,
                }
            })
        })
    }
}

pub(super) fn matches_physics_owner(world: &World) -> bool {
    let Some(scene) = world.get_resource::<InitialScene>() else {
        return false;
    };
    match &scene.0.physics {
        InitialPhysics::Dynamic(initial) => world
            .get_resource::<PhysicsBackend>()
            .is_some_and(|backend| backend.owns_initial_state(initial)),
        #[cfg(feature = "gpu-batch")]
        InitialPhysics::Gpu(owner) => {
            crate::gpu_scene::physics_owner(world).as_ref() == Some(owner)
        }
        InitialPhysics::Tpe(owner) => world
            .get_resource::<tpe::TpeWorld>()
            .is_some_and(|current| Arc::ptr_eq(owner, &current.0)),
    }
}

// A live handle is not sufficient: swapping two valid handles must not redirect
// an entity-state edit to another loaded body's native state.
pub(super) fn owns_loaded_body(world: &World, link_id: u64, body: BodyId) -> bool {
    loaded_body(world, link_id) == Some(body)
}

pub(super) fn loaded_body(world: &World, link_id: u64) -> Option<BodyId> {
    let nodes = &world.get_resource::<InitialScene>()?.0.nodes;
    let index = nodes
        .binary_search_by_key(&link_id, |node| node.id.get())
        .ok()?;
    nodes[index].body
}

// Compare live attribution against the immutable loaded blueprint before native IO.
pub(super) fn owns_contact_collision(
    world: &World,
    entity: Entity,
    binding: crate::contact_sensor::CollisionBinding,
) -> bool {
    let Some(id) = world.get::<EntityId>(entity).map(EntityId::get) else {
        return false;
    };
    let Some(scene) = world.get_resource::<InitialScene>() else {
        return false;
    };
    let Ok(index) = scene
        .0
        .nodes
        .binary_search_by_key(&id, |node| node.id.get())
    else {
        return false;
    };
    let node = &scene.0.nodes[index];
    node.kind == EntityKind::Collision
        && node.contact_collision == Some(binding)
        && world.get::<EntityKind>(entity) == Some(&EntityKind::Collision)
        && world
            .get::<Name>(entity)
            .is_some_and(|name| name.0 == node.name)
        && world
            .get::<LocalName>(entity)
            .is_some_and(|name| name.0 == node.local_name)
        && world.get::<LocalPose>(entity).is_some_and(|pose| {
            pose.0.translation == node.local.0.translation
                && pose.0.rotation == node.local.0.rotation
        })
        && world
            .get::<ChildOf>(entity)
            .and_then(|p| world.get::<EntityId>(p.parent()))
            .map(EntityId::get)
            == node.parent
}

pub(super) fn contact_collisions_intact(world: &World) -> bool {
    let Some(scene) = world.get_resource::<InitialScene>() else {
        return false;
    };
    if !matches_physics_owner(world) {
        return false;
    }
    let Some(backend) = world.get_resource::<PhysicsBackend>() else {
        return false;
    };
    scene.0.nodes.iter().all(|node| {
        let Some(binding) = node.contact_collision else {
            return true;
        };
        // Removing an owned model retires its links and native bodies together.
        // A retained link must still own every authored collision identity.
        match gz_sim_core::entity_by_id(world, binding.link) {
            None => backend.state(binding.body).is_none(),
            Some(_) => gz_sim_core::entity_by_id(world, node.id.get()).is_some_and(|entity| {
                world.get::<crate::contact_sensor::CollisionBinding>(entity) == Some(&binding)
                    && owns_contact_collision(world, entity, binding)
            }),
        }
    })
}

pub(super) fn capture(sim: &mut Simulation) {
    let world = sim.world();
    let mut nodes = Vec::new();
    let mut cameras = Vec::new();
    let mut articulations = Vec::new();
    for entity in world.iter_entities().filter(|e| e.contains::<EntityKind>()) {
        let id = reserve_id(world, entity.id()).expect("loader assigned every scene identity");
        if let Some(camera) = entity.get::<CameraSensor>() {
            cameras.push((id.get(), camera.clone()));
        }
        if let Some(assembly) = entity.get::<articulation::SwitchableArticulation>() {
            articulations.push((id.get(), assembly.clone()));
        }
        nodes.push(Node {
            id,
            parent: entity.get::<ChildOf>().map(|parent| {
                world
                    .get::<EntityId>(parent.parent())
                    .expect("loader owns every parent")
                    .get()
            }),
            name: entity
                .get::<Name>()
                .expect("loader named every node")
                .0
                .clone(),
            local_name: entity
                .get::<LocalName>()
                .expect("loader named every node")
                .0
                .clone(),
            kind: *entity.get::<EntityKind>().expect("selected scene node"),
            local: *entity
                .get::<LocalPose>()
                .expect("loader provided local poses"),
            pose: *entity
                .get::<WorldPose>()
                .expect("loader provided world poses"),
            body: entity.get::<BodyHandle>().map(BodyHandle::id),
            joint: entity.get::<JointHandle>().copied(),
            joint_definition: entity.get::<JointDefinition>().cloned(),
            joint_force: entity.get::<JointForceConfiguration>().cloned(),
            drive: entity.get::<crate::diff_drive::Drive>().cloned(),
            controller: entity.get::<crate::joint_controller::Controller>().cloned(),
            controller_configuration: entity.get::<JointControllerConfiguration>().cloned(),
            drive_configuration: entity.get::<DiffDriveConfiguration>().cloned(),
            joint_sample: entity.get::<JointSample>().copied(),
            universal_joint_sample: entity.get::<UniversalJointSample>().copied(),
            ball_joint_sample: entity.get::<BallJointSample>().copied(),
            motion: entity.get::<gz_physics_tpe::Motion>().cloned(),
            tpe_link: entity.get::<tpe::TpeLink>().cloned(),
            tpe_bounds: entity.get::<gz_physics_tpe::ModelBounds>().cloned(),
            velocity: entity.get::<Velocity>().copied(),
            center: entity.get::<LinkCenterOfMass>().copied(),
            anchor: entity.get::<ModelAnchor>().cloned(),
            attached: entity.contains::<AttachedPose>(),
            imu: entity.get::<Imu>().cloned(),
            lidar: entity.get::<crate::lidar::Lidar>().cloned(),
            lidar_publication: entity.get::<LidarPublication>().cloned(),
            altimeter: entity.get::<crate::altimeter::Altimeter>().cloned(),
            altimeter_publication: entity.get::<AltimeterPublication>().cloned(),
            air_speed: entity.get::<crate::air_speed::AirSpeed>().cloned(),
            air_speed_publication: entity.get::<AirSpeedPublication>().cloned(),
            force_torque_attachment: entity
                .contains::<crate::force_torque::ForceTorqueAttachment>(),
            force_torque_sensor: entity
                .get::<crate::force_torque::ForceTorqueSensor>()
                .cloned(),
            force_torque_publication: entity.get::<ForceTorquePublication>().cloned(),
            contact_sensor: entity
                .get::<crate::contact_sensor::ContactSensor>()
                .cloned(),
            contact_publication: entity.get::<ContactPublication>().cloned(),
            logical_camera: entity
                .get::<crate::logical_camera::LogicalCamera>()
                .cloned(),
            logical_camera_publication: entity.get::<LogicalCameraPublication>().cloned(),
            pose_publisher: entity.get::<crate::pose_publisher::Publisher>().cloned(),
            battery: entity.get::<crate::linear_battery::Battery>().cloned(),
            pose_publication: entity.get::<PosePublication>().cloned(),
            ground_truth_odometry_publisher: entity
                .get::<crate::odometry_publisher::Publisher>()
                .cloned(),
            ground_truth_odometry_publication: entity
                .get::<GroundTruthOdometryPublication>()
                .cloned(),
            apply_link_wrench_configuration: entity.get::<ApplyLinkWrenchConfiguration>().cloned(),
            air_pressure: entity.get::<crate::air_pressure::AirPressure>().cloned(),
            air_pressure_publication: entity.get::<AirPressurePublication>().cloned(),
            magnetometer: entity.get::<crate::magnetometer::Magnetometer>().cloned(),
            magnetometer_publication: entity.get::<MagnetometerPublication>().cloned(),
            joint_state_publisher: entity
                .get::<crate::joint_state_publisher::Publisher>()
                .cloned(),
            joint_state_publication: entity.get::<JointStatePublication>().cloned(),
            publication: entity.get::<ImuPublication>().cloned(),
            visual: entity.get::<VisualProperties>().cloned(),
            material: entity.get::<VisualMaterial>().cloned(),
            visual_geometry: entity.get::<VisualGeometry>().cloned(),
            link_properties: entity.get::<LinkProperties>().copied(),
            laser_retros: entity.get::<crate::lidar::LaserRetros>().cloned(),
            surface: entity.get::<crate::visual_rays::Surface>().cloned(),
            contact_collision: entity
                .get::<crate::contact_sensor::CollisionBinding>()
                .copied(),
            collision_density: entity.get::<CollisionDensity>().copied(),
            collision_geometry: entity.get::<CollisionGeometry>().cloned(),
            rendering_sensors: entity.contains::<RenderingSensorsConfiguration>(),
            world_light: entity.get::<WorldLight>().cloned(),
        });
    }
    nodes.sort_by_key(|node| node.id.get());
    let mut joints_by_owner = std::collections::BTreeMap::new();
    for (index, node) in nodes.iter().enumerate() {
        if let (Some(parent), Some(joint)) = (node.parent, node.joint) {
            joints_by_owner.entry((parent, joint.id())).or_insert(index);
        }
    }
    let initial = Blueprint {
        nodes,
        joints_by_owner,
        cameras,
        articulations,
        physics: if let Some(backend) = world.get_resource::<PhysicsBackend>() {
            InitialPhysics::Dynamic(backend.initial_state())
        } else {
            #[cfg(feature = "gpu-batch")]
            if let Some(owner) = crate::gpu_scene::physics_owner(world) {
                InitialPhysics::Gpu(owner)
            } else {
                InitialPhysics::Tpe(world.resource::<tpe::TpeWorld>().0.clone())
            }
            #[cfg(not(feature = "gpu-batch"))]
            {
                InitialPhysics::Tpe(world.resource::<tpe::TpeWorld>().0.clone())
            }
        },
        gravity: world.resource::<Gravity>().0,
        world_physics: world.get_resource::<crate::WorldPhysics>().cloned(),
    };
    sim.world_mut()
        .insert_resource(InitialScene(Arc::new(initial)));
}

/// Original configured controllers, including retired entities restored by a loaded reset.
/// The iterator borrows the immutable loader blueprint; it performs no IO.
pub fn initial_joint_force_configurations(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &JointForceConfiguration)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.joint_force
            .as_ref()
            .map(|configuration| (node.id.get(), configuration))
    }))
}

/// Original loaded drive identity, borrowed from the immutable reset blueprint.
/// Removed models remain represented; names retain their world scope.
#[derive(Clone, Copy, Debug)]
pub struct InitialDiffDriveIdentity<'a> {
    pub id: u64,
    pub kind: EntityKind,
    pub name: &'a str,
    pub parent: Option<u64>,
    pub configuration: &'a DiffDriveConfiguration,
}

pub(super) struct InitialDiffDriveWheelIdentity<'a> {
    pub(super) id: u64,
    pub(super) kind: EntityKind,
    pub(super) name: &'a str,
    pub(super) parent: Option<u64>,
    pub(super) handle: JointHandle,
    pub(super) definition: &'a JointDefinition,
}

/// Original drive identities, including removed loaded owners, without IO or mutation.
/// Missing loader state differs from a loaded scene with no configured drives.
pub fn initial_diff_drive_configurations_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = InitialDiffDriveIdentity<'_>>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.diff_drive_identities())
}

/// Original configured drive streams, including removed loaded models.
pub fn initial_diff_drive_configurations(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &DiffDriveConfiguration>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.drive_configuration.as_ref()))
}

/// Initial configured controllers paired with their stable loaded joint IDs.
pub fn initial_joint_controller_configurations(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &JointControllerConfiguration)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.controller_configuration
            .as_ref()
            .map(|configuration| (node.id.get(), configuration))
    }))
}

/// Borrowed original controller identity, including its saved parent model ID.
/// The name retains its world scope and does not consult live components.
#[derive(Clone, Copy, Debug)]
pub struct InitialJointControllerIdentity<'a> {
    pub id: u64,
    pub kind: EntityKind,
    pub name: &'a str,
    pub parent: Option<u64>,
    pub configuration: &'a JointControllerConfiguration,
}

/// Original configured joint identities, including removed loaded controllers.
/// Missing loader state differs from a loaded scene with no configured inputs.
/// This borrows the immutable blueprint without IO or runtime mutation.
pub fn initial_joint_controller_configurations_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = InitialJointControllerIdentity<'_>>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.joint_controller_identities())
}

/// Initial stream configuration, including sensors whose runtime entities were removed.
/// The iterator borrows the immutable loader blueprint; it performs no IO.
pub fn initial_imu_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &ImuPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.publication.as_ref()))
}

/// Initial configured lidar streams, including removed original entities.
pub fn initial_lidar_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &LidarPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.lidar_publication.as_ref()))
}

/// Initial lidar identities and metadata, including removed original sensors.
/// The name retains its world scope; publication entity names omit that prefix.
/// This borrows the immutable loader blueprint and performs no IO or mutation.
pub fn initial_lidar_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &LidarPublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.lidar_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial loaded altimeter metadata, including removed original entities.
pub fn initial_altimeter_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &AltimeterPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.altimeter_publication.as_ref()))
}

/// Initial altimeter identities and metadata, including removed original sensors.
/// The name retains its world scope; publication entity names omit that prefix.
/// This borrows the immutable loader blueprint and performs no IO or mutation.
pub fn initial_altimeter_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &AltimeterPublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.altimeter_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial loaded airspeed metadata, including removed original sensors.
pub fn initial_air_speed_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &AirSpeedPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.air_speed_publication.as_ref()))
}

/// Initial air-speed identities and metadata, including removed original sensors.
/// The name retains its world scope; publication entity names omit that prefix.
/// This borrows the immutable loader blueprint and performs no IO or mutation.
pub fn initial_air_speed_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &AirSpeedPublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.air_speed_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial logical-camera metadata, including removed original sensors.
pub fn initial_logical_camera_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &LogicalCameraPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.logical_camera_publication.as_ref()))
}

/// Initial logical-camera identities and metadata, including removed sensors.
/// Names retain the complete WORLD scope; metadata entity names omit that prefix.
/// This borrows the immutable loader blueprint without IO or mutation.
pub fn initial_logical_camera_identities(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &LogicalCameraPublication)>, SceneResetError>
{
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.logical_camera_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial pose configurations paired with stable loaded model identities.
pub fn initial_pose_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &PosePublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.pose_publication.as_ref().map(|p| (node.id.get(), p))))
}

/// Original PosePublisher owners with their immutable loaded kind and full name.
/// Removed owners remain available until the initial scene is replaced.
pub fn initial_pose_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &PosePublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.pose_publication
            .as_ref()
            .map(|publication| (node.id.get(), node.kind, node.name.as_str(), publication))
    }))
}

/// Initial pose-derived odometry configurations and their stable loaded owners.
pub fn initial_ground_truth_odometry_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &GroundTruthOdometryPublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.ground_truth_odometry_publication
            .as_ref()
            .map(|p| (node.id.get(), p))
    }))
}

/// Original odometry owners and metadata, including models removed since load.
pub fn initial_ground_truth_odometry_publications_with_identity(
    sim: &Simulation,
) -> Result<
    impl Iterator<Item = (u64, EntityKind, &str, &GroundTruthOdometryPublication)>,
    SceneResetError,
> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.ground_truth_odometry_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// The configured world input metadata survives removal of the last eligible link.
pub fn initial_apply_link_wrench_configuration(
    sim: &Simulation,
) -> Result<Option<(u64, &ApplyLinkWrenchConfiguration)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().find_map(|node| {
        node.apply_link_wrench_configuration
            .as_ref()
            .map(|p| (node.id.get(), p))
    }))
}

/// Initial loaded pressure metadata, including removed original entities.
pub fn initial_air_pressure_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &AirPressurePublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.air_pressure_publication.as_ref()))
}

/// Initial pressure identities and metadata, including removed original sensors.
/// The name retains its world scope; publication entity names omit that prefix.
/// This borrows the immutable loader blueprint and performs no IO or mutation.
pub fn initial_air_pressure_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &AirPressurePublication)>, SceneResetError>
{
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.air_pressure_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial loaded magnetic streams, including removed original sensors.
pub fn initial_magnetometer_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &MagnetometerPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.magnetometer_publication.as_ref()))
}

/// Initial magnetic identities and metadata, including removed original sensors.
/// The name retains its world scope; publication entity names omit that prefix.
/// This borrows the immutable loader blueprint and performs no IO or mutation.
pub fn initial_magnetometer_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &MagnetometerPublication)>, SceneResetError>
{
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.magnetometer_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Initial joint-state configurations paired with stable loaded model IDs.
pub fn initial_joint_state_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &JointStatePublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.joint_state_publication
            .as_ref()
            .map(|publication| (node.id.get(), publication))
    }))
}

/// Initial joint-state identities and metadata, including removed original models.
/// Names retain their world scope. This borrows the immutable loader blueprint
/// without consulting live components or acquiring publication resources.
pub fn initial_joint_state_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &JointStatePublication)>, SceneResetError>
{
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.joint_state_publication
            .as_ref()
            .map(|metadata| (node.id.get(), node.kind, node.name.as_str(), metadata))
    }))
}

/// Restores the loaded scene in the same Bevy World, then invokes reset handlers.
/// The immutable observer runs before runtime additions retire, matching native
/// reset-time removal observation. Its result is returned after cleanup.
/// Preflight failures precede mutation. A reported reset fault is terminal after
/// reconstruction: pending nodes retire and observation is skipped.
/// A panicking handler/observer invalidates the run.
/// Custom resources survive; custom system state requires an explicit Reset handler.
pub fn reset_loaded_world<R>(
    sim: &mut Simulation,
    observe: impl FnOnce(&Simulation) -> R,
) -> Result<R, SceneResetError> {
    let epoch = sim.validate_reset()?;
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?
        .0
        .clone();
    let initial_ids: BTreeSet<_> = initial.nodes.iter().map(|node| node.id.get()).collect();
    for node in &initial.nodes {
        node.id.validate(sim.world())?;
    }
    let mut current = Vec::new();
    let mut extra = Vec::new();
    let mut parents = Vec::new();
    let mut removed_ids = Vec::new();
    let runtime_nodes = crate::world_spawn::reset_nodes(sim.world())
        .map_err(|_| SceneResetError::RuntimePhysics)?;
    if runtime_nodes.iter().any(|entity| {
        sim.world()
            .get::<EntityId>(*entity)
            .is_none_or(|id| initial_ids.contains(&id.get()))
    }) {
        return Err(SceneResetError::RuntimePhysics);
    }
    for entity in sim.world().iter_entities() {
        let id = entity.get::<EntityId>().map(EntityId::get);
        if let Some(id) = id
            && entity_by_id(sim.world(), id) != Some(entity.id())
        {
            return Err(IdentityError::MovedIdentity.into());
        }
        if entity.contains::<IsResource>()
            || entity.contains::<SystemIdMarker>()
            || entity.contains::<Observer>()
        {
            if entity.contains::<ChildOf>() || id.is_some_and(|id| initial_ids.contains(&id)) {
                return Err(SceneResetError::InfrastructureOwnership);
            }
            continue;
        }
        current.push(entity.id());
        if id.is_none_or(|id| !initial_ids.contains(&id)) {
            if entity.contains::<gz_physics_tpe::Motion>()
                || entity.contains::<tpe::TpeLink>()
                || entity.contains::<gz_physics_tpe::ModelBounds>()
                || entity.contains::<JointHandle>()
                || entity.contains::<crate::articulation::SwitchableArticulation>()
                || entity.contains::<Imu>()
                || (!runtime_nodes.contains(&entity.id())
                    && (entity.contains::<BodyHandle>()
                        || entity.contains::<LinkCenterOfMass>()
                        || entity.contains::<ModelAnchor>()
                        || entity.contains::<AttachedPose>()))
            {
                return Err(SceneResetError::RuntimePhysics);
            }
            let parent = entity.get::<ChildOf>().map(ChildOf::parent);
            let parent_id = parent
                .and_then(|parent| sim.world().get::<EntityId>(parent))
                .map(EntityId::get);
            parents.push((entity.id(), parent, parent_id));
            extra.push(entity.id());
            removed_ids.extend(id);
        }
    }
    let prepared = match &initial.physics {
        InitialPhysics::Dynamic(initial) => {
            if sim.world().contains_resource::<tpe::TpeWorld>() {
                return Err(SceneResetError::ForeignPhysics);
            }
            Some(
                sim.world()
                    .get_resource::<PhysicsBackend>()
                    .ok_or(SceneResetError::MissingPhysics)?
                    .prepare_initial(initial)?,
            )
        }
        #[cfg(feature = "gpu-batch")]
        InitialPhysics::Gpu(owner) => {
            if crate::gpu_scene::physics_owner(sim.world()).as_ref() != Some(owner)
                || sim.world().contains_resource::<PhysicsBackend>()
                || sim.world().contains_resource::<tpe::TpeWorld>()
            {
                return Err(SceneResetError::ForeignPhysics);
            }
            None
        }
        InitialPhysics::Tpe(owner) => {
            let current = sim
                .world()
                .get_resource::<tpe::TpeWorld>()
                .ok_or(SceneResetError::MissingPhysics)?;
            if !Arc::ptr_eq(owner, &current.0) || sim.world().contains_resource::<PhysicsBackend>()
            {
                return Err(SceneResetError::ForeignPhysics);
            }
            None
        }
    };
    let previous_time = sim.elapsed();
    let world = sim.world_mut();
    // Commit physics before replacing any public entities. Worker-backed resets
    // can still fail at their durable commit after the scene preflight succeeds.
    if let Some(prepared) = prepared {
        world
            .resource_mut::<PhysicsBackend>()
            .apply_initial(prepared)?;
    }
    // Detach first so replacing original parents cannot recursively delete additions.
    for entity in &current {
        world.entity_mut(*entity).remove::<ChildOf>();
    }
    // Native restoration removes runtime bodies. Keep their public geometry and
    // final poses for PendingResetRemoval observation, but retire physics/sync
    // bindings before the reset schedule can query the restored backend.
    for entity in &runtime_nodes {
        world
            .entity_mut(*entity)
            .remove::<(BodyHandle, LinkCenterOfMass, ModelAnchor, AttachedPose)>();
    }
    let extras: BTreeSet<_> = extra.iter().copied().collect();
    for entity in current {
        if !extras.contains(&entity) {
            world.entity_mut(entity).despawn();
        }
    }
    let mut restored = BTreeMap::new();
    for node in &initial.nodes {
        let mut entity = world.spawn((
            Name(node.name.clone()),
            LocalName(node.local_name.clone()),
            node.kind,
            node.local,
            node.pose,
        ));
        if let Some(motion) = &node.motion {
            entity.insert(motion.clone());
        }
        if let Some(link) = &node.tpe_link {
            entity.insert(link.clone());
        }
        if let Some(bounds) = &node.tpe_bounds {
            entity.insert(bounds.clone());
        }
        if let Some(joint) = node.joint {
            entity.insert((joint, joints::JointNode));
        }
        if let Some(definition) = &node.joint_definition {
            entity.insert(definition.clone());
        }
        if let Some(configuration) = &node.joint_force {
            entity.insert((configuration.clone(), JointForceCommand::default()));
        }
        if let Some(controller) = &node.controller {
            entity.insert(controller.clone());
        }
        if let Some(configuration) = &node.controller_configuration {
            entity.insert(configuration.clone());
        }
        if let Some(drive) = &node.drive {
            entity.insert(drive.clone());
        }
        if let Some(configuration) = &node.drive_configuration {
            entity.insert(configuration.clone());
        }
        if let Some(sample) = node.universal_joint_sample {
            entity.insert(sample);
        }
        if let Some(sample) = node.ball_joint_sample {
            entity.insert(sample);
        }
        if let Some(sample) = node.joint_sample {
            entity.insert(sample);
        }
        if let Some(body) = node.body {
            entity.insert(BodyHandle(body));
        }
        if let Some(velocity) = node.velocity {
            entity.insert(velocity);
        }
        if let Some(center) = node.center {
            entity.insert(center);
        }
        if let Some(anchor) = &node.anchor {
            entity.insert(anchor.clone());
        }
        if node.attached {
            entity.insert(AttachedPose);
        }
        if let Some(lidar) = &node.lidar {
            entity.insert(lidar.clone());
        }
        if let Some(publication) = &node.lidar_publication {
            entity.insert(publication.clone());
        }
        if let Some(altimeter) = &node.altimeter {
            entity.insert(altimeter.clone());
        }
        if let Some(publication) = &node.altimeter_publication {
            entity.insert(publication.clone());
        }
        if let Some(sensor) = &node.air_speed {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.air_speed_publication {
            entity.insert(publication.clone());
        }
        if node.force_torque_attachment {
            entity.insert(crate::force_torque::ForceTorqueAttachment);
        }
        if let Some(sensor) = &node.force_torque_sensor {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.force_torque_publication {
            entity.insert(publication.clone());
        }
        if let Some(sensor) = &node.contact_sensor {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.contact_publication {
            entity.insert(publication.clone());
        }
        if let Some(binding) = node.contact_collision {
            entity.insert(binding);
        }
        if let Some(sensor) = &node.logical_camera {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.logical_camera_publication {
            entity.insert(publication.clone());
        }
        if let Some(publisher) = &node.pose_publisher {
            entity.insert(publisher.clone());
        }
        if let Some(battery) = &node.battery {
            entity.insert(battery.clone());
        }
        if let Some(publication) = &node.pose_publication {
            entity.insert(publication.clone());
        }
        if let Some(publisher) = &node.ground_truth_odometry_publisher {
            entity.insert(publisher.clone());
        }
        if let Some(publication) = &node.ground_truth_odometry_publication {
            entity.insert(publication.clone());
        }
        if let Some(configuration) = &node.apply_link_wrench_configuration {
            entity.insert(configuration.clone());
        }
        if let Some(air_pressure) = &node.air_pressure {
            entity.insert(air_pressure.clone());
        }
        if let Some(publication) = &node.air_pressure_publication {
            entity.insert(publication.clone());
        }
        if let Some(sensor) = &node.magnetometer {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.magnetometer_publication {
            entity.insert(publication.clone());
        }
        if let Some(publisher) = &node.joint_state_publisher {
            entity.insert(publisher.clone());
        }
        if let Some(publication) = &node.joint_state_publication {
            entity.insert(publication.clone());
        }
        if let Some(imu) = &node.imu {
            entity.insert(imu.clone());
        }
        if let Some(visual) = &node.visual {
            entity.insert(visual.clone());
        }
        if let Some(material) = &node.material {
            entity.insert(material.clone());
        }
        if let Some(geometry) = &node.visual_geometry {
            entity.insert(geometry.clone());
        }
        if let Some(retros) = &node.laser_retros {
            entity.insert(retros.clone());
        }
        if let Some(surface) = &node.surface {
            entity.insert(surface.clone());
        }
        if let Some(properties) = node.link_properties {
            entity.insert(properties);
        }
        if let Some(geometry) = &node.collision_geometry {
            entity.insert(geometry.clone());
        }
        if let Some(density) = node.collision_density {
            entity.insert(density);
        }
        if node.rendering_sensors {
            entity.insert(RenderingSensorsConfiguration);
        }
        if let Some(light) = &node.world_light {
            entity.insert(light.clone());
        }
        if let Some(publication) = &node.publication {
            entity.insert(publication.clone());
        }
        let entity = entity.id();
        restore_id(world, entity, &node.id)
            .expect("same allocator and vacant identities were preflighted");
        restored.insert(node.id.get(), entity);
    }
    for (id, camera) in &initial.cameras {
        world.entity_mut(restored[id]).insert(camera.clone());
    }
    for (id, assembly) in &initial.articulations {
        world.entity_mut(restored[id]).insert(assembly.clone());
    }
    for node in &initial.nodes {
        if let Some(parent) = node.parent {
            world
                .entity_mut(restored[&node.id.get()])
                .insert(ChildOf(restored[&parent]));
        }
    }
    for (entity, parent, parent_id) in parents {
        let parent = parent_id
            .and_then(|id| restored.get(&id).copied())
            .or(parent);
        if let Some(parent) = parent {
            world.entity_mut(entity).insert(ChildOf(parent));
        }
        world.entity_mut(entity).insert(PendingResetRemoval);
    }
    world.insert_resource(Gravity(initial.gravity));
    if let Some(metadata) = &initial.world_physics {
        world.insert_resource(metadata.clone());
    } else {
        world.remove_resource::<crate::WorldPhysics>();
    }
    removed_ids.sort_unstable();
    world.insert_resource(SceneResetInfo {
        previous_time,
        epoch,
        restored_ids: initial_ids.into_iter().collect(),
        removed_ids,
    });
    world.insert_resource(RestoredPhysics { epoch });
    for (id, assembly) in &initial.articulations {
        crate::support_loss_promotion::bind(sim, *id, assembly.root_body);
    }
    crate::imu_lifecycle::install(sim);
    crate::lidar::install(sim);
    crate::altimeter::install(sim);
    crate::air_pressure::install(sim);
    crate::air_speed::install(sim);
    crate::logical_camera::install(sim);
    crate::contact_sensor::install(sim);
    crate::force_torque::install(sim);
    crate::pose_publisher::install(sim);
    crate::odometry_publisher::install(sim);
    crate::linear_battery::install(sim);
    crate::apply_link_wrench::install(sim);
    crate::magnetometer::install(sim);
    crate::joint_lifecycle::install(sim);
    crate::joint_force_lifecycle::install(sim);
    crate::diff_drive::install(sim);
    crate::joint_controller::install(sim);
    crate::joint_state_publisher::install(sim);
    let reset = sim.reset();
    sim.world_mut().remove_resource::<RestoredPhysics>();
    let result = reset
        .map_err(|_| SceneResetError::CommittedReset)
        .map(|_| observe(sim));
    for entity in extra {
        if sim.world().get_entity(entity).is_ok() {
            sim.world_mut().entity_mut(entity).despawn();
        }
    }
    if let Err(error) = crate::lifecycle::retire_unused_systems(sim) {
        sim.world().resource::<StepFault>().report(error);
        return Err(SceneResetError::CommittedReset);
    }
    result
}

#[cfg(test)]
#[path = "../tests/private/initial.rs"]
mod tests;

/// Immutable original contact metadata, including removed sensors restored by reset.
pub fn initial_contact_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &ContactPublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.contact_publication.as_ref()))
}
/// Immutable original contact sensor identities; names include world scope.
pub fn initial_contact_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &ContactPublication)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.contact_publication
            .as_ref()
            .map(|m| (node.id.get(), node.kind, node.name.as_str(), m))
    }))
}

/// Immutable original force-torque metadata, including sensors restored after removal.
pub fn initial_force_torque_publications(
    sim: &Simulation,
) -> Result<impl Iterator<Item = &ForceTorquePublication>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .0
        .nodes
        .iter()
        .filter_map(|node| node.force_torque_publication.as_ref()))
}
/// Names include world scope; these records are independent of live ECS mutations.
pub fn initial_force_torque_publications_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, EntityKind, &str, &ForceTorquePublication)>, SceneResetError>
{
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.nodes.iter().filter_map(|node| {
        node.force_torque_publication
            .as_ref()
            .map(|m| (node.id.get(), node.kind, node.name.as_str(), m))
    }))
}
pub(super) fn owns_force_torque_sensor(
    world: &World,
    entity: Entity,
    sensor: &crate::force_torque::ForceTorqueSensor,
) -> bool {
    let Some(id) = world.get::<EntityId>(entity).map(EntityId::get) else {
        return false;
    };
    let Some(scene) = world.get_resource::<InitialScene>() else {
        return false;
    };
    let Ok(index) = scene
        .0
        .nodes
        .binary_search_by_key(&id, |node| node.id.get())
    else {
        return false;
    };
    let node = &scene.0.nodes[index];
    node.force_torque_sensor
        .as_ref()
        .is_some_and(|s| crate::force_torque::same_binding(s, sensor))
        && world.get::<Name>(entity).is_some_and(|n| n.0 == node.name)
        && world
            .get::<LocalName>(entity)
            .is_some_and(|n| n.0 == node.local_name)
        && world.get::<LocalPose>(entity).is_some_and(|p| {
            p.0.translation == node.local.0.translation && p.0.rotation == node.local.0.rotation
        })
        && world
            .get::<ChildOf>(entity)
            .and_then(|p| world.get::<EntityId>(p.parent()))
            .map(EntityId::get)
            == node.parent
}
