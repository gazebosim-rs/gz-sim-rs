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
    #[error("initial TPE scene belongs to a different backend")]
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
    velocity_control: Option<crate::velocity_control::Controller>,
    velocity_configuration: Option<VelocityControlConfiguration>,
    drive: Option<crate::diff_drive::Drive>,
    controller: Option<crate::joint_controller::Controller>,
    controller_configuration: Option<JointControllerConfiguration>,
    drive_configuration: Option<DiffDriveConfiguration>,
    joint_sample: Option<JointSample>,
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
    logical_camera: Option<crate::logical_camera::LogicalCamera>,
    logical_camera_publication: Option<LogicalCameraPublication>,
    pose_publisher: Option<crate::pose_publisher::Publisher>,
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
    collision_density: Option<CollisionDensity>,
    rendering_sensors: bool,
    world_light: Option<WorldLight>,
}

enum InitialPhysics {
    Dynamic(InitialPhysicsState),
    Tpe(Arc<()>),
}

struct Blueprint {
    nodes: Vec<Node>,
    cameras: Vec<(u64, CameraSensor)>,
    physics: InitialPhysics,
    gravity: [f64; 3],
    world_physics: Option<crate::WorldPhysics>,
}

#[derive(Resource)]
pub(super) struct InitialScene(Arc<Blueprint>);
impl InitialScene {
    pub(super) fn owns_backend(&self, backend: &PhysicsBackend) -> bool {
        matches!(&self.0.physics, InitialPhysics::Dynamic(initial) if backend.owns_initial_state(initial))
    }

    pub(super) fn velocity_control_identities(
        &self,
    ) -> impl Iterator<Item = InitialVelocityControlIdentity<'_>> {
        self.0.nodes.iter().filter_map(|node| {
            node.velocity_configuration.as_ref().map(|configuration| {
                InitialVelocityControlIdentity {
                    id: node.id.get(),
                    kind: node.kind,
                    name: node.name.as_str(),
                    parent: node.parent,
                    configuration,
                }
            })
        })
    }
    pub(super) fn velocity_control_blueprint(
        &self,
        id: u64,
    ) -> Option<&crate::velocity_control::Controller> {
        self.0
            .nodes
            .iter()
            .find(|n| n.id.get() == id)?
            .velocity_control
            .as_ref()
    }

    pub(super) fn diff_drive_identities(
        &self,
    ) -> impl Iterator<Item = InitialDiffDriveIdentity<'_>> {
        self.0.nodes.iter().filter_map(|node| {
            node.drive_configuration
                .as_ref()
                .map(|configuration| InitialDiffDriveIdentity {
                    id: node.id.get(),
                    kind: node.kind,
                    name: node.name.as_str(),
                    parent: node.parent,
                    configuration,
                })
        })
    }

    pub(super) fn diff_drive_blueprint(&self, id: u64) -> Option<&crate::diff_drive::Drive> {
        self.0
            .nodes
            .iter()
            .find(|node| node.id.get() == id)?
            .drive
            .as_ref()
    }

    pub(super) fn diff_drive_wheel_identity(
        &self,
        model: u64,
        joint: gz_physics::JointId,
    ) -> Option<InitialDiffDriveWheelIdentity<'_>> {
        self.0.nodes.iter().find_map(|node| {
            let handle = node.joint?;
            if node.parent != Some(model) || handle.id() != joint {
                return None;
            }
            Some(InitialDiffDriveWheelIdentity {
                id: node.id.get(),
                kind: node.kind,
                name: node.name.as_str(),
                parent: node.parent,
                handle,
                definition: node.joint_definition.as_ref()?,
            })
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
        InitialPhysics::Tpe(owner) => world
            .get_resource::<tpe::TpeWorld>()
            .is_some_and(|current| Arc::ptr_eq(owner, &current.0)),
    }
}

// A live handle is not sufficient: swapping two valid handles must not redirect
// an entity-state edit to another loaded body's native state.
pub(super) fn owns_loaded_body(world: &World, link_id: u64, body: BodyId) -> bool {
    world.get_resource::<InitialScene>().is_some_and(|scene| {
        scene
            .0
            .nodes
            .iter()
            .any(|node| node.id.get() == link_id && node.body == Some(body))
    })
}

// Route by construction membership, never by a mutable current child count. A
// damaged compound must not become an apparently admissible singleton.
pub(super) fn original_compound_model(world: &World, id: u64) -> bool {
    world.get_resource::<InitialScene>().is_some_and(|scene| {
        let links: BTreeSet<_> = scene
            .0
            .nodes
            .iter()
            .filter(|node| node.parent == Some(id) && node.kind == EntityKind::Link)
            .map(|node| node.id.get())
            .collect();
        scene
            .0
            .nodes
            .iter()
            .filter(|node| {
                node.kind == EntityKind::Collision
                    && node.parent.is_some_and(|parent| links.contains(&parent))
            })
            .count()
            >= 2
    })
}

pub(super) fn matches_compound_world_edit(world: &World, id: u64) -> bool {
    let Some(scene) = world.get_resource::<InitialScene>() else {
        return false;
    };
    let nodes = &scene.0.nodes;
    let Some(model) = nodes.iter().find(|node| node.id.get() == id) else {
        return false;
    };
    let children: Vec<_> = nodes
        .iter()
        .filter(|node| node.parent == Some(id))
        .collect();
    if model.kind != EntityKind::Model || children.len() != 1 {
        return false;
    }
    let link = children[0];
    let attached: Vec<_> = nodes
        .iter()
        .filter(|node| node.parent == Some(link.id.get()))
        .collect();
    let collisions = attached
        .iter()
        .filter(|node| node.kind == EntityKind::Collision)
        .count();
    if link.kind != EntityKind::Link
        || !(2..=16).contains(&collisions)
        || attached.len() != collisions + 1
        || attached
            .iter()
            .filter(|node| node.kind == EntityKind::Visual)
            .count()
            != 1
        || !identity(Transform {
            translation: link.local.0.translation,
            rotation: link.local.0.rotation,
        })
        || link.body.is_none()
    {
        return false;
    }
    let matches = |node: &Node, pin_local: bool| {
        let Some(entity) = entity_by_id(world, node.id.get()) else {
            return false;
        };
        node.id.validate(world).is_ok()
            && world.get::<EntityKind>(entity) == Some(&node.kind)
            && world.get::<BodyHandle>(entity).map(BodyHandle::id) == node.body
            && world.entity(entity).contains::<AttachedPose>() == node.attached
            && world
                .get::<Name>(entity)
                .is_some_and(|name| name.0 == node.name)
            && world
                .get::<LocalName>(entity)
                .is_some_and(|name| name.0 == node.local_name)
            && world
                .get::<ChildOf>(entity)
                .and_then(|parent| world.get::<EntityId>(parent.parent()))
                .map(EntityId::get)
                == node.parent
            && (!pin_local
                || world.get::<LocalPose>(entity).is_some_and(|pose| {
                    pose.0.translation == node.local.0.translation
                        && pose.0.rotation == node.local.0.rotation
                }))
    };
    let Some(parent) = model
        .parent
        .and_then(|id| nodes.iter().find(|node| node.id.get() == id))
    else {
        return false;
    };
    if parent.kind != EntityKind::World
        || !matches(parent, false)
        || !matches(model, false)
        || !matches(link, false)
    {
        return false;
    }
    let model_entity = entity_by_id(world, id).expect("matched model identity");
    let link_entity = entity_by_id(world, link.id.get()).expect("matched link identity");
    // Canonical-link synchronization recomposes this identity frame in f64.
    // Use the existing link admission domain; attached child locals stay exact.
    if world
        .get::<Children>(model_entity)
        .is_none_or(|current| current.len() != 1 || current[0] != link_entity)
        || !world.get::<LocalPose>(link_entity).is_some_and(|pose| {
            identity(Transform {
                translation: pose.0.translation,
                rotation: pose.0.rotation,
            })
        })
        || world.get::<BodyHandle>(link_entity).map(BodyHandle::id) != link.body
        || world
            .get::<LinkCenterOfMass>(link_entity)
            .map(|center| center.0)
            != link.center.map(|center| center.0)
    {
        return false;
    }
    let Some(current) = world.get::<Children>(link_entity) else {
        return false;
    };
    if current.len() != attached.len() {
        return false;
    }
    for node in attached {
        if !matches(node, true)
            || !node.attached
            || nodes
                .iter()
                .any(|child| child.parent == Some(node.id.get()))
        {
            return false;
        }
        let entity = entity_by_id(world, node.id.get()).expect("matched child identity");
        if !current.contains(&entity)
            || !world.entity(entity).contains::<AttachedPose>()
            || world
                .get::<Children>(entity)
                .is_some_and(|children| !children.is_empty())
        {
            return false;
        }
        if node.kind == EntityKind::Visual
            && !node.visual_geometry.as_ref().is_some_and(|original| {
                world
                    .get::<VisualGeometry>(entity)
                    .is_some_and(|current| Arc::ptr_eq(&original.0, &current.0))
            })
        {
            return false;
        }
    }
    true
}

pub(super) fn capture(sim: &mut Simulation) {
    let world = sim.world();
    let mut nodes = Vec::new();
    let mut cameras = Vec::new();
    for entity in world.iter_entities().filter(|e| e.contains::<EntityKind>()) {
        let id = reserve_id(world, entity.id()).expect("loader assigned every scene identity");
        if let Some(camera) = entity.get::<CameraSensor>() {
            cameras.push((id.get(), camera.clone()));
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
            velocity_control: entity.get::<crate::velocity_control::Controller>().cloned(),
            velocity_configuration: entity.get::<VelocityControlConfiguration>().cloned(),
            drive: entity.get::<crate::diff_drive::Drive>().cloned(),
            controller: entity.get::<crate::joint_controller::Controller>().cloned(),
            controller_configuration: entity.get::<JointControllerConfiguration>().cloned(),
            drive_configuration: entity.get::<DiffDriveConfiguration>().cloned(),
            joint_sample: entity.get::<JointSample>().copied(),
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
            logical_camera: entity
                .get::<crate::logical_camera::LogicalCamera>()
                .cloned(),
            logical_camera_publication: entity.get::<LogicalCameraPublication>().cloned(),
            pose_publisher: entity.get::<crate::pose_publisher::Publisher>().cloned(),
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
            collision_density: entity.get::<CollisionDensity>().copied(),
            rendering_sensors: entity.contains::<RenderingSensorsConfiguration>(),
            world_light: entity.get::<WorldLight>().cloned(),
        });
    }
    nodes.sort_by_key(|node| node.id.get());
    let initial = Blueprint {
        nodes,
        cameras,
        physics: if let Some(backend) = world.get_resource::<PhysicsBackend>() {
            InitialPhysics::Dynamic(backend.initial_state())
        } else {
            InitialPhysics::Tpe(world.resource::<tpe::TpeWorld>().0.clone())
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

/// Original immutable model identity, retained after loaded owner removal.
#[derive(Clone, Copy, Debug)]
pub struct InitialVelocityControlIdentity<'a> {
    pub id: u64,
    pub kind: EntityKind,
    pub name: &'a str,
    pub parent: Option<u64>,
    pub configuration: &'a VelocityControlConfiguration,
}

/// Original configurations; absence differs from missing loaded-scene state.
pub fn initial_velocity_control_configurations(
    sim: &Simulation,
) -> Result<impl Iterator<Item = (u64, &VelocityControlConfiguration)>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial
        .velocity_control_identities()
        .map(|row| (row.id, row.configuration)))
}

/// Read original model identity and configuration, including removed owners.
pub fn initial_velocity_control_configurations_with_identity(
    sim: &Simulation,
) -> Result<impl Iterator<Item = InitialVelocityControlIdentity<'_>>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.velocity_control_identities())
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

/// Immutable loaded-camera identity, including cameras removed from the live world.
/// `default_image_topic` is the raw typed parent chain before topic normalization
/// or remapping. The sensor Arc is the original loader-owned metadata.
pub struct InitialCameraOutputIdentity<'a> {
    pub id: u64,
    pub kind: EntityKind,
    pub scoped_name: &'a str,
    pub sensor: &'a CameraSensor,
    pub default_image_topic: String,
}

/// Borrow original camera metadata without consulting live entities or doing IO.
/// A bare simulation returns MissingInitialState; a loaded camera-free scene
/// returns an empty iterator. Removal and metadata edits cannot rewrite it.
pub fn initial_camera_output_identities(
    sim: &Simulation,
) -> Result<impl Iterator<Item = InitialCameraOutputIdentity<'_>>, SceneResetError> {
    let initial = sim
        .world()
        .get_resource::<InitialScene>()
        .ok_or(SceneResetError::MissingInitialState)?;
    Ok(initial.0.cameras.iter().map(move |(id, sensor)| {
        let node = initial
            .0
            .nodes
            .iter()
            .find(|node| node.id.get() == *id)
            .expect("captured camera belongs to the loader blueprint");
        let mut chain = vec![node];
        let mut parent = node.parent;
        while let Some(id) = parent {
            let node = initial
                .0
                .nodes
                .iter()
                .find(|node| node.id.get() == id)
                .expect("captured parent belongs to the loader blueprint");
            chain.push(node);
            parent = node.parent;
        }
        let mut topic = String::new();
        for node in chain.into_iter().rev() {
            let kind = match node.kind {
                EntityKind::World => "world",
                EntityKind::Model => "model",
                EntityKind::Link => "link",
                EntityKind::Sensor => "sensor",
                _ => unreachable!("loader camera ancestry is world/model/link/sensor"),
            };
            topic.push_str(&format!("/{kind}/{}", node.local_name));
        }
        topic.push_str("/image");
        InitialCameraOutputIdentity {
            id: *id,
            kind: node.kind,
            scoped_name: &node.name,
            sensor,
            default_image_topic: topic,
        }
    }))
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
        if let Some(controller) = &node.velocity_control {
            entity.insert(controller.clone());
        }
        if let Some(configuration) = &node.velocity_configuration {
            entity.insert(configuration.clone());
        }
        if let Some(drive) = &node.drive {
            entity.insert(drive.clone());
        }
        if let Some(configuration) = &node.drive_configuration {
            entity.insert(configuration.clone());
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
        if let Some(sensor) = &node.logical_camera {
            entity.insert(sensor.clone());
        }
        if let Some(publication) = &node.logical_camera_publication {
            entity.insert(publication.clone());
        }
        if let Some(publisher) = &node.pose_publisher {
            entity.insert(publisher.clone());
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
        if let Some(properties) = node.link_properties {
            entity.insert(properties);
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
    if let Some(prepared) = prepared {
        world
            .resource_mut::<PhysicsBackend>()
            .apply_initial(prepared)
            .expect("exclusive transaction retained the preflighted backend");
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
    crate::imu_lifecycle::install(sim);
    crate::lidar::install(sim);
    crate::altimeter::install(sim);
    crate::air_pressure::install(sim);
    crate::air_speed::install(sim);
    crate::logical_camera::install(sim);
    crate::pose_publisher::install(sim);
    crate::odometry_publisher::install(sim);
    crate::apply_link_wrench::install(sim);
    crate::magnetometer::install(sim);
    crate::joint_lifecycle::install(sim);
    crate::joint_force_lifecycle::install(sim);
    crate::velocity_control::install(sim);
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

#[cfg(test)]
mod compound_edit_tests {
    use super::*;
    use crate::{ModelState, WorldEditError, model_state, set_model_state};

    fn loaded(
        collisions: usize,
        sensor: bool,
        link_pose: &str,
        extra_link: bool,
        controlled: bool,
    ) -> Simulation {
        let children: String=(0..collisions).map(|i| format!("<collision name='c{i}'><pose>{} 0 0 0 0 0</pose><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>",i*2)).collect();
        let control = if controlled {
            "<plugin filename='gz-sim-velocity-control-system' name='gz::sim::systems::VelocityControl'/>"
        } else {
            ""
        };
        let sensor = if sensor {
            "<sensor name='imu' type='imu'><always_on>true</always_on><update_rate>100</update_rate></sensor>"
        } else {
            ""
        };
        let extra = if extra_link {
            "<link name='other'><collision name='c'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link>"
        } else {
            ""
        };
        let xml = format!(
            "<sdf version='1.12'><world name='w'><gravity>0 0 0</gravity><physics name='p' type='ode'><max_step_size>0.001</max_step_size></physics><model name='rig'>{control}<link name='body'><pose>{link_pose}</pose><inertial><mass>2</mass><inertia><ixx>2</ixx><iyy>3</iyy><izz>4</izz></inertia></inertial>{children}<visual name='view'><geometry><box><size>1 1 1</size></box></geometry></visual>{sensor}</link>{extra}</model></world></sdf>"
        );
        load_world_with_sdf_step(
            &xml,
            "compound-edit-private",
            "w",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap()
    }
    fn id(sim: &Simulation, name: &str) -> u64 {
        sim.world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get()
    }
    fn request() -> ModelState {
        ModelState {
            translation: [4., 5., 6.],
            rotation: [0., 0., 0., 1.],
            linear_velocity: [1., 2., 3.],
            angular_velocity: [0.25, -0.5, 0.75],
        }
    }

    #[test]
    fn compound_edit_original_reservations_center_and_attachment_refusals_preserve_pending_state() {
        for fault in 0..7 {
            let mut sim = loaded(2, false, "0 0 0 0 0 0", false, true);
            let rig = id(&sim, "w::rig");
            let link = entity_by_id(sim.world(), id(&sim, "w::rig::body")).unwrap();
            let child = entity_by_id(sim.world(), id(&sim, "w::rig::body::c1")).unwrap();
            let body = sim.world().get::<BodyHandle>(link).unwrap().id();
            assert!(original_compound_model(sim.world(), rig));
            assert!(matches_compound_world_edit(sim.world(), rig));
            assert!(model_state(&sim, rig).is_ok());
            crate::set_velocity_control_command(&mut sim, rig, [2., 0., 0.], [0.; 3]).unwrap();
            let before = sim.world().resource::<PhysicsBackend>().state(body);
            let mut identities: Vec<_> = sim
                .world()
                .iter_entities()
                .filter_map(|e| e.get::<EntityId>().map(|id| (id.get(), e.id())))
                .collect();
            identities.sort_unstable();
            let original_link_local = *sim.world().get::<LocalPose>(link).unwrap();
            let clock = (sim.elapsed(), sim.epoch());
            let mut original = None;
            match fault {
                0 => {
                    sim.world_mut().entity_mut(child).remove::<AttachedPose>();
                }
                1 => {
                    assert!(sim.world().get::<LinkCenterOfMass>(link).is_none());
                    sim.world_mut()
                        .entity_mut(link)
                        .insert(LinkCenterOfMass([0.25, 0., 0.]));
                }
                2 => {
                    original = sim.world_mut().remove_resource::<InitialScene>();
                }
                3 => {
                    let mut foreign = loaded(2, false, "0 0 0 0 0 0", false, true);
                    let wrong = foreign
                        .world_mut()
                        .remove_resource::<InitialScene>()
                        .unwrap();
                    original = sim.world_mut().remove_resource::<InitialScene>();
                    sim.world_mut().insert_resource(wrong);
                }
                4 => {
                    let model = entity_by_id(sim.world(), rig).unwrap();
                    sim.world_mut().entity_mut(model).insert(AttachedPose);
                }
                5 => {
                    sim.world_mut().entity_mut(link).insert(AttachedPose);
                }
                _ => {
                    let mut drift = original_link_local;
                    drift.0.translation[0] = 2. * POSE_TOLERANCE;
                    sim.world_mut().entity_mut(link).insert(drift);
                }
            }
            assert!(
                !matches_compound_world_edit(sim.world(), rig),
                "fault {fault}"
            );
            assert!(model_state(&sim, rig).is_err());
            assert!(set_model_state(&mut sim, rig, request()).is_err());
            assert_eq!(sim.world().resource::<PhysicsBackend>().state(body), before);
            let mut current_identities: Vec<_> = sim
                .world()
                .iter_entities()
                .filter_map(|e| e.get::<EntityId>().map(|id| (id.get(), e.id())))
                .collect();
            current_identities.sort_unstable();
            assert_eq!(current_identities.len(), identities.len());
            assert_eq!(current_identities, identities);
            assert_eq!((sim.elapsed(), sim.epoch()), clock);
            match fault {
                0 => {
                    sim.world_mut().entity_mut(child).insert(AttachedPose);
                }
                1 => {
                    sim.world_mut()
                        .entity_mut(link)
                        .remove::<LinkCenterOfMass>();
                }
                2 | 3 => {
                    sim.world_mut().insert_resource(original.unwrap());
                }
                4 => {
                    let model = entity_by_id(sim.world(), rig).unwrap();
                    sim.world_mut().entity_mut(model).remove::<AttachedPose>();
                }
                5 => {
                    sim.world_mut().entity_mut(link).remove::<AttachedPose>();
                }
                _ => {
                    sim.world_mut().entity_mut(link).insert(original_link_local);
                }
            }
            assert!(matches_compound_world_edit(sim.world(), rig));
            assert!(crate::velocity_control_binding_matches(&sim, rig));
            // Repairing the test's one-field drift cannot consume a pending command.
            sim.step_exact(1).unwrap();
            assert_eq!(
                sim.world()
                    .resource::<PhysicsBackend>()
                    .state(body)
                    .unwrap()
                    .velocity,
                [0.; 3]
            );
            sim.step_exact(1).unwrap();
            assert_eq!(
                sim.world()
                    .resource::<PhysicsBackend>()
                    .state(body)
                    .unwrap()
                    .velocity,
                [2., 0., 0.]
            );
        }
    }

    #[test]
    fn compound_edit_helper_original_domains_and_late_state_failures_remain_atomic() {
        let plain = Simulation::new(Duration::from_millis(1)).unwrap();
        assert!(!original_compound_model(plain.world(), 1));
        assert!(!matches_compound_world_edit(plain.world(), 1));
        for (count, sensor, pose, multilink) in [
            (1, false, "0 0 0 0 0 0", false),
            (2, true, "0 0 0 0 0 0", false),
            (2, false, "0.25 0 0 0 0 0", false),
            (2, false, "0 0 0 0 0 0", true),
        ] {
            let sim = loaded(count, sensor, pose, multilink, false);
            let rig = id(&sim, "w::rig");
            assert!(!matches_compound_world_edit(sim.world(), rig));
            if count == 1 {
                assert!(model_state(&sim, rig).is_ok());
            } else {
                assert!(model_state(&sim, rig).is_err());
            }
            assert!(!matches_compound_world_edit(sim.world(), u64::MAX));
            assert!(!matches_compound_world_edit(
                sim.world(),
                id(&sim, "w::rig::body")
            ));
        }
        // Fixed-body validation rejects finite nonzero velocities only after
        // complete hierarchy and attached-pose preflight.
        let xml = "<sdf version='1.12'><world name='w'><model name='rig'><static>true</static><link name='body'><collision name='a'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision><collision name='b'><pose>2 0 0 0 0 0</pose><geometry><box><size>1 1 1</size></box></geometry></collision><visual name='view'><geometry><box><size>1 1 1</size></box></geometry></visual></link></model></world></sdf>";
        let mut fixed = load_world_with_sdf_step(
            xml,
            "fixed-atomic",
            "w",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let rig = id(&fixed, "w::rig");
        let before = model_state(&fixed, rig).unwrap();
        assert!(matches!(
            set_model_state(&mut fixed, rig, request()),
            Err(WorldEditError::Physics(PhysicsError::InvalidValue))
        ));
        assert_eq!(model_state(&fixed, rig).unwrap(), before);
        assert_eq!(fixed.elapsed(), Duration::ZERO);
        // Original, admitted visual offset: only the requested composition
        // overflows f32 presentation space, after the earlier children fit.
        let late_xml = xml.replacen("<static>true</static>", "", 1).replacen(
            "<visual name='view'>",
            "<visual name='view'><pose>3e38 0 0 0 0 0</pose>",
            1,
        );
        let mut late = load_world_with_sdf_step(
            &late_xml,
            "late-visual-atomic",
            "w",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let rig = id(&late, "w::rig");
        assert!(matches_compound_world_edit(late.world(), rig));
        let before = model_state(&late, rig).unwrap();
        let link = entity_by_id(late.world(), id(&late, "w::rig::body")).unwrap();
        let body = late.world().get::<BodyHandle>(link).unwrap().id();
        let native = late.world().resource::<PhysicsBackend>().state(body);
        let mut request = request();
        request.translation = [3e38, 0., 0.];
        assert!(matches!(
            set_model_state(&mut late, rig, request),
            Err(WorldEditError::InvalidState)
        ));
        assert_eq!(model_state(&late, rig).unwrap(), before);
        assert_eq!(
            late.world().resource::<PhysicsBackend>().state(body),
            native
        );
        assert_eq!(late.elapsed(), Duration::ZERO);
    }
}
