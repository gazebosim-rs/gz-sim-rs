// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Ideal reaction sensing at one world-mounted Rapier hinge or fixed joint origin.
use super::*;
use gz_physics::JointId;
use gz_sim_core::entity_by_id;
use sdformat::{ForceTorqueFrame, ForceTorqueMeasureDirection};

#[derive(Component, Debug, Clone, PartialEq)]
pub struct ForceTorquePublication {
    pub entity_name: String,
    pub topic: String,
    /// Orientation frame only. The measured moment is always about the joint origin.
    pub frame_id: String,
}
#[derive(Component, Debug, Clone, Copy, PartialEq)]
pub struct ForceTorqueSample {
    pub time: Duration,
    pub epoch: u64,
    pub force: [f64; 3],
    pub torque: [f64; 3],
}
// Pose ownership survives removal of the sampling component.
#[derive(Component)]
pub(super) struct ForceTorqueAttachment;

#[derive(Component, Clone)]
pub(super) struct ForceTorqueSensor {
    schedule: SampleSchedule,
    owner: u64,
    joint: u64,
    native: JointId,
    child: u64,
    body: BodyId,
    sensor_in_child: WorldPose,
    frame: ForceTorqueFrame,
    direction: ForceTorqueMeasureDirection,
    publication: ForceTorquePublication,
}
#[derive(Resource)]
pub(super) struct Installed;
#[derive(Resource)]
struct Interest(bool);

pub(super) fn blocks_inputs(world: &World) -> bool {
    world.contains_resource::<Installed>()
}
fn selected(model: &Model) -> bool {
    model.joints.iter().any(|j| !j.sensors.is_empty()) || model.models.iter().any(selected)
}
fn valid_topic(topic: &str) -> bool {
    topic.starts_with('/')
        && topic.len() > 1
        && topic.len() <= 65535
        && !topic
            .bytes()
            .any(|b| b.is_ascii_control() || b.is_ascii_whitespace())
        && !["~", "//", "@", ":="]
            .iter()
            .any(|part| topic.contains(part))
}
fn topic(sensor: &sdformat::Sensor, world: &str, model: &str, joint: &str) -> String {
    if sensor.topic.is_empty() || sensor.topic == "__default__" {
        format!(
            "/world/{world}/model/{model}/joint/{joint}/sensor/{}/wrench",
            sensor.name
        )
    } else {
        sensor.topic.clone()
    }
}
/// Entire selected shape is checked before constructing a simulation or physics body.
pub(super) fn preflight(
    sdf: &Sdf,
    world: &sdformat::World,
    engine: PhysicsEngine,
) -> Result<bool, LoadError> {
    if !world.models.iter().any(selected) {
        return Ok(false);
    }
    let feature =
        "force-torque sensor requires one ideal world-mounted Rapier hinge or fixed joint";
    require(
        engine == PhysicsEngine::Rapier && world.models.len() == 1 && world.plugins.is_empty(),
        &world.name,
        feature,
    )?;
    let model = &world.models[0];
    require(
        !model.is_static
            && model.models.is_empty()
            && model.links.len() == 1
            && model.joints.len() == 1
            && model.plugins.is_empty(),
        &model.scoped_name,
        feature,
    )?;
    let link = &model.links[0];
    let joint = &model.joints[0];
    let joint_name = format!("{}::{}", model.scoped_name, joint.name);
    require(
        link.sensors.is_empty()
            && link.plugins.is_empty()
            && link.velocity_decay.is_none()
            && link.collisions.len() == 1
            && matches!(
                link.collisions[0].geometry,
                Geometry::Sphere { .. }
                    | Geometry::Box { .. }
                    | Geometry::Cylinder { .. }
                    | Geometry::Capsule { .. }
            ),
        &link.scoped_name,
        feature,
    )?;
    require(
        matches!(
            joint.kind,
            sdformat::JointKind::Revolute | sdformat::JointKind::Fixed
        ) && joint.axis2.is_none()
            && joint.physics_xml.is_none()
            && joint.sensors.len() == 1
            && sdf.resolve_name(&model.scoped_name, &joint.parent)? == world.name
            && sdf.resolve_name(&model.scoped_name, &joint.child)? == link.scoped_name,
        &joint_name,
        feature,
    )?;
    require(
        if joint.kind == sdformat::JointKind::Fixed {
            joint.axis.is_none()
        } else {
            joint.axis.as_ref().is_some_and(|a| {
                a.lower == f64::NEG_INFINITY
                    && a.upper == f64::INFINITY
                    && a.dynamics.damping == 0.0
                    && a.dynamics.friction == 0.0
                    && a.dynamics.spring_stiffness == 0.0
                    && a.dynamics.spring_reference == 0.0
                    && a.mimic.is_none()
            })
        },
        &joint_name,
        feature,
    )?;
    let sensor = &joint.sensors[0];
    let name = format!("{joint_name}::{}", sensor.name);
    let config = sensor
        .force_torque()
        .ok_or_else(|| LoadError::Unsupported {
            entity: name.clone(),
            feature,
        })?;
    require(
        sensor.kind == "force_torque"
            && sensor.effective_type() == Some(sdformat::SensorType::ForceTorque)
            && config.force == [sdformat::Noise::default(); 3]
            && config.torque == [sdformat::Noise::default(); 3]
            && !sensor.visualize
            && !sensor.enable_metrics
            && sensor.plugins.is_empty()
            && sensor.extensions.is_empty()
            && sensor.frame_id.is_empty()
            && sensor.gz_frame_id.is_none(),
        &name,
        feature,
    )?;
    SampleSchedule::new(sensor.update_rate).map_err(|_| LoadError::Unsupported {
        entity: name.clone(),
        feature: "force-torque sensor rate",
    })?;
    require(
        valid_topic(&topic(sensor, &world.name, &model.name, &joint.name)),
        &name,
        "force-torque sensor topic",
    )?;
    sdf.resolve_pose(
        &sensor.pose,
        &model.scoped_name,
        &joint_name,
        &link.scoped_name,
    )?;
    Ok(true)
}

pub(super) fn spawn(
    sdf: &Sdf,
    model: &Model,
    context: &SceneContext<'_>,
    sim: &mut Simulation,
    backend: &PhysicsBackend,
) -> Result<(), LoadError> {
    for joint in &model.joints {
        if joint.sensors.is_empty() {
            continue;
        }
        let sensor = &joint.sensors[0];
        let config = sensor
            .force_torque()
            .expect("complete force-torque preflight");
        let joint_name = format!("{}::{}", model.scoped_name, joint.name);
        let parent = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == joint_name))
            .expect("constructed joint");
        let handle = *parent
            .get::<JointHandle>()
            .expect("constructed joint handle");
        let joint_id = parent.get::<EntityId>().expect("joint identity").get();
        let parent = parent.id();
        let child = entity_by_id(sim.world(), handle.child()).expect("constructed child");
        let body = sim
            .world()
            .get::<BodyHandle>(child)
            .expect("constructed body")
            .id();
        backend
            .downcast_ref::<RapierBackend>()
            .expect("admitted Rapier")
            .validate_joint_reaction_sensor(handle.id())?;
        let name = format!("{joint_name}::{}", sensor.name);
        let local = sdf.resolve_pose(&sensor.pose, &model.scoped_name, &joint_name, &joint_name)?;
        let pose =
            sdf.resolve_pose(&sensor.pose, &model.scoped_name, &joint_name, context.world)?;
        let sensor_in_child = sdf
            .resolve_pose(
                &sensor.pose,
                &model.scoped_name,
                &joint_name,
                &model.links[0].scoped_name,
            )?
            .into();
        let entity = spawn_node(sim, Some(parent), &name, EntityKind::Sensor, local, pose)?;
        let entity_name = name
            .strip_prefix(&format!("{}::", context.world))
            .expect("world scope")
            .to_owned();
        let frame_id = match config.frame {
            ForceTorqueFrame::Parent => context.world.to_owned(),
            ForceTorqueFrame::Child => format!("{}::{}", model.name, model.links[0].name),
            ForceTorqueFrame::Sensor => entity_name.clone(),
        };
        let publication = ForceTorquePublication {
            entity_name,
            topic: topic(sensor, context.world, &model.name, &joint.name),
            frame_id,
        };
        let owner = sim
            .world()
            .get::<EntityId>(entity)
            .expect("sensor identity")
            .get();
        sim.world_mut().entity_mut(entity).insert((
            AttachedPose,
            ForceTorqueAttachment,
            publication.clone(),
            ForceTorqueSensor {
                schedule: SampleSchedule::new(sensor.update_rate).expect("preflight rate"),
                owner,
                joint: joint_id,
                native: handle.id(),
                child: handle.child(),
                body,
                sensor_in_child,
                frame: config.frame,
                direction: config.measure_direction,
                publication,
            },
        ));
    }
    Ok(())
}

pub fn set_force_torque_interest(
    sim: &mut Simulation,
    connected: impl IntoIterator<Item = Entity>,
) {
    if !sim.world().contains_resource::<Installed>() {
        return;
    }
    let enabled = connected
        .into_iter()
        .any(|e| sim.world().get::<ForceTorqueSensor>(e).is_some());
    sim.world_mut().insert_resource(Interest(enabled));
    if !enabled {
        clear_samples_and_demand(sim.world_mut());
    }
}
/// Detach the external interest policy; standalone Scene acquisition resumes.
pub fn clear_force_torque_interest(sim: &mut Simulation) {
    sim.world_mut().remove_resource::<Interest>();
    clear_samples_and_demand(sim.world_mut());
}
fn clear_samples_and_demand(world: &mut World) {
    let samples: Vec<_> = world
        .iter_entities()
        .filter(|e| e.contains::<ForceTorqueSample>())
        .map(|e| e.id())
        .collect();
    for entity in samples {
        world.entity_mut(entity).remove::<ForceTorqueSample>();
    }
    // The observer belongs to the loaded physics owner, not to a surviving ECS handle.
    // Component removal and metadata drift must not leave a recorder alive.
    if initial::matches_physics_owner(world)
        && let Some(mut backend) = world.get_resource_mut::<PhysicsBackend>()
        && let Some(rapier) = backend.downcast_mut::<RapierBackend>()
    {
        rapier.clear_joint_reaction_demand();
    }
}

fn valid(world: &World, entity: Entity, sensor: &ForceTorqueSensor) -> bool {
    if !initial::matches_physics_owner(world)
        || !joints::bindings_valid(world)
        || !initial::owns_force_torque_sensor(world, entity, sensor)
    {
        return false;
    }
    let Some(joint) = entity_by_id(world, sensor.joint) else {
        return false;
    };
    let Some(child) = entity_by_id(world, sensor.child) else {
        return false;
    };
    world.get::<EntityId>(entity).map(EntityId::get) == Some(sensor.owner)
        && entity_by_id(world, sensor.owner) == Some(entity)
        && world.get::<EntityKind>(entity) == Some(&EntityKind::Sensor)
        && world.get::<ForceTorqueAttachment>(entity).is_some()
        && world.get::<ChildOf>(entity).map(ChildOf::parent) == Some(joint)
        && world.get::<ForceTorquePublication>(entity) == Some(&sensor.publication)
        && world
            .get::<JointHandle>(joint)
            .is_some_and(|h| h.id() == sensor.native && h.child() == sensor.child)
        && world.get::<BodyHandle>(child).map(BodyHandle::id) == Some(sensor.body)
        && initial::owns_loaded_body(world, sensor.child, sensor.body)
        && world.get::<JointForceCommand>(joint).is_none()
}
fn prepare(world: &mut World) {
    if world.resource::<UpdateInfo>().dt.is_zero() {
        return;
    }
    let entries: Vec<_> = world
        .iter_entities()
        .filter_map(|e| e.get::<ForceTorqueSensor>().map(|s| (e.id(), s.clone())))
        .collect();
    let interested = world.get_resource::<Interest>().is_none_or(|i| i.0);
    for (entity, sensor) in entries {
        if !valid(world, entity, &sensor) {
            clear_samples_and_demand(world);
            world
                .resource::<StepFault>()
                .report(PhysicsError::InvalidValue);
            return;
        }
        let result = world
            .resource_mut::<PhysicsBackend>()
            .downcast_mut::<RapierBackend>()
            .ok_or(PhysicsError::InvalidValue)
            .and_then(|b| b.set_joint_reaction_demand(sensor.native, interested));
        if let Err(error) = result {
            clear_samples_and_demand(world);
            world.resource::<StepFault>().report(error);
            return;
        }
    }
}
fn sync_poses(world: &mut World) {
    let entries: Vec<_> = world
        .iter_entities()
        .filter_map(|e| {
            e.get::<ForceTorqueSensor>()
                .map(|s| (e.id(), s.child, s.sensor_in_child))
        })
        .collect();
    for (entity, child, local) in entries {
        let Some(pose) = entity_by_id(world, child)
            .and_then(|e| world.get::<WorldPose>(e))
            .copied()
        else {
            clear_samples_and_demand(world);
            world
                .resource::<StepFault>()
                .report(PhysicsError::InvalidValue);
            return;
        };
        world.entity_mut(entity).insert(pose.compose(local));
    }
}
fn sample(world: &mut World) {
    let time = *world.resource::<UpdateInfo>();
    if time.dt.is_zero() || world.get_resource::<Interest>().is_some_and(|i| !i.0) {
        return;
    }
    let entries: Vec<_> = world
        .iter_entities()
        .filter_map(|e| e.get::<ForceTorqueSensor>().map(|s| (e.id(), s.clone())))
        .collect();
    for (entity, sensor) in entries {
        let result = (|| {
            if !valid(world, entity, &sensor) {
                return Err(PhysicsError::InvalidValue);
            }
            let backend = world
                .resource::<PhysicsBackend>()
                .downcast_ref::<RapierBackend>()
                .ok_or(PhysicsError::InvalidValue)?;
            let reading = backend
                .joint_reaction_sample(sensor.native)?
                .ok_or(PhysicsError::InvalidValue)?;
            if reading.interval != time.dt {
                return Err(PhysicsError::InvalidValue);
            }
            let rotation = match sensor.frame {
                ForceTorqueFrame::Parent => DQuat::IDENTITY,
                ForceTorqueFrame::Child => DQuat::from_array(
                    world
                        .get::<WorldPose>(
                            entity_by_id(world, sensor.child).ok_or(PhysicsError::InvalidValue)?,
                        )
                        .ok_or(PhysicsError::InvalidValue)?
                        .rotation,
                ),
                ForceTorqueFrame::Sensor => DQuat::from_array(
                    world
                        .get::<WorldPose>(entity)
                        .ok_or(PhysicsError::InvalidValue)?
                        .rotation,
                ),
            };
            if !rotation.is_finite() || (rotation.length_squared() - 1.0).abs() > 1e-12 {
                return Err(PhysicsError::InvalidValue);
            }
            let sign = if sensor.direction == ForceTorqueMeasureDirection::ParentToChild {
                1.0
            } else {
                -1.0
            };
            let force = rotation.conjugate() * DVec3::from_array(reading.force_n) * sign;
            let torque = rotation.conjugate() * DVec3::from_array(reading.torque_nm) * sign;
            if !force.is_finite() || !torque.is_finite() {
                return Err(PhysicsError::InvalidValue);
            }
            Ok((force.to_array(), torque.to_array()))
        })();
        match result {
            Ok((force, torque)) => {
                match world
                    .get_mut::<ForceTorqueSensor>(entity)
                    .expect("selected sensor")
                    .schedule
                    .take_sample(time.sim_time, false)
                {
                    Ok(true) => {
                        world.entity_mut(entity).insert(ForceTorqueSample {
                            time: time.sim_time,
                            epoch: time.epoch,
                            force,
                            torque,
                        });
                    }
                    Ok(false) => {}
                    Err(error) => {
                        clear_samples_and_demand(world);
                        world.resource::<StepFault>().report(error);
                        return;
                    }
                }
            }
            Err(error) => {
                clear_samples_and_demand(world);
                world.resource::<StepFault>().report(error);
                return;
            }
        }
    }
}
fn reset(world: &mut World) {
    clear_samples_and_demand(world);
    let mut query = world.query::<&mut ForceTorqueSensor>();
    for mut sensor in query.iter_mut(world) {
        sensor.schedule.reset();
    }
}
pub(super) fn install(sim: &mut Simulation) {
    if sim.world().contains_resource::<Installed>()
        || !sim
            .world()
            .iter_entities()
            .any(|e| e.contains::<ForceTorqueSensor>())
    {
        return;
    }
    sim.add_systems(
        Phase::PhysicsPrepare,
        prepare
            .after(joints::preflight)
            .before(inputs::apply_joint_forces),
    );
    sim.add_systems(Phase::PhysicsCommit, sync_poses.after(joints::sample));
    sim.add_systems(Phase::PostStep, sample);
    sim.add_systems(
        Phase::Reset,
        (reset, sync_poses).chain().after(joints::sample),
    );
    sim.world_mut().insert_resource(Installed);
}
pub(super) fn retire_if_unused(
    sim: &mut Simulation,
) -> Result<(), bevy_ecs::schedule::ScheduleError> {
    if !sim.world().contains_resource::<Installed>()
        || sim
            .world()
            .iter_entities()
            .any(|e| e.contains::<ForceTorqueSensor>())
    {
        return Ok(());
    }
    clear_samples_and_demand(sim.world_mut());
    sim.initialize_schedules()?;
    sim.remove_systems_in_set(Phase::PhysicsPrepare, prepare)?;
    sim.remove_systems_in_set(Phase::PhysicsCommit, sync_poses)?;
    sim.remove_systems_in_set(Phase::PostStep, sample)?;
    sim.remove_systems_in_set(Phase::Reset, reset)?;
    sim.remove_systems_in_set(Phase::Reset, sync_poses)?;
    sim.world_mut().remove_resource::<Installed>();
    sim.world_mut().remove_resource::<Interest>();
    Ok(())
}

pub(super) fn same_binding(a: &ForceTorqueSensor, b: &ForceTorqueSensor) -> bool {
    a.owner == b.owner
        && a.joint == b.joint
        && a.native == b.native
        && a.child == b.child
        && a.body == b.body
        && a.frame == b.frame
        && a.direction == b.direction
        && a.publication == b.publication
        && a.sensor_in_child.translation == b.sensor_in_child.translation
        && a.sensor_in_child.rotation == b.sensor_in_child.rotation
}
#[cfg(test)]
#[path = "../tests/private/force_torque.rs"]
mod tests;
