// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Selected primitive parts, sampled from Rapier without force or solver ownership.
use super::*;

pub const MAX_CONTACT_POINTS: usize = 64;
const MAX_COLLISIONS: usize = 128;

#[derive(Debug, Clone, PartialEq)]
pub struct ContactIdentity {
    pub id: u64,
    pub name: String,
}
#[derive(Component, Debug, Clone, PartialEq)]
pub struct ContactPublication {
    pub entity_name: String,
    pub topic: String,
    pub world: ContactIdentity,
    pub collision: ContactIdentity,
}
#[derive(Debug, Clone, PartialEq)]
pub struct ContactReading {
    pub other: ContactIdentity,
    pub position: [f64; 3],
    pub normal: [f64; 3],
    pub depth: f64,
}
#[derive(Component, Debug)]
pub struct ContactSample {
    pub time: Duration,
    pub epoch: u64,
    pub reading: Vec<ContactReading>,
}
#[derive(Component, Clone)]
pub(super) struct ContactSensor {
    schedule: SampleSchedule,
    owner: u64,
    link: u64,
    part: u32,
    publication: ContactPublication,
}
// Authored ordinal is the native compound child index, never an ECS traversal index.
#[derive(Component, Debug, Clone, Copy, PartialEq, Eq)]
#[component(immutable)]
pub(super) struct CollisionBinding {
    pub link: u64,
    pub body: BodyId,
    pub part: u32,
}
#[derive(Resource)]
pub(super) struct Installed;
#[derive(Resource, Default)]
struct Interest(Vec<u64>);

pub fn set_contact_interest(sim: &mut Simulation, connected: impl IntoIterator<Item = Entity>) {
    if !sim.world().contains_resource::<Installed>() {
        return;
    }
    let ids: Vec<_> = connected
        .into_iter()
        .filter_map(|e| {
            sim.world()
                .get::<ContactSensor>(e)
                .map(|sensor| sensor.owner)
        })
        .collect();
    let world = sim.world_mut();
    let mut interest = Interest(ids);
    interest.0.sort_unstable();
    interest.0.dedup();
    let stale: Vec<_> = world
        .iter_entities()
        .filter(|e| {
            e.contains::<ContactSample>()
                && e.get::<EntityId>()
                    .is_none_or(|id| interest.0.binary_search(&id.get()).is_err())
        })
        .map(|e| e.id())
        .collect();
    for entity in stale {
        world.entity_mut(entity).remove::<ContactSample>();
    }
    world.insert_resource(interest);
}
pub fn clear_contact_interest(sim: &mut Simulation) {
    sim.world_mut().remove_resource::<Interest>();
}
fn valid_topic(topic: &str) -> bool {
    topic.starts_with('/')
        && topic.len() > 1
        && topic.len() <= 65535
        && !topic
            .bytes()
            .any(|b| b.is_ascii_control() || b.is_ascii_whitespace())
        && !["~", "//", "@", ":="].iter().any(|s| topic.contains(s))
}
fn finite(geometry: &Geometry) -> bool {
    matches!(
        geometry,
        Geometry::Sphere { .. }
            | Geometry::Box { .. }
            | Geometry::Cylinder { .. }
            | Geometry::Capsule { .. }
    )
}
fn nested_contact(models: &[Model]) -> bool {
    models.iter().any(|m| {
        m.links
            .iter()
            .any(|l| l.sensors.iter().any(|s| s.contact().is_some()))
            || nested_contact(&m.models)
    })
}
pub(super) fn preflight(
    sdf: &Sdf,
    world: &sdformat::World,
    engine: PhysicsEngine,
) -> Result<bool, LoadError> {
    let sensors: Vec<_> = world
        .models
        .iter()
        .flat_map(|m| &m.links)
        .flat_map(|l| &l.sensors)
        .filter(|s| s.contact().is_some())
        .collect();
    let nested = world.models.iter().any(|m| nested_contact(&m.models));
    if sensors.is_empty() && !nested {
        return Ok(false);
    }
    require(
        !nested,
        &world.name,
        "contact sensor top-level direct-link sensor",
    )?;
    require(
        engine == PhysicsEngine::Rapier,
        &world.name,
        "one Rapier contact sensor",
    )?;
    require(
        (1..=2).contains(&sensors.len()),
        &world.name,
        "one or two Rapier contact sensors",
    )?;
    let mut count = 0;
    for model in &world.models {
        require(
            model.models.is_empty() && model.joints.is_empty(),
            &model.scoped_name,
            "contact sensor flat unjointed finite bodies",
        )?;
        for link in &model.links {
            require(
                (1..=2).contains(&link.collisions.len())
                    && link.collisions.iter().all(|c| finite(&c.geometry))
                    && link
                        .collisions
                        .iter()
                        .map(|c| &c.name)
                        .collect::<std::collections::BTreeSet<_>>()
                        .len()
                        == link.collisions.len(),
                &link.scoped_name,
                "contact sensor one or two finite primitive collisions per link",
            )?;
            count += link.collisions.len();
            for sensor in &link.sensors {
                if let Some(config) = sensor.contact() {
                    let name = format!("{}::{}", link.scoped_name, sensor.name);
                    require(
                        sensor.kind == "contact"
                            && sensor.effective_type() == Some(sdformat::SensorType::Contact),
                        &name,
                        "canonical contact sensor kind",
                    )?;
                    require(
                        config.collisions.len() == 1
                            && link
                                .collisions
                                .iter()
                                .any(|c| c.name == config.collisions[0])
                            && config.collisions[0] != "__default__",
                        &name,
                        "one explicit local contact collision",
                    )?;
                    require(
                        !sensor.enable_metrics && sensor.plugins.is_empty(),
                        &name,
                        "contact sensor metrics/plugins",
                    )?;
                    SampleSchedule::new(sensor.update_rate).map_err(|_| {
                        LoadError::Unsupported {
                            entity: name.clone(),
                            feature: "contact sensor rate",
                        }
                    })?;
                    let topic = topic(sensor, &world.name, &model.name, &link.name);
                    require(valid_topic(&topic), &name, "contact sensor topic")?;
                    sdf.resolve_pose(
                        &sensor.pose,
                        &model.scoped_name,
                        &link.scoped_name,
                        &world.name,
                    )?;
                }
            }
        }
    }
    require(
        count <= MAX_COLLISIONS,
        &world.name,
        "bounded contact collision identities",
    )?;
    Ok(true)
}
fn topic(sensor: &sdformat::Sensor, world: &str, model: &str, link: &str) -> String {
    let config = sensor.contact().expect("selected contact config");
    if config.topic == "__default_topic__" {
        format!(
            "/world/{world}/model/{model}/link/{link}/sensor/{}/contact",
            sensor.name
        )
    } else {
        config.topic.clone()
    }
}
pub(super) fn spawn(
    sdf: &Sdf,
    model: &Model,
    sensor: &sdformat::Sensor,
    context: &SceneContext<'_>,
    sim: &mut Simulation,
    link: &sdformat::Link,
    parent: Entity,
) -> Result<(), LoadError> {
    let link_id = sim
        .world()
        .get::<EntityId>(parent)
        .expect("loaded contact parent identity")
        .get();
    let name = format!("{}::{}", link.scoped_name, sensor.name);
    let selected = &sensor.contact().expect("preflight contact").collisions[0];
    let part = link
        .collisions
        .iter()
        .position(|c| &c.name == selected)
        .expect("preflight selector") as u32;
    let collision_name = format!("{}::{}", link.scoped_name, selected);
    let collision = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>().is_some_and(|n| n.0 == collision_name)
                && e.get::<EntityKind>() == Some(&EntityKind::Collision)
        })
        .expect("collision spawned before sensors");
    let world = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<EntityKind>() == Some(&EntityKind::World))
        .expect("world spawned first");
    let publication = ContactPublication {
        entity_name: name
            .strip_prefix(&format!("{}::", context.world))
            .expect("world scope")
            .into(),
        topic: topic(sensor, context.world, &model.name, &link.name),
        world: ContactIdentity {
            id: world.get::<EntityId>().expect("world identity").get(),
            name: context.world.into(),
        },
        collision: ContactIdentity {
            id: collision
                .get::<EntityId>()
                .expect("collision identity")
                .get(),
            name: collision_name
                .strip_prefix(&format!("{}::", context.world))
                .expect("world scope")
                .into(),
        },
    };
    let local = sdf.resolve_pose(
        &sensor.pose,
        &model.scoped_name,
        &link.scoped_name,
        &link.scoped_name,
    )?;
    let pose = sdf.resolve_pose(
        &sensor.pose,
        &model.scoped_name,
        &link.scoped_name,
        context.world,
    )?;
    let entity = spawn_node(sim, Some(parent), &name, EntityKind::Sensor, local, pose)?;
    let owner = sim
        .world()
        .get::<EntityId>(entity)
        .expect("sensor identity")
        .get();
    sim.world_mut().entity_mut(entity).insert((
        AttachedPose,
        publication.clone(),
        ContactSensor {
            schedule: SampleSchedule::new(sensor.update_rate).expect("preflight rate"),
            owner,
            link: link_id,
            part,
            publication,
        },
    ));
    Ok(())
}
pub(super) fn install(sim: &mut Simulation) {
    if sim.world().contains_resource::<Installed>()
        || !sim
            .world()
            .iter_entities()
            .any(|e| e.contains::<ContactSensor>())
    {
        return;
    }
    sim.add_systems(Phase::PostStep, sample);
    sim.add_systems(Phase::Reset, reset);
    sim.world_mut().insert_resource(Installed);
}
pub(super) fn retire_if_unused(
    sim: &mut Simulation,
) -> Result<(), bevy_ecs::schedule::ScheduleError> {
    if !sim.world().contains_resource::<Installed>()
        || sim
            .world()
            .iter_entities()
            .any(|e| e.contains::<ContactSensor>())
    {
        return Ok(());
    }
    sim.initialize_schedules()?;
    sim.remove_systems_in_set(Phase::PostStep, sample)?;
    sim.remove_systems_in_set(Phase::Reset, reset)?;
    sim.world_mut().remove_resource::<Installed>();
    sim.world_mut().remove_resource::<Interest>();
    Ok(())
}
fn read_contacts(
    world: &World,
    entity: Entity,
    sensor: &ContactSensor,
) -> Result<Vec<ContactReading>, PhysicsError> {
    let bad = PhysicsError::InvalidValue;
    if world.get::<EntityId>(entity).map(EntityId::get) != Some(sensor.owner)
        || gz_sim_core::entity_by_id(world, sensor.owner) != Some(entity)
        || world.get::<EntityKind>(entity) != Some(&EntityKind::Sensor)
        || world.get::<Name>(entity).map(|n| n.0.as_str())
            != Some(
                format!(
                    "{}::{}",
                    sensor.publication.world.name, sensor.publication.entity_name
                )
                .as_str(),
            )
        || world.get::<ContactPublication>(entity) != Some(&sensor.publication)
    {
        return Err(bad);
    }
    let owner = gz_sim_core::entity_by_id(world, sensor.publication.world.id).ok_or(bad.clone())?;
    if world.get::<EntityKind>(owner) != Some(&EntityKind::World)
        || world.get::<Name>(owner).map(|n| n.0.as_str())
            != Some(sensor.publication.world.name.as_str())
    {
        return Err(bad);
    }
    let parent = gz_sim_core::entity_by_id(world, sensor.link).ok_or(bad.clone())?;
    if world.get::<ChildOf>(entity).map(ChildOf::parent) != Some(parent)
        || world.get::<EntityKind>(parent) != Some(&EntityKind::Link)
    {
        return Err(bad);
    }
    let body = world.get::<BodyHandle>(parent).ok_or(bad.clone())?.id();
    if !initial::contact_collisions_intact(world) {
        return Err(bad);
    }
    let mut collisions = BTreeMap::new();
    for collision in world.iter_entities().filter(|e| {
        e.get::<EntityKind>() == Some(&EntityKind::Collision) || e.contains::<CollisionBinding>()
    }) {
        if collisions.len() == MAX_COLLISIONS {
            return Err(bad);
        }
        let link = collision.get::<ChildOf>().ok_or(bad.clone())?.parent();
        let id = world.get::<BodyHandle>(link).ok_or(bad.clone())?.id();
        let binding = collision.get::<CollisionBinding>().ok_or(bad.clone())?;
        let link_id = world.get::<EntityId>(link).ok_or(bad.clone())?.get();
        if world.get::<EntityKind>(link) != Some(&EntityKind::Link)
            || gz_sim_core::entity_by_id(world, link_id) != Some(link)
            || binding.link != link_id
            || binding.body != id
            || !initial::owns_loaded_body(world, link_id, id)
            || !initial::owns_contact_collision(world, collision.id(), *binding)
        {
            return Err(bad);
        }
        let public = collision.get::<EntityId>().ok_or(bad.clone())?.get();
        if gz_sim_core::entity_by_id(world, public) != Some(collision.id()) {
            return Err(bad);
        }
        let name = collision
            .get::<Name>()
            .ok_or(bad.clone())?
            .0
            .strip_prefix(&(sensor.publication.world.name.clone() + "::"))
            .ok_or(bad.clone())?
            .to_owned();
        if collisions
            .insert((id, binding.part), ContactIdentity { id: public, name })
            .is_some()
        {
            return Err(bad);
        }
    }
    if collisions.get(&(body, sensor.part)) != Some(&sensor.publication.collision) {
        return Err(bad);
    }
    let backend = world
        .get_resource::<PhysicsBackend>()
        .ok_or(bad.clone())?
        .downcast_ref::<gz_physics_rapier::RapierBackend>()
        .ok_or(bad.clone())?;
    backend
        .contact_geometry_for_part(body, sensor.part, MAX_CONTACT_POINTS)?
        .into_iter()
        .map(|point| {
            Ok(ContactReading {
                other: {
                    if point.bodies[0] != body || point.parts[0] != sensor.part {
                        return Err(bad.clone());
                    }
                    collisions
                        .get(&(point.bodies[1], point.parts[1]))
                        .ok_or(bad.clone())?
                        .clone()
                },
                position: point.position,
                normal: point.normal,
                depth: point.depth,
            })
        })
        .collect()
}
fn sample(world: &mut World) {
    let time = *world.resource::<UpdateInfo>();
    if time.dt.is_zero() {
        return;
    }
    let entities: Vec<_> = world
        .iter_entities()
        .filter(|e| e.contains::<ContactSensor>())
        .map(|e| e.id())
        .collect();
    for entity in entities {
        let owner = world
            .get::<ContactSensor>(entity)
            .expect("selected sensor")
            .owner;
        if world
            .get_resource::<Interest>()
            .is_some_and(|i| i.0.binary_search(&owner).is_err())
        {
            continue;
        }
        let due = world
            .get_mut::<ContactSensor>(entity)
            .expect("selected sensor")
            .schedule
            .take_sample(time.sim_time, false);
        match due {
            Ok(false) => continue,
            Err(error) => {
                world.resource::<StepFault>().report(error);
                return;
            }
            Ok(true) => {}
        }
        match read_contacts(
            world,
            entity,
            world.get::<ContactSensor>(entity).expect("selected sensor"),
        ) {
            Ok(reading) => {
                world.entity_mut(entity).insert(ContactSample {
                    time: time.sim_time,
                    epoch: time.epoch,
                    reading,
                });
            }
            Err(error) => {
                world.entity_mut(entity).remove::<ContactSample>();
                world.resource::<StepFault>().report(error);
                return;
            }
        }
    }
}
fn reset(mut sensors: Query<(Entity, &mut ContactSensor)>, mut commands: Commands) {
    for (entity, mut sensor) in &mut sensors {
        sensor.schedule.reset();
        commands.entity(entity).remove::<ContactSample>();
    }
}
#[cfg(test)]
#[path = "../tests/private/contact_sensor.rs"]
mod tests;
