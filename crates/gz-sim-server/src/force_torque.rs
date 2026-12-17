// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent canonical force_torque streams; physics and acquisition remain in Scene.
use super::*;
use gz_sim_proto::msgs::{Header, Wrench, header::Map};
use gz_sim_scene::{
    EntityKind, ForceTorquePublication, ForceTorqueSample, Name, PendingResetRemoval,
};
use std::collections::BTreeSet;

pub(super) struct Stream {
    entity: Entity,
    identity: u64,
    scoped_name: String,
    pub(super) metadata: ForceTorquePublication,
    pub(super) endpoint: String,
    pub(super) publisher: Arc<world_io::ForceTorqueOutput>,
    sequence: u64,
    last_sample: Option<(u64, Duration)>,
}

fn valid_metadata(metadata: &ForceTorquePublication) -> bool {
    [&metadata.entity_name, &metadata.frame_id]
        .iter()
        .all(|value| {
            !value.is_empty()
                && value.len() <= 65535
                && !value.bytes().any(|b| b.is_ascii_control())
        })
        && metadata.topic.starts_with('/')
        && metadata.topic.len() > 1
        && metadata.topic.len() <= 65535
        && !metadata
            .topic
            .bytes()
            .any(|b| b.is_ascii_control() || b.is_ascii_whitespace())
        && !["~", "//", "@", ":="]
            .iter()
            .any(|part| metadata.topic.contains(part))
}
fn packet(
    metadata: &ForceTorquePublication,
    sample: &ForceTorqueSample,
    sequence: u64,
) -> Option<Wrench> {
    if !valid_metadata(metadata)
        || !sample
            .force
            .iter()
            .chain(&sample.torque)
            .all(|v| v.is_finite())
    {
        return None;
    }
    Some(Wrench {
        header: Some(Header {
            stamp: Some(time(sample.time.as_nanos() as i128).ok()?),
            data: vec![
                Map {
                    key: "frame_id".into(),
                    value: vec![metadata.frame_id.clone()],
                },
                Map {
                    key: "seq".into(),
                    value: vec![sequence.to_string()],
                },
            ],
        }),
        force: Some(vector3(sample.force)),
        torque: Some(vector3(sample.torque)),
        // Torque is already about the joint origin, not a displaced force application.
        force_offset: None,
    })
}

// Reset metadata retains the immutable loaded identity, not only its endpoint.
pub(super) type Prepared = BTreeMap<
    String,
    (
        u64,
        String,
        ForceTorquePublication,
        Arc<world_io::ForceTorqueOutput>,
    ),
>;
const MAX_FORCE_TORQUES: usize = 1;

fn world_name(simulation: &Simulation) -> Result<&str, Error> {
    let mut owners = simulation
        .world()
        .iter_entities()
        .filter(|e| e.get::<EntityKind>() == Some(&EntityKind::World));
    let owner = owners.next().ok_or(Error::ForceTorqueIdentity)?;
    if owners.next().is_some() {
        return Err(Error::ForceTorqueIdentity);
    }
    owner
        .get::<Name>()
        .map(|name| name.0.as_str())
        .filter(|name| !name.is_empty())
        .ok_or(Error::ForceTorqueIdentity)
}

fn valid_owner(
    world: &str,
    id: u64,
    kind: EntityKind,
    name: &str,
    metadata: &ForceTorquePublication,
) -> bool {
    id != 0
        && kind == EntityKind::Sensor
        && valid_metadata(metadata)
        && name
            .strip_prefix(world)
            .and_then(|tail| tail.strip_prefix("::"))
            == Some(metadata.entity_name.as_str())
}

/// Validate the entire immutable reset set before even looking up a CPU lease.
pub(super) fn prepare_reset(
    server: &Server,
    occupied: &BTreeSet<String>,
) -> Result<Prepared, Error> {
    let originals: Vec<_> =
        gz_sim_scene::initial_force_torque_publications_with_identity(&server.simulation)?
            .map(|(id, kind, name, metadata)| (id, kind, name.to_owned(), metadata.clone()))
            .collect();
    if originals.len() > MAX_FORCE_TORQUES {
        return Err(Error::ForceTorqueIdentity);
    }
    if originals.is_empty() {
        return Ok(BTreeMap::new());
    }
    let world = world_name(&server.simulation)?;
    let mut ids = BTreeSet::new();
    let mut names = BTreeSet::new();
    let mut keys = occupied.clone();
    let mut selected = Vec::new();
    for (id, kind, name, metadata) in originals {
        if !valid_owner(world, id, kind, &name, &metadata)
            || !ids.insert(id)
            || !names.insert(name.clone())
        {
            return Err(Error::ForceTorqueIdentity);
        }
        let endpoint = server
            .network_config
            .topic_key(&options::as_valid_topic(&metadata.topic))?;
        if !keys.insert(endpoint.clone()) {
            return Err(Error::ForceTorqueIdentity);
        }
        selected.push((id, name, metadata, endpoint));
    }
    // Check every reusable binding before the first possible declaration. A
    // later bad reset entry cannot follow an earlier publisher side effect.
    for (id, name, metadata, endpoint) in &selected {
        if let Some(stream) = server
            .force_torques
            .iter()
            .find(|s| &s.endpoint == endpoint)
            && (stream.identity != *id
                || &stream.scoped_name != name
                || &stream.metadata != metadata)
        {
            return Err(Error::ResetForceTorques);
        }
    }
    let mut prepared = BTreeMap::new();
    for (id, name, metadata, endpoint) in selected {
        let publisher = match server.force_torques.iter().find(|s| s.endpoint == endpoint) {
            Some(stream) => Arc::clone(&stream.publisher),
            None => server
                .world_io
                .force_torque_output(endpoint.clone())
                .map_err(|error| Error::WorldNetwork(error.to_string()))?,
        };
        prepared.insert(endpoint, (id, name, metadata, publisher));
    }
    Ok(prepared)
}

pub(super) fn streams(
    simulation: &Simulation,
    io: &world_io::WorldIo,
    options: &ServerOptions,
    occupied: &BTreeSet<String>,
    prepared: Option<&Prepared>,
) -> Result<Vec<Stream>, Error> {
    let candidates: Vec<_> = simulation
        .world()
        .iter_entities()
        .filter(|e| !e.contains::<PendingResetRemoval>() && e.contains::<ForceTorquePublication>())
        .map(|e| e.id())
        .collect();
    if candidates.len() > MAX_FORCE_TORQUES {
        return Err(Error::ForceTorqueIdentity);
    }
    if candidates.is_empty() {
        return if prepared.is_some_and(|p| !p.is_empty()) {
            Err(Error::ResetForceTorques)
        } else {
            Ok(Vec::new())
        };
    }
    let world = world_name(simulation)?;
    let originals: Vec<_> =
        gz_sim_scene::initial_force_torque_publications_with_identity(simulation)?
            .map(|(id, kind, name, original)| (id, kind, name.to_owned(), original.clone()))
            .collect();
    let mut ids = BTreeSet::new();
    let mut names = BTreeSet::new();
    let mut keys = occupied.clone();
    let mut selected = Vec::new();
    for entity in candidates {
        let owner = simulation.world().entity(entity);
        let metadata = owner
            .get::<ForceTorquePublication>()
            .expect("selected metadata");
        let id = owner
            .get::<EntityId>()
            .ok_or(Error::ForceTorqueIdentity)?
            .get();
        let name = owner.get::<Name>().ok_or(Error::ForceTorqueIdentity)?;
        let kind = owner
            .get::<EntityKind>()
            .ok_or(Error::ForceTorqueIdentity)?;
        if !valid_owner(world, id, *kind, &name.0, metadata)
            || entity_by_id(simulation.world(), id) != Some(entity)
            || !originals
                .iter()
                .any(|(initial_id, initial_kind, initial_name, original)| {
                    *initial_id == id
                        && initial_kind == kind
                        && initial_name == &name.0
                        && (prepared.is_some() || original == metadata)
                })
            || !ids.insert(id)
            || !names.insert(name.0.clone())
        {
            return Err(Error::ForceTorqueIdentity);
        }
        let endpoint = options.topic_key(&options::as_valid_topic(&metadata.topic))?;
        if !keys.insert(endpoint.clone()) {
            return Err(Error::ForceTorqueIdentity);
        }
        if let Some(prepared) = prepared {
            let (initial_id, initial_name, original, _) =
                prepared.get(&endpoint).ok_or(Error::ResetForceTorques)?;
            if *initial_id != id || initial_name != &name.0 || original != metadata {
                return Err(Error::ResetForceTorques);
            }
        }
        selected.push((entity, id, name.0.clone(), metadata.clone(), endpoint));
    }
    if prepared.is_some_and(|p| p.len() != selected.len()) {
        return Err(Error::ResetForceTorques);
    }
    let mut result = Vec::new();
    for (entity, identity, scoped_name, metadata, endpoint) in selected {
        let publisher = match prepared {
            Some(p) => Arc::clone(&p.get(&endpoint).expect("entire prepared set validated").3),
            None => io
                .force_torque_output(endpoint.clone())
                .map_err(|e| Error::WorldNetwork(e.to_string()))?,
        };
        result.push(Stream {
            entity,
            identity,
            scoped_name,
            metadata,
            endpoint,
            publisher,
            sequence: 0,
            last_sample: None,
        });
    }
    Ok(result)
}

impl Stream {
    fn live(&self, simulation: &Simulation) -> bool {
        let world = simulation.world();
        world.get::<EntityKind>(self.entity) == Some(&EntityKind::Sensor)
            && world
                .get::<Name>(self.entity)
                .is_some_and(|name| name.0 == self.scoped_name)
            && world.get::<ForceTorquePublication>(self.entity) == Some(&self.metadata)
            && world.get::<EntityId>(self.entity).map(EntityId::get) == Some(self.identity)
            && entity_by_id(world, self.identity) == Some(self.entity)
    }
}

impl Server {
    pub(super) fn refresh_force_torque_interest(&mut self) {
        if self.interest_policy == InterestPolicy::Always {
            gz_sim_scene::clear_force_torque_interest(&mut self.simulation);
            return;
        }
        let counters = &mut self.counters;
        gz_sim_scene::set_force_torque_interest(
            &mut self.simulation,
            self.force_torques.iter().filter_map(|stream| {
                match if self.world_io.session.is_closed() {
                    Err("world session is closed")
                } else {
                    stream.publisher.matching()
                } {
                    Ok(true) => Some(stream.entity),
                    Ok(false) => None,
                    Err(_) => {
                        counters.interest_failures += 1;
                        None
                    }
                }
            }),
        );
    }

    pub(super) fn publish_force_torques(&mut self) {
        for stream in &mut self.force_torques {
            if !stream.live(&self.simulation) {
                continue;
            }
            let Some(sample) = self
                .simulation
                .world()
                .get::<ForceTorqueSample>(stream.entity)
            else {
                continue;
            };
            let key = (sample.epoch, sample.time);
            if stream.last_sample == Some(key) {
                continue;
            }
            stream.last_sample = Some(key);
            let message = (sample.epoch == self.simulation.epoch()
                && sample.time <= self.simulation.elapsed())
            .then(|| packet(&stream.metadata, sample, stream.sequence))
            .flatten();
            let Some(message) = message else {
                self.counters.invalid_force_torque_samples += 1;
                continue;
            };
            stream.sequence = stream.sequence.wrapping_add(1);
            if self
                .world_io
                .publish_force_torque(&stream.publisher, message.encode_to_vec())
                .is_ok()
            {
                self.counters.force_torques_queued += 1;
            } else {
                self.counters.force_torque_failures += 1;
            }
        }
    }

    pub(super) fn retire_force_torques(&mut self) {
        self.force_torques
            .retain(|stream| stream.live(&self.simulation));
        if self.force_torques.is_empty() {
            self.force_torques = Vec::new();
        }
    }
}

#[cfg(test)]
#[path = "../tests/private/force_torque.rs"]
mod tests;
