// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent canonical contact streams; physics and acquisition remain in Scene.
use super::*;
use gz_sim_proto::msgs::{Contacts, Header};
use gz_sim_scene::{ContactPublication, ContactSample, EntityKind, Name, PendingResetRemoval};
use std::collections::BTreeSet;

pub(super) struct Stream {
    entity: Entity,
    identity: u64,
    scoped_name: String,
    pub(super) metadata: ContactPublication,
    pub(super) endpoint: String,
    pub(super) publisher: Arc<world_io::ContactOutput>,
    sequence: u64,
    last_sample: Option<(u64, Duration)>,
}

fn valid_identity(identity: &gz_sim_scene::ContactIdentity) -> bool {
    identity.id != 0
        && !identity.name.is_empty()
        && identity.name.len() <= 65535
        && !identity.name.bytes().any(|b| b.is_ascii_control())
}
fn valid_metadata(metadata: &ContactPublication) -> bool {
    !metadata.entity_name.is_empty()
        && metadata.entity_name.len() <= 65535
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
        && valid_identity(&metadata.world)
        && valid_identity(&metadata.collision)
}
fn identity(value: &gz_sim_scene::ContactIdentity, kind: i32) -> gz_sim_proto::msgs::Entity {
    gz_sim_proto::msgs::Entity {
        header: None,
        id: value.id,
        name: value.name.clone(),
        r#type: kind,
    }
}
fn packet(
    metadata: &ContactPublication,
    sample: &ContactSample,
    _sequence: u64,
) -> Option<Contacts> {
    if !valid_metadata(metadata) || sample.reading.len() > gz_sim_scene::MAX_CONTACT_POINTS {
        return None;
    }
    let header = Header {
        stamp: Some(time(sample.time.as_nanos() as i128).ok()?),
        data: vec![],
    };
    let mut contacts: BTreeMap<u64, gz_sim_proto::msgs::Contact> = BTreeMap::new();
    for point in &sample.reading {
        if !valid_identity(&point.other)
            || point.other.id == metadata.collision.id
            || !point
                .position
                .iter()
                .chain(point.normal.iter())
                .all(|v| v.is_finite())
            || !point.depth.is_finite()
            || point.depth < 0.0
            || (point.normal.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() > 1e-12
        {
            return None;
        }
        let contact =
            contacts
                .entry(point.other.id)
                .or_insert_with(|| gz_sim_proto::msgs::Contact {
                    header: Some(header.clone()),
                    collision1: Some(identity(&metadata.collision, 5)),
                    collision2: Some(identity(&point.other, 5)),
                    world: Some(identity(&metadata.world, 9)),
                    position: vec![],
                    normal: vec![],
                    depth: vec![],
                    wrench: vec![],
                });
        if contact.collision2.as_ref()?.name != point.other.name {
            return None;
        }
        contact.position.push(vector3(point.position));
        contact.normal.push(vector3(point.normal));
        contact.depth.push(point.depth);
    }
    Some(Contacts {
        header: Some(header),
        contact: contacts.into_values().collect(),
    })
}

// Reset metadata retains the immutable loaded identity, not only its endpoint.
pub(super) type Prepared = BTreeMap<
    String,
    (
        u64,
        String,
        ContactPublication,
        Arc<world_io::ContactOutput>,
    ),
>;
const MAX_CONTACTS: usize = 1;

fn world_name(simulation: &Simulation) -> Result<&str, Error> {
    let mut owners = simulation
        .world()
        .iter_entities()
        .filter(|e| e.get::<EntityKind>() == Some(&EntityKind::World));
    let owner = owners.next().ok_or(Error::ContactIdentity)?;
    if owners.next().is_some() {
        return Err(Error::ContactIdentity);
    }
    owner
        .get::<Name>()
        .map(|name| name.0.as_str())
        .filter(|name| !name.is_empty())
        .ok_or(Error::ContactIdentity)
}

fn valid_owner(
    world: &str,
    id: u64,
    kind: EntityKind,
    name: &str,
    metadata: &ContactPublication,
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
        gz_sim_scene::initial_contact_publications_with_identity(&server.simulation)?
            .map(|(id, kind, name, metadata)| (id, kind, name.to_owned(), metadata.clone()))
            .collect();
    if originals.len() > MAX_CONTACTS {
        return Err(Error::ContactIdentity);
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
            return Err(Error::ContactIdentity);
        }
        let endpoint = server
            .network_config
            .topic_key(&options::as_valid_topic(&metadata.topic))?;
        if !keys.insert(endpoint.clone()) {
            return Err(Error::ContactIdentity);
        }
        selected.push((id, name, metadata, endpoint));
    }
    // Check every reusable binding before the first possible declaration. A
    // later bad reset entry cannot follow an earlier publisher side effect.
    for (id, name, metadata, endpoint) in &selected {
        if let Some(stream) = server.contacts.iter().find(|s| &s.endpoint == endpoint)
            && (stream.identity != *id
                || &stream.scoped_name != name
                || &stream.metadata != metadata)
        {
            return Err(Error::ResetContacts);
        }
    }
    let mut prepared = BTreeMap::new();
    for (id, name, metadata, endpoint) in selected {
        let publisher = match server.contacts.iter().find(|s| s.endpoint == endpoint) {
            Some(stream) => Arc::clone(&stream.publisher),
            None => server
                .world_io
                .contact_output(endpoint.clone())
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
        .filter(|e| !e.contains::<PendingResetRemoval>() && e.contains::<ContactPublication>())
        .map(|e| e.id())
        .collect();
    if candidates.len() > MAX_CONTACTS {
        return Err(Error::ContactIdentity);
    }
    if candidates.is_empty() {
        return if prepared.is_some_and(|p| !p.is_empty()) {
            Err(Error::ResetContacts)
        } else {
            Ok(Vec::new())
        };
    }
    let world = world_name(simulation)?;
    let originals: Vec<_> = gz_sim_scene::initial_contact_publications_with_identity(simulation)?
        .map(|(id, kind, name, original)| (id, kind, name.to_owned(), original.clone()))
        .collect();
    let mut ids = BTreeSet::new();
    let mut names = BTreeSet::new();
    let mut keys = occupied.clone();
    let mut selected = Vec::new();
    for entity in candidates {
        let owner = simulation.world().entity(entity);
        let metadata = owner
            .get::<ContactPublication>()
            .expect("selected metadata");
        let id = owner.get::<EntityId>().ok_or(Error::ContactIdentity)?.get();
        let name = owner.get::<Name>().ok_or(Error::ContactIdentity)?;
        let kind = owner.get::<EntityKind>().ok_or(Error::ContactIdentity)?;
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
            return Err(Error::ContactIdentity);
        }
        let endpoint = options.topic_key(&options::as_valid_topic(&metadata.topic))?;
        if !keys.insert(endpoint.clone()) {
            return Err(Error::ContactIdentity);
        }
        if let Some(prepared) = prepared {
            let (initial_id, initial_name, original, _) =
                prepared.get(&endpoint).ok_or(Error::ResetContacts)?;
            if *initial_id != id || initial_name != &name.0 || original != metadata {
                return Err(Error::ResetContacts);
            }
        }
        selected.push((entity, id, name.0.clone(), metadata.clone(), endpoint));
    }
    if prepared.is_some_and(|p| p.len() != selected.len()) {
        return Err(Error::ResetContacts);
    }
    let mut result = Vec::new();
    for (entity, identity, scoped_name, metadata, endpoint) in selected {
        let publisher = match prepared {
            Some(p) => Arc::clone(&p.get(&endpoint).expect("entire prepared set validated").3),
            None => io
                .contact_output(endpoint.clone())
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
            && world.get::<ContactPublication>(self.entity) == Some(&self.metadata)
            && world.get::<EntityId>(self.entity).map(EntityId::get) == Some(self.identity)
            && entity_by_id(world, self.identity) == Some(self.entity)
    }
}

impl Server {
    pub(super) fn refresh_contact_interest(&mut self) {
        if self.interest_policy == InterestPolicy::Always {
            gz_sim_scene::clear_contact_interest(&mut self.simulation);
            return;
        }
        let counters = &mut self.counters;
        gz_sim_scene::set_contact_interest(
            &mut self.simulation,
            self.contacts.iter().filter_map(|stream| {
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

    pub(super) fn publish_contacts(&mut self) {
        for stream in &mut self.contacts {
            if !stream.live(&self.simulation) {
                continue;
            }
            let Some(sample) = self.simulation.world().get::<ContactSample>(stream.entity) else {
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
                self.counters.invalid_contact_samples += 1;
                continue;
            };
            if message.contact.is_empty() {
                continue;
            }
            stream.sequence = stream.sequence.wrapping_add(1);
            if self
                .world_io
                .publish_contact(&stream.publisher, message.encode_to_vec())
                .is_ok()
            {
                self.counters.contacts_queued += 1;
            } else {
                self.counters.contact_failures += 1;
            }
        }
    }

    pub(super) fn retire_contacts(&mut self) {
        self.contacts.retain(|stream| stream.live(&self.simulation));
        if self.contacts.is_empty() {
            self.contacts = Vec::new();
        }
    }
}

#[cfg(test)]
#[path = "../tests/private/contact.rs"]
mod tests;
