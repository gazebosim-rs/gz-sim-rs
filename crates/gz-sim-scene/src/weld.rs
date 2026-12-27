// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links welded together while a world runs, as a gripper holds a box. Unlike a
//! carried payload, a welded link keeps its own dynamics and loads what holds it.
use super::*;
use gz_physics::JointId;
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::entity_by_id;
use std::collections::BTreeMap;

#[derive(Debug, thiserror::Error)]
pub enum WeldError {
    #[error("entity {0} is not a link with a body")]
    NotLink(u64),
    #[error("the links are already welded")]
    AlreadyWelded,
    #[error("the links are not welded")]
    NotWelded,
    #[error("welds need the multi-fidelity engine")]
    Engine,
    #[error(transparent)]
    Physics(#[from] PhysicsError),
}

/// Joints by parent and child link. Reset drops them.
#[derive(Resource, Default)]
struct Welds(BTreeMap<[u64; 2], JointId>);

fn body(world: &World, link: u64) -> Result<BodyId, WeldError> {
    entity_by_id(world, link)
        .filter(|&entity| world.get::<EntityKind>(entity) == Some(&EntityKind::Link))
        .and_then(|entity| world.get::<BodyHandle>(entity))
        .map(BodyHandle::id)
        .ok_or(WeldError::NotLink(link))
}

/// Fix `child_link` to `parent_link` where they are now, until [`release_weld`], a reset
/// or the removal of either. Both must be dynamic. They pass forces to each other and no
/// longer collide with each other.
pub fn weld_links(
    sim: &mut Simulation,
    parent_link: u64,
    child_link: u64,
) -> Result<(), WeldError> {
    let world = sim.world();
    let [parent, child] = [body(world, parent_link)?, body(world, child_link)?];
    if links_welded(sim, parent_link, child_link) || links_welded(sim, child_link, parent_link) {
        return Err(WeldError::AlreadyWelded);
    }
    let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
    let joint = backend
        .downcast_mut::<MultiFidelityBackend>()
        .ok_or(WeldError::Engine)?
        .weld(parent, child)?;
    if !sim.world().contains_resource::<Welds>() {
        sim.world_mut().init_resource::<Welds>();
        sim.add_systems(Phase::Reset, |mut welds: ResMut<Welds>| welds.0.clear());
    }
    let mut welds = sim.world_mut().resource_mut::<Welds>();
    welds.0.insert([parent_link, child_link], joint);
    Ok(())
}

/// Release two links welded by [`weld_links`]. They keep their velocities.
pub fn release_weld(
    sim: &mut Simulation,
    parent_link: u64,
    child_link: u64,
) -> Result<(), WeldError> {
    let world = sim.world_mut();
    let joint = world
        .get_resource_mut::<Welds>()
        .and_then(|mut welds| welds.0.remove(&[parent_link, child_link]))
        .ok_or(WeldError::NotWelded)?;
    if world.resource_mut::<PhysicsBackend>().remove_joint(joint) {
        Ok(())
    } else {
        Err(WeldError::NotWelded)
    }
}

/// Whether [`weld_links`] holds these two links together.
pub fn links_welded(sim: &Simulation, parent_link: u64, child_link: u64) -> bool {
    let world = sim.world();
    // The engine drops a joint with either of its bodies.
    world
        .get_resource::<Welds>()
        .and_then(|welds| welds.0.get(&[parent_link, child_link]))
        .is_some_and(|&joint| {
            let backend = world.resource::<PhysicsBackend>();
            backend.joint_child(joint).is_some()
        })
}

/// The links that touch a link after the last step, in order of their ids. Links that a
/// joint or a weld connects do not touch each other.
pub fn touching_links(sim: &Simulation, link: u64) -> Result<Vec<u64>, WeldError> {
    let world = sim.world();
    let id = body(world, link)?;
    let backend = world.resource::<PhysicsBackend>();
    let touching = backend
        .downcast_ref::<MultiFidelityBackend>()
        .ok_or(WeldError::Engine)?
        .touching_bodies(id)
        .ok_or(PhysicsError::MissingBody)?;
    if touching.is_empty() {
        return Ok(Vec::new());
    }
    let mut links: Vec<_> = world
        .iter_entities()
        .filter(|entity| {
            entity
                .get::<BodyHandle>()
                .is_some_and(|body| touching.binary_search(&body.id()).is_ok())
        })
        .filter_map(|entity| entity.get::<EntityId>().map(EntityId::get))
        .collect();
    links.sort_unstable();
    Ok(links)
}
