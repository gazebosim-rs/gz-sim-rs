// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Links welded together while a world runs, as a gripper holds a box. Unlike a
//! carried payload, a welded link keeps its own dynamics and loads what holds it.
use super::*;
use gz_physics::JointId;
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::entity_by_id;

#[derive(Debug, thiserror::Error)]
pub enum WeldError {
    #[error("entity {0} is not a link with a body")]
    NotLink(u64),
    #[error("the links are already welded")]
    AlreadyWelded,
    #[error("the links are not welded")]
    NotWelded,
    #[error("a link has a queued velocity or wrench that only a free link can take")]
    PendingInput,
    #[error("a link belongs to a payload that another link carries")]
    Carried,
    #[error("welds need the multi-fidelity engine")]
    Engine,
    #[error(transparent)]
    Physics(#[from] PhysicsError),
}

fn body(world: &World, link: u64) -> Result<BodyId, WeldError> {
    entity_by_id(world, link)
        .filter(|&entity| world.get::<EntityKind>(entity) == Some(&EntityKind::Link))
        .and_then(|entity| world.get::<BodyHandle>(entity))
        .map(BodyHandle::id)
        .ok_or(WeldError::NotLink(link))
}

fn engine(world: &World) -> Result<&MultiFidelityBackend, WeldError> {
    world
        .get_resource::<PhysicsBackend>()
        .and_then(|backend| backend.downcast_ref())
        .ok_or(WeldError::Engine)
}

fn weld(world: &World, a: u64, b: u64) -> Result<Option<JointId>, WeldError> {
    Ok(engine(world)?.weld_between(body(world, a)?, body(world, b)?))
}

/// Fix `child_link` to `parent_link` where they are now, until [`release_weld`], a reset
/// or the removal of either. Both must be dynamic. They pass forces to each other and no
/// longer collide with each other. A heavy load on a long lever makes the weld give a little.
///
/// A link with a queued velocity or wrench is refused until a step has applied it, and one
/// of a carried payload until it is detached.
pub fn weld_links(
    sim: &mut Simulation,
    parent_link: u64,
    child_link: u64,
) -> Result<(), WeldError> {
    let world = sim.world();
    if weld(world, parent_link, child_link)?.is_some() {
        return Err(WeldError::AlreadyWelded);
    }
    let [parent, child] = [body(world, parent_link)?, body(world, child_link)?];
    for link in [parent_link, child_link] {
        let entity = entity_by_id(world, link).expect("a link");
        if inputs::input_pending(world, entity) {
            return Err(WeldError::PendingInput);
        }
        let model = world.get::<ChildOf>(entity).map(|link| link.parent());
        let model = model.and_then(|model| world.get::<EntityId>(model));
        if model.is_some_and(|model| payload_carrier(sim, model.get()).is_some()) {
            return Err(WeldError::Carried);
        }
    }
    let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
    let local = backend.downcast_mut::<MultiFidelityBackend>();
    local.ok_or(WeldError::Engine)?.weld(parent, child)?;
    Ok(())
}

/// Release two links welded by [`weld_links`], in either order. They keep their velocities.
pub fn release_weld(sim: &mut Simulation, a: u64, b: u64) -> Result<(), WeldError> {
    let joint = weld(sim.world(), a, b)?.ok_or(WeldError::NotWelded)?;
    let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
    let released = backend.remove_joint(joint);
    released.then_some(()).ok_or(WeldError::NotWelded)
}

/// Whether [`weld_links`] holds these two links together, in either order.
pub fn links_welded(sim: &Simulation, a: u64, b: u64) -> bool {
    weld(sim.world(), a, b).is_ok_and(|joint| joint.is_some())
}

/// The links that touch a link after the last step, in order of their ids. Links that a
/// joint or a weld connects do not touch each other.
pub fn touching_links(sim: &Simulation, link: u64) -> Result<Vec<u64>, WeldError> {
    let world = sim.world();
    let touching = engine(world)?
        .touching_bodies(body(world, link)?)
        .ok_or(PhysicsError::MissingBody)?;
    if touching.is_empty() {
        return Ok(Vec::new());
    }
    let mut bodies = world
        .try_query::<(&EntityId, &BodyHandle)>()
        .expect("loaded components");
    let mut links: Vec<_> = bodies
        .iter(world)
        .filter(|(_, body)| touching.binary_search(&body.id()).is_ok())
        .map(|(id, _)| id.get())
        .collect();
    links.sort_unstable();
    Ok(links)
}
