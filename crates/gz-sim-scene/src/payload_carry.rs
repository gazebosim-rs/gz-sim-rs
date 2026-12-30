// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Carried payloads: a world-editable model moved rigidly with a carrier link
//! after every step. This is a kinematic weld, not a joint: the payload puts no
//! force on its carrier, and its own dynamics are overwritten while carried.
use super::*;
use gz_sim_core::entity_by_id;
use std::collections::BTreeMap;

#[derive(Debug, thiserror::Error)]
pub enum CarryError {
    #[error("carrier must be a link outside the payload and outside any carried payload")]
    InvalidCarrier,
    #[error("payload is already carried")]
    AlreadyCarried,
    #[error("payload is a carrier of another payload")]
    CarriesPayload,
    #[error("payload is not carried")]
    NotCarried,
    #[error("payload is fixed, so it cannot follow a moving carrier")]
    FixedPayload,
    #[error("carry offset is not a finite unit pose")]
    InvalidOffset,
    #[error(transparent)]
    Edit(#[from] WorldEditError),
}

#[derive(Clone, Copy)]
struct Carry {
    link: u64,
    offset: WorldPose,
}

/// Payload model id to its carry. Runtime only: reset drops every carry.
#[derive(Resource, Default)]
struct Carried(BTreeMap<u64, Carry>);

/// Carry `payload_model` with `carrier_link`, `offset` being the payload's pose in
/// the link frame; `None` keeps their current relative pose. The payload moves to
/// that offset now. It must be a dynamic model `set_model_state` admits,
/// without sensors.
pub fn attach_payload(
    sim: &mut Simulation,
    carrier_link: u64,
    payload_model: u64,
    offset: Option<WorldPose>,
) -> Result<(), CarryError> {
    let world = sim.world();
    let payload_link = world_edit::edited_link(world, payload_model)?;
    let body = world
        .get::<BodyHandle>(payload_link)
        .ok_or(WorldEditError::InvalidScene)?
        .id();
    if world.resource::<PhysicsBackend>().is_dynamic(body) != Some(true) {
        return Err(CarryError::FixedPayload);
    }
    let carried = world.get_resource::<Carried>();
    if carried.is_some_and(|c| c.0.contains_key(&payload_model)) {
        return Err(CarryError::AlreadyCarried);
    }
    let payload_link_id = world
        .get::<EntityId>(payload_link)
        .ok_or(WorldEditError::InvalidScene)?
        .get();
    if carried.is_some_and(|c| c.0.values().any(|carry| carry.link == payload_link_id)) {
        return Err(CarryError::CarriesPayload);
    }
    let carrier = carrier_entity(world, carrier_link).ok_or(CarryError::InvalidCarrier)?;
    let carrier_model = world
        .get::<ChildOf>(carrier)
        .and_then(|parent| world.get::<EntityId>(parent.parent()))
        .map(EntityId::get);
    if carrier == payload_link
        || carrier_model.is_some_and(|model| carried.is_some_and(|c| c.0.contains_key(&model)))
    {
        return Err(CarryError::InvalidCarrier);
    }
    let carrier_pose = *world.get::<WorldPose>(carrier).expect("carrier pose");
    let offset = offset.unwrap_or_else(|| {
        carrier_pose
            .inverse()
            .compose(*world.get::<WorldPose>(payload_link).expect("admitted pose"))
    });
    if !world_edit::representable(offset) {
        return Err(CarryError::InvalidOffset);
    }
    let carry = Carry {
        link: carrier_link,
        offset,
    };
    let state = follow_state(world, carrier, carry.offset);
    world_edit::set_model_state_in(sim.world_mut(), payload_model, state)?;
    if !sim.world().contains_resource::<Carried>() {
        sim.world_mut().init_resource::<Carried>();
        sim.add_systems(Phase::PostStep, follow);
        sim.add_systems(Phase::Reset, drop_carries);
    }
    sim.world_mut()
        .resource_mut::<Carried>()
        .0
        .insert(payload_model, carry);
    Ok(())
}

/// Release a carried payload where it stands; physics moves it from the next step.
pub fn detach_payload(sim: &mut Simulation, payload_model: u64) -> Result<(), CarryError> {
    sim.world_mut()
        .get_resource_mut::<Carried>()
        .and_then(|mut carried| carried.0.remove(&payload_model))
        .map(|_| ())
        .ok_or(CarryError::NotCarried)
}

/// The link carrying `payload_model`, if any.
pub fn payload_carrier(sim: &Simulation, payload_model: u64) -> Option<u64> {
    let carried = sim.world().get_resource::<Carried>()?;
    carried.0.get(&payload_model).map(|carry| carry.link)
}

fn carrier_entity(world: &World, link: u64) -> Option<Entity> {
    let entity = entity_by_id(world, link)?;
    (world.get::<EntityKind>(entity) == Some(&EntityKind::Link)
        && world.get::<WorldPose>(entity).is_some()
        && world.get::<Velocity>(entity).is_some())
    .then_some(entity)
}

/// The payload state that rides rigidly on the carrier's current motion.
fn follow_state(world: &World, carrier: Entity, offset: WorldPose) -> ModelState {
    let pose = *world.get::<WorldPose>(carrier).expect("carrier pose");
    let velocity = *world.get::<Velocity>(carrier).expect("carrier velocity");
    let target = pose.compose(offset);
    let lever = DVec3::from_array(target.translation) - DVec3::from_array(pose.translation);
    let angular = DVec3::from_array(velocity.angular);
    ModelState {
        translation: target.translation,
        rotation: target.rotation,
        linear_velocity: (DVec3::from_array(velocity.linear) + angular.cross(lever)).to_array(),
        angular_velocity: velocity.angular,
    }
}

#[derive(Debug, thiserror::Error)]
#[error("carried payload {0} could not follow its carrier")]
struct CarryFault(u64);

fn follow(world: &mut World) {
    if world.resource::<UpdateInfo>().paused {
        return;
    }
    let carries: Vec<_> = world
        .resource::<Carried>()
        .0
        .iter()
        .map(|(&payload, &carry)| (payload, carry))
        .collect();
    for (payload, carry) in carries {
        // A removed carrier or payload ends its carry, as a removed joint endpoint would.
        let result = match carrier_entity(world, carry.link) {
            Some(carrier) => {
                let state = follow_state(world, carrier, carry.offset);
                world_edit::set_model_state_in(world, payload, state)
            }
            None => Err(WorldEditError::UnsupportedModel),
        };
        if let Err(error) = result {
            world.resource_mut::<Carried>().0.remove(&payload);
            if !matches!(error, WorldEditError::UnsupportedModel) {
                world.resource::<StepFault>().report(CarryFault(payload));
                return;
            }
        }
    }
}

fn drop_carries(mut carried: ResMut<Carried>) {
    carried.0.clear();
}
