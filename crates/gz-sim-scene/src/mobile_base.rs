// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Mobile bases without wheels: a body held at a commanded planar velocity.
//! Height, roll and pitch stay with physics, and so does what stops the base:
//! a contact takes its speed away, and it accelerates again from there.
use super::*;
use glam::DVec2;
use gz_sim_core::entity_by_id;
use std::collections::BTreeMap;

/// A velocity for a base, at its link origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaseCommand {
    /// Forward and to the left, along the link's heading, in m/s.
    pub velocity: [f64; 2],
    /// About the world's vertical, in rad/s.
    pub yaw_rate: f64,
    /// Most the velocity changes, in m/s². Infinite for at once.
    pub linear_acceleration: f64,
    /// Most the yaw rate changes, in rad/s². Infinite for at once.
    pub angular_acceleration: f64,
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum BaseError {
    #[error(
        "a base is a top-level dynamic model of one link and no joints, on the multifidelity engine"
    )]
    UnsupportedModel,
    #[error("a base command needs finite velocities and accelerations above zero")]
    InvalidCommand,
    #[error("model is not a commanded base")]
    NotCommanded,
}

/// Model id to its command. Runtime only: reset drops every command.
#[derive(Resource, Default)]
struct Bases(BTreeMap<u64, BaseCommand>);

/// Move `model` at `command` from the next step on, until another command,
/// [`release_base`] or a reset. Friction with the floor slows a base as it does
/// any body, so give one that rests on the floor a frictionless surface.
pub fn command_base(
    sim: &mut Simulation,
    model: u64,
    command: BaseCommand,
) -> Result<(), BaseError> {
    let velocities = [command.velocity[0], command.velocity[1], command.yaw_rate];
    let accelerations = [command.linear_acceleration, command.angular_acceleration];
    if !velocities.into_iter().all(f64::is_finite)
        || !accelerations.into_iter().all(|limit| limit > 0.0)
    {
        return Err(BaseError::InvalidCommand);
    }
    base(sim.world(), model).ok_or(BaseError::UnsupportedModel)?;
    if !sim.world().contains_resource::<Bases>() {
        sim.world_mut().init_resource::<Bases>();
        sim.add_systems(Phase::PreStep, drive);
        sim.add_systems(Phase::Reset, |mut bases: ResMut<Bases>| bases.0.clear());
    }
    sim.world_mut()
        .resource_mut::<Bases>()
        .0
        .insert(model, command);
    Ok(())
}

/// Leave a base to physics, at the velocity it has.
pub fn release_base(sim: &mut Simulation, model: u64) -> Result<(), BaseError> {
    sim.world_mut()
        .get_resource_mut::<Bases>()
        .and_then(|mut bases| bases.0.remove(&model))
        .map(|_| ())
        .ok_or(BaseError::NotCommanded)
}

/// The command a base is moving at, if any.
pub fn base_command(sim: &Simulation, model: u64) -> Option<BaseCommand> {
    sim.world().get_resource::<Bases>()?.0.get(&model).copied()
}

/// The body of a model that can be a base, and its centre of mass in the link.
fn base(world: &World, model: u64) -> Option<(BodyId, DVec3)> {
    let model = entity_by_id(world, model)?;
    let parent = world.get::<ChildOf>(model)?.parent();
    let [link] = world.get::<Children>(model)?[..] else {
        return None;
    };
    let body = world.get::<BodyHandle>(link)?.id();
    let backend = world.get_resource::<PhysicsBackend>()?;
    (world.get::<EntityKind>(model) == Some(&EntityKind::Model)
        && world.get::<EntityKind>(parent) == Some(&EntityKind::World)
        // The engine whose SDF surfaces can be frictionless, as the floor under a base must be.
        && backend.engine() == "multifidelity"
        && world_edit::supports_model_edits(world, backend)
        && backend.is_dynamic(body) == Some(true)
        && backend.is_kinematic(body) == Some(false)
        && backend.is_jointed(body) == Some(false))
    .then(|| {
        let center = world.get::<LinkCenterOfMass>(link);
        (body, center.map_or(DVec3::ZERO, |c| DVec3::from_array(c.0)))
    })
}

#[derive(Debug, thiserror::Error)]
#[error("base {model}: {error}")]
struct BaseFault {
    model: u64,
    error: PhysicsError,
}

fn drive(world: &mut World) {
    let info = world.resource::<UpdateInfo>();
    if info.paused || info.dt.is_zero() {
        return;
    }
    let dt = info.dt.as_secs_f64();
    world.resource_scope(|world, mut bases: Mut<Bases>| {
        // A removed model takes its command with it.
        bases.0.retain(|&model, command| {
            let Some((body, center)) = base(world, model) else {
                return false;
            };
            let mut backend = world.resource_mut::<PhysicsBackend>();
            let Some(state) = backend.state(body) else {
                return false;
            };
            let (linear, angular) = next_velocity(&state, center, command, dt);
            if let Err(error) = backend.set_world_velocity(body, linear, angular) {
                world
                    .resource::<StepFault>()
                    .report(BaseFault { model, error });
            }
            true
        });
    });
}

/// The body's velocity at its centre of mass for the step of `dt` ahead.
fn next_velocity(
    state: &gz_physics::BodyState,
    center: DVec3,
    command: &BaseCommand,
    dt: f64,
) -> ([f64; 3], [f64; 3]) {
    let orientation = DQuat::from_array(state.orientation);
    let arm = orientation * center;
    let velocity = DVec3::from_array(state.velocity);
    let mut angular = DVec3::from_array(state.angular_velocity);
    let origin = velocity - angular.cross(arm);

    let change = command.yaw_rate - angular.z;
    let limit = command.angular_acceleration * dt;
    angular.z += change.clamp(-limit, limit);

    // The heading halfway through the step, so that an arc closes on itself.
    let halfway = DQuat::from_rotation_z(angular.z * dt / 2.0);
    let forward = (orientation * DVec3::X).truncate().normalize_or(DVec2::X);
    let turned = |v: DVec2| (halfway * v.extend(0.0)).truncate();
    let wanted = turned(forward.rotate(DVec2::from_array(command.velocity)));
    let current = origin.truncate();
    let planar = current + (wanted - current).clamp_length_max(command.linear_acceleration * dt);

    let linear = planar.extend(origin.z) + angular.cross(halfway * arm);
    (linear.to_array(), angular.to_array())
}
