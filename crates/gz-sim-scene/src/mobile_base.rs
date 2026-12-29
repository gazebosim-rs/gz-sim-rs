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
    /// Most the drive speeds up or slows the base, in m/s², besides what holds it
    /// on a slope. It also bounds the push on what stands in the way, at the
    /// base's mass times this; downhill, the slope's pull on the base can add to
    /// that. What holds the base on a slope also resists a push up it. Infinite
    /// for at once, and for a push that grows as the step shrinks.
    pub linear_acceleration: f64,
    /// Most the yaw rate changes, in rad/s². Infinite for at once.
    pub angular_acceleration: f64,
}

/// Beyond any base, and short of what overflows in the solver, in m/s and rad/s.
const MAX_VELOCITY: f64 = 1e6;

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum BaseError {
    #[error(
        "a base is a top-level dynamic model of one link and no joints, on the multifidelity engine"
    )]
    UnsupportedModel,
    #[error("a base command needs velocities of at most 1e6 and accelerations above zero")]
    InvalidCommand,
    #[error("model is not a commanded base")]
    NotCommanded,
}

/// Model id to its drive. Runtime only: reset drops every command.
#[derive(Resource, Default)]
struct Bases(BTreeMap<u64, Drive>);

struct Drive {
    command: BaseCommand,
    /// What it gave the body for the last step.
    given: Option<Given>,
}

#[derive(Clone, Copy)]
struct Given {
    /// Of the centre of mass.
    velocity: DVec3,
    angular: DVec3,
    /// The velocity a force took from the slide down a slope, over the step.
    hold: DVec3,
}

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
    if !velocities.into_iter().all(|v| v.abs() <= MAX_VELOCITY)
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
    let bases = &mut sim.world_mut().resource_mut::<Bases>().0;
    bases
        .entry(model)
        .and_modify(|drive| drive.command = command)
        .or_insert(Drive {
            command,
            given: None,
        });
    Ok(())
}

/// Leave a base to physics, at the velocity it has.
pub fn release_base(sim: &mut Simulation, model: u64) -> Result<(), BaseError> {
    base_command(sim, model).ok_or(BaseError::NotCommanded)?;
    sim.world_mut().resource_mut::<Bases>().0.remove(&model);
    Ok(())
}

/// The command a base is moving at, if any.
pub fn base_command(sim: &Simulation, model: u64) -> Option<BaseCommand> {
    entity_by_id(sim.world(), model)?;
    let bases = sim.world().get_resource::<Bases>()?;
    bases.0.get(&model).map(|drive| drive.command)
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
    if info.dt.is_zero() {
        return;
    }
    let dt = info.dt.as_secs_f64();
    let gravity = world.get_resource::<Gravity>();
    let gravity = gravity.map_or(DVec3::ZERO, |g| DVec3::from_array(g.0));
    world.resource_scope(|world, mut bases: Mut<Bases>| {
        // A removed model takes its command with it.
        bases.0.retain(|&model, drive| {
            let Some((body, center)) = base(world, model) else {
                return false;
            };
            let mut backend = world.resource_mut::<PhysicsBackend>();
            let Some(state) = backend.state(body) else {
                return false;
            };
            let next = next_velocity(&state, center, gravity, drive, dt);
            drive.given = Some(next);
            let [linear, angular] = [next.velocity, next.angular].map(|v| v.to_array());
            let given = inverse_mass(&backend, body).and_then(|inverse_mass| {
                let force = next.hold / (inverse_mass * dt);
                backend.set_world_velocity(body, linear, angular)?;
                backend.add_world_wrench(body, force.to_array(), [0.0; 3])
            });
            if let Err(error) = given {
                world
                    .resource::<StepFault>()
                    .report(BaseFault { model, error });
            }
            true
        });
    });
}

/// The engine's own, read off what an impulse of one would do.
fn inverse_mass(backend: &PhysicsBackend, body: BodyId) -> Result<f64, PhysicsError> {
    let engine = backend.downcast_ref::<MultiFidelityBackend>();
    let engine = engine.expect("a base is on the multifidelity engine");
    let velocity = |impulse| engine.velocity_after_impulse(body, [0.0, 0.0, impulse], [0.0; 3]);
    Ok(velocity(1.0)?.0[2] - velocity(0.0)?.0[2])
}

/// What to give the body for the step of `dt` ahead.
fn next_velocity(
    state: &gz_physics::BodyState,
    center: DVec3,
    gravity: DVec3,
    drive: &Drive,
    dt: f64,
) -> Given {
    let command = &drive.command;
    let orientation = DQuat::from_array(state.orientation);
    let arm = orientation * center;
    let velocity = DVec3::from_array(state.velocity);
    let mut angular = DVec3::from_array(state.angular_velocity);
    let turned = |v: DVec2, yaw: f64| DVec2::from_angle(yaw).rotate(v);
    let given_yaw = drive.given.map_or(angular.z, |given| given.angular.z);

    // How fast the centre of mass goes about the link's origin at a yaw rate.
    let tilting = angular;
    let about = |yaw_rate: f64, arm: DVec3| tilting.with_z(yaw_rate).cross(arm);

    // The body still has the velocity set halfway through the last step. A contact
    // that turned it since pushed its centre of mass, and not its origin.
    let last_turn = angular.z * dt / 2.0;
    let last_arm = DQuat::from_rotation_z(-last_turn) * arm;
    let origin = velocity - about(given_yaw, last_arm);

    let limit = command.angular_acceleration * dt;
    let steered = |from: f64| from + (command.yaw_rate - from).clamp(-limit, limit);
    angular.z = steered(angular.z);

    // Halfway through this step, so that an arc closes on itself.
    let turn = angular.z * dt / 2.0;
    let halfway_arm = DQuat::from_rotation_z(turn) * arm;
    let swing = about(angular.z, halfway_arm);
    let forward = (orientation * DVec3::X).truncate().normalize_or(DVec2::X);
    let wanted = turned(forward.rotate(DVec2::from_array(command.velocity)), turn);
    let wanted = wanted + swing.truncate();
    // A base's velocity turns with it, as wheels make it.
    let current = turned(origin.truncate(), last_turn + turn)
        + about(steered(given_yaw), halfway_arm).truncate();

    // On a slope the drive also holds the base there, against as much of the slide
    // as the last step had: a base that something else holds too slides less. In
    // the air nothing holds it.
    let up = orientation * DVec3::Z;
    let fall = gravity * dt;
    let slide = fall - up * fall.dot(up);
    let hold = drive.given.map_or(DVec3::ZERO, |given| {
        let gained = velocity - given.velocity;
        let borne = (gained - fall).dot(up) > fall.length() / 2.0;
        let share = (gained - given.hold).dot(slide) / slide.length_squared();
        if borne && share > 0.0 {
            -slide * share.min(1.0)
        } else {
            DVec3::ZERO
        }
    });

    let limit = command.linear_acceleration * dt;
    let planar = current + (wanted - current).clamp_length_max(limit);
    Given {
        velocity: planar.extend(velocity.z - about(tilting.z, last_arm).z + swing.z),
        angular,
        hold,
    }
}
