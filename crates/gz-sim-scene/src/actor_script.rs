// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Scripted actors: kinematic models that follow waypoints in simulation time.
//! Nothing an actor meets stops it or moves it.
use super::*;
use glam::{DQuat, DVec3};
use gz_sim_core::entity_by_id;
use std::collections::BTreeMap;

/// Where an actor is at a time after its script starts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Waypoint {
    pub time: Duration,
    /// Of the link origin, in the world.
    pub position: [f64; 3],
    /// Heading in rad: where the link's x axis points, seen from above. An actor
    /// turns through the values between two waypoints, so a whole turn is 2π
    /// more. It turns to the first waypoint the short way round.
    pub yaw: f64,
}

/// Waypoints an actor passes in straight lines, at a steady speed and turn rate
/// between each two. It starts from where it is when the script is set, and
/// waits where two waypoints share a pose.
#[derive(Clone, Debug, PartialEq)]
pub struct ActorScript {
    /// In increasing time, all after zero.
    pub waypoints: Vec<Waypoint>,
    /// Start again on reaching the last waypoint, which must be the starting pose.
    pub repeat: bool,
}

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum ActorError {
    #[error("an actor is a top-level kinematic model of one link, on the multifidelity engine")]
    UnsupportedModel,
    #[error("an actor script needs finite waypoints, in increasing time after zero")]
    InvalidWaypoints,
    #[error("a repeating actor script must end at the pose it starts from")]
    OpenLoop,
    #[error("waypoint {0} is too far from the one before it for the time between them")]
    TooFast(usize),
    #[error("a one-way boundary of a material only turns as its deck does")]
    CannotTurn,
    #[error("model has no actor script")]
    NoScript,
}

struct Running {
    start: Duration,
    /// The starting pose, then the script's waypoints.
    waypoints: Vec<Waypoint>,
    repeat: bool,
    /// What turns with the heading: the rest of the starting orientation.
    tilt: DQuat,
}

/// Model id to its script.
#[derive(Resource, Default)]
struct Scripts(BTreeMap<u64, Running>);

/// How far the ends of a repeating script may lie apart, in m and rad.
const CLOSED: f64 = 1e-6;
/// What a step may need over a script's own speed, to make up for rounding and
/// for how the engine rotates a body within a step.
const MARGIN: f64 = 1.02;
/// What a step does not correct, in m and rad. The engine refuses a velocity
/// whose square is zero, and some decks refuse the smallest turn.
const NEGLIGIBLE: f64 = 1e-12;

/// Move `model` along `script` from the next step on, in place of any script it
/// has. A reset starts a script again that was set before the first step and not
/// replaced or cleared since, and drops any other.
pub fn set_actor_script(
    sim: &mut Simulation,
    model: u64,
    script: &ActorScript,
) -> Result<(), ActorError> {
    let (link, body) = actor(sim.world(), model).ok_or(ActorError::UnsupportedModel)?;
    let backend = sim.world().resource::<PhysicsBackend>();
    let state = backend.state(body).ok_or(ActorError::UnsupportedModel)?;
    let orientation = DQuat::from_array(state.orientation);
    let forward = orientation * DVec3::X;
    let mut start = Waypoint {
        time: Duration::ZERO,
        position: state.position,
        yaw: forward.y.atan2(forward.x),
    };
    if let Some(first) = script.waypoints.first().filter(|w| w.yaw.is_finite()) {
        let turns = (first.yaw - start.yaw) / std::f64::consts::TAU;
        // Half a turn goes the way its sign says.
        start.yaw += (turns.abs() - 0.5).ceil().copysign(turns) * std::f64::consts::TAU;
    }
    let mut waypoints = vec![start];
    waypoints.extend(&script.waypoints);
    let last = waypoints[waypoints.len() - 1];
    let finite = |w: &Waypoint| w.yaw.is_finite() && w.position.iter().all(|v| v.is_finite());
    if script.waypoints.is_empty()
        || !waypoints.iter().all(finite)
        || waypoints
            .windows(2)
            .any(|pair| pair[0].time >= pair[1].time)
    {
        return Err(ActorError::InvalidWaypoints);
    }
    let dt = sim.step_duration();
    for (index, pair) in waypoints.windows(2).enumerate() {
        let time = (pair[1].time - pair[0].time).as_secs_f64() / MARGIN;
        let moved = DVec3::from_array(pair[1].position) - DVec3::from_array(pair[0].position);
        let turn = DVec3::Z * (pair[1].yaw - pair[0].yaw) / time;
        backend
            .validate_kinematic_velocity((moved / time).to_array(), turn.to_array(), dt)
            .map_err(|_| ActorError::TooFast(index))?;
        let turn = turn.to_array();
        if (pair[1].yaw - pair[0].yaw).abs() > NEGLIGIBLE
            && (damped_sole::translating_support(sim.world(), link)
                || !deformable::admits_angular_command(sim.world(), link, turn, dt))
        {
            return Err(ActorError::CannotTurn);
        }
    }
    let ends = DVec3::from_array(last.position).distance(DVec3::from_array(start.position));
    let turned = (last.yaw - start.yaw).rem_euclid(std::f64::consts::TAU);
    let turned = turned.min(std::f64::consts::TAU - turned);
    if script.repeat && (ends > CLOSED || turned > CLOSED) {
        return Err(ActorError::OpenLoop);
    }
    let running = Running {
        start: sim.elapsed(),
        waypoints,
        repeat: script.repeat,
        tilt: DQuat::from_rotation_z(-start.yaw) * orientation,
    };
    if !sim.world().contains_resource::<Scripts>() {
        sim.world_mut().init_resource::<Scripts>();
        sim.add_systems(Phase::PreStep, act);
        sim.add_systems(Phase::Reset, |mut scripts: ResMut<Scripts>| {
            scripts.0.retain(|_, script| script.start.is_zero());
        });
    }
    let mut scripts = sim.world_mut().resource_mut::<Scripts>();
    scripts.0.insert(model, running);
    Ok(())
}

/// Stop an actor where it is.
pub fn clear_actor_script(sim: &mut Simulation, model: u64) -> Result<(), ActorError> {
    let scripts = sim.world_mut().get_resource_mut::<Scripts>();
    let removed = scripts.and_then(|mut scripts| scripts.0.remove(&model));
    removed.ok_or(ActorError::NoScript)?;
    if let Some((_, body)) = actor(sim.world(), model) {
        let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
        // A body at rest is one the engine has admitted.
        let _ = backend.set_world_velocity(body, [0.0; 3], [0.0; 3]);
    }
    Ok(())
}

/// The waypoint an actor is on its way to, counted from zero, or `None` once it
/// has passed them all or if it has no script.
pub fn actor_waypoint(sim: &Simulation, model: u64) -> Option<usize> {
    let script = sim.world().get_resource::<Scripts>()?.0.get(&model)?;
    entity_by_id(sim.world(), model)?;
    let time = script.time(sim.elapsed());
    script.waypoints[1..].iter().position(|w| w.time > time)
}

/// The link of a model that can be an actor, by id and by body.
fn actor(world: &World, model: u64) -> Option<(u64, BodyId)> {
    let model = entity_by_id(world, model)?;
    let parent = world.get::<ChildOf>(model)?.parent();
    let mut links = world.get::<Children>(model)?.iter();
    let link = links.find(|&child| world.get::<EntityKind>(child) == Some(&EntityKind::Link))?;
    let body = world.get::<BodyHandle>(link)?.id();
    let backend = world.get_resource::<PhysicsBackend>()?;
    let engine = backend.downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>()?;
    (world.get::<EntityKind>(model) == Some(&EntityKind::Model)
        && world.get::<EntityKind>(parent) == Some(&EntityKind::World)
        && backend.is_kinematic(body) == Some(true)
        && engine.translation_path(body).is_none())
    .then_some((world.get::<EntityId>(link)?.get(), body))
}

impl Running {
    /// The script's own time when the simulation's is `now`.
    fn time(&self, now: Duration) -> Duration {
        let time = now.saturating_sub(self.start);
        let end = self.waypoints[self.waypoints.len() - 1].time;
        if !self.repeat {
            return time.min(end);
        }
        Duration::from_nanos_u128(time.as_nanos() % end.as_nanos())
    }

    /// The link's pose at a simulation time.
    fn pose(&self, now: Duration) -> (DVec3, DQuat) {
        let time = self.time(now);
        let next = self.waypoints.partition_point(|w| w.time <= time);
        let next = next.min(self.waypoints.len() - 1);
        let (from, to) = (&self.waypoints[next - 1], &self.waypoints[next]);
        let part = (time - from.time).as_secs_f64() / (to.time - from.time).as_secs_f64();
        let position = DVec3::from_array(from.position).lerp(DVec3::from_array(to.position), part);
        let yaw = from.yaw + (to.yaw - from.yaw) * part;
        (position, DQuat::from_rotation_z(yaw) * self.tilt)
    }
}

#[derive(Debug, thiserror::Error)]
#[error("actor {model}: {error}")]
struct ActorFault {
    model: u64,
    error: PhysicsError,
}

fn act(world: &mut World) {
    let info = *world.resource::<UpdateInfo>();
    if info.dt.is_zero() {
        return;
    }
    let dt = info.dt.as_secs_f64();
    world.resource_scope(|world, mut scripts: Mut<Scripts>| {
        scripts.0.retain(|&model, script| {
            let Some((_, body)) = actor(world, model) else {
                // A reset brings a removed model back, and its first script with it.
                return script.start.is_zero();
            };
            let mut backend = world.resource_mut::<PhysicsBackend>();
            let Some(state) = backend.state(body) else {
                return false;
            };
            // From where the body is, so that rounding never adds up.
            let (position, orientation) = script.pose(info.sim_time);
            let moved = position - DVec3::from_array(state.position);
            let mut turn = orientation * DQuat::from_array(state.orientation).conjugate();
            if turn.w < 0.0 {
                turn = -turn;
            }
            let [linear, angular] = [moved, turn.to_scaled_axis()].map(|by| {
                if by.length() < NEGLIGIBLE {
                    DVec3::ZERO
                } else {
                    by / dt
                }
            });
            // Another command may have moved it further than one step makes up for.
            let mut share = 1.0;
            let set = loop {
                let [linear, angular] = [linear, angular].map(|v| (v * share).to_array());
                let valid = backend.validate_kinematic_velocity(linear, angular, info.dt);
                if valid.is_ok() || share < 1e-3 {
                    break valid.and_then(|()| backend.set_world_velocity(body, linear, angular));
                }
                share *= 0.5;
            };
            if let Err(error) = set {
                world
                    .resource::<StepFault>()
                    .report(ActorFault { model, error });
            }
            true
        });
    });
}
