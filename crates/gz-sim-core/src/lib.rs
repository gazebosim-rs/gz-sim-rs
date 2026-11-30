// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Explicit simulation steps over a Bevy ECS world, independent of rendering.

mod fault;
pub use fault::StepFault;

mod identity;
pub use identity::{
    EntityId, EntityLookup, IdentityError, ReservedId, advance_entity_id_floor, assign_id,
    entity_by_id, next_entity_id, reserve_id, restore_id,
};

use bevy_ecs::{prelude::*, schedule::ScheduleConfigs, system::ScheduleSystem};
use std::{any::TypeId, collections::HashSet, time::Duration};

/// Ordered phases of one simulation tick. Systems within a phase may run in parallel.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Phase {
    Ingress,
    Lifecycle,
    PreStep,
    PhysicsPrepare,
    PhysicsStep,
    PhysicsCommit,
    PostStep,
    Publish,
    Finalize,
    Reset,
}

/// Time visible to systems. `sim_time` is the end of the step, as in gz-sim.
#[derive(Resource, Debug, Clone, Copy, PartialEq, Eq)]
pub struct UpdateInfo {
    pub start_time: Duration,
    pub sim_time: Duration,
    pub dt: Duration,
    pub iteration: u64,
    pub epoch: u64,
    pub paused: bool,
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum StepError {
    #[error("step duration must be positive")]
    ZeroDuration,
    #[error("simulation time, iteration, or epoch overflow")]
    Overflow,
    #[error("committed clock is inconsistent with the fixed timestep or last update")]
    InvalidClock,
    #[error("a simulation system failed")]
    Faulted,
}

/// Owns the ECS and advances only when explicitly requested.
///
/// `tick` respects pause; `step_exact` advances a requested number of steps even
/// while paused. Reset handlers restore domain state; the core resets only time.
/// Reported faults stop later registered systems and make the run terminal.
/// Earlier/running/deferred effects are not rolled back; panics also invalidate the run.
pub struct Simulation {
    world: World,
    schedule: Schedule,
    reset_schedule: Schedule,
    schedule_revision: u64,
    step_duration: Duration,
    elapsed: Duration,
    iteration: u64,
    epoch: u64,
    paused: bool,
    extensions: HashSet<TypeId>,
    faulted: bool,
}

fn validate_committed_clock(step_duration: Duration, info: UpdateInfo) -> Result<(), StepError> {
    if step_duration.is_zero() {
        return Err(StepError::ZeroDuration);
    }
    let elapsed = step_duration
        .as_nanos()
        .checked_mul(u128::from(info.iteration));
    let valid_dt = if info.dt.is_zero() {
        info.paused || (info.iteration == 0 && info.epoch != 0)
    } else {
        info.dt == step_duration && !info.paused && info.iteration > 0
    };
    if elapsed != Some(info.sim_time.as_nanos())
        || info.start_time.checked_add(info.dt) != Some(info.sim_time)
        || !valid_dt
    {
        return Err(StepError::InvalidClock);
    }
    Ok(())
}

impl Simulation {
    pub fn new(step_duration: Duration) -> Result<Self, StepError> {
        Self::from_committed_clock(
            step_duration,
            UpdateInfo {
                start_time: Duration::ZERO,
                sim_time: Duration::ZERO,
                dt: Duration::ZERO,
                iteration: 0,
                epoch: 0,
                paused: true,
            },
            true,
        )
    }

    /// Start a fresh ECS world at a previously committed clock boundary. Callers
    /// restore domain resources before advancing. The current pause setting can
    /// differ from the recorded update after step_exact or a pause command.
    pub fn from_committed_clock(
        step_duration: Duration,
        info: UpdateInfo,
        paused: bool,
    ) -> Result<Self, StepError> {
        validate_committed_clock(step_duration, info)?;
        let mut world = World::new();
        world.init_resource::<StepFault>();
        world.insert_resource(info);
        let mut schedule = Schedule::default();
        schedule.set_executor(bevy_ecs::schedule::SingleThreadedExecutor::new());
        schedule.configure_sets(
            (
                Phase::Ingress,
                Phase::Lifecycle,
                Phase::PreStep,
                Phase::PhysicsPrepare,
                Phase::PhysicsStep,
                Phase::PhysicsCommit,
                Phase::PostStep,
                Phase::Publish,
                Phase::Finalize,
            )
                .chain(),
        );
        Ok(Self {
            world,
            schedule,
            reset_schedule: Schedule::default(),
            schedule_revision: 0,
            step_duration,
            elapsed: info.sim_time,
            iteration: info.iteration,
            epoch: info.epoch,
            paused,
            extensions: HashSet::new(),
            faulted: false,
        })
    }

    /// Selects Bevy's executor for ticks; reset handlers keep their own schedule.
    /// The default avoids worker handoffs in the ordered headless pipeline.
    /// Backend-internal and query parallelism are independent of this choice.
    pub fn set_step_executor(
        &mut self,
        executor: impl bevy_ecs::schedule::SystemExecutor + 'static,
    ) {
        self.schedule.set_executor(executor);
        self.record_schedule_change();
    }

    /// Claims a system extension once, independently of mutable ECS resources.
    pub fn register_extension<T: 'static>(&mut self) -> bool {
        self.extensions.insert(TypeId::of::<T>())
    }

    /// Registers systems using Bevy's own scheduling configuration.
    pub fn add_systems<M>(
        &mut self,
        phase: Phase,
        systems: impl IntoScheduleConfigs<ScheduleSystem, M>,
    ) {
        let configured: ScheduleConfigs<ScheduleSystem> =
            systems.in_set(phase).distributive_run_if(fault::healthy);
        if phase == Phase::Reset {
            self.reset_schedule.add_systems(configured);
        } else {
            self.schedule.add_systems(configured);
        }
        self.record_schedule_change();
    }

    /// Initializes pending registrations without running tick/reset callbacks.
    /// Use before a lifecycle transaction that changes both schedules.
    pub fn initialize_schedules(&mut self) -> Result<(), bevy_ecs::schedule::ScheduleError> {
        self.schedule.initialize(&mut self.world)?;
        self.reset_schedule.initialize(&mut self.world)?;
        Ok(())
    }

    /// World-local version of the installed tick/reset callbacks and executor.
    /// An external owner may use this to reject restoring a customized schedule.
    pub fn schedule_revision(&self) -> u64 {
        self.schedule_revision
    }

    fn record_schedule_change(&mut self) {
        self.schedule_revision = self
            .schedule_revision
            .checked_add(1)
            .expect("schedule revision exhausted");
    }

    /// Registered (tick, reset) system counts, including pending registrations.
    pub fn scheduled_system_counts(&self) -> (usize, usize) {
        (
            self.schedule.graph().systems.len(),
            self.reset_schedule.graph().systems.len(),
        )
    }

    /// Count the systems in one phase without running or retiring them.
    pub fn phase_system_count(
        &mut self,
        phase: Phase,
    ) -> Result<usize, bevy_ecs::schedule::ScheduleError> {
        let schedule = if phase == Phase::Reset {
            &mut self.reset_schedule
        } else {
            &mut self.schedule
        };
        schedule.initialize(&mut self.world)?;
        // In an initialized graph the only missing lookup is an unregistered phase.
        Ok(schedule
            .graph()
            .systems_in_set(phase.intern())
            .map_or(0, |set| set.len()))
    }

    /// Retires all systems in a Bevy set while retaining ordering for reactivation.
    /// Owned system and per-system condition state is released before success.
    /// Collective/set-level condition state remains with retained ordering sets.
    /// `phase` selects the tick schedule or the separate reset schedule.
    /// Call at a lifecycle boundary outside schedule execution. Bevy may initialize
    /// pending registrations; removal errors follow its schedule error contract.
    pub fn remove_systems_in_set<M>(
        &mut self,
        phase: Phase,
        set: impl IntoSystemSet<M>,
    ) -> Result<usize, bevy_ecs::schedule::ScheduleError> {
        let schedule = if phase == Phase::Reset {
            &mut self.reset_schedule
        } else {
            &mut self.schedule
        };
        let removed = schedule.remove_systems_in_set(
            set,
            &mut self.world,
            bevy_ecs::schedule::ScheduleCleanupPolicy::RemoveSystemsOnly,
        )?;
        // Rebuild now so retired executable systems release Local/query state
        // before the lifecycle boundary returns, even if no later tick runs.
        let initialized = schedule.initialize(&mut self.world);
        if removed != 0 {
            self.record_schedule_change();
        }
        initialized?;
        Ok(removed)
    }

    pub fn world(&self) -> &World {
        &self.world
    }

    /// Direct ECS access. UpdateInfo is refreshed before every tick and reset.
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
    }

    pub fn is_paused(&self) -> bool {
        self.paused
    }

    pub fn elapsed(&self) -> Duration {
        self.elapsed
    }

    /// Validate the externally visible update against the privately committed clock.
    /// Recovery callers can reject overwritten ECS clock data before publication.
    pub fn committed_update_info(&self) -> Result<UpdateInfo, StepError> {
        let info = *self
            .world
            .get_resource::<UpdateInfo>()
            .ok_or(StepError::InvalidClock)?;
        if info.epoch != self.epoch
            || info.iteration != self.iteration
            || info.sim_time != self.elapsed
        {
            return Err(StepError::InvalidClock);
        }
        validate_committed_clock(self.step_duration, info)?;
        Ok(info)
    }

    /// Epoch of the committed simulation state.
    pub fn epoch(&self) -> u64 {
        self.epoch
    }

    /// Whether the current run has failed and cannot advance or reset.
    pub fn is_faulted(&self) -> bool {
        self.faulted || self.fault().is_some()
    }

    pub fn step_duration(&self) -> Duration {
        self.step_duration
    }

    /// First typed diagnostic from a failed system, retained for this run.
    pub fn fault(&self) -> Option<&(dyn std::error::Error + Send + Sync + 'static)> {
        self.world.resource::<StepFault>().error()
    }

    fn ensure_healthy(&mut self) -> Result<(), StepError> {
        if self.faulted || self.fault().is_some() {
            self.faulted = true;
            return Err(StepError::Faulted);
        }
        Ok(())
    }

    /// Runs all phases once. Paused ticks have zero dt and do not advance time.
    pub fn tick(&mut self) -> Result<UpdateInfo, StepError> {
        self.run_tick(self.paused)
    }

    /// Advances exactly `count` steps, retaining the current pause setting.
    /// Overflow is checked for the whole request before any system runs.
    pub fn step_exact(&mut self, count: u64) -> Result<(), StepError> {
        self.ensure_healthy()?;
        self.validate_steps(count)?;
        for _ in 0..count {
            self.run_tick(false)?;
        }
        Ok(())
    }

    /// Checks a complete future request without advancing or changing pause state.
    pub fn validate_steps(&self, count: u64) -> Result<(), StepError> {
        if self.faulted || self.fault().is_some() {
            return Err(StepError::Faulted);
        }
        let nanos = self
            .step_duration
            .as_nanos()
            .checked_mul(u128::from(count))
            .ok_or(StepError::Overflow)?;
        let available = (Duration::MAX - self.elapsed).as_nanos();
        if nanos > available || self.iteration.checked_add(count).is_none() {
            return Err(StepError::Overflow);
        }
        Ok(())
    }

    fn run_tick(&mut self, paused: bool) -> Result<UpdateInfo, StepError> {
        self.ensure_healthy()?;
        let previous = *self.world.resource::<UpdateInfo>();
        let dt = if paused {
            Duration::ZERO
        } else {
            self.step_duration
        };
        let end = self.elapsed.checked_add(dt).ok_or(StepError::Overflow)?;
        let iteration = self
            .iteration
            .checked_add(u64::from(!paused))
            .ok_or(StepError::Overflow)?;
        let info = UpdateInfo {
            start_time: self.elapsed,
            sim_time: end,
            dt,
            iteration,
            epoch: self.epoch,
            paused,
        };
        self.world.insert_resource(info);
        self.schedule.run(&mut self.world);
        if let Err(error) = self.ensure_healthy() {
            self.world.insert_resource(previous);
            return Err(error);
        }
        self.elapsed = end;
        self.iteration = iteration;
        Ok(info)
    }

    /// Starts a new epoch and invokes reset handlers without advancing physics.
    pub fn reset(&mut self) -> Result<(), StepError> {
        self.ensure_healthy()?;
        let epoch = self.validate_reset()?;
        self.elapsed = Duration::ZERO;
        self.iteration = 0;
        self.epoch = epoch;
        self.world.insert_resource(UpdateInfo {
            start_time: Duration::ZERO,
            sim_time: Duration::ZERO,
            dt: Duration::ZERO,
            iteration: 0,
            epoch,
            paused: self.paused,
        });
        self.reset_schedule.run(&mut self.world);
        self.ensure_healthy()
    }

    /// Checks the next reset epoch before a domain transaction changes the world.
    pub fn validate_reset(&self) -> Result<u64, StepError> {
        if self.faulted || self.fault().is_some() {
            return Err(StepError::Faulted);
        }
        self.epoch.checked_add(1).ok_or(StepError::Overflow)
    }
}

#[cfg(test)]
#[path = "../tests/private/overflow.rs"]
mod overflow_tests;
