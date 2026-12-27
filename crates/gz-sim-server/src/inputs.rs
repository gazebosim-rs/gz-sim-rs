// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The inputs that change a running world, recorded with the step each took
//! effect on and applied again on that step.
use crate::Server;
use bevy_ecs::prelude::Resource;
use gz_sim_core::Simulation;
use gz_sim_proto::msgs::{WorldControl, WorldReset};
use gz_sim_scene::ApplyLinkWrenchMode;
use std::{collections::BTreeMap, fmt, str::FromStr, time::Duration};

/// A change to a running world, by the public ids of what it changes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Input {
    Reset,
    RemoveModel {
        model: u64,
    },
    /// Position in m and orientation as x, y, z, w. The model moves on as it was moving.
    SetPose {
        model: u64,
        position: [f64; 3],
        orientation: [f64; 4],
    },
    /// Hz.
    ImuRate {
        sensor: u64,
        rate: f64,
    },
    /// N or N·m.
    JointForce {
        joint: u64,
        force: f64,
    },
    /// The command of a `JointPositionController` or `JointController`.
    JointController {
        controller: u64,
        command: f64,
    },
    /// The command of a `DiffDrive` model, in m/s and rad/s.
    DiffDrive {
        model: u64,
        linear: f64,
        angular: f64,
    },
    /// On a link or a model's canonical link, in N and N·m, for one step or until cleared.
    LinkWrench {
        entity: u64,
        force: [f64; 3],
        torque: [f64; 3],
        persistent: bool,
    },
    ClearLinkWrench {
        entity: u64,
    },
}

/// An input, and the end of the step it is applied at. As text it is
/// `EPOCH TIME_NS KIND [ID] VALUES..`, which reads back to the same value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimedInput {
    /// The number of resets before it.
    pub epoch: u64,
    /// Simulation time.
    pub time: Duration,
    pub input: Input,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("not an input `EPOCH TIME_NS KIND [ID] VALUES..`")]
pub struct InvalidInput;

impl fmt::Display for TimedInput {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {} ", self.epoch, self.time.as_nanos())?;
        let mut row = |kind: &str, id: u64, values: &[&[f64]]| {
            write!(f, "{kind} {id}")?;
            values
                .iter()
                .copied()
                .flatten()
                .try_for_each(|value| write!(f, " {value}"))
        };
        match &self.input {
            Input::Reset => f.write_str("reset"),
            Input::RemoveModel { model } => row("remove_model", *model, &[]),
            Input::SetPose {
                model,
                position,
                orientation,
            } => row("set_pose", *model, &[position, orientation]),
            Input::ImuRate { sensor, rate } => row("imu_rate", *sensor, &[&[*rate]]),
            Input::JointForce { joint, force } => row("joint_force", *joint, &[&[*force]]),
            Input::JointController {
                controller,
                command,
            } => row("joint_controller", *controller, &[&[*command]]),
            Input::DiffDrive {
                model,
                linear,
                angular,
            } => row("diff_drive", *model, &[&[*linear, *angular]]),
            Input::LinkWrench {
                entity,
                force,
                torque,
                persistent,
            } => {
                let kind = if *persistent {
                    "persistent_link_wrench"
                } else {
                    "link_wrench"
                };
                row(kind, *entity, &[force, torque])
            }
            Input::ClearLinkWrench { entity } => row("clear_link_wrench", *entity, &[]),
        }
    }
}

impl FromStr for TimedInput {
    type Err = InvalidInput;

    fn from_str(line: &str) -> Result<Self, InvalidInput> {
        let mut words = line.split_ascii_whitespace();
        let epoch = number(words.next())?;
        let time = Duration::from_nanos(number(words.next())?);
        let kind = words.next().ok_or(InvalidInput)?;
        let input = if kind == "reset" {
            Input::Reset
        } else {
            let id = number(words.next())?;
            let mut next = || number::<f64>(words.next());
            match kind {
                "remove_model" => Input::RemoveModel { model: id },
                "set_pose" => Input::SetPose {
                    model: id,
                    position: [next()?, next()?, next()?],
                    orientation: [next()?, next()?, next()?, next()?],
                },
                "imu_rate" => Input::ImuRate {
                    sensor: id,
                    rate: next()?,
                },
                "joint_force" => Input::JointForce {
                    joint: id,
                    force: next()?,
                },
                "joint_controller" => Input::JointController {
                    controller: id,
                    command: next()?,
                },
                "diff_drive" => Input::DiffDrive {
                    model: id,
                    linear: next()?,
                    angular: next()?,
                },
                "link_wrench" | "persistent_link_wrench" => Input::LinkWrench {
                    entity: id,
                    force: [next()?, next()?, next()?],
                    torque: [next()?, next()?, next()?],
                    persistent: kind == "persistent_link_wrench",
                },
                "clear_link_wrench" => Input::ClearLinkWrench { entity: id },
                _ => return Err(InvalidInput),
            }
        };
        let read = Self { epoch, time, input };
        words.next().is_none().then_some(read).ok_or(InvalidInput)
    }
}

fn number<T: FromStr>(word: Option<&str>) -> Result<T, InvalidInput> {
    word.and_then(|word| word.parse().ok()).ok_or(InvalidInput)
}

/// The inputs that took effect, while they are recorded.
#[derive(Resource, Default)]
struct Recorded {
    inputs: Vec<TimedInput>,
    /// Links whose wrenches the next tick clears, also those set before it.
    clears: Vec<u64>,
}

pub(super) fn start(sim: &mut Simulation) {
    sim.world_mut().init_resource::<Recorded>();
}

pub(super) fn take(sim: &mut Simulation) -> Vec<TimedInput> {
    let recorded = sim.world_mut().get_resource_mut::<Recorded>();
    recorded.map_or_else(Vec::new, |mut recorded| {
        std::mem::take(&mut recorded.inputs)
    })
}

/// Note that `input` took effect.
pub(super) fn record(sim: &mut Simulation, input: Input) {
    let (epoch, time) = (sim.epoch(), sim.elapsed());
    if let Some(mut recorded) = sim.world_mut().get_resource_mut::<Recorded>() {
        recorded.inputs.push(TimedInput { epoch, time, input });
    }
}

/// Note a reset that took place at `epoch` and `time`.
pub(super) fn record_reset(sim: &mut Simulation, epoch: u64, time: Duration) {
    if let Some(mut recorded) = sim.world_mut().get_resource_mut::<Recorded>() {
        // It also cancels the clears that wait for a tick.
        recorded.clears.clear();
        let input = Input::Reset;
        recorded.inputs.push(TimedInput { epoch, time, input });
    }
}

/// Note that the next tick clears a link's wrenches.
pub(super) fn record_clear(sim: &mut Simulation, entity: u64) {
    if let Some(mut recorded) = sim.world_mut().get_resource_mut::<Recorded>() {
        recorded.clears.push(entity);
    }
}

/// Note the clears that the tick about to run carries out.
pub(super) fn record_clears(sim: &mut Simulation) {
    let recorded = sim.world_mut().get_resource_mut::<Recorded>();
    let clears = recorded.map(|mut recorded| std::mem::take(&mut recorded.clears));
    for entity in clears.unwrap_or_default() {
        record(sim, Input::ClearLinkWrench { entity });
    }
}

/// Inputs to apply, by epoch, time and the order they were given in.
#[derive(Default)]
pub(super) struct Scheduled {
    inputs: BTreeMap<(u64, Duration, u64), Input>,
    given: u64,
}

impl Server {
    /// Record each input that takes effect from now on, whether it comes over the
    /// wire or from [`Self::schedule_input`]. What an application changes by
    /// calling this server, and link impulses on the GPU engine, are not recorded.
    pub fn record_inputs(&mut self) {
        start(&mut self.simulation);
    }

    /// The inputs recorded since they were last taken, in the order they took effect.
    pub fn take_recorded_inputs(&mut self) -> Vec<TimedInput> {
        take(&mut self.simulation)
    }

    /// Apply `input` at the end of the first step at or after its time, or in the
    /// next `prepare_io` if that has passed. Inputs of one time keep the order
    /// they are given in. The step does not depend on the real-time factor, on
    /// pauses or on stepping, so a run given another run's recorded inputs repeats it.
    pub fn schedule_input(&mut self, input: TimedInput) {
        let scheduled = &mut self.scheduled_inputs;
        let key = (input.epoch, input.time, scheduled.given);
        scheduled.inputs.insert(key, input.input);
        scheduled.given += 1;
    }

    pub(super) fn apply_scheduled_inputs(&mut self) {
        while let Some(due) = self.scheduled_inputs.inputs.first_entry() {
            let (epoch, time, _) = *due.key();
            if (epoch, time) > (self.simulation.epoch(), self.simulation.elapsed()) {
                break;
            }
            let input = due.remove();
            if self.apply_input(input) {
                self.counters.scheduled_inputs_applied += 1;
            } else {
                self.counters.scheduled_inputs_rejected += 1;
            }
        }
    }

    fn apply_input(&mut self, input: Input) -> bool {
        let sim = &mut self.simulation;
        let applied = match input {
            // These two are recorded where they take effect.
            Input::Reset => {
                return self.apply_control(WorldControl {
                    pause: self.simulation.is_paused(),
                    reset: Some(WorldReset {
                        all: true,
                        ..Default::default()
                    }),
                    ..Default::default()
                });
            }
            Input::SetPose {
                model,
                position,
                orientation,
            } => return self.place_model(model, position, orientation),
            Input::RemoveModel { model } => gz_sim_scene::remove_model(sim, model).is_ok(),
            Input::ImuRate { sensor, rate } => {
                gz_sim_scene::set_imu_rate(sim, sensor, rate).is_ok()
            }
            Input::JointForce { joint, force } => {
                gz_sim_scene::set_joint_force(sim, joint, force).is_ok()
            }
            Input::JointController {
                controller,
                command,
            } => gz_sim_scene::set_joint_controller_command(sim, controller, command).is_ok(),
            Input::DiffDrive {
                model,
                linear,
                angular,
            } => gz_sim_scene::set_diff_drive_command(sim, model, linear, angular).is_ok(),
            Input::LinkWrench {
                entity,
                force,
                torque,
                persistent,
            } => {
                let mode = if persistent {
                    ApplyLinkWrenchMode::Persistent
                } else {
                    ApplyLinkWrenchMode::Once
                };
                gz_sim_scene::queue_apply_link_wrench(sim, entity, force, torque, mode).is_ok()
            }
            Input::ClearLinkWrench { entity } => {
                gz_sim_scene::drop_persistent_link_wrenches(sim, entity).is_ok()
            }
        };
        if applied {
            record(sim, input);
        }
        applied
    }
}

#[cfg(test)]
#[path = "../tests/private/inputs.rs"]
mod tests;
