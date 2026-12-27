// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! `/world/<name>/set_physics`, of which the real-time factor can change in a run.
use crate::{Error, Server};
use gz_sim_core::Simulation;
use gz_sim_proto::{msgs::Physics, prost::Message};
use std::{sync::mpsc, time::Duration};

/// The longest a step may take in real time. Requests are read once a step, so
/// a slower world could not be told to speed up again.
const MAX_UPDATE_PERIOD: Duration = Duration::from_secs(1);

/// The real-time factor the world's physics profile declares, or 1 without one.
pub fn declared_real_time_factor(simulation: &Simulation) -> f64 {
    simulation
        .world()
        .get_resource::<gz_sim_scene::WorldPhysics>()
        .and_then(gz_sim_scene::WorldPhysics::selected)
        .map_or(1.0, |physics| physics.real_time_factor)
}

impl Server {
    /// The real-time factor to run at; zero is as fast as possible. `Server` does
    /// not wait between ticks: who calls `tick` does.
    pub fn real_time_factor(&self) -> f64 {
        self.real_time_factor
    }

    pub(super) fn poll_set_physics(&mut self) -> Result<(), Error> {
        for _ in 0..self.command_budget.get() {
            let request = match self.physics_requests.try_recv() {
                Ok(request) => request,
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => return Err(Error::WorldClosed),
            };
            let set = Physics::decode(request.payload.as_slice())
                .is_ok_and(|physics| self.set_physics(&physics));
            if set {
                self.counters.physics_set += 1;
            } else {
                self.counters.physics_requests_rejected += 1;
            }
            if self.world_io.reply_boolean(request, set).is_err() {
                self.counters.response_failures += 1;
            }
        }
        Ok(())
    }

    /// As upstream, a factor or step that is not positive asks for no change.
    fn set_physics(&mut self, physics: &Physics) -> bool {
        let step = self.simulation.step_duration().as_secs_f64();
        let other_step =
            physics.max_step_size > 0.0 && (physics.max_step_size - step).abs() > step * 1e-9;
        if other_step || physics.max_step_size.is_nan() || physics.gravity.is_some() {
            return false;
        }
        let factor = physics.real_time_factor;
        if factor <= 0.0 {
            return true;
        }
        let paced = Duration::try_from_secs_f64(step / factor)
            .is_ok_and(|period| !period.is_zero() && period <= MAX_UPDATE_PERIOD);
        if paced {
            self.real_time_factor = factor;
        }
        paced
    }
}

#[cfg(test)]
#[path = "../tests/private/set_physics.rs"]
mod tests;
