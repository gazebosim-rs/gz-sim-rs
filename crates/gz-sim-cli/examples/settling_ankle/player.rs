// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Run the measured trajectory on the simulator schedule. Physics owns the
//! complete interval and publishes one report before the next input.
use super::*;
use bevy_ecs::prelude::{Res, ResMut, Resource};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Phase, Simulation, StepFault, UpdateInfo};

#[derive(Default, Resource)]
pub(super) struct Last(pub StepReport);

pub(super) struct Player {
    pub sim: Simulation,
    pub body: BodyId,
    pub plane: BodyId,
    pub(super) leg: BodyId,
    joint: JointId,
}

impl Player {
    pub fn new(c: Case) -> Result<Self> {
        let Scene {
            world,
            body,
            leg,
            plane,
            joint,
        } = Scene::new(c)?;
        let mut sim = Simulation::new(Duration::from_nanos(c.step()))?;
        sim.world_mut().init_resource::<Last>();
        sim.add_systems(Phase::Reset, |mut last: ResMut<Last>| {
            last.0 = StepReport::default()
        });
        install_with_step(
            &mut sim,
            world,
            move |time: Res<UpdateInfo>,
                  fault: Res<StepFault>,
                  mut be: ResMut<PhysicsBackend>,
                  mut last: ResMut<Last>| {
                last.0 = StepReport::default();
                let Some(solver) = be.downcast_mut::<MultiFidelityBackend>() else {
                    fault.report(gz_physics::PhysicsError::InvalidValue);
                    return;
                };
                match c.solve(solver, joint, plane, time.dt) {
                    Ok(h) => last.0 = h,
                    Err(e) => fault.report(e),
                }
            },
        )?;
        Ok(Self {
            sim,
            body,
            leg,
            plane,
            joint,
        })
    }

    pub fn backend(&self) -> Result<&MultiFidelityBackend> {
        self.sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref()
            .ok_or_else(|| "missing moving ankle backend".into())
    }

    pub fn read(&self) -> Result<Observation> {
        observe(self.backend()?, self.body, self.leg, self.plane, self.joint)
    }

    pub fn advance(&mut self) -> Result<StepReport> {
        self.sim.step_exact(1)?;
        Ok(std::mem::take(
            &mut self.sim.world_mut().resource_mut::<Last>().0,
        ))
    }
}
