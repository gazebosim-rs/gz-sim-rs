// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Select additional native solves near either finite support after loss of reach.
use super::{Phase, Result, rig};
use gz_physics::{BodyId, PhysicsBackend};
use gz_sim_core::Simulation;
use gz_sim_scene::primary_contact::landing_bounds::{LandingBounds, LandingBox, LandingRest};
use gz_sim_scene::{BodyHandle, Name};
use serde::Serialize;
use std::time::Duration;

#[derive(Default, Serialize)]
pub(super) struct Counts {
    refined_ticks: u32,
    ordinary_ticks: u32,
    first_refined_ms: Option<f64>,
}
pub(super) struct Landing {
    parcel: BodyId,
    collision: LandingBox,
    decks: [LandingBounds; 2],
    gravity: [f64; 3],
    active: bool,
    rest: LandingRest,
    pub counts: Counts,
}
impl Landing {
    pub fn bind(sim: &Simulation, sdf: &sdformat::Sdf) -> Result<Self> {
        let w = sim.world();
        let mut ids = w
            .try_query::<(&Name, &BodyHandle)>()
            .ok_or("missing rigid links")?;
        let world = sdf.worlds.first().ok_or("missing landing world")?;
        let mut shape =
            |model: &str, link: &str, stationary: bool| -> Result<(BodyId, LandingBox)> {
                let m = world
                    .models
                    .iter()
                    .find(|m| m.name == model && m.is_static == stationary)
                    .ok_or("missing landing model or unsupported mobility")?;
                let l = m
                    .links
                    .iter()
                    .find(|l| l.name == link)
                    .ok_or("missing landing link")?;
                let [collision] = l.collisions.as_slice() else {
                    return Err("landing requires one collision per nominated link".into());
                };
                let sdformat::Geometry::Box { size } = collision.geometry else {
                    return Err("landing requires cuboids".into());
                };
                let pose = |p| sdf.resolve_pose(p, &m.scoped_name, &l.scoped_name, &l.scoped_name);
                let shape = LandingBox::from_link(
                    size.map(|s| s * 0.5),
                    pose(&collision.pose)?,
                    pose(&l.inertial.pose)?.translation,
                )
                .ok_or("invalid landing cuboid")?;
                let id = ids
                    .iter(w)
                    .find(|(n, _)| n.0 == l.scoped_name)
                    .map(|(_, b)| b.id())
                    .ok_or("missing rigid landing body")?;
                Ok((id, shape))
            };
        let (parcel, collision) = shape("parcel", "body", false)?;
        let mut support = |model, link| -> Result<LandingBounds> {
            let (id, shape) = shape(model, link, true)?;
            Ok(shape.bounds(
                &w.resource::<PhysicsBackend>()
                    .state(id)
                    .ok_or("missing fixed support")?,
            ))
        };
        Ok(Self {
            parcel,
            collision,
            decks: [
                support("receiver", "deck")?,
                support("catch_basin", "floor")?,
            ],
            gravity: world.gravity,
            active: false,
            rest: LandingRest::default(),
            counts: Counts::default(),
        })
    }
    pub fn prepare(
        &mut self,
        sim: &mut Simulation,
        phase: Phase,
        basin_force: f64,
        calls: u32,
    ) -> Result<()> {
        if phase != Phase::Missed {
            return Ok(());
        }
        let body = sim
            .world()
            .resource::<PhysicsBackend>()
            .state(self.parcel)
            .ok_or("missing parcel state")?;
        let settled = self.rest.settled(
            basin_force > 0.1,
            &body,
            rig::DT,
            Duration::from_millis(10),
            0.002,
            0.1,
        );
        let swept = self.collision.swept(&body, self.gravity, rig::DT, 0.0005);
        let refine = !settled && self.decks.iter().any(|deck| deck.overlaps(swept));
        if refine {
            self.counts
                .first_refined_ms
                .get_or_insert(sim.elapsed().as_secs_f64() * 1000.);
            self.counts.refined_ticks += 1;
        } else {
            self.counts.ordinary_ticks += 1;
        }
        if refine != self.active {
            rig::interval::set_native_calls(sim, if refine { calls } else { 1 })?;
            self.active = refine;
        }
        Ok(())
    }
}

#[cfg(test)]
#[path = "landing_tests.rs"]
mod tests;
