// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn load(xml: &str) -> Result<Simulation> {
    Ok(load_world_with_sdf_step(
        xml,
        "terrain_walk.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?)
}

pub(super) fn bind(sim: &mut Simulation, course: Course) -> Result<(Robot, u64)> {
    let world = sim.world_mut();
    let mut query = world.query::<(&Name, &EntityId, Option<&BodyHandle>)>();
    let mut named = |name: &str| {
        query
            .iter(world)
            .find(|(n, _, _)| n.0 == name)
            .ok_or_else(|| format!("missing {name}"))
    };
    let floor = named("default::floor")?.1.get();
    let mut extra = Vec::new();
    for i in 1..course.decks().len() {
        extra.push(
            named(&format!("default::tile{i}::ground"))?
                .2
                .ok_or("missing support")?
                .id(),
        );
    }
    let robot = Robot::bind_on(sim, &extra)?;
    // The SDF reset restores the integration parameters captured at load.
    // Install the experiment's solver settings at the start of each epoch.
    {
        let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
        let native = backend
            .downcast_mut::<MultiFidelityBackend>()
            .ok_or("missing local physics")?;
        native.set_contact_linear_slop(0.0001)?;
        native.set_static_contact_frequency_hz(240.)?;
        native.refine_terrain_landings(&robot.feet, &robot.grounds, 4)?;
    }
    Ok((robot, floor))
}

pub(crate) const EDIT_MS: usize = 1200;

pub(crate) fn edit(sim: &mut Simulation, change: TreadChange) -> Result<()> {
    if change == TreadChange::Steady {
        return Ok(());
    }
    let world = sim.world_mut();
    let id = world
        .query::<(&Name, &EntityId)>()
        .iter(world)
        .find(|(n, _)| n.0 == "default::tile1")
        .ok_or("missing movable tread")?
        .1
        .get();
    let mut state = gz_sim_scene::model_state(sim, id)?;
    state.translation[2] += change.delta_m();
    gz_sim_scene::set_model_state(sim, id, state)?;
    Ok(())
}
