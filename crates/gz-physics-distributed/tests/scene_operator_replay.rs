// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use bevy_ecs::prelude::*;
use gz_physics::PhysicsBackend;
use gz_physics_distributed::{SceneBackend, pool::PlacementRecord};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::{Phase, Simulation, StepFault, UpdateInfo};
use gz_sim_scene::{
    PhysicsEngine, WorldLoadOptions, WorldRuntimeOptions, passive_checkpoint::PassivePoolScene,
};
use std::{error::Error, path::Path, time::Duration};

type Test = Result<(), Box<dyn Error>>;
const DT: Duration = Duration::from_millis(10);
const WORKER: &str = env!("CARGO_BIN_EXE_physics_worker");

fn loaded() -> Result<Simulation, Box<dyn Error>> {
    Ok(PassivePoolScene::load(
        include_str!("../../../examples/distributed_ground.sdf"),
        "ground.sdf",
        "default",
        WorldLoadOptions {
            engine: PhysicsEngine::DistributedIslands(3),
            step: Some(DT),
            noise_seed: [0; 32],
            distributed_worker: Some(Path::new(WORKER)),
        },
        WorldRuntimeOptions::default(),
    )?
    .into_simulation())
}

fn at(tick: u64) -> PlacementRecord {
    PlacementRecord {
        target_tick: tick,
        optional_move: None,
    }
}

#[derive(Resource)]
struct Exchange {
    next: Option<PhysicsBackend>,
    previous: Option<PhysicsBackend>,
}

fn exchange_once(world: &mut World) {
    if world.resource::<Exchange>().previous.is_none() {
        let next = world.resource_mut::<Exchange>().next.take();
        let original = world.remove_resource::<PhysicsBackend>();
        if let Some(next) = next {
            world.insert_resource(next);
        }
        world.resource_mut::<Exchange>().previous = original;
    }
}

#[test]
fn an_identical_receipt_cannot_authorize_a_different_physics_world() -> Test {
    let mut control = loaded()?;
    SceneBackend::step_simulation_with_placement(&mut control, &at(1))?;
    let mut twin = loaded()?;
    SceneBackend::step_simulation_with_placement(&mut twin, &at(1))?;
    let swaps = [
        (
            twin.world_mut().remove_resource::<PhysicsBackend>(),
            "replaced",
        ),
        (Some(MultiFidelityBackend::new([0.; 3])?.into()), "replaced"),
        (None, "removed"),
    ];
    let expected = control
        .world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<SceneBackend>()
        .unwrap();
    for (next, reason) in swaps {
        let mut sim = loaded()?;
        sim.world_mut().insert_resource(Exchange {
            next,
            previous: None,
        });
        sim.add_systems(Phase::PostStep, exchange_once);
        let result = SceneBackend::step_simulation_with_placement(&mut sim, &at(1));
        assert!(result.unwrap_err().to_string().contains(reason));
        let retired = sim
            .world()
            .resource::<Exchange>()
            .previous
            .as_ref()
            .unwrap()
            .downcast_ref::<SceneBackend>()
            .unwrap();
        assert_eq!(
            retired.last_island_placement(),
            expected.last_island_placement()
        );
        assert_eq!(retired.pool_frame(), expected.pool_frame());
    }
    Ok(())
}

#[test]
fn replay_reports_missing_backend_pool_and_unexecuted_physics_phase() -> Test {
    let mut sim = Simulation::new(DT)?;
    let rejected = |sim: &mut Simulation, text: &str| {
        let e = SceneBackend::step_simulation_with_placement(sim, &at(1)).unwrap_err();
        assert!(e.to_string().contains(text), "{e}");
    };
    let clock = sim.world_mut().remove_resource::<UpdateInfo>().unwrap();
    rejected(&mut sim, "committed clock is inconsistent");
    sim.world_mut().insert_resource(clock);
    rejected(&mut sim, "installed physics backend");
    sim.world_mut()
        .insert_resource(PhysicsBackend::from(MultiFidelityBackend::new([0.; 3])?));
    rejected(&mut sim, "distributed scene");
    sim.world_mut()
        .insert_resource(PhysicsBackend::from(SceneBackend::new(
            Path::new(WORKER),
            [0.; 3],
            DT,
        )?));
    rejected(&mut sim, "initialized process pool");
    assert_eq!(sim.committed_update_info()?.iteration, 0);
    let mut donor = loaded()?;
    sim.world_mut().insert_resource(
        donor
            .world_mut()
            .remove_resource::<PhysicsBackend>()
            .unwrap(),
    );
    rejected(&mut sim, "did not commit");
    let scene = sim
        .world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<SceneBackend>()
        .unwrap();
    assert_eq!(scene.pool_frame().unwrap().tick, 0);
    assert!(scene.last_island_placement().is_none());
    let mut faulted = loaded()?;
    faulted.add_systems(Phase::PreStep, |fault: Res<StepFault>| {
        fault.report(std::io::Error::other("controller stopped before physics"));
    });
    rejected(&mut faulted, "simulation system failed");
    rejected(&mut faulted, "simulation system failed");
    let idle = faulted
        .world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<SceneBackend>()
        .unwrap();
    assert_eq!(idle.pool_frame().unwrap().tick, 0);
    assert!(idle.last_island_placement().is_none());
    Ok(())
}
