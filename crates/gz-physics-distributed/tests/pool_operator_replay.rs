// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics::BodyState;
use gz_physics_distributed::{
    coordinator::Error,
    physics::{Body, BodyWrench, SimulationStep, fixture},
    pool::{PeriodicPlacement, PlacementRecord, WorkerPool},
};
use std::path::Path;

type Test = Result<(), Box<dyn std::error::Error>>;
fn body(id: u64, x: f64) -> Body {
    Body {
        id,
        position: [x, 0., 0.],
        linear: [0.; 3],
        ..fixture()[1].clone()
    }
}

fn pool(seeds: Vec<Vec<Body>>) -> Result<WorkerPool, Error> {
    WorkerPool::spawn(
        Path::new(env!("CARGO_BIN_EXE_physics_worker")),
        730184,
        seeds,
        SimulationStep::Ms10,
        None,
        128,
    )
}

#[test]
fn lost_step_receipts_fence_paused_population_edits_until_the_physics_outcome_is_known() -> Test {
    let seeds = || vec![vec![body(0, -1.)], vec![body(1, 1.)], vec![]];
    let mut p = pool(seeds())?;
    let mut reference = pool(seeds())?;
    let state = BodyState {
        position: [-2., 0., 0.],
        orientation: [0., 0., 0., 1.],
        velocity: [0.; 3],
        angular_velocity: [0.; 3],
    };
    let valid: PeriodicPlacement = "1,1,100,0".parse()?;
    let invalid = PeriodicPlacement {
        sample_ticks: valid.horizon_ticks,
        ..valid
    };
    assert!(p.set_periodic_placement(Some(invalid)).is_err());
    assert!(p.validate_state_in_field(42, state, [0.; 3], &[]).is_err());
    let load = [BodyWrench {
        id: 42,
        force: [0., 1., 0.],
        torque: [0.; 3],
    }];
    assert!(p.validate_state_in_field(0, state, [0.; 3], &load).is_err());
    let record = PlacementRecord {
        target_tick: 1,
        optional_move: None,
    };
    assert!(
        p.validate_island_placement([0.; 3], &load, &record)
            .is_err()
    );
    let raw = r#"{"target_tick":1,"optional_move":{"source":0,"destination":1,"members":[{"id":0,"generation":"lost"}]}}"#;
    assert!(serde_json::from_str::<PlacementRecord>(raw).is_err());
    p.drop_next_acknowledgement(1)?;
    assert!(matches!(
        p.advance_islands_with_placement([0.; 3], &[], &record),
        Err(Error::Transport(_))
    ));
    assert!(matches!(
        p.validate_island_placement([0., 0., -9.81], &[], &record),
        Err(Error::Pending)
    ));
    assert!(matches!(
        p.replace_state_in_field(0, state, [0.; 3], &[]),
        Err(Error::Pending)
    ));
    assert!(matches!(p.insert_body(body(2, 4.)), Err(Error::Pending)));
    assert!(matches!(p.retire(0), Err(Error::Pending)));
    assert_eq!(p.frame(), reference.frame());
    assert!(p.rollback_interrupted_placement()?);
    for world in [&mut p, &mut reference] {
        world.replace_state_in_field(0, state, [0.; 3], &[])?;
        world.insert_body(body(2, 4.))?;
        world.retire(2)?;
    }
    // An interrupted ordinary step also needs its own final receipt before replay.
    p.drop_next_acknowledgement(0)?;
    assert!(matches!(
        p.advance_islands_in_field([0.; 3], &[]),
        Err(Error::Transport(_))
    ));
    assert!(matches!(
        p.validate_island_placement([0.; 3], &[], &record),
        Err(Error::Pending)
    ));
    p.advance_islands_in_field([0.; 3], &[])?;
    reference.advance_islands_in_field([0.; 3], &[])?;
    assert_eq!(p.frame(), reference.frame());
    assert_eq!(p.last_island_placement(), Some(&record));
    Ok(())
}

#[test]
fn thirty_third_nearby_body_requires_a_larger_solver_and_retains_its_unused_handle() -> Test {
    let mut chunks = vec![Vec::new(); 3];
    for id in 0..32 {
        chunks[id % 3].push(body(id as u64, id as f64 * 0.70));
    }
    let mut p = pool(chunks)?;
    p.advance()?;
    let before = p.frame().clone();
    assert!(matches!(
        p.insert_body(body(32, 32. * 0.70)),
        Err(Error::Colocation | Error::Capacity)
    ));
    assert_eq!(p.frame(), &before);
    p.insert_body(body(32, 40.))?;
    p.advance()?;
    assert!(p.frame().body(32).is_some());
    Ok(())
}

#[test]
fn measured_load_transfers_publish_a_record_that_recreates_every_owner_and_body() -> Test {
    let seeds = || {
        vec![
            (0..8).map(|id| body(id, 5. * id as f64)).collect(),
            vec![],
            vec![],
        ]
    };
    let mut measured = pool(seeds())?;
    let mut playback = pool(seeds())?;
    measured.set_periodic_placement(Some("2,4,24,0".parse()?))?;
    for tick in 1..=32 {
        measured.advance_islands_in_field([0.; 3], &[])?;
        let published = measured.last_island_placement().unwrap();
        let bytes = serde_json::to_vec(published)?;
        let recorded: PlacementRecord = serde_json::from_slice(&bytes)?;
        assert_eq!(recorded.target_tick, tick);
        playback.advance_islands_with_placement([0.; 3], &[], &recorded)?;
        assert_eq!(playback.frame(), measured.frame());
        if let Some(movement) = recorded.optional_move {
            let (at, decision) = measured
                .placement_status()
                .unwrap()
                .last_move
                .as_ref()
                .unwrap();
            assert_eq!(*at, tick);
            assert_eq!(
                (movement.source, movement.destination),
                (decision.source, decision.destination)
            );
            for member in movement.members {
                assert!(decision.members.contains(&member.id));
                let owner = &playback.frame().workers[usize::from(movement.destination)];
                assert_eq!(owner.generations[&member.id], member.generation + 1);
            }
            return Ok(());
        }
    }
    assert_eq!(
        std::thread::available_parallelism()?.get(),
        1,
        "no transfer after eight eligible measurement periods"
    );
    Ok(())
}
