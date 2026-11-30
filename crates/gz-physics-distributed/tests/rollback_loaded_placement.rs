// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A lost acknowledgement may leave multiple live workers ahead of the published floor.
use gz_physics_distributed::{
    physics::{GroundPlane, SimulationStep, fixture},
    pool::{PlacementMember, PlacementMove, PlacementRecord, PoolNativeRecovery, WorkerPool},
};
use std::{error::Error, path::Path, time::Duration};

#[test]
fn cancel_completed_handoff_restores_contact_and_queued_impulse_before_different_placement()
-> Result<(), Box<dyn Error>> {
    let binary = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let gravity = [0., 0., -9.81];
    let mut foot = fixture()[1].clone();
    foot.position = [0., 0., foot.size[2] * 0.5];
    foot.linear = [0.; 3];
    foot.friction = 0.6;
    let mut live = WorkerPool::spawn(
        binary,
        6751,
        vec![vec![foot], vec![], vec![]],
        SimulationStep::Ms10,
        Some(GroundPlane::with_friction(0., 0.6)?),
        32,
    )?;
    let stay = |target_tick| PlacementRecord {
        target_tick,
        optional_move: None,
    };
    for tick in 1..=6 {
        live.advance_islands_with_placement(gravity, &[], &stay(tick))?;
    }
    assert!(
        live.frame().workers[0]
            .snapshot
            .supports
            .iter()
            .any(|p| p.body == 2 && p.normal_impulse > 0.)
    );
    live.queue_impulse(2, [0.03, 0., 0.])?;
    let dir = tempfile::tempdir()?;
    let archive = dir.path().join("loaded.gzpool");
    live.save_native_recovery(&archive)?;
    let mut control = PoolNativeRecovery::open(&archive)?.resume(binary)?;
    let proposed = |destination| PlacementRecord {
        target_tick: 7,
        optional_move: Some(PlacementMove {
            source: 0,
            destination,
            members: vec![PlacementMember {
                id: 2,
                generation: 0,
            }],
        }),
    };
    // Source and destination have both advanced their ownership protocol when
    // the final, independent participant disappears during its step.
    let floor = live.frame().clone();
    live.terminate_after_command(2, 0)?;
    assert!(
        live.advance_islands_with_placement(gravity, &[], &proposed(1))
            .is_err()
    );
    assert_eq!(live.frame(), &floor);
    assert!(live.rollback_interrupted_placement()?);
    assert!(!live.rollback_interrupted_placement()?);
    assert_eq!(live.frame(), &floor);
    assert!(
        live.set_handoff_confirmation_window(Some(Duration::ZERO))
            .is_err()
    );
    live.set_handoff_confirmation_window(Some(Duration::from_millis(150)))?;
    live.terminate_after_command(0, 0)?;
    let next = proposed(2);
    assert_eq!(
        live.advance_islands_with_placement(gravity, &[], &next)?,
        control.advance_islands_with_placement(gravity, &[], &next)?
    );
    assert_eq!(live.frame().workers[2].generations[&2], 1);
    assert!(live.frame().workers[2].snapshot.supports[0].normal_impulse > 0.);
    for tick in 8..=10 {
        assert_eq!(
            live.advance_islands_with_placement(gravity, &[], &stay(tick))?,
            control.advance_islands_with_placement(gravity, &[], &stay(tick))?
        );
    }
    Ok(())
}

#[test]
fn restored_parallel_ground_islands_require_fresh_measured_work_before_placement()
-> Result<(), Box<dyn Error>> {
    use gz_physics_distributed::pool::{PoolBalancePolicy, PoolLoadMode};
    use std::num::NonZeroU16;
    let binary = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let gravity = [0., 0., -9.81];
    let feet = (0..2)
        .map(|i| {
            let mut b = fixture()[1].clone();
            b.id = i + 1;
            b.position = [128. * i as f64, 0., b.size[2] * 0.5];
            b.linear = [0.; 3];
            b
        })
        .collect();
    let mut pool = WorkerPool::spawn(
        binary,
        6752,
        vec![feet, vec![], vec![]],
        SimulationStep::Ms10,
        Some(GroundPlane::new(0.)?),
        32,
    )?;
    pool.set_local_helper_limit(Some(1));
    for tick in 1..=4 {
        pool.advance_islands_with_placement(
            gravity,
            &[],
            &PlacementRecord {
                target_tick: tick,
                optional_move: None,
            },
        )?;
    }
    let dir = tempfile::tempdir()?;
    let file = dir.path().join("islands.gzpool");
    pool.save_native_recovery(&file)?;
    let mut reference = PoolNativeRecovery::open(file)?.resume(binary)?;
    reference.set_local_helper_limit(Some(0));
    let measure = |p: &mut WorkerPool, control: &mut WorkerPool| -> Result<_, Box<dyn Error>> {
        let token =
            p.start_load_sample_with_mode(NonZeroU16::new(1).unwrap(), PoolLoadMode::Scheduled)?;
        let decision = PlacementRecord {
            target_tick: p.frame().tick + 1,
            optional_move: None,
        };
        assert_eq!(
            p.advance_islands_with_placement(gravity, &[], &decision)?,
            control.advance_islands_with_placement(gravity, &[], &decision)?
        );
        let sample = p.finish_load_sample(token)?;
        assert_eq!(sample.workers()[0].len(), 2);
        assert!(sample.workers()[0].iter().all(|row| row.elapsed_ns > 0));
        Ok(sample)
    };
    let policy = PoolBalancePolicy {
        horizon: NonZeroU16::new(4).unwrap(),
        handoff_cost: Duration::from_secs(86_400),
    };
    let sample = measure(&mut pool, &mut reference)?;
    // An unrepresentable measured handoff budget must fail before moving either native world.
    assert!(
        pool.plan_rebalance(
            &sample,
            PoolBalancePolicy {
                handoff_cost: Duration::MAX,
                ..policy
            },
            gravity,
            &[]
        )
        .is_err()
    );
    assert!(
        pool.plan_rebalance(&sample, policy, gravity, &[])?
            .is_none()
    );
    let pid = pool.worker_pid(0);
    pool.recover(0)?;
    assert_ne!(pool.worker_pid(0), pid);
    assert!(pool.plan_rebalance(&sample, policy, gravity, &[]).is_err());
    let fresh = measure(&mut pool, &mut reference)?;
    assert!(pool.plan_rebalance(&fresh, policy, gravity, &[])?.is_none());
    assert_eq!(pool.frame().workers[0].snapshot.supports.len(), 2);
    Ok(())
}
