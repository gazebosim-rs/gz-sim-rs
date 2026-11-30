// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use std::{error::Error, fs, path::PathBuf};

type Test = std::result::Result<(), Box<dyn Error>>;

#[test]
#[ignore = "requires the qualified warm humanoid checkpoint and physical worker"]
fn rejected_local_archives_and_failed_publications_preserve_one_loaded_owner() -> Test {
    let worker = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let source = fs::read(std::env::var("GZ_ROBOT_LOADED_CUT")?)?;
    let session = tempfile::tempdir()?;
    let reference = tempfile::tempdir()?;
    let file = session.path().join(FILE);
    fs::write(&file, &source)?;
    fs::write(reference.path().join(FILE), &source)?;
    let mut managed = GroundedRobotPool::resume(&worker, session.path())?;
    let mut control = GroundedRobotPool::resume(&worker, reference.path())?;
    let epoch = managed.epoch();
    let tick = managed.tick();
    let j = managed.spec().joints[0].joint_id;
    let body = managed.spec().links[0].id;
    let staged = RobotLocalInputs {
        efforts: vec![(j, 0.125)],
        forces: vec![(body, [2., -1., 0.])],
    };
    for pool in [&mut managed, &mut control] {
        pool.queue_effort(j, 0.0625)?;
    }
    let guard = managed.release_to_local_at(epoch, tick, [0x58; 32], staged.clone())?;
    assert_eq!(guard.inputs(), &staged);
    let archive = fs::read(&file)?;
    drop(guard);
    drop(managed);
    type Change = fn(&mut LocalCut);
    for (why, change) in [
        (
            "unknown joint",
            (|s| s.inputs.efforts[0].0 = u64::MAX) as Change,
        ),
        ("duplicate force", |s| {
            s.inputs.forces.push(s.inputs.forces[0])
        }),
        ("nonfinite torque", |s| {
            s.inputs.efforts[0].1 = f64::INFINITY
        }),
        ("nonfinite force", |s| s.inputs.forces[0].1[2] = f64::NAN),
        ("owner generation", |s| s.generation = s.epoch),
        ("body pose", |s| {
            s.snapshot.state.links[0].position[1] += 0.001
        }),
        ("unloaded reaction signed zero", |s| {
            let impulse = s
                .snapshot
                .reactions
                .iter_mut()
                .flat_map(|reaction| &mut reaction.tangent_impulse)
                .find(|impulse| **impulse == 0.)
                .expect("standing fixture has unloaded links");
            *impulse = -*impulse;
        }),
        ("support reaction", |s| {
            s.snapshot.reactions[0].normal_impulse += 0.25
        }),
        ("support witness", |s| {
            s.snapshot.patches[0].points[0].solver_point[2] += 0.001
        }),
        ("missing native graph", |s| s.snapshot.image = None),
        ("native graph checksum", |s| {
            s.snapshot.image.as_mut().unwrap()[12] ^= 1
        }),
    ] {
        let mut cut: LocalCut = codec(FILE_LIMIT).deserialize(&archive[40..])?;
        change(&mut cut);
        let bytes = codec(FILE_LIMIT).serialize(&cut)?;
        let altered = [LOCAL_ARCHIVE.as_slice(), &Sha256::digest(&bytes), &bytes].concat();
        fs::write(&file, &altered)?;
        assert!(
            ReturnedGroundedRobot::resume(session.path()).is_err(),
            "accepted different {why}"
        );
        assert_eq!(fs::read(&file)?, altered);
    }
    fs::write(&file, &archive)?;
    let mut local = ReturnedGroundedRobot::resume(session.path())?;
    assert_eq!(local.inputs(), &staged);
    control.advance_with_inputs_at(epoch, tick, &staged.efforts, &staged.forces)?;
    let image = control.native_image().unwrap().to_vec();
    let next = tick + 1;
    // The private physical result exists. Refuse publication and reopen the old cut.
    let blocked = session.path().join("barrier.pending.gzhinge");
    fs::create_dir(&blocked)?;
    assert!(matches!(
        local.checkpoint_native(epoch, next, &image),
        Err(ArticulationError::Publication(_))
    ));
    assert!(!local.publication_certain());
    assert!(local.checkpoint_native(epoch, next, &image).is_err());
    assert_eq!(fs::read(&file)?, archive);
    fs::remove_dir(&blocked)?;
    drop(local);
    let mut local = ReturnedGroundedRobot::resume(session.path())?;
    assert_eq!(local.inputs(), &staged);
    local.checkpoint_native(epoch, next, &image)?;
    assert_eq!(local.inputs(), &RobotLocalInputs::default());
    let acknowledged = fs::read(&file)?;

    let missing_worker = session.path().join("missing-worker");
    assert!(
        local
            .rejoin_workers_at(&missing_worker, epoch, next, &image)
            .is_err()
    );
    assert!(local.publication_certain());
    fs::create_dir(&blocked)?;
    assert!(matches!(
        local.rejoin_workers_at(&worker, epoch, next, &image),
        Err(ArticulationError::Publication(_))
    ));
    assert!(!local.publication_certain());
    assert!(
        local
            .rejoin_workers_at(&worker, epoch, next, &image)
            .is_err()
    );
    assert_eq!(fs::read(&file)?, acknowledged);
    fs::remove_dir(blocked)?;
    drop(local);

    let mut local = ReturnedGroundedRobot::resume(session.path())?;
    let mut recovered = local.rejoin_workers_at(&worker, epoch, next, &image)?;
    for _ in 0..8 {
        assert_eq!(control.native_image(), recovered.native_image());
        assert_eq!(control.ground_patches(), recovered.ground_patches());
        assert_eq!(control.ground_reactions(), recovered.ground_reactions());
        control.advance()?;
        recovered.advance()?;
    }
    Ok(())
}

#[test]
#[ignore = "requires a warm humanoid and real worker-to-local authority transitions"]
fn reopening_discards_stale_and_future_staging_files_across_owner_changes() -> Test {
    let worker = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let source = std::fs::read(std::env::var("GZ_ROBOT_LOADED_CUT")?)?;
    let seed = tempfile::tempdir()?;
    let seed_file = seed.path().join(FILE);
    fs::write(&seed_file, &source)?;
    let mut managed = GroundedRobotPool::resume(&worker, seed.path())?;
    let joint = managed.spec().joints[0].joint_id;
    managed.queue_effort(joint, -0.0625)?;
    let prior = fs::read(&seed_file)?;
    managed.advance()?;
    let next = fs::read(&seed_file)?;
    let local = managed.release_to_local_at(
        managed.epoch(),
        managed.tick(),
        [0x39; 32],
        RobotLocalInputs::default(),
    )?;
    let returned = fs::read(&seed_file)?;
    drop(local);
    drop(managed);
    assert_ne!(prior, next);
    assert_ne!(next, returned);

    for (published, abandoned, is_local) in [
        (&prior, &next, false),
        (&next, &prior, false),
        (&next, &returned, false),
        (&returned, &next, true),
        (&returned, &prior, true),
    ] {
        let dir = tempfile::tempdir()?;
        let twins = tempfile::tempdir()?;
        let file = dir.path().join(FILE);
        fs::write(&file, published)?;
        fs::write(
            twins.path().join(FILE),
            if is_local { &next } else { published },
        )?;
        // An earlier successful opener established the staging name in the ledger.
        if is_local {
            drop(ReturnedGroundedRobot::resume(dir.path())?);
        } else {
            drop(GroundedRobotPool::resume(&worker, dir.path())?);
        }
        let staging = dir.path().join("barrier.pending.gzhinge");
        fs::write(&staging, abandoned)?;
        let mut control = GroundedRobotPool::resume(&worker, twins.path())?;
        let mut recovered = if is_local {
            let mut local = ReturnedGroundedRobot::resume(dir.path())?;
            assert_eq!(fs::read(&file)?, *published);
            assert_eq!(
                (local.epoch(), local.tick()),
                (control.epoch(), control.tick())
            );
            let native = local.native_image().to_vec();
            local.rejoin_workers_at(&worker, local.epoch(), local.tick(), &native)?
        } else {
            let recovered = GroundedRobotPool::resume(&worker, dir.path())?;
            assert_eq!(fs::read(&file)?, *published);
            recovered
        };
        assert!(!staging.try_exists()?);
        for _ in 0..8 {
            assert_eq!(
                (recovered.epoch(), recovered.tick()),
                (control.epoch(), control.tick())
            );
            assert_eq!(recovered.native_image(), control.native_image());
            assert_eq!(recovered.ground_patches(), control.ground_patches());
            recovered.advance()?;
            control.advance()?;
        }
    }
    Ok(())
}

#[test]
#[ignore = "exercises real owner loss and discarded unacknowledged native inputs at release"]
fn returning_a_robot_reconciles_the_published_load_after_an_unacknowledged_solve_or_owner_loss()
-> Test {
    #[derive(Clone, Copy)]
    enum Interruption {
        PrivateSolve,
        OwnerKilled,
        CannotRestartWorker,
    }

    let stock = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let source = fs::read(std::env::var("GZ_ROBOT_LOADED_CUT")?)?;
    for fault in [
        Interruption::PrivateSolve,
        Interruption::OwnerKilled,
        Interruption::CannotRestartWorker,
    ] {
        let session = tempfile::tempdir()?;
        let twin = tempfile::tempdir()?;
        let file = session.path().join(FILE);
        fs::write(&file, &source)?;
        fs::write(twin.path().join(FILE), &source)?;
        let executable = if matches!(fault, Interruption::CannotRestartWorker) {
            let private = session.path().join("physics_worker");
            fs::copy(&stock, &private)?;
            private
        } else {
            stock.clone()
        };
        let mut p = GroundedRobotPool::resume(&executable, session.path())?;
        let mut control = GroundedRobotPool::resume(&stock, twin.path())?;
        let joint = p.spec().joints[0].joint_id;
        p.queue_effort(joint, 0.125)?;
        control.queue_effort(joint, 0.125)?;
        let accepted = fs::read(&file)?;
        let epoch = p.epoch();
        let tick = p.tick();
        if matches!(fault, Interruption::PrivateSolve) {
            // A worker finished the interval, but its controller did not publish that result.
            p.call(
                p.owner(),
                tick,
                p.generation(),
                Op::Step {
                    efforts: vec![(joint, -0.375)],
                    forces: vec![],
                },
            )?;
        } else {
            if matches!(fault, Interruption::CannotRestartWorker) {
                fs::remove_file(&executable)?;
            }
            let pid = p.worker_pid(p.owner()).unwrap();
            assert!(
                std::process::Command::new("kill")
                    .args(["-KILL", &pid.to_string()])
                    .status()?
                    .success()
            );
        }

        let release = |p: &mut GroundedRobotPool| {
            p.release_to_local_at(epoch, tick, [0x6a; 32], RobotLocalInputs::default())
        };
        let mut local = match fault {
            Interruption::OwnerKilled => release(&mut p)?,
            Interruption::PrivateSolve => {
                assert!(release(&mut p).is_err());
                p.check_interval(epoch, tick)?;
                assert_eq!(fs::read(&file)?, accepted);
                release(&mut p)?
            }
            Interruption::CannotRestartWorker => {
                assert!(release(&mut p).is_err());
                assert!(p.check_interval(epoch, tick).is_err());
                assert_eq!(fs::read(&file)?, accepted);
                drop(p);
                let mut restored = GroundedRobotPool::resume(&stock, session.path())?;
                release(&mut restored)?
            }
        };
        assert_eq!(local.native_image(), control.native_image().unwrap());
        let retained = local.native_image().to_vec();
        let mut recovered = local.rejoin_workers_at(&stock, epoch, tick, &retained)?;
        assert_eq!(
            recovered
                .observation()
                .joints
                .iter()
                .find(|row| row.joint_id == joint)
                .unwrap()
                .pending_effort,
            Some(0.125)
        );
        for _ in 0..8 {
            recovered.advance()?;
            control.advance()?;
            assert_eq!(recovered.native_image(), control.native_image());
            assert_eq!(recovered.ground_reactions(), control.ground_reactions());
        }
    }
    Ok(())
}
