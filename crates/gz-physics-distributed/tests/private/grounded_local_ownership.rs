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
