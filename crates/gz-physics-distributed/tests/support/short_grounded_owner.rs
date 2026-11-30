// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_distributed::grounded_robot::{
    GroundedRobotPool, ReturnedGroundedRobot, RobotLocalInputs,
};

fn require_short<T>(result: PoolResult<T>) {
    match result {
        Err(ArticulationError::Publication(e)) => assert_eq!(e.kind(), io::ErrorKind::FileTooLarge),
        Err(e) => panic!("expected short publication: {e}"),
        Ok(_) => panic!("published a partially written grounded robot"),
    }
}

pub(super) fn standing_robot(exe: &Path) -> Result<()> {
    let dir = tempfile::tempdir()?;
    let control_dir = tempfile::tempdir()?;
    let archive = "barrier.gzgroundedrobot";
    let file = dir.path().join(archive);
    let seed = lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grounded-feedback/standing-batch16.gzgroundedrobot.lz4"
    ))?;
    fs::write(&file, &seed)?;
    fs::write(control_dir.path().join(archive), &seed)?;
    let mut managed = GroundedRobotPool::resume(exe, dir.path())?;
    let mut control = GroundedRobotPool::resume(exe, control_dir.path())?;
    let epoch = managed.epoch();
    let tick = managed.tick();
    let width = managed.width();
    let joint = managed.spec().joints[0].joint_id;
    let foot_count = |p: &GroundedRobotPool| {
        p.ground_patches()
            .iter()
            .filter(|patch| patch.points.iter().any(|q| q.normal_impulse > 0.))
            .count()
    };
    assert_eq!(foot_count(&managed), 2);
    let inputs = RobotLocalInputs {
        efforts: vec![(joint, 0.03125)],
        forces: vec![(managed.spec().links[0].id, [0.25, -0.125, 0.])],
    };
    for p in [&mut managed, &mut control] {
        p.queue_effort(joint, -0.015625)?;
    }
    let held = fs::read(&file)?;
    let original_names = names(dir.path())?;
    // The native owner has already fenced itself when the local-owner file is published.
    require_short(with_writer_limit(48, || {
        managed.release_to_local_at(epoch, tick, [0x58; 32], inputs.clone())
    })?);
    assert_eq!(fs::read(&file)?, held);
    assert_eq!(names(dir.path())?, original_names);
    for slot in 0..width {
        assert!(managed.worker_pid(slot).is_none());
    }
    drop(managed);
    assert!(ReturnedGroundedRobot::resume(dir.path()).is_err());
    let mut managed = GroundedRobotPool::resume(exe, dir.path())?;
    let mut local = managed.release_to_local_at(epoch, tick, [0x58; 32], inputs.clone())?;
    drop(managed);
    let held_local = fs::read(&file)?;
    control.advance_with_inputs_at(epoch, tick, &inputs.efforts, &inputs.forces)?;
    assert_eq!(foot_count(&control), 2);
    let next = control.native_image().unwrap().to_vec();
    require_short(with_writer_limit(512, || {
        local.checkpoint_native(epoch, tick + 1, &next)
    })?);
    assert!(!local.publication_certain());
    assert_eq!(fs::read(&file)?, held_local);
    drop(local);
    let mut local = ReturnedGroundedRobot::resume(dir.path())?;
    assert_eq!(local.inputs(), &inputs);
    local.checkpoint_native(epoch, tick + 1, &next)?;
    assert_eq!(local.inputs(), &RobotLocalInputs::default());
    let before_rejoin = fs::read(&file)?;
    require_short(with_writer_limit(24, || {
        local.rejoin_workers_at(exe, epoch, tick + 1, &next)
    })?);
    assert!(!local.publication_certain());
    assert_eq!(fs::read(&file)?, before_rejoin);
    assert_eq!(names(dir.path())?, original_names);
    for slot in 0..width {
        let lease = fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(dir.path().join(format!("worker-{slot}.lock")))?;
        lease.try_lock()?;
    }
    drop(local);
    assert!(GroundedRobotPool::resume(exe, dir.path()).is_err());
    let mut local = ReturnedGroundedRobot::resume(dir.path())?;
    let mut rejoined = local.rejoin_workers_at(exe, epoch, tick + 1, &next)?;
    assert_eq!(rejoined.ground_patches(), control.ground_patches());
    for p in [&mut rejoined, &mut control] {
        p.advance()?;
    }
    assert_eq!(foot_count(&rejoined), 2);
    assert_eq!(rejoined.native_image(), control.native_image());
    assert_eq!(rejoined.ground_patches(), control.ground_patches());
    Ok(())
}
