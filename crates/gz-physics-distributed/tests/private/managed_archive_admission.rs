// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_distributed::{
    articulation::{ArticulationError, ArticulationPool, NativeArticulation},
    grounded_robot::{ReturnedGroundedRobot, RobotLocalInputs},
};
use sha2::{Digest, Sha256};

const FILE: &str = "barrier.gzgroundedrobot";
fn worker() -> &'static Path {
    Path::new(env!("CARGO_BIN_EXE_physics_worker"))
}
fn standing() -> Result<Vec<u8>> {
    Ok(lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grounded-feedback/standing-batch16.gzgroundedrobot.lz4"
    ))?)
}
fn envelope(magic: &[u8], payload: &[u8]) -> Vec<u8> {
    [magic, &Sha256::digest(payload), payload].concat()
}

#[test]
fn missing_workers_and_inconsistent_imports_preserve_loaded_local_ownership() -> Result<()> {
    let reference = tempfile::tempdir()?;
    fs::write(reference.path().join(FILE), standing()?)?;
    let mut control = GroundedRobotPool::resume(worker(), reference.path())?;
    let spec = control.spec().clone();
    let epoch = control.epoch();
    let tick = control.tick();
    let image = control.native_image().unwrap().to_vec();
    let joint = spec.joints[0].joint_id;
    let session = tempfile::tempdir()?;
    let file = session.path().join(FILE);
    let missing = session.path().join("missing-worker");
    let import = |exe: &Path, recipe, bytes: &[u8]| {
        GroundedRobotPool::create_from_native(exe, session.path(), 2, recipe, epoch, tick, bytes)
    };
    let mut invalid = spec.clone();
    invalid.links.clear();
    assert!(import(worker(), invalid, &image).is_err());
    let mut altered = image.clone();
    *altered.last_mut().unwrap() ^= 1;
    assert!(import(worker(), spec.clone(), &altered).is_err());
    assert!(import(&missing, spec.clone(), &image).is_err());
    assert!(!file.try_exists()?);
    let mut managed = import(worker(), spec.clone(), &image)?;
    assert_eq!(managed.encoding(), RobotGraphEncoding::Packed);
    assert_eq!(managed.ground_reactions(), control.ground_reactions());
    assert!(
        managed
            .ground_reactions()
            .iter()
            .any(|p| p.normal_impulse > 0.)
    );
    let original = fs::read(&file)?;
    for mode in [RobotGraphEncoding::Packed, RobotGraphEncoding::FullPages] {
        drop(managed);
        assert!(import(worker(), spec.clone(), &image).is_err());
        assert!(GroundedRobotPool::resume_with_encoding(&missing, session.path(), mode).is_err());
        managed = GroundedRobotPool::resume_with_encoding(worker(), session.path(), mode)?;
        assert_eq!(managed.encoding(), mode);
        assert_eq!(fs::read(&file)?, original);
    }
    for bad_id in [0, u64::MAX] {
        assert!(managed.queue_effort(bad_id, 1.).is_err());
        assert!(
            managed
                .advance_with_inputs_at(epoch, tick, &[(bad_id, 1.)], &[])
                .is_err()
        );
    }
    assert!(managed.queue_effort(joint, f64::INFINITY).is_err());
    let excess = vec![(joint, 1.); spec.joints.len() + 1];
    assert!(
        managed
            .advance_with_inputs_at(epoch, tick, &excess, &[])
            .is_err()
    );
    assert!(managed.drop_next_acknowledgement(managed.width()).is_err());
    assert_eq!(fs::read(&file)?, original);
    let source: [u8; 32] = Sha256::digest(&original).into();
    let inputs = RobotLocalInputs {
        efforts: vec![(joint, 0.125)],
        forces: vec![],
    };
    let mut local = managed.release_to_local_at(epoch, tick, source, inputs.clone())?;
    assert_eq!(local.spec(), &spec);
    assert_eq!(local.source_digest(), source);
    assert!(managed.drop_next_acknowledgement(0).is_err());
    let previous = fs::read(&file)?;
    assert!(local.checkpoint_native(epoch, tick + 1, &altered).is_err());
    assert!(local.publication_certain());
    assert_eq!(fs::read(&file)?, previous);
    drop(local);
    for invalid in [envelope(b"GZRBLC01", &[]), envelope(b"GZRBLC01", &[0; 30])] {
        fs::write(&file, &invalid)?;
        assert!(matches!(
            ReturnedGroundedRobot::resume(session.path()),
            Err(ArticulationError::Io(_))
        ));
        assert_eq!(fs::read(&file)?, invalid);
    }
    // Reopening an oversized regular file must preserve the released
    // authority, including the staged effort, once the authentic cut is back.
    fs::File::create(&file)?.set_len(8 * 1024 * 1024)?;
    assert!(matches!(
        ReturnedGroundedRobot::resume(session.path()),
        Err(ArticulationError::Invalid(
            "invalid local-owner robot archive"
        ))
    ));
    assert_eq!(fs::metadata(&file)?.len(), 8 * 1024 * 1024);
    fs::write(&file, &previous)?;
    let mut local = ReturnedGroundedRobot::resume(session.path())?;
    assert_eq!(local.inputs(), &inputs);
    control.advance_with_inputs_at(epoch, tick, &inputs.efforts, &inputs.forces)?;
    let advanced = control.native_image().unwrap().to_vec();
    local.checkpoint_native(epoch, tick + 1, &advanced)?;
    assert!(
        local
            .rejoin_workers_at(&missing, epoch, tick + 1, &advanced)
            .is_err()
    );
    let mut resumed = local.rejoin_workers_at(worker(), epoch, tick + 1, &advanced)?;
    for _ in 0..4 {
        resumed.advance()?;
        control.advance()?;
        assert_eq!(resumed.native_image(), control.native_image());
        assert_eq!(resumed.ground_reactions(), control.ground_reactions());
        assert_eq!(resumed.ground_patches(), control.ground_patches());
    }
    Ok(())
}

#[test]
fn grounded_hinge_keeps_its_last_published_contact_when_a_reset_cannot_be_written() -> Result<()> {
    let sdf = include_str!("../../../../examples/distributed_grounded_hinge.sdf");
    let spec = gz_sim_scene::distributed_hinge_spec(sdf, "grounded.sdf", "default")?;
    let joint = spec.joint_id;
    let session = tempfile::tempdir()?;
    let dir = session.path();
    let file = dir.join("barrier.gzhinge");
    let stage = dir.join("barrier.pending.gzhinge");
    let missing = dir.join("missing-worker");
    let mut invalid = spec;
    invalid.links[0].mass = -1.;
    assert!(ArticulationPool::create(worker(), dir, 2, invalid).is_err());
    assert!(ArticulationPool::create(worker(), dir, 1, spec).is_err());
    assert!(ArticulationPool::create(&missing, dir, 2, spec).is_err());
    assert!(!file.try_exists()?);
    let mut managed = ArticulationPool::open_scene(worker(), dir, None, spec)?;
    assert_eq!(managed.width(), 2);
    assert!(managed.worker_pid(managed.width()).is_none());
    // The ordinary native solver remains live while the managed controller is replaced.
    let mut direct = NativeArticulation::new(&spec)?;
    for _ in 0..640 {
        managed.advance()?;
        direct.advance()?;
        if direct
            .observe()
            .ground_reactions
            .unwrap()
            .iter()
            .any(|p| p.normal_impulse > 0.)
        {
            break;
        }
    }
    assert!(
        direct
            .observe()
            .ground_reactions
            .unwrap()
            .iter()
            .any(|p| p.normal_impulse > 0.)
    );
    managed.queue_effort(joint, 0.375)?;
    direct.effort(joint, 0.375)?;
    let previous = fs::read(&file)?;
    fs::create_dir(&stage)?;
    assert!(matches!(
        managed.reset(),
        Err(ArticulationError::Publication(_))
    ));
    for operation in [
        managed.drop_next_acknowledgement(0),
        managed.replace_worker(0),
        managed.reset(),
        managed.transfer(1),
        managed.advance(),
        managed.advance_with_effort(joint, 0.25),
    ] {
        assert!(matches!(
            operation,
            Err(ArticulationError::Invalid("reopen the fenced session"))
        ));
    }
    assert_eq!(fs::read(&file)?, previous);
    drop(managed);
    assert!(ArticulationPool::resume(worker(), dir).is_err());
    fs::remove_dir(&stage)?;
    // A digest can be correct for an empty or cross-profile payload.
    for invalid in [envelope(b"GZHNGP02", &[]), envelope(b"GZHNGP01", b"{}")] {
        fs::write(&file, &invalid)?;
        assert!(ArticulationPool::open_scene(worker(), dir, None, spec).is_err());
        assert_eq!(fs::read(&file)?, invalid);
    }
    fs::write(&file, &previous)?;
    let mut managed = ArticulationPool::resume(worker(), dir)?;
    assert_eq!(managed.observation(), &direct.observe());
    assert_eq!(managed.pending_joint_effort(), Some(0.375));
    for _ in 0..4 {
        direct.advance()?;
        managed.advance()?;
        assert_eq!(managed.observation(), &direct.observe());
        assert_eq!(managed.image(), direct.capture()?);
    }
    Ok(())
}

#[cfg(unix)]
#[test]
fn an_unreadable_session_never_substitutes_an_empty_or_foreign_robot() -> Result<()> {
    use std::os::unix::fs::symlink;
    let session = tempfile::tempdir()?;
    let dir = session.path();
    let file = dir.join(FILE);
    let missing_worker = dir.join("missing-worker");
    let bytes = standing()?;
    fs::write(&file, &bytes)?;
    let mut control = GroundedRobotPool::resume(worker(), dir)?;
    let spec = control.spec().clone();
    let backup = tempfile::tempdir()?;
    let target = backup.path();
    let archive = target.join(FILE);
    let marker = target.join("controller.lock");
    let alternate = target.join("barrier.gzhinge");
    let resume = || GroundedRobotPool::open_scene(worker(), target, None, spec.clone());
    fs::write(&archive, &bytes)?;
    fs::write(&marker, b"foreign controller")?;
    assert!(resume().is_err());
    assert_eq!(fs::read(&marker)?, b"foreign controller");
    fs::remove_file(&marker)?;
    symlink("barrier.gzhinge", &alternate)?;
    assert!(resume().is_err());
    fs::remove_file(&alternate)?;
    fs::write(&alternate, b"other physics session")?;
    assert!(matches!(
        resume(),
        Err(ArticulationError::Invalid(
            "another physics profile owns this session"
        ))
    ));
    fs::remove_file(alternate)?;
    assert_eq!(fs::read(&archive)?, bytes);
    fs::remove_file(&archive)?;
    fs::create_dir(&archive)?;
    assert!(matches!(resume(), Err(ArticulationError::Io(_))));
    assert!(matches!(
        ReturnedGroundedRobot::resume(target),
        Err(ArticulationError::Io(_))
    ));
    fs::remove_dir(&archive)?;
    assert!(matches!(
        ReturnedGroundedRobot::resume(target),
        Err(ArticulationError::Io(_))
    ));
    // Existence checks must distinguish an inaccessible archive from a free session.
    symlink(FILE, &archive)?;
    assert!(GroundedRobotPool::create(worker(), target, 2, spec.clone()).is_err());
    assert!(
        GroundedRobotPool::create_from_native(
            worker(),
            target,
            2,
            spec.clone(),
            control.epoch(),
            control.tick(),
            control.native_image().unwrap()
        )
        .is_err()
    );
    assert!(resume().is_err());
    fs::remove_file(&archive)?;
    for magic in [b"GZRBCU01", b"GZRBCU02"] {
        let invalid = envelope(magic, &[]);
        fs::write(&archive, &invalid)?;
        assert!(matches!(resume(), Err(ArticulationError::Io(_))));
        assert_eq!(fs::read(&archive)?, invalid);
    }
    // The standing archive contains the authored recipe, the worker authority,
    // then the native snapshot and the posture receipt. Keep both physical
    // records intact while testing a slot outside its published worker set.
    let mut payload = std::io::Cursor::new(&bytes[40..]);
    let recipe: gz_physics_distributed::grounded_robot::GroundedRobotSpec =
        bincode::deserialize_from(&mut payload)?;
    assert_eq!(recipe, spec);
    let (width, owner, epoch, generation): (u8, u8, u64, u64) =
        bincode::deserialize_from(&mut payload)?;
    assert_eq!((width, owner), (control.width(), control.owner()));
    for (wrong_width, wrong_owner) in [(0, owner), (9, owner), (width, width)] {
        let mut edited =
            bincode::serialize(&(&recipe, wrong_width, wrong_owner, epoch, generation))?;
        edited.extend_from_slice(&payload.get_ref()[payload.position() as usize..]);
        fs::write(&archive, envelope(&bytes[..8], &edited))?;
        assert!(matches!(
            GroundedRobotPool::resume(&missing_worker, target),
            Err(ArticulationError::Invalid(
                "invalid grounded robot authority"
            ))
        ));
    }
    fs::write(&archive, &bytes)?;
    assert!(
        GroundedRobotPool::resume_with_encoding(
            &missing_worker,
            target,
            RobotGraphEncoding::FullPages
        )
        .is_err()
    );
    let mut restored = resume()?;
    assert_eq!(restored.owner(), control.owner());
    for _ in 0..4 {
        control.advance()?;
        restored.advance()?;
        assert_eq!(restored.native_image(), control.native_image());
        assert_eq!(restored.ground_reactions(), control.ground_reactions());
        assert_eq!(restored.ground_patches(), control.ground_patches());
    }
    Ok(())
}

#[cfg(unix)]
#[test]
fn robot_readers_and_controller_locks_reject_pipes_on_open() -> Result<()> {
    use rustix::fs::{CWD, Mode, mkfifoat};
    use std::{io::ErrorKind, os::unix::fs::symlink};
    const MODE: &str = "GZ_ROBOT_TEST_FIFO_MODE";
    const DIR: &str = "GZ_ROBOT_TEST_FIFO_DIR";
    const NAME: &str =
        "managed_archive_admission::robot_readers_and_controller_locks_reject_pipes_on_open";
    if let Some(mode) = std::env::var_os(MODE) {
        let directory = std::env::var_os(DIR).unwrap();
        let dir = Path::new(&directory);
        let result = match mode.to_str().unwrap() {
            "hinge" => ArticulationPool::resume(worker(), dir).map(drop),
            "returned" => ReturnedGroundedRobot::resume(dir).map(drop),
            "managed" | "lock" => GroundedRobotPool::resume(worker(), dir).map(drop),
            mode => panic!("unknown pipe test {mode}"),
        };
        assert!(
            matches!(result, Err(ArticulationError::Io(e)) if e.kind() == ErrorKind::InvalidInput)
        );
        if mode != "lock" {
            fs::File::options()
                .read(true)
                .write(true)
                .open(dir.join("controller.lock"))?
                .try_lock()?;
        }
        return Ok(());
    }
    let reference = tempfile::tempdir()?;
    let saved = reference.path().join(FILE);
    fs::write(&saved, standing()?)?;
    let mut control = GroundedRobotPool::resume(worker(), reference.path())?;
    let mut blocked = Vec::new();
    for (mode, entry) in [
        ("hinge", "barrier.gzhinge"),
        ("returned", FILE),
        ("managed", FILE),
        ("lock", "controller.lock"),
    ] {
        let session = tempfile::tempdir()?;
        let dir = session.path();
        let pipe = dir.join("pipe");
        mkfifoat(CWD, &pipe, Mode::RUSR | Mode::WUSR)?;
        symlink(&pipe, dir.join(entry))?;
        if mode == "lock" {
            symlink(&saved, dir.join(FILE))?;
        }
        let child = Command::new(std::env::current_exe()?)
            .args(["--exact", NAME])
            .env(MODE, mode)
            .env(DIR, dir)
            .spawn()?;
        match bounded_child::wait(child)? {
            Some(status) => assert!(status.success(), "{mode}"),
            None => blocked.push(mode),
        }
        if mode == "lock" {
            fs::remove_file(dir.join(entry))?;
            let mut restored = GroundedRobotPool::resume(worker(), dir)?;
            assert_eq!(restored.native_image(), control.native_image());
            for _ in 0..4 {
                restored.advance()?;
                control.advance()?;
                assert_eq!(restored.native_image(), control.native_image());
                assert_eq!(restored.ground_reactions(), control.ground_reactions());
            }
        }
    }
    assert!(blocked.is_empty(), "reader waited on a pipe: {blocked:?}");
    Ok(())
}
