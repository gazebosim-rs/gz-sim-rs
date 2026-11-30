// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics_distributed::moving::{MovingPool, MovingSpec};
use gz_sim_scene::distributed_hinge::distributed_moving_hinge_spec;
#[cfg(unix)]
use sha2::{Digest, Sha256};
use std::{error::Error, fs, path::Path};
#[cfg(unix)]
#[path = "support/bounded_child.rs"]
mod bounded_child;

const SDF: &str = include_str!("../../../examples/distributed_hinge_impact.sdf");
const ARCHIVE: &str = "barrier.gzmoving";
type Test = Result<(), Box<dyn Error>>;

fn spec() -> MovingSpec {
    distributed_moving_hinge_spec(SDF, "distributed_hinge_impact.sdf", "default").unwrap()
}

#[cfg(unix)]
fn with_recipe(archive: &[u8], recipe: &[u8]) -> Vec<u8> {
    // The moving format stores an eight-byte tag, SHA-256, then a length-prefixed JSON recipe.
    let old = u64::from_le_bytes(archive[40..48].try_into().unwrap()) as usize;
    let mut payload = (recipe.len() as u64).to_le_bytes().to_vec();
    payload.extend_from_slice(recipe);
    payload.extend_from_slice(&archive[48 + old..]);
    let mut bytes = archive[..8].to_vec();
    bytes.extend_from_slice(&Sha256::digest(&payload));
    bytes.extend_from_slice(&payload);
    bytes
}

#[cfg(unix)]
#[test]
fn unavailable_and_damaged_barriers_do_not_consume_the_committed_torque() -> Test {
    use std::os::unix::fs::symlink;
    let dir = tempfile::tempdir()?;
    let reference_dir = tempfile::tempdir()?;
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let spec = spec();
    let make = |path: &Path| MovingPool::create(worker, path, 2, spec);
    let joint = spec.hinge.joint_id;
    let mut reference = make(reference_dir.path())?;
    let mut pool = make(dir.path())?;
    for p in [&mut pool, &mut reference] {
        p.advance_with_effort(joint, 0.75)?;
        p.queue_effort(joint, -0.5)?;
    }
    let checkpoint = *pool.observation();
    let file = dir.path().join(ARCHIVE);
    let good = fs::read(&file)?;
    drop(pool);

    let other = dir.path().join("barrier.gzhinge");
    symlink(&other, &other)?;
    assert!(MovingPool::resume(worker, dir.path()).is_err());
    fs::remove_file(other)?;
    assert_eq!(fs::read(&file)?, good);

    fs::remove_file(&file)?;
    assert!(MovingPool::resume(worker, dir.path()).is_err());
    symlink(&file, &file)?;
    assert!(make(dir.path()).is_err());
    assert!(MovingPool::open_scene(worker, dir.path(), Some(2), spec).is_err());
    fs::remove_file(&file)?;
    fs::create_dir(&file)?;
    assert!(MovingPool::resume(worker, dir.path()).is_err());
    fs::remove_dir(&file)?;

    let mut inadmissible = spec;
    inadmissible.sphere.radius = 0.;
    let mut truncated = good[..40].to_vec();
    truncated[8..40].copy_from_slice(&Sha256::digest([]));
    for bad in [
        truncated,
        with_recipe(&good, b"{"),
        with_recipe(&good, &serde_json::to_vec(&inadmissible)?),
    ] {
        fs::write(&file, &bad)?;
        assert!(MovingPool::resume(worker, dir.path()).is_err());
        assert_eq!(fs::read(&file)?, bad);
    }
    fs::write(&file, &good)?;
    let mut changed = spec;
    changed.sphere.velocity[0] += 0.125;
    assert!(MovingPool::open_scene(worker, dir.path(), Some(2), changed).is_err());
    assert_eq!(fs::read(&file)?, good);
    let mut restored = MovingPool::resume(worker, dir.path())?;
    assert_eq!(restored.observation(), &checkpoint);
    assert_eq!(restored.pending_joint_effort(), Some(-0.5));
    for _ in 0..3 {
        reference.advance()?;
        restored.advance()?;
        assert_eq!(restored.observation(), reference.observation());
        assert_eq!(restored.pending_joint_effort(), None);
    }
    Ok(())
}

#[test]
fn failed_publication_fences_processes_and_reopens_the_exact_prior_cut() -> Test {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dir = tempfile::tempdir()?;
    let oracle_dir = tempfile::tempdir()?;
    let spec = spec();
    let mut pool = MovingPool::create(worker, dir.path(), 2, spec)?;
    let mut expected = MovingPool::create(worker, oracle_dir.path(), 2, spec)?;
    for current in [&mut pool, &mut expected] {
        current.advance()?;
        current.queue_effort(spec.hinge.joint_id, 0.2)?;
    }
    let barrier = dir.path().join(ARCHIVE);
    let old = fs::read(&barrier)?;
    let pending = dir.path().join("barrier.pending.gzhinge");
    fs::create_dir(&pending)?;
    assert!(pool.advance().is_err());
    assert_eq!(pool.observation(), expected.observation());
    assert_eq!(pool.pending_joint_effort(), Some(0.2));
    for slot in 0..2 {
        assert!(pool.worker_pid(slot).is_none());
        assert!(pool.worker_steps(slot).is_none());
        assert!(pool.replace_worker(slot).is_err());
    }
    assert!(pool.reset().is_err());
    drop(pool);
    assert_eq!(fs::read(&barrier)?, old);
    fs::remove_dir(pending)?;
    let mut reopened = MovingPool::resume(worker, dir.path())?;
    reopened.advance()?;
    expected.advance()?;
    assert_eq!(reopened.observation(), expected.observation());
    assert_eq!(reopened.pending_joint_effort(), None);
    Ok(())
}

#[test]
#[cfg(unix)]
fn interrupted_creation_and_worker_replacement_leave_one_reopenable_generation() -> Test {
    use std::os::unix::fs::symlink;
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dir = tempfile::tempdir()?;
    let oracle_dir = tempfile::tempdir()?;
    let exe = dir.path().join("owner");
    let spec = spec();
    let create = || MovingPool::create(&exe, dir.path(), 2, spec);
    assert!(create().is_err());
    symlink(worker, &exe)?;
    let pending = dir.path().join("barrier.pending.gzhinge");
    fs::create_dir(&pending)?;
    assert!(create().is_err());
    assert!(!dir.path().join(ARCHIVE).exists());
    fs::remove_dir(&pending)?;
    let mut pool = create()?;
    let mut reference = MovingPool::create(worker, oracle_dir.path(), 2, spec)?;
    for p in [&mut pool, &mut reference] {
        p.advance()?;
        p.queue_effort(spec.hinge.joint_id, -0.125)?;
    }
    let slot = dir.path().join("worker-1.lock");
    let saved_lease = dir.path().join("parked-slot");
    fs::rename(&slot, &saved_lease)?;
    fs::create_dir(&slot)?;
    assert!(pool.replace_worker(1).is_err());
    assert!(pool.advance().is_err());
    assert_eq!(pool.observation(), reference.observation());
    drop(pool);
    fs::remove_dir(&slot)?;
    fs::rename(saved_lease, slot)?;
    let mut reopened = MovingPool::resume(&exe, dir.path())?;
    reopened.advance()?;
    reference.advance()?;
    assert_eq!(reopened.observation(), reference.observation());
    assert_eq!(reopened.pending_joint_effort(), None);
    Ok(())
}

#[cfg(unix)]
#[test]
fn fifo_readers_return_without_a_writer_and_release_the_controller_lease() -> Test {
    use gz_physics_distributed::{
        coordinator::{RecoveryError, RecoveryPlan},
        trajectory::{read_scene_cut, save_scene_cut},
    };
    use rustix::fs::{CWD, Mode, mkfifoat};
    use std::{os::unix::fs::symlink, process::Command};
    const NAME: &str = "fifo_readers_return_without_a_writer_and_release_the_controller_lease";
    const MODE: &str = "GZ_TEST_MOVING_FIFO_READER";
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    if let Some(mode) = std::env::var_os(MODE) {
        let dir = std::env::var_os("GZ_TEST_MOVING_FIFO_DIRECTORY").unwrap();
        let dir = Path::new(&dir);
        if mode == "moving" {
            assert!(MovingPool::resume(worker, dir).is_err());
        } else if mode == "coordinator" {
            assert!(RecoveryPlan::open(dir.join("curve")).is_err());
        } else {
            assert!(read_scene_cut(&dir.join("curve")).is_err());
        }
        return Ok(());
    }
    let dir = tempfile::tempdir()?;
    let spec = spec();
    let mut owner = MovingPool::create(worker, dir.path(), 2, spec)?;
    owner.advance_with_effort(spec.hinge.joint_id, 0.25)?;
    let accepted = *owner.observation();
    drop(owner);
    let cut = dir.path().join("curve");
    save_scene_cut(&cut, b"public clock", b"native cut")?;
    let oversized = dir.path().join("oversized");
    fs::File::create(&oversized)?.set_len(44 + 6 * 1024 * 1024 + 1)?;
    assert!(matches!(
        read_scene_cut(&oversized),
        Err(RecoveryError::Format("oversized curve scene cut"))
    ));
    let fifo = dir.path().join("pipe");
    mkfifoat(CWD, &fifo, Mode::RUSR | Mode::WUSR)?;
    let mut blocked = Vec::new();
    for (mode, name) in [
        ("moving", ARCHIVE),
        ("curve", "curve"),
        ("coordinator", "curve"),
    ] {
        let path = dir.path().join(name);
        let retained = dir.path().join(format!("{mode}.retained"));
        fs::rename(&path, &retained)?;
        symlink(&fifo, &path)?;
        let child = Command::new(std::env::current_exe()?)
            .args(["--exact", NAME])
            .env(MODE, mode)
            .env("GZ_TEST_MOVING_FIFO_DIRECTORY", dir.path())
            .spawn()?;
        match bounded_child::wait(child)? {
            Some(status) => assert!(status.success()),
            None => blocked.push(mode),
        }
        fs::remove_file(&path)?;
        // Existing operator aliases to a regular generation remain readable.
        symlink(&retained, &path)?;
        if mode == "moving" {
            let mut reopened = MovingPool::resume(worker, dir.path())?;
            assert_eq!(reopened.observation(), &accepted);
            reopened.advance()?;
            assert_eq!(reopened.observation().hinge.tick, accepted.hinge.tick + 1);
        } else {
            assert_eq!(
                read_scene_cut(&path)?,
                (b"public clock".to_vec(), b"native cut".to_vec())
            );
        }
    }
    assert!(
        blocked.is_empty(),
        "readers blocked without a FIFO writer: {blocked:?}"
    );
    Ok(())
}

#[cfg(unix)]
#[test]
fn a_nonregular_worker_lease_cannot_claim_a_loaded_hinge() -> Test {
    use gz_physics_distributed::moving::WorkerTransport;
    use rustix::fs::{CWD, Mode, mkfifoat};
    use std::os::unix::fs::symlink;

    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let spec = spec();
    let joint = spec.hinge.joint_id;
    for transport in [WorkerTransport::Pipe, WorkerTransport::LoopbackZenoh] {
        let a = tempfile::tempdir()?;
        let b = tempfile::tempdir()?;
        let make = |dir: &Path| MovingPool::create_with_transport(worker, dir, 2, spec, transport);
        let mut reference = make(a.path())?;
        let mut pool = make(b.path())?;
        for p in [&mut pool, &mut reference] {
            p.advance_with_effort(joint, 0.75)?;
            p.queue_effort(joint, -0.5)?;
        }
        let received = *pool.observation();
        let archive = b.path().join(ARCHIVE);
        let accepted = fs::read(&archive)?;
        drop(pool);
        // The first slot may already have started when the second lease fails.
        let second = b.path().join("worker-1.lock");
        let original = b.path().join("retained-lease");
        fs::rename(&second, &original)?;
        mkfifoat(CWD, &second, Mode::RUSR | Mode::WUSR)?;
        let resume = || MovingPool::resume_with_transport(worker, b.path(), transport);
        assert!(
            resume().is_err(),
            "{transport:?} accepted a named pipe as the second worker's lease"
        );
        assert_eq!(fs::read(&archive)?, accepted);
        fs::remove_file(&second)?;
        symlink(&original, &second)?;
        let mut restored = resume()?;
        assert_eq!(restored.observation(), &received);
        assert_eq!(restored.pending_joint_effort(), Some(-0.5));
        for _ in 0..4 {
            reference.advance()?;
            restored.advance()?;
            assert_eq!(restored.observation(), reference.observation());
            assert_eq!(fs::read(&archive)?, fs::read(a.path().join(ARCHIVE))?);
        }
    }
    Ok(())
}
