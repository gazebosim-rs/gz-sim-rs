// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use rustix::process::{Resource, Rlimit, getrlimit, setrlimit};
use std::{collections::BTreeSet, process::Command};

struct Topology {
    width: u8,
    owners: Vec<u8>,
    generation: u64,
    pids: Vec<u32>,
}
fn topology(
    owners: &[u8],
    generation: u64,
    width: u8,
    pid: impl Fn(u8) -> Option<u32>,
) -> Topology {
    Topology {
        width,
        owners: owners.to_vec(),
        generation,
        pids: (0..width).filter_map(pid).collect(),
    }
}
fn names(dir: &Path) -> io::Result<BTreeSet<std::ffi::OsString>> {
    fs::read_dir(dir)?.map(|e| Ok(e?.file_name())).collect()
}

fn with_writer_limit<T>(bytes: u64, work: impl FnOnce() -> T) -> io::Result<T> {
    let original = getrlimit(Resource::Fsize);
    setrlimit(
        Resource::Fsize,
        Rlimit {
            current: Some(bytes),
            ..original
        },
    )?;
    let result = work();
    setrlimit(Resource::Fsize, original)?;
    Ok(result)
}

#[path = "short_grounded_owner.rs"]
mod grounded_owner;

// The three limits end the write inside the tag, digest and native payload.
// The last cut is large enough to contain real solver warmstart data.
fn exercise_loaded<P: SessionBackend>(
    exe: &Path,
    archive: &str,
    seed: &[u8],
    open: Open<P>,
    layout: fn(&P) -> Topology,
    reaction: fn(&P) -> f64,
    transfer: fn(&mut P, u8) -> PoolResult<()>,
) -> Result<()> {
    let reference = tempfile::tempdir()?;
    let trial = tempfile::tempdir()?;
    let original = trial.path().join(archive);
    fs::write(&original, seed)?;
    fs::write(reference.path().join(archive), seed)?;
    // Copying a saved robot into a new directory creates its first session
    // claim on reopen. An interrupted claim must leave the archive reusable.
    let refused = with_writer_limit(4, || open(exe, trial.path()))?;
    assert!(
        matches!(refused, Err(ArticulationError::Io(ref e)) if e.kind() == io::ErrorKind::FileTooLarge)
    );
    assert_eq!(fs::read(&original)?, seed);
    assert!(fs::read(trial.path().join("controller.lock"))?.is_empty());
    let mut direct = open(exe, reference.path())?;
    let joint = direct.hinge_sample().joint_id;
    let prior = *direct.hinge_sample();
    let held = direct.pending_joint_effort();
    assert!(held.is_some() && reaction(&direct) > 0.);
    let authority = layout(&direct);
    direct.advance()?;
    let after = *direct.hinge_sample();
    let next_reaction = reaction(&direct);
    assert!(next_reaction > 0.);
    let expected = fs::read(reference.path().join(archive))?;
    for (op, bytes) in [
        ("torque", 4),
        ("transfer", 24),
        ("reset", 48),
        ("advance", 512),
    ] {
        fs::write(&original, seed)?;
        let mut robot = open(exe, trial.path())?;
        let before = names(trial.path())?;
        let old_pids = layout(&robot).pids;
        let result = with_writer_limit(bytes, || match op {
            "torque" => robot.queue_effort(joint, 0.375),
            "transfer" => transfer(&mut robot, (authority.owners[0] + 1) % authority.width),
            "reset" => robot.reset(),
            _ => robot.advance(),
        })?;
        assert!(
            matches!(result,Err(ArticulationError::Publication(ref e)) if e.kind()==io::ErrorKind::FileTooLarge),
            "{archive} {op} at {bytes} bytes: {result:?}"
        );
        assert_eq!(fs::read(&original)?, seed);
        assert_eq!(names(trial.path())?, before);
        assert!(
            robot.advance().is_err(),
            "fenced controller advanced {archive}"
        );
        assert!(
            layout(&robot).pids.is_empty(),
            "publication left a live owner"
        );
        for slot in 0..authority.width {
            let file = fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(trial.path().join(format!("worker-{slot}.lock")))?;
            file.try_lock()?;
        }
        drop(robot);
        for pid in old_pids {
            assert!(
                !Path::new("/proc").join(pid.to_string()).exists(),
                "worker survived {op}"
            );
        }
        let mut reopened = open(exe, trial.path())?;
        let actual = layout(&reopened);
        assert_eq!(actual.owners, authority.owners);
        assert_eq!(actual.generation, authority.generation);
        assert_eq!(reopened.hinge_sample(), &prior);
        assert_eq!(reopened.pending_joint_effort(), held);
        reopened.advance()?;
        assert_eq!(reopened.hinge_sample(), &after);
        assert_eq!(reaction(&reopened).to_bits(), next_reaction.to_bits());
        assert_eq!(fs::read(&original)?, expected);
    }
    Ok(())
}

#[test]
fn failed_in_place_robot_writes_reopen_the_original_contact_and_owner() -> Result<()> {
    const CHILD: &str = "GZ_SHORT_ROBOT_WRITER_CHILD";
    if std::env::var_os(CHILD).is_none() {
        let test = concat!(
            "short_robot_writes::",
            stringify!(failed_in_place_robot_writes_reopen_the_original_contact_and_owner)
        );
        let out = Command::new("sh")
            .args(["-c", "trap '' XFSZ; exec \"$@\"", "robot-writer"])
            .arg(std::env::current_exe()?)
            .args(["--exact", test])
            .env(CHILD, "1")
            .env("GZ_SHORT_WRITE_REAL_WORKER", EXE)
            .output()?;
        assert!(
            out.status.success(),
            "{}\n{}\n{}",
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        return Ok(());
    }
    // A reset spawns new solvers. The file limit belongs to the checkpoint
    // writer only: restore the original limit before exec so real workers and
    // their LLVM profiles retain ordinary filesystem behavior.
    use std::os::unix::fs::PermissionsExt;
    let launcher = tempfile::tempdir()?;
    let worker = launcher.path().join("physics_worker");
    let limits = getrlimit(Resource::Fsize);
    let number = |v: Option<u64>| v.map_or_else(|| "unlimited".into(), |n| n.to_string());
    fs::write(
        &worker,
        format!(
            "#!/bin/sh\nexec prlimit --fsize={}:{} -- \"$GZ_SHORT_WRITE_REAL_WORKER\" \"$@\"\n",
            number(limits.current),
            number(limits.maximum)
        ),
    )?;
    fs::set_permissions(&worker, fs::Permissions::from_mode(0o700))?;
    let exe = worker.as_path();
    let dir = tempfile::tempdir()?;
    let spec = distributed_hinge_spec(
        include_str!("../../../../examples/distributed_grounded_hinge.sdf"),
        "ground.sdf",
        "default",
    )?;
    let mut ground = ArticulationPool::create(exe, dir.path(), 2, spec)?;
    let ground_reaction = |p: &ArticulationPool| {
        p.observation()
            .ground_reactions
            .unwrap()
            .iter()
            .map(|r| r.normal_impulse)
            .sum::<f64>()
    };
    for _ in 0..420 {
        ground.advance()?;
        if ground
            .observation()
            .ground_reactions
            .unwrap()
            .iter()
            .any(|r| r.warmstart_normal_impulse > 0.)
        {
            break;
        }
    }
    assert!(ground_reaction(&ground) > 0.);
    ground.queue_effort(spec.joint_id, -0.005)?;
    drop(ground);
    exercise_loaded(
        exe,
        "barrier.gzhinge",
        &fs::read(dir.path().join("barrier.gzhinge"))?,
        ArticulationPool::resume,
        |p| topology(&[p.owner()], p.generation(), p.width(), |i| p.worker_pid(i)),
        ground_reaction,
        ArticulationPool::transfer,
    )?;
    exercise_loaded(
        exe,
        "barrier.gzmoving",
        include_bytes!("../fixtures/moving-hinge-v1/loaded-205.gzmoving"),
        MovingPool::resume,
        |p| topology(&p.owners(), p.generation(), p.width(), |i| p.worker_pid(i)),
        |p| {
            p.observation()
                .reactions
                .iter()
                .map(|r| r.normal_impulse)
                .sum()
        },
        MovingPool::transfer,
    )?;
    exercise_loaded(
        exe,
        "barrier.gzmultisphere",
        include_bytes!("../fixtures/pair-warm-v1-tick-1292.gzmultisphere"),
        MultiSpherePool::resume,
        |p| topology(&p.owners(), p.generation(), p.width(), |i| p.worker_pid(i)),
        |p| p.observation().sphere_reaction.normal_impulse,
        MultiSpherePool::transfer,
    )?;
    grounded_owner::standing_robot(exe)?;
    Ok(())
}
