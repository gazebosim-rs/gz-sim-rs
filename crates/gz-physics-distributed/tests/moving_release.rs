// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Check signed effort at a recovered separation against the ordinary SDF world.
#[cfg(unix)]
#[path = "support/checkpoint_permission.rs"]
mod checkpoint_permission;
#[path = "../examples/moving_hinge/reference.rs"]
mod reference;

use gz_physics_distributed::moving::{MovingObservation, MovingPool, MovingSpec};
use gz_sim_scene::distributed_hinge::distributed_moving_hinge_spec;
use reference::Reference;
use sha2::{Digest, Sha256};
use std::{error::Error, fs, path::Path};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const SOURCE: &str = "distributed_hinge_impact.sdf";
const SDF: &str = include_str!("../../../examples/distributed_hinge_impact.sdf");
const WORKER: &str = env!("CARGO_BIN_EXE_physics_worker");
const ARCHIVE: &str = "barrier.gzmoving";

fn spec() -> Result<MovingSpec> {
    Ok(distributed_moving_hinge_spec(SDF, SOURCE, "default")?)
}

#[test]
fn historical_joined_hinge_retains_the_loaded_contact_and_the_release_trajectory() -> Result<()> {
    // The original November 19 physics_worker (SHA-256 39d5efbe…b6cd5eab) produced
    // these digests over the serialized observations of the next sixteen accepted steps.
    for (tick, source, expected) in [
        (
            205,
            include_bytes!("fixtures/moving-hinge-v1/loaded-205.gzmoving").as_slice(),
            "201284bff5b791681cc4efa67924194c2123774c3659c060a6cb30b05852790e",
        ),
        (
            700,
            include_bytes!("fixtures/moving-hinge-v1/releasing-700.gzmoving").as_slice(),
            "fbe129b39ba53babb1859c40dd1c4f8e89bcc99ee1d97fdfedda35aa53604d13",
        ),
    ] {
        let dir = tempfile::tempdir()?;
        let file = dir.path().join(ARCHIVE);
        fs::write(&file, source)?;
        let mut pool = MovingPool::resume(Path::new(WORKER), dir.path())?;
        assert_eq!(fs::read(&file)?, source);
        assert_eq!(pool.observation().hinge.tick, tick);
        assert_eq!(pool.owners(), [1, 1]);
        assert_eq!(pool.pending_joint_effort(), (tick == 205).then_some(2.25));
        assert_eq!(
            pool.observation()
                .reactions
                .iter()
                .any(|r| r.normal_impulse > 0.),
            tick == 205
        );
        #[cfg(unix)]
        if tick == 205 && checkpoint_permission::deny_directory_open(dir.path(), || pool.advance())?
        {
            drop(pool);
            assert_eq!(
                fs::read(&file)?,
                source,
                "failed solve replaced the warm hinge"
            );
            pool = MovingPool::resume(Path::new(WORKER), dir.path())?;
            assert_eq!(pool.pending_joint_effort(), Some(2.25));
        }
        let mut history = Sha256::new();
        for _ in 0..16 {
            pool.advance()?;
            assert_eq!(pool.pending_joint_effort(), None);
            assert_eq!(pool.owners()[0] != pool.owners()[1], tick == 700);
            history.update(bincode::serialize(pool.observation())?);
        }
        assert_eq!(format!("{:x}", history.finalize()), expected);
    }
    Ok(())
}

#[test]
fn recovered_split_torque_causes_a_second_loaded_impact_and_handoff() -> Result<()> {
    const KICK_AT: u64 = 500;
    const KICK_NM: f64 = -10_000.;
    let directory = tempfile::tempdir()?;
    let exe = Path::new(WORKER);
    let spec = spec()?;
    let mut native = Reference::load(&spec)?;
    let mut coasting = Reference::load(&spec)?;
    let mut pool = MovingPool::create(exe, directory.path(), 3, spec)?;
    let mut second_impact = None;
    let mut split = None;
    let mut joined = None;
    for tick in 1..=780 {
        let owners_before = pool.owners();
        pool.advance()?;
        native.advance()?;
        coasting.advance()?;
        let expected = native.observe(&spec, tick)?;
        assert_eq!(*pool.observation(), expected, "tick {tick}");
        let owners = pool.owners();
        let coupled = owners[0] == owners[1];
        if owners_before != owners {
            println!("tick {tick}: owners {owners_before:?} -> {owners:?}");
            if !coupled && tick > 205 && split.is_none() {
                split = Some(tick);
            }
            if coupled && tick > KICK_AT {
                joined = Some(tick);
            }
        }
        if tick == 205 {
            // Reproduce the qualified first impact and its queued drive.
            assert!(expected.reactions[1].normal_impulse > 1.);
            for world in [&mut native, &mut coasting] {
                world.queue(spec.hinge.joint_id, 2.25)?;
            }
            pool.queue_effort(spec.hinge.joint_id, 2.25)?;
        }
        if tick == KICK_AT {
            assert!(
                !coupled,
                "expected the tightened bound to have released the hinge"
            );
            assert!(split.is_some());
            pool.drop_next_acknowledgement(owners[0])?;
            pool.queue_effort(spec.hinge.joint_id, KICK_NM)?;
            native.queue(spec.hinge.joint_id, KICK_NM)?;
            drop(pool);
            pool = MovingPool::resume(exe, directory.path())?;
            assert_eq!(pool.owners(), owners);
            assert_eq!(*pool.observation(), expected);
        }
        if tick > KICK_AT {
            let unforced = coasting.observe(&spec, tick)?;
            assert!(
                unforced
                    .reactions
                    .iter()
                    .all(|r| !r.active && r.normal_impulse == 0.)
            );
            if tick == KICK_AT + 1 {
                assert!((expected.hinge.qdot - unforced.hinge.qdot).abs() > 100.);
            }
            if expected.reactions.iter().any(|r| r.normal_impulse > 0.) && second_impact.is_none() {
                assert!(coupled && joined.is_some_and(|t| t < tick));
                assert!(expected.reactions[1].warmstart_normal_impulse > 0.);
                let image = pool.image().unwrap().to_owned();
                let destination = (owners[0] + 1) % pool.width();
                pool.transfer(destination)?;
                assert_eq!(pool.image(), Some(image.as_slice()));
                drop(pool);
                pool = MovingPool::resume(exe, directory.path())?;
                assert_eq!(pool.owners(), [destination; 2]);
                assert_eq!(pool.image(), Some(image.as_slice()));
                assert_eq!(*pool.observation(), expected);
                second_impact = Some(tick);
                println!(
                    "second impact tick {tick}: normal {} N·s, cached {} N·s, migrated to {destination}, restored {} bytes",
                    expected.reactions[1].normal_impulse,
                    expected.reactions[1].warmstart_normal_impulse,
                    image.len()
                );
            }
        }
    }
    assert!(
        second_impact.is_some_and(|t| t <= 764),
        "expected at least 16 exact post-impact steps"
    );
    Ok(())
}

#[test]
fn cancelling_efforts_and_rejected_overflow_survive_reopen() -> Result<()> {
    let spec = spec()?;
    let dir = tempfile::tempdir()?;
    let archive = dir.path().join(ARCHIVE);
    let worker = Path::new(WORKER);
    let joint = spec.hinge.joint_id;
    let mut pool = MovingPool::create(worker, dir.path(), 3, spec)?;
    let mut ordinary = Reference::load(&spec)?;
    let mut loaded = false;
    for tick in 0..240 {
        let has_load = pool
            .observation()
            .reactions
            .iter()
            .any(|r| r.normal_impulse > 0.);
        if tick < 2 || has_load {
            // Exercise the cold first image, the compact warm image and the coupled image.
            assert_eq!(pool.pending_joint_effort(), None);
            pool.queue_effort(joint, f64::MAX)?;
            let before = fs::read(&archive)?;
            assert!(pool.queue_effort(joint, f64::MAX).is_err());
            assert_eq!(pool.pending_joint_effort(), Some(f64::MAX));
            assert_eq!(fs::read(&archive)?, before);
            pool.queue_effort(joint, -f64::MAX)?;
            assert_eq!(pool.pending_joint_effort(), Some(0.));
            drop(pool);
            pool = MovingPool::resume(worker, dir.path())?;
            assert_eq!(pool.pending_joint_effort(), Some(0.));
            if has_load {
                let destination = (pool.owners()[0] + 1) % pool.width();
                pool.transfer(destination)?;
                assert_eq!(pool.pending_joint_effort(), Some(0.));
                loaded = true;
            }
            ordinary.queue(joint, 0.)?;
        }
        pool.advance()?;
        ordinary.advance()?;
        assert_eq!(pool.pending_joint_effort(), None);
        assert_eq!(
            bincode::serialize(pool.observation())?,
            bincode::serialize(&ordinary.observe(&spec, tick + 1)?)?
        );
        if loaded {
            break;
        }
    }
    assert!(loaded, "expected a coupled loaded receipt");
    Ok(())
}

#[test]
fn replacing_the_loaded_owner_preserves_the_next_impulse_across_transports() -> Result<()> {
    use gz_physics_distributed::moving::WorkerTransport;

    let directory = tempfile::tempdir()?;
    let exe = Path::new(WORKER);
    let spec = spec()?;
    let joint = spec.hinge.joint_id;
    let archive = directory.path().join(ARCHIVE);
    let mut native = Reference::load(&spec)?;
    let mut pool = MovingPool::create(exe, directory.path(), 2, spec)?;
    for _ in 0..205 {
        pool.advance()?;
        native.advance()?;
    }
    let impact = native.observe(&spec, 205)?;
    assert!(impact.reactions[1].normal_impulse > 1.);
    assert_eq!(pool.observation(), &impact);
    pool.queue_effort(joint, -2.25)?;
    native.queue(joint, -2.25)?;
    let image = pool.image().expect("coupled contact image").to_owned();
    let archive_at_impact = fs::read(&archive)?;
    let owner = pool.owners()[0];
    let other = (owner + 1) % pool.width();
    let active_pid = pool.worker_pid(owner).unwrap();
    let idle_pid = pool.worker_pid(other).unwrap();

    assert!(pool.replace_worker(pool.width()).is_err());
    assert!(pool.transfer(owner).is_err());
    assert!(pool.queue_effort(spec.sphere.id, 8.).is_err());
    pool.replace_worker(owner)?;
    assert_ne!(pool.worker_pid(owner), Some(active_pid));
    assert_eq!(pool.worker_pid(other), Some(idle_pid));
    assert_eq!(pool.worker_steps(owner), Some(0));
    assert_eq!(pool.image(), Some(image.as_slice()));
    assert_eq!(pool.pending_joint_effort(), Some(-2.25));
    assert_eq!(fs::read(&archive)?, archive_at_impact);

    drop(pool);
    assert!(MovingPool::create(exe, directory.path(), 2, spec).is_err());
    assert!(MovingPool::open_scene(exe, directory.path(), Some(3), spec).is_err());
    let mut pool =
        MovingPool::resume_with_transport(exe, directory.path(), WorkerTransport::LoopbackZenoh)?;
    assert_eq!(pool.image(), Some(image.as_slice()));
    assert_eq!(pool.observation(), &impact);
    assert_eq!(pool.pending_joint_effort(), Some(-2.25));
    pool.drop_next_acknowledgement(owner)?;
    for tick in 206..=209 {
        pool.advance()?;
        native.advance()?;
        assert_eq!(pool.observation(), &native.observe(&spec, tick)?);
        assert_eq!(pool.worker_steps(owner), Some(tick - 205));
        assert_eq!(pool.pending_joint_effort(), None);
    }
    Ok(())
}
