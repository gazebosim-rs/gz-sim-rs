// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn fails<T>(result: Result<T>, expected: &str) {
    let Err(err) = result else {
        panic!("expected {expected}");
    };
    assert!(err.to_string().contains(expected), "{err}");
}

#[test]
fn moving_images_and_role_receipts_must_match_their_physical_identities() -> Result<()> {
    let spec = crash_tests::spec();
    let mut cut = Cut::new(spec, 2)?;
    let origin = cut.sphere;
    let incorrect = ArticulationLinkState {
        id: origin.id + 1,
        ..origin
    };
    fails(
        cut.accept(0, Part::Sphere(origin)),
        "unexpected moving role",
    );
    fails(
        cut.accept(1, Part::Sphere(incorrect)),
        "incorrect moving body identity",
    );
    let mut stale = cut.hinge.clone();
    stale.links[1].id = stale.links[0].id;
    cut.accept(1, Part::Sphere(origin))?;
    fails(
        cut.accept(0, Part::Hinge(Motion::Cold(None), stale)),
        "incorrect moving body identity",
    );

    fails(Motion::Cold(Some(f64::NAN)).pending_effort(), "nonfinite");
    assert!(Motion::Warm(vec![]).pending_effort().is_err());
    for (tick, seed) in [
        (1, Seed::Hinge(Motion::Warm(vec![]))),
        (1, Seed::Joined(Motion::Warm(vec![]))),
        (0, Seed::Hinge(Motion::Cold(Some(f64::INFINITY)))),
    ] {
        assert!(Resident::load(&spec, tick, &seed).is_err());
    }
    let sphere = Seed::Sphere(origin);
    let mut resident = Resident::load(&spec, u64::MAX, &sphere)?;
    fails(resident.effort(0.125), "no hinge");
    fails(resident.advance(), "moving tick exhausted");
    let hinge = Resident::load(&spec, 0, &Seed::Hinge(Motion::Cold(None)))?;
    fails(hinge.detached(&spec), "missing moving sphere");
    Ok(())
}

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn split_owners_recover_last_published_torque_after_a_failed_write() -> Result<()> {
    let path = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let exe = Path::new(&path);
    let root = tempfile::tempdir()?;
    let dir = root.path().join("session");
    let spec = crash_tests::spec();
    let bad = root.path().join("missing-worker");
    assert!(MovingPool::create(&bad, &dir, 2, spec).is_err());
    fails(
        MovingPool::open_scene(exe, &dir, Some(9), spec),
        "two to eight",
    );
    let mut pool = MovingPool::open_scene(exe, &dir, Some(2), spec)?;
    let joint = spec.hinge.joint_id;
    assert_eq!(pool.owners(), [0, 1]);
    assert!(pool.worker_pid(2).is_none());
    assert!(pool.worker_steps(2).is_none());
    fails(pool.drop_next_acknowledgement(2), "unknown moving worker");
    pool.advance_with_effort_at(0, 0, joint, -0.375)?;
    pool.queue_effort(joint, 0.25)?;
    let observed = *pool.observation();
    let archive = dir.join("barrier.gzmoving");
    let before = std::fs::read(&archive)?;
    // A stale staging path prevents a new atomic checkpoint. Reopening must
    // consume only the torque that actually reached the durable barrier.
    let staging = dir.join("barrier.pending.gzhinge");
    std::fs::create_dir(&staging)?;
    assert!(matches!(
        pool.advance_with_effort_at(0, 1, joint, 0.125),
        Err(ArticulationError::Publication(_))
    ));
    fails(pool.advance(), "reopen the fenced moving session");
    assert!(pool.worker_pid(0).is_none());
    assert_eq!(std::fs::read(&archive)?, before);
    drop(pool);
    std::fs::remove_dir(staging)?;

    fails(MovingPool::create(exe, &dir, 2, spec), "already exists");
    fails(
        MovingPool::open_scene(exe, &dir, Some(3), spec),
        "recipe or width",
    );
    let mut changed = spec;
    changed.sphere.mass += 0.05;
    fails(
        MovingPool::open_scene(exe, &dir, None, changed),
        "recipe or width",
    );
    let mut resumed = MovingPool::resume(exe, &dir)?;
    assert_eq!(*resumed.observation(), observed);
    assert_eq!(resumed.pending_joint_effort(), Some(0.25));
    let mut uninterrupted = MovingPool::create(exe, &root.path().join("reference"), 2, spec)?;
    uninterrupted.advance_with_effort_at(0, 0, joint, -0.375)?;
    uninterrupted.queue_effort(joint, 0.25)?;
    resumed.advance()?;
    uninterrupted.advance()?;
    assert_eq!(resumed.observation(), uninterrupted.observation());
    assert_eq!(resumed.pending_joint_effort(), None);
    Ok(())
}

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn moving_reopen_checks_observations_and_survives_an_unavailable_replacement() -> Result<()> {
    let source = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let root = tempfile::tempdir()?;
    let exe = root.path().join("physics_worker");
    let install =
        || std::fs::hard_link(&source, &exe).or_else(|_| std::fs::copy(&source, &exe).map(|_| ()));
    install()?;
    let dir = root.path().join("session");
    let spec = crash_tests::spec();
    let joint = spec.hinge.joint_id;
    let mut pool = MovingPool::create(&exe, &dir, 2, spec)?;
    pool.advance_with_effort(joint, 0.75)?;
    pool.queue_effort(joint, -0.15)?;
    let prior = pool.cut.clone();
    let archive = dir.join("barrier.gzmoving");
    let bytes = std::fs::read(&archive)?;
    std::fs::remove_file(&exe)?;
    assert!(pool.replace_worker(1).is_err());
    fails(pool.advance(), "reopen");
    assert_eq!(std::fs::read(&archive)?, bytes);
    drop(pool);
    install()?;

    let publish = |cut: &Cut| {
        Disk::lock(&dir, false)?
            .publish(cut)
            .map_err(ArticulationError::from)
    };
    let mut changed = prior.clone();
    changed.hinge.links[1].position[1] += 0.01;
    publish(&changed)?;
    fails(
        MovingPool::resume(&exe, &dir),
        "differs from durable barrier",
    );
    for mutation in 0..4 {
        let mut changed = prior.clone();
        match mutation {
            0 => changed.owners[1] = changed.width,
            1 => changed.epoch = changed.generation + 1,
            2 => changed.motion = Motion::Cold(None),
            _ => changed.width = 1,
        }
        publish(&changed)?;
        fails(
            MovingPool::resume(&exe, &dir),
            "invalid moving barrier ownership or image",
        );
    }
    let mut wrong_image = prior.clone();
    wrong_image.motion = Motion::Warm(Vec::new());
    publish(&wrong_image)?;
    assert!(MovingPool::open_scene(&exe, &dir, None, spec).is_err());
    publish(&prior)?;
    assert_eq!(std::fs::read(&archive)?, bytes);
    let mut resumed = MovingPool::open_scene(&exe, &dir, None, spec)?;
    assert_eq!(*resumed.observation(), prior.state());
    assert_eq!(resumed.pending_joint_effort(), Some(-0.15));
    let mut reference = MovingPool::create(&exe, &root.path().join("reference"), 2, spec)?;
    reference.advance_with_effort(joint, 0.75)?;
    reference.queue_effort(joint, -0.15)?;
    resumed.advance()?;
    reference.advance()?;
    assert_eq!(resumed.observation(), reference.observation());
    Ok(())
}
