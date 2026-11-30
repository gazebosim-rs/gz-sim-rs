// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics::{PlaneSpec, Shape};
use gz_physics_distributed::pool::{NativeSolverProfile, PoolNativeRecovery, ScenePopulation};

const DT: Duration = Duration::from_millis(2);
const META: &[u8] = b"loaded foot on a shared floor";
const STANDARD: NativeSolverProfile = NativeSolverProfile::Standard32;

fn foot(
    width: u8,
    dt: Duration,
    profile: NativeSolverProfile,
    floor_z: f64,
    mass: f64,
) -> Result<(SceneBackend, BodyId), Box<dyn Error>> {
    let scene = SceneBackend::new(
        Path::new(env!("CARGO_BIN_EXE_physics_worker")),
        [0., 0., -9.81],
        dt,
    )?
    .with_worker_count(width)?
    .with_native_solver_profile(profile)?;
    load_foot(scene, floor_z, mass)
}

fn load_foot(
    mut scene: SceneBackend,
    floor_z: f64,
    mass: f64,
) -> Result<(SceneBackend, BodyId), Box<dyn Error>> {
    scene.spawn_ground_surface(
        PlaneSpec {
            position: [0., 0., floor_z],
            orientation: [0., 0., 0., 1.],
            size: [2.; 2],
        },
        0.6,
    )?;
    let body = scene.spawn_primitive_link(
        BodySpec {
            shape: Shape::Box {
                half_extents: [0.1, 0.08, 0.05],
            },
            mass: Some(mass),
            position: [0., 0., 0.051],
            velocity: [0.; 3],
        },
        RotationSpec::default(),
        None,
        Tier::Dynamic,
        0.6,
    )?;
    Ok((scene, body))
}

fn open(path: &Path) -> PoolNativeRecovery {
    let (manifest, native) = PoolNativeRecovery::open_scene(path).unwrap();
    assert_eq!(manifest, META);
    native
}

#[test]
fn loaded_foot_rejects_foreign_barriers_then_resumes_the_same_ground_reaction()
-> Result<(), Box<dyn Error>> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("warm");
    let cold = dir.path().join("cold");
    let (mut control, body) = foot(3, DT, STANDARD, 0., 1.)?;
    assert!(control.save_loaded_pool_checkpoint(&cold, 0, META).is_err());
    assert!(!cold.exists());
    control.initialize()?;
    control.save_loaded_pool_checkpoint(&cold, 0, META)?;
    let (mut resumed, _) = foot(3, DT, STANDARD, 0., 1.)?;
    assert!(resumed.restore_loaded_pool_checkpoint(open(&cold), 0)?);
    assert!(
        resumed
            .restore_loaded_pool_checkpoint(open(&cold), 0)
            .is_err()
    );
    drop(resumed);
    for _ in 0..40 {
        control.step(DT)?;
    }
    control.save_loaded_pool_checkpoint(&path, 40, META)?;
    let patches = open(&path).ground_contact_patches()?;
    assert!(patches.iter().flatten().any(|p| p.body == body.raw()
        && p.points.iter().any(|point| point.normal_impulse > 0.)));
    for (width, dt, profile, height, mass) in [
        (4, DT, STANDARD, 0., 1.),
        (3, Duration::from_millis(5), STANDARD, 0., 1.),
        (3, DT, STANDARD, -0.01, 1.),
        (3, DT, STANDARD, 0., 2.),
        (3, DT, NativeSolverProfile::Standard32PerPoint, 0., 1.),
    ] {
        let (mut other, id) = foot(width, dt, profile, height, mass)?;
        let initial = other.state(id);
        assert!(
            other
                .restore_loaded_pool_checkpoint(open(&path), 40)
                .is_err()
        );
        assert!(other.pool_frame().is_none());
        assert_eq!(other.state(id), initial);
    }
    let (mut resumed, _) = foot(3, DT, STANDARD, 0., 1.)?;
    assert!(
        resumed
            .restore_loaded_pool_checkpoint(open(&path), 39)
            .is_err()
    );
    assert!(!resumed.restore_loaded_pool_checkpoint(open(&path), 40)?);
    assert_eq!(control.pool_frame(), resumed.pool_frame());
    for sim in [&mut control, &mut resumed] {
        sim.add_world_wrench(body, [0.6, 0., 0.], [0., 0.01, 0.])?;
    }
    for tick in 41..=48 {
        control.step(DT)?;
        resumed.step(DT)?;
        assert_eq!(control.pool_frame(), resumed.pool_frame(), "frame {tick}");
        for (name, sim) in [("control", &mut control), ("resumed", &mut resumed)] {
            sim.save_loaded_pool_checkpoint(
                &dir.path().join(format!("{name}-{tick}")),
                tick,
                META,
            )?;
        }
        let reaction =
            |name: &str| open(&dir.path().join(format!("{name}-{tick}"))).ground_contact_patches();
        assert_eq!(
            reaction("control")?,
            reaction("resumed")?,
            "reaction {tick}"
        );
    }
    Ok(())
}

#[test]
fn a_rejected_clone_preserves_the_next_handle_across_a_population_restore()
-> Result<(), Box<dyn Error>> {
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("edited");
    let (mut scene, source) = foot(3, DT, STANDARD, 0., 1.)?;
    let new = BodyId::from_raw(7);
    let pose = [0.8, 0., 0.1];
    let q = [0., 0., 0., 1.];
    for (template, id, xyz, quat) in [
        (new, new, pose, q),
        (source, source, pose, q),
        (source, BodyId::from_raw(u64::MAX), pose, q),
        (source, new, [f64::NAN; 3], q),
        (source, new, pose, [0.; 4]),
    ] {
        assert!(
            scene
                .stage_recovered_clone(template, id, xyz, quat)
                .is_err()
        );
        assert_eq!(scene.next_body_handle(), 1);
        assert!(scene.state(new).is_none());
    }
    scene.stage_recovered_clone(source, new, pose, q)?;
    assert!(scene.advance_staged_body_floor(7).is_err());
    scene.advance_staged_body_floor(12)?;
    scene.initialize()?;
    assert!(scene.advance_staged_body_floor(13).is_err());
    assert!(
        scene
            .stage_recovered_clone(source, BodyId::from_raw(12), pose, q)
            .is_err()
    );
    assert!(scene.save_loaded_pool_checkpoint(&path, 0, META).is_err());
    scene.save_population_checkpoint(&path, 0, META, ScenePopulation::Edited)?;
    assert!(PoolNativeRecovery::open_scene(&path).is_err());
    let (kind, manifest, plan) = PoolNativeRecovery::open_scene_manifest(&path)?;
    assert_eq!((kind, manifest.as_slice()), (ScenePopulation::Edited, META));
    let (mut restored, _) = foot(3, DT, STANDARD, 0., 1.)?;
    restored.stage_recovered_clone(source, new, pose, q)?;
    restored.advance_staged_body_floor(12)?;
    assert!(restored.restore_population_checkpoint(plan, 0, kind)?);
    for _ in 0..5 {
        scene.step(DT)?;
        restored.step(DT)?;
        assert_eq!(scene.pool_frame(), restored.pool_frame());
    }
    assert_eq!(restored.next_body_handle(), 12);
    Ok(())
}

#[test]
fn a_lost_impulse_reply_preserves_translation_rotation_and_the_next_ground_solve()
-> Result<(), Box<dyn Error>> {
    for width in [2, 3] {
        for packed in [false, true] {
            let (mut control, body) = foot(width, DT, STANDARD, 0., 1.)?;
            let (mut subject, _) = foot(width, DT, STANDARD, 0., 1.)?;
            for sim in [&mut control, &mut subject] {
                sim.set_packed_observations(packed);
                sim.initialize()?;
                for _ in 0..40 {
                    sim.step(DT)?;
                }
            }
            for (linear, angular) in [([0.; 3], [0., 0.003, 0.]), ([0.1, 0., 0.], [0.; 3])] {
                let owner = match subject.pool_frame() {
                    Some(pool) => pool.body(body.raw()).unwrap().0,
                    None => subject.frame().unwrap().body(body.raw()).unwrap().0,
                };
                subject.drop_next_acknowledgement(owner)?;
                let before = control.state(body).unwrap();
                control.apply_impulse(body, linear, angular)?;
                subject.apply_impulse(body, linear, angular)?;
                let after = control.state(body).unwrap();
                assert_eq!(subject.state(body), Some(after));
                if linear == [0.; 3] {
                    assert_eq!(
                        before.velocity.map(f64::to_bits),
                        after.velocity.map(f64::to_bits)
                    );
                    assert_ne!(before.angular_velocity, after.angular_velocity);
                } else {
                    assert_eq!(
                        before.angular_velocity.map(f64::to_bits),
                        after.angular_velocity.map(f64::to_bits)
                    );
                    assert_ne!(before.velocity, after.velocity);
                }
                for _ in 0..4 {
                    control.step(DT)?;
                    subject.step(DT)?;
                    assert_eq!(control.frame(), subject.frame());
                    assert_eq!(control.pool_frame(), subject.pool_frame());
                }
            }
        }
    }
    Ok(())
}

#[test]
fn staged_edits_and_retirement_apply_only_the_surviving_bodys_inputs() -> Result<(), Box<dyn Error>>
{
    for width in [2, 3] {
        let (mut subject, body) = foot(width, DT, STANDARD, 0., 1.)?;
        let (mut control, _) = foot(width, DT, STANDARD, 0., 1.)?;
        let cube = BodySpec {
            shape: Shape::Box {
                half_extents: [0.1; 3],
            },
            mass: Some(1.),
            position: [1., 0., 0.5],
            velocity: [0.; 3],
        };
        let extra = |s: &mut SceneBackend, spec, tier| {
            s.spawn_box_link(spec, RotationSpec::default(), None, tier, 0.3)
        };
        let mut sphere = cube;
        sphere.shape = Shape::Sphere { radius: 0.1 };
        assert!(extra(&mut subject, sphere, Tier::Dynamic).is_err());
        let mut massless = cube;
        massless.mass = None;
        assert!(extra(&mut subject, massless, Tier::Prescribed).is_err());
        let start = subject.state(body).unwrap();
        let box_id = extra(&mut subject, cube, Tier::Dynamic)?;
        let mut pose = start;
        pose.position[0] = 1.;
        pose.position[2] = 0.5;
        assert!(subject.set_body_state(body, pose).is_err());
        assert_eq!(subject.state(body), Some(start));
        subject.queue_linear_impulse(box_id, [0.13, 0., 0.])?;
        assert!(subject.remove(box_id));
        assert!(!subject.remove(box_id));
        assert!(subject.queue_linear_impulse(box_id, [0.1; 3]).is_err());
        assert!(subject.apply_impulse(box_id, [0.; 3], [0.; 3]).is_err());
        let floor = BodyId::from_raw(u64::MAX);
        assert!(
            subject
                .validate_world_wrench(floor, [0.1; 3], [0.; 3])
                .is_err()
        );
        assert!(subject.apply_impulse(floor, [0.; 3], [0.1; 3]).is_err());
        for engine in [&mut control, &mut subject] {
            engine.set_body_state(body, pose)?;
            engine.set_world_velocity(body, [0.1, 0., -0.05], [0., 0.2, 0.])?;
            engine.queue_linear_impulse(body, [0.02, 0., 0.])?;
            engine.initialize()?;
            engine.set_packed_observations(false);
        }
        for _ in 0..10 {
            control.step(DT)?;
            subject.step(DT)?;
            assert_eq!(control.state(body), subject.state(body));
            assert!(subject.state(box_id).is_none());
        }
        assert!(subject.state(body).unwrap().position[0] > pose.position[0]);
        subject.reset()?;
        assert_eq!(subject.state(body), Some(start));
        assert!(subject.state(box_id).is_none());
    }
    Ok(())
}

#[cfg(unix)]
#[test]
fn failure_to_start_a_replacement_scene_preserves_the_live_workers_and_the_pending_load()
-> Result<(), Box<dyn Error>> {
    let worker = Path::new(env!("CARGO_BIN_EXE_physics_worker"));
    let dir = tempfile::tempdir()?;
    let link = dir.path().join("physics_worker");
    std::os::unix::fs::symlink(worker, &link)?;
    for (width, canonical) in [(2, false), (3, false), (4, true)] {
        let make = |exe: &Path| -> Result<_, Box<dyn Error>> {
            let scene = SceneBackend::new(exe, [0., 0., -9.81], DT)?.with_worker_count(width)?;
            let scene = if canonical {
                scene
                    .with_native_solver_profile(NativeSolverProfile::Extended64)?
                    .with_canonical_reference()?
            } else {
                scene
            };
            load_foot(scene, 0., 1.)
        };
        let (mut live, body) = make(&link)?;
        let (mut control, _) = make(worker)?;
        let seed = live.state(body);
        for world in [&mut live, &mut control] {
            world.initialize()?;
            for _ in 0..40 {
                world.step(DT)?;
            }
            world.add_world_wrench(body, [0.4, 0., 0.], [0., 0.01, 0.])?;
        }
        let pids = live.local_worker_pids().unwrap();
        std::fs::remove_file(&link)?;
        assert!(live.reset().is_err());
        assert_eq!(live.local_worker_pids().as_ref(), Some(&pids));
        assert_eq!(live.state(body), control.state(body));
        assert_eq!(live.held_scene_wrenches(), control.held_scene_wrenches());
        for _ in 0..4 {
            live.step(DT)?;
            control.step(DT)?;
            assert_eq!(live.frame(), control.frame());
            assert_eq!(live.pool_frame(), control.pool_frame());
        }
        std::os::unix::fs::symlink(worker, &link)?;
        live.reset()?;
        assert_eq!(live.state(body), seed);
        assert!(live.held_scene_wrenches().is_empty());
        assert!(
            live.local_worker_pids()
                .unwrap()
                .iter()
                .all(|pid| !pids.contains(pid))
        );
    }
    Ok(())
}

#[cfg(unix)]
#[test]
fn restoring_a_loaded_foot_preserves_staged_edits_and_can_retry_worker_start()
-> Result<(), Box<dyn Error>> {
    let dir = tempfile::tempdir()?;
    let saved = dir.path().join("loaded");
    let (mut control, body) = foot(3, DT, STANDARD, 0., 1.)?;
    control.initialize()?;
    for _ in 0..40 {
        control.step(DT)?;
    }
    control.add_world_wrench(body, [0.6, 0., 0.], [0., 0.01, 0.])?;
    let held = control.held_scene_wrenches().to_vec();
    control.save_population_checkpoint_with_wrenches(
        &saved,
        40,
        META,
        ScenePopulation::Loaded,
        &held,
    )?;
    assert!(open(&saved).ground_contact_patches()?.iter().flatten().any(|p| p.body == body.raw() && p.points.iter().any(|point| point.normal_impulse > 0.)));

    let executable = dir.path().join("physics_worker");
    std::os::unix::fs::symlink(env!("CARGO_BIN_EXE_physics_worker"), &executable)?;
    let world = SceneBackend::new(&executable, [0., 0., -9.81], DT)?.with_worker_count(3)?;
    let (mut staging, id) = load_foot(world, 0., 1.)?;
    let original = staging.state(id).unwrap();
    staging.set_world_velocity(id, [0.03, 0., 0.], [0., 0., 0.02])?;
    let edited = staging.state(id);
    let restore = |staging: &mut SceneBackend| {
        staging.restore_population_checkpoint_with_wrenches(
            open(&saved),
            40,
            ScenePopulation::Loaded,
            held.clone(),
        )
    };
    assert!(restore(&mut staging).is_err());
    assert_eq!(staging.state(id), edited);
    assert!(staging.pool_frame().is_none());

    staging.set_body_state(id, original)?;
    std::fs::remove_file(&executable)?;
    assert!(restore(&mut staging).is_err());
    assert_eq!(staging.state(id), Some(original));
    assert!(staging.pool_frame().is_none());
    assert!(staging.held_scene_wrenches().is_empty());
    std::os::unix::fs::symlink(env!("CARGO_BIN_EXE_physics_worker"), &executable)?;
    assert!(!restore(&mut staging)?);
    assert_eq!(staging.held_scene_wrenches(), held);
    for tick in 41..=44 {
        control.step(DT)?;
        staging.step(DT)?;
        assert_eq!(staging.pool_frame(), control.pool_frame());
        let capture = |scene: &mut SceneBackend, name: &str| -> Result<_, Box<dyn Error>> {
            let path = dir.path().join(format!("{name}-{tick}"));
            scene.save_loaded_pool_checkpoint(&path, tick, META)?;
            Ok(open(&path).ground_contact_patches()?)
        };
        assert_eq!(
            capture(&mut staging, "restored")?,
            capture(&mut control, "control")?
        );
    }
    Ok(())
}
