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
    let mut scene = SceneBackend::new(
        Path::new(env!("CARGO_BIN_EXE_physics_worker")),
        [0., 0., -9.81],
        dt,
    )?
    .with_worker_count(width)?
    .with_native_solver_profile(profile)?;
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
