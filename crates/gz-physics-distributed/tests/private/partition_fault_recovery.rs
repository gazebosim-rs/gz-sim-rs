// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn interrupted_ground_solve_fences_edits_exports_and_capture_until_exact_native_restart() {
    let mut foot = crate::physics::fixture()[1].clone();
    foot.position = [0., 0., 0.5 * foot.size[2]];
    foot.linear = [0.; 3];
    foot.friction = 0.5;
    let other = Body {
        id: 3,
        position: [4., 0., 2.],
        ..foot.clone()
    };
    let ground = Some(GroundPlane::with_friction(0., 0.5).unwrap());
    let seed = Snapshot {
        ground,
        bodies: vec![foot.clone(), other.clone()],
        ..Default::default()
    };
    let gravity = [0., 0., -9.81];
    let mut control = Partition::restore(&seed).unwrap();
    for _ in 0..5 {
        control.step_in_field(gravity, &[]).unwrap();
    }
    control.queue_impulse(foot.id, [0.02, 0., 0.]).unwrap();
    let image = control.image().unwrap();
    let mut failed = Partition::from_image(&image).unwrap();
    let published = failed.snapshot();
    assert!(
        published
            .supports
            .iter()
            .any(|p| p.body == foot.id && p.normal_impulse > 0.)
    );
    let index = failed.owner(other.id).unwrap();
    // Bevy reports a fault in PhysicsCommit after the preceding native world advanced.
    failed.solvers[index].inject_commit_fault();
    let Err(WorldError::Fault(reason)) = failed.step_in_field(gravity, &[]) else {
        panic!("injected commit was published")
    };
    let incoming = Island::restore(&Snapshot {
        tick: published.tick,
        ground,
        bodies: vec![other.clone()],
        ..Default::default()
    })
    .unwrap();
    macro_rules! fenced {
        ($operation:expr) => {
            assert!(matches!($operation, Err(WorldError::Fault(ref error)) if error == &reason), "{}", stringify!($operation))
        };
    }
    fenced!(failed.check_step());
    fenced!(failed.set_velocity(foot.id, [0.; 3], [0.; 3]));
    fenced!(failed.preview_impulse(foot.id, [1., 0., 0.], [0.; 3]));
    fenced!(failed.impulse_now(foot.id, [1., 0., 0.], [0.; 3]));
    fenced!(failed.replace_state(&foot));
    fenced!(failed.retire(other.id));
    fenced!(failed.split_component(foot.id));
    fenced!(failed.release_component(&[foot.id]));
    fenced!(failed.checkpoint_pair([foot.id, other.id]));
    fenced!(failed.validate_import(&other));
    fenced!(failed.check_insert(&incoming));
    fenced!(failed.check_insert_component(&incoming));
    fenced!(failed.image());
    assert_eq!(failed.snapshot(), published);
    let mut restarted = Partition::from_image(&image).unwrap();
    for _ in 0..4 {
        control.step_in_field(gravity, &[]).unwrap();
        restarted.step_in_field(gravity, &[]).unwrap();
        assert_eq!(restarted.snapshot(), control.snapshot());
        assert_eq!(
            restarted.ground_contact_patches(),
            control.ground_contact_patches()
        );
    }
}

#[test]
fn loaded_island_checks_restore_each_scheduled_lane_after_a_native_torque_overflow()
-> Result<(), WorldError> {
    let mut bodies: Vec<_> = (0..3)
        .map(|id| Body {
            id,
            position: [id as f64 * 30., 0., 0.1201],
            primitive: Primitive::Sphere,
            size: [0.24; 3],
            mass: 0.5 + id as f64,
            linear: [0.; 3],
            friction: 0.15 + 0.2 * id as f64,
            ..fixture()[1].clone()
        })
        .collect();
    bodies[2].primitive = Primitive::Cylinder;
    let seed = Snapshot {
        bodies,
        ground: Some(GroundPlane::with_friction(0., 0.6)?),
        ..Snapshot::default()
    };
    let schedule = SolveSchedule::Islands(&[0, 1, 2]);
    let g = [0., 0., -9.81];
    let mut reference = Island::restore(&seed)?;
    let mut source = Partition::restore(&seed)?;
    for _ in 0..4 {
        reference.step_refined_in_field(g, &[], 10)?;
        source.step_scheduled(g, &[], schedule)?;
    }
    assert_eq!(source.snapshot(), reference.snapshot());
    assert_eq!(source.snapshot().supports.len(), 3);
    source.queue_impulse(1, [0.015, 0., 0.])?;
    reference.queue_impulse(1, [0.015, 0., 0.])?;
    let saved = source.image()?;
    for id in [0, 2] {
        let mut failed = Partition::from_image(&saved)?;
        failed.helper_allowed = true;
        failed.start_probe_in_mode(4, 2, true)?;
        assert!(failed.start_probe_in_mode(4, 2, false).is_err());
        assert!(matches!(
            failed.start_probe_in_mode(u64::MAX, 1, true),
            Err(WorldError::TimeOverflow)
        ));
        let load = BodyWrench {
            id,
            force: [0.; 3],
            torque: [0., f64::MAX, 0.],
        };
        let before = failed.snapshot();
        assert!(matches!(
            failed.step_scheduled(g, &[load], schedule),
            Err(WorldError::Fault(_))
        ));
        assert_eq!(failed.snapshot(), before);
        assert!(failed.image().is_err());
        assert!(failed.read_probe(4, 2).is_none());
    }
    let mut restored = Partition::from_image(&saved)?;
    restored.helper_allowed = true;
    restored.start_probe_in_mode(4, 2, true)?;
    for _ in 0..2 {
        restored.step_scheduled(g, &[], schedule)?;
        reference.step_refined_in_field(g, &[], 10)?;
        assert_eq!(restored.snapshot(), reference.snapshot());
    }
    let sample = restored.read_probe(4, 2).unwrap();
    assert!(sample.iter().all(|row| row.elapsed_ns > 0));
    assert_eq!(sample.len(), 3);
    Ok(())
}
