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
