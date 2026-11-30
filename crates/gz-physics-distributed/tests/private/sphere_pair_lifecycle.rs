// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::super::test_scene::approaching_pair;
use super::*;

#[test]
fn oblique_pair_impulse_matches_both_incoming_momenta() -> Result<()> {
    for ratio in [0.03125, 1., 32.] {
        let mut spec = approaching_pair();
        spec.spheres[1].velocity[1] = 0.2;
        spec.spheres[1].mass *= ratio;
        for i in &mut spec.spheres[1].inertia_tensor {
            *i *= ratio;
        }
        let origin = [
            spec.single(0).initial_sphere(),
            spec.single(1).initial_sphere(),
        ];
        let mut native = PairIsland::load(&spec, 0, None, origin)?;
        let mut before = native.state(&spec)?;
        let mut max = 0f64;
        let mut load = 0f64;
        for tick in 0..40 {
            native.step()?;
            let after = native.state(&spec)?;
            after.check_step_impulse(&spec, tick, &before)?;
            let contact = after.reaction;
            for (i, sphere) in spec.spheres.iter().enumerate() {
                for axis in 0..3 {
                    let expected = (contact.normal[axis] * contact.normal_impulse
                        + contact.tangent_impulse[axis])
                        * if i == 0 { 1. } else { -1. };
                    let actual = sphere.mass
                        * (after.spheres[i].velocity[axis] - before.spheres[i].velocity[axis]);
                    max = max.max((expected - actual).abs());
                }
            }
            load = load.max(contact.normal_impulse);
            before = after;
        }
        assert!(load > 0.);
        assert!(max < 1e-12, "mass ratio {ratio}, impulse residual {max}");
    }
    Ok(())
}

#[test]
fn capped_pair_requires_its_native_contact_and_complete_successor_receipt() -> Result<()> {
    let mut spec = approaching_pair();
    spec.spheres[1].position[0] -= 0.002;
    for sphere in &mut spec.spheres {
        sphere.velocity[1] = 800.;
    }
    let spheres = [0, 1].map(|i| spec.single(i).initial_sphere());
    let mut pair = PairIsland::load(&spec, 0, None, spheres)?;
    let before = pair.state(&spec)?;
    pair.step()?;
    let after = pair.state(&spec)?;
    assert!(after.reaction.active && after.reaction.normal_impulse > 0.);
    after.check_step_impulse(&spec, 0, &before)?;

    // The actual endpoints alone cannot prove the contact or its warm native history.
    let mut false_reaction = after.clone();
    false_reaction.reaction = MovingReaction::default();
    assert!(
        false_reaction
            .check_step_impulse(&spec, 0, &before)
            .is_err()
    );
    // An unchanged velocity with zero reaction would pass a simple momentum check.
    for (sphere, incoming) in false_reaction.spheres.iter_mut().zip(spheres) {
        sphere.velocity = incoming.velocity;
    }
    assert!(
        false_reaction
            .check_step_impulse(&spec, 0, &before)
            .is_err()
    );

    let mut false_successor = after.clone();
    false_successor.image.clone_from(&before.image);
    assert!(
        false_successor
            .check_step_impulse(&spec, 0, &before)
            .is_err()
    );
    let mut false_successor = after.clone();
    false_successor.drained = !after.drained;
    assert!(
        false_successor
            .check_step_impulse(&spec, 0, &before)
            .is_err()
    );
    let mut false_successor = after.clone();
    false_successor.spheres[0].angular_velocity[2] += 0.1;
    assert!(
        false_successor
            .check_step_impulse(&spec, 0, &before)
            .is_err()
    );

    // Moving the second sphere away produces a genuine step at capped speed
    // with no contact. A previous encounter's reaction cannot be substituted.
    spec.spheres[1].position[0] += 1.;
    let apart = [0, 1].map(|i| spec.single(i).initial_sphere());
    let mut coast = PairIsland::load(&spec, 0, None, apart)?;
    let previous = coast.state(&spec)?;
    coast.step()?;
    let mut successor = coast.state(&spec)?;
    assert!(!successor.reaction.active);
    successor.check_step_impulse(&spec, 0, &previous)?;
    successor.reaction = after.reaction;
    assert!(successor.check_step_impulse(&spec, 0, &previous).is_err());
    Ok(())
}

#[test]
fn midflight_pair_formation_uses_the_live_poses_of_both_spheres() -> Result<()> {
    // Both spheres start inside the hinge's conservative exclusion zone. By
    // the handoff tick the independent owners have moved well clear of it.
    let mut spec = approaching_pair();
    for (i, sphere) in spec.spheres.iter_mut().enumerate() {
        sphere.position = spec.hinge.links[i].position;
    }

    let mut arrivals = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    for (i, s) in arrivals.iter_mut().enumerate() {
        s.position = [
            10. + i as f64 * (spec.spheres[0].radius + spec.spheres[1].radius + 0.001),
            2.,
            0.,
        ];
    }
    let mut pair = PairIsland::load(&spec, 17, None, arrivals)?;
    let mut control_spec = spec;
    for (s, a) in control_spec.spheres.iter_mut().zip(arrivals) {
        s.position = a.position;
    }
    let mut control = PairIsland::load(&control_spec, 0, None, arrivals)?;
    let state = pair.state(&spec)?;
    assert_eq!(state.spheres, arrivals);
    // Stale poses, partial native images and invalid orientations must all
    // fail before a launched recipient can claim these moving bodies.
    for i in 0..2 {
        let mut invalid = arrivals;
        invalid[i].orientation = [f64::NAN; 4];
        assert!(PairIsland::load(&spec, 17, None, invalid).is_err());
        let mut stale = arrivals;
        stale[i].angular_velocity[0] += 0.001;
        assert!(PairIsland::load(&spec, 17, Some(&state.image), stale).is_err());
        assert!(
            PairIsland::load(
                &spec,
                17,
                Some(&state.image[..state.image.len() / 2]),
                arrivals
            )
            .is_err()
        );
    }
    let mut recovered = PairIsland::load(&spec, 17, Some(&state.image), arrivals)?;
    let mut peak = 0f64;
    for _ in 0..6 {
        pair.step()?;
        recovered.step()?;
        control.step()?;
        let actual = pair.state(&spec)?;
        let resumed = recovered.state(&spec)?;
        let expected = control.state(&control_spec)?;
        assert_eq!(actual.spheres, expected.spheres);
        assert!(actual.reaction.same_bits(&expected.reaction));
        assert!(actual == resumed);
        peak = peak.max(actual.reaction.normal_impulse);
    }
    assert!(peak > 0.);
    Ok(())
}

#[test]
fn a_bad_nonresident_sphere_cannot_stage_or_change_the_committed_hinge() -> Result<()> {
    let spec = approaching_pair();
    let mut hinge = Hinge::load(&spec, None)?;
    let original = hinge.state(&spec)?;
    let origins = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    for mask in [0, 1, 2, 3] {
        let mut supplied = origins;
        supplied[if mask == 1 { 0 } else { 1 }].velocity[0] = f64::INFINITY;
        assert!(
            hinge.plan(&spec, 4, mask, supplied).is_err(),
            "invalid proposed mask {mask}"
        );
        assert!(hinge.state(&spec)? == original);
    }
    let mut reference = Hinge::load(&spec, Some(&original.image))?;
    hinge.step()?;
    reference.step()?;
    assert!(hinge.state(&spec)? == reference.state(&spec)?);
    Ok(())
}

pub(super) fn historical_loaded_hinge_survives_transfer_and_owner_restart() -> Result<()> {
    let exe = PathBuf::from(std::env::var_os("GZ_MULTI_TEST_WORKER").expect("native binary"));
    let image = include_bytes!("../fixtures/pair-warm-v1-tick-1292.gzmultisphere");
    let controls: [MultiSphereObservation; 4] = serde_json::from_slice(include_bytes!(
        "../fixtures/pair-warm-v1-direct-1292-1295.json"
    ))
    .unwrap();
    let dir = tempfile::tempdir()?;
    let archive = dir.path().join("barrier.gzmultisphere");
    std::fs::write(&archive, image)?;
    let mut pool = MultiSpherePool::resume(&exe, dir.path())?;
    assert!(pool.observation().same_bits(&controls[0]));
    let source = pool.owners()[0];
    let destination = (source + 1) % pool.width();
    pool.drop_next_acknowledgement(source)?;
    pool.transfer(destination)?;
    assert_eq!(pool.owners()[0], destination);
    assert!(pool.observation().same_bits(&controls[0]));
    assert_eq!(pool.pending_joint_effort(), Some(0.01));
    let pid = pool.worker_pid(destination);
    pool.replace_worker(destination)?;
    assert_ne!(pool.worker_pid(destination), pid);
    for (i, control) in controls[1..].iter().enumerate() {
        if i > 0 {
            pool.queue_effort(pool.spec().hinge.joint_id, 0.01)?;
        }
        pool.drop_next_acknowledgement(destination)?;
        pool.advance()?;
        assert!(
            pool.observation().same_bits(control),
            "historical oracle tick {}",
            control.hinge.tick
        );
    }
    drop(pool);
    let restored = MultiSpherePool::resume(&exe, dir.path())?;
    assert!(restored.observation().same_bits(&controls[3]));
    Ok(())
}
