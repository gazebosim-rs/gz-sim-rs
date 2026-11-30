// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

use super::super::test_scene::approaching_pair;

fn call(peer: &mut Peer, tick: u64, cmd: Command) -> Result<Reply> {
    peer.call_typed(tick, cmd)
}

fn rejected(peer: &mut Peer, tick: u64, cmd: Command, reason: &str) {
    let Err(error) = call(peer, tick, cmd) else {
        panic!("worker accepted command at tick {tick}, expected {reason}");
    };
    assert!(error.to_string().contains(reason), "{error}");
}

fn pair(reply: Reply) -> PairPart {
    let Reply::Pair(pair) = reply else {
        panic!("expected independent sphere-pair receipt")
    };
    *pair
}

fn hinge(reply: Reply) -> HingePart {
    let Reply::Hinge(hinge) = reply else {
        panic!("expected articulated island receipt")
    };
    *hinge
}

fn worker(spec: &MultiSphereSpec, path: &Path, slot: u8) -> Result<Peer> {
    let executable = std::env::var_os("GZ_MULTI_TEST_WORKER").expect("qualified native worker");
    Peer::new_profile(Path::new(&executable), slot, path, spec, WORKER_FLAG, MAGIC)
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the native physics worker"]
fn staged_pair_impact_recovers_after_role_clock_and_checkpoint_rejections() -> Result<()> {
    let spec = approaching_pair();
    let spheres = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    let dir = tempfile::tempdir()?;
    let mut peer = worker(&spec, &dir.path().join("pair.lease"), 0)?;
    let cold = || {
        Command::Install(Seed::Pair {
            image: None,
            spheres,
        })
    };
    let mut shifted = spheres;
    shifted[1].position[0] += 0.005;
    for (seed, reason) in [
        (
            Seed::Sphere(2, spheres[0]),
            "unexpected independent sphere identity",
        ),
        (
            Seed::Sphere(0, spheres[1]),
            "unexpected independent sphere identity",
        ),
        (Seed::Sphere(1, shifted[1]), "wrong cold sphere pose"),
        (
            Seed::Pair {
                image: None,
                spheres: shifted,
            },
            "invalid initial pair state",
        ),
    ] {
        rejected(&mut peer, 0, Command::Install(seed), reason);
        rejected(&mut peer, 0, Command::Step, "incompatible");
    }
    let initial = pair(call(&mut peer, 0, cold())?);
    assert_eq!(initial.spheres, spheres);
    rejected(&mut peer, 0, cold(), "requires fencing");
    let prior = pair(call(&mut peer, 0, cold())?);
    assert_eq!(prior.image, initial.image);
    rejected(&mut peer, 1, Command::Step, "clock mismatch");
    assert_eq!(peer.steps, 0);

    let mut hinge_owner = Hinge::load(&spec, None)?;
    let mut reference = PairIsland::load(&spec, 0, None, spheres)?;
    let mut saved = initial;
    for tick in 0..5 {
        let restore = || {
            Command::Install(Seed::Pair {
                image: Some(saved.image.clone()),
                spheres: saved.spheres,
            })
        };
        let reloaded = pair(call(&mut peer, tick, restore())?);
        assert_eq!(worker::encode(&reloaded)?, worker::encode(&saved)?);
        let Reply::PairEndpoint(end) = call(&mut peer, tick, Command::PreviewPair)? else {
            panic!("missing preview");
        };
        if tick == 0 {
            rejected(&mut peer, tick, Command::PreviewPair, "incompatible");
            assert_eq!(peer.steps, 0);
            call(&mut peer, tick, restore())?;
            let Reply::PairEndpoint(retried) = call(&mut peer, tick, Command::PreviewPair)? else {
                panic!("missing recovered preview");
            };
            assert_eq!(retried, end);
        }
        hinge_owner.step()?;
        reference.step()?;
        let expected = reference.state(&spec)?;
        peer.withhold = true;
        saved = pair(call(&mut peer, tick, Command::Step)?);
        assert_eq!(peer.steps, tick + 1);
        assert_eq!(saved.spheres.map(|s| s.position), end);
        assert_eq!(worker::encode(&saved)?, worker::encode(&expected)?);
        call(&mut peer, tick + 1, Command::Fence)?;
        let mut stale = saved.spheres;
        stale[0].position[0] += 0.001;
        rejected(
            &mut peer,
            tick + 1,
            Command::Install(Seed::Pair {
                image: Some(saved.image.clone()),
                spheres: stale,
            }),
            "restored pair bodies differ",
        );
        if saved.reaction.normal_impulse > 0. {
            let mut destination = worker(&spec, &dir.path().join("hinge.lease"), 1)?;
            rejected(
                &mut destination,
                tick + 1,
                Command::Install(Seed::Hinge(None)),
                "requires a native checkpoint",
            );
            let hinge_image = hinge_owner.image()?;
            let install_hinge = || Command::Install(Seed::Hinge(Some(hinge_image.to_vec())));
            let mut stale_reaction = saved.clone();
            stale_reaction.reaction.normal_impulse += 0.125;
            for mismatch in [
                stale_reaction,
                PairPart {
                    spheres: stale,
                    ..saved.clone()
                },
            ] {
                call(&mut destination, tick + 1, install_hinge())?;
                rejected(
                    &mut destination,
                    tick + 1,
                    Command::MergePair(Box::new(mismatch)),
                    "sphere pair receipt differs after merge",
                );
            }
            call(&mut destination, tick + 1, install_hinge())?;
            let merged = hinge(call(
                &mut destination,
                tick + 1,
                Command::MergePair(Box::new(saved.clone())),
            )?);
            assert_eq!(merged.sample.spheres, saved.spheres);
            assert_eq!(merged.sample.sphere_reaction, saved.reaction);
            call(&mut destination, tick + 1, Command::Fence)?;
            call(
                &mut destination,
                tick + 1,
                Command::Install(Seed::Hinge(Some(merged.image))),
            )?;
            let resumed = hinge(call(&mut destination, tick + 1, Command::Step)?);
            reference.step()?;
            let expected = reference.state(&spec)?;
            assert_eq!(resumed.sample.spheres, expected.spheres);
            assert_eq!(resumed.sample.sphere_reaction, expected.reaction);
            return Ok(());
        }
    }
    panic!("approaching spheres never exchanged a normal impulse");
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the native physics worker"]
fn a_fenced_speculative_hinge_and_a_clock_exhausted_sphere_restore_the_previous_barrier()
-> Result<()> {
    super::lifecycle_tests::historical_loaded_hinge_survives_transfer_and_owner_restart()?;
    let spec = approaching_pair();
    let dir = tempfile::tempdir()?;
    let mut owner = worker(&spec, &dir.path().join("hinge.lease"), 0)?;
    let original = hinge(call(&mut owner, 0, Command::Install(Seed::Hinge(None)))?);
    let spheres = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    let reload = || Command::Install(Seed::Hinge(Some(original.image.clone())));
    rejected(
        &mut owner,
        0,
        Command::Plan {
            mask: 3,
            spheres: [spheres[1], spheres[0]],
        },
        "plan companion identities differ",
    );
    call(&mut owner, 0, reload())?;
    rejected(
        &mut owner,
        0,
        Command::Plan { mask: 4, spheres },
        "incompatible",
    );
    call(&mut owner, 0, reload())?;
    rejected(&mut owner, 0, Command::Torque(f64::NAN), "invalid numeric");
    call(&mut owner, 0, reload())?;
    // Both distant spheres remain joined to this proposed owner. Plan tests that state
    // against the complete solve and stages the next tick for a single Step receipt.
    let proposed = hinge(call(&mut owner, 0, Command::Plan { mask: 3, spheres })?);
    call(&mut owner, 0, Command::Fence)?;
    let restore_joined = || Command::Install(Seed::Hinge(Some(proposed.image.clone())));
    // A routing request may carry independent sphere motion, but the resident
    // remains authoritative for its own members until the handoff is complete.
    for member in 0..2 {
        let mut stale = proposed.sample.spheres;
        stale[member].velocity[1] += 0.001;
        call(&mut owner, 0, restore_joined())?;
        rejected(
            &mut owner,
            0,
            Command::Plan {
                mask: 3 ^ (1 << member),
                spheres: stale,
            },
            "differs from the resident sphere",
        );
        let restored = hinge(call(&mut owner, 0, restore_joined())?);
        assert_eq!(worker::encode(&restored)?, worker::encode(&proposed)?);
        call(&mut owner, 0, Command::Fence)?;
    }
    call(&mut owner, 0, restore_joined())?;
    assert!(matches!(
        call(&mut owner, 0, Command::Plan { mask: 3, spheres })?,
        Reply::Empty
    ));
    rejected(&mut owner, 0, Command::Torque(0.125), "incompatible");
    call(&mut owner, 0, restore_joined())?;
    call(&mut owner, 0, Command::Torque(0.125))?;
    let mut reference = Hinge::load(&spec, Some(&proposed.image))?;
    let joint = reference.joint;
    reference.edit(|b| b.add_joint_effort(joint, 0.125))?;
    reference.step()?;
    let resumed = hinge(call(&mut owner, 0, Command::Step)?);
    assert_eq!(
        worker::encode(&resumed)?,
        worker::encode(&reference.state(&spec)?)?
    );
    call(&mut owner, 1, Command::Fence)?;

    // The last representable tick may be inspected or installed, but cannot advance.
    let install_sphere = || Command::Install(Seed::Sphere(0, spheres[0]));
    call(&mut owner, u64::MAX, install_sphere())?;
    rejected(&mut owner, u64::MAX, Command::Step, "tick exhausted");
    assert_eq!(owner.steps, 1);
    let Reply::Sphere(restored) = call(&mut owner, 1, install_sphere())? else {
        panic!("expected sphere receipt");
    };
    assert_eq!(restored, spheres[0]);
    let Reply::Sphere(resumed) = call(&mut owner, 1, Command::Step)? else {
        panic!("missing resumed sphere");
    };
    let mut reference = Sphere::load(&spec, 0, 1, spheres[0])?;
    reference.step()?;
    assert_eq!(resumed, reference.state(&spec)?);
    Ok(())
}

#[test]
fn reinstalling_a_hinge_after_tick_zero_requires_its_native_image() {
    let spec = approaching_pair();
    let Err(error) = World::load(&spec, 1, Seed::Hinge(None)) else {
        panic!("worker reconstructed a warm hinge from the cold recipe");
    };
    assert!(error.to_string().contains("requires a native checkpoint"));
}

#[test]
fn restart_rejects_responses_from_the_wrong_island_before_accepting_a_cut() -> Result<()> {
    let spec = approaching_pair();
    let spheres = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    let mut cut = Cut {
        width: 3,
        tick: 0,
        epoch: 0,
        generation: 0,
        owners: [0, 1, 2],
        hinge: Hinge::load(&spec, None)?.state(&spec)?,
        spheres,
        pending: None,
        pair: None,
    };
    let native = |seed| World::load(&spec, 0, seed)?.state(&spec);
    cut.validate(&spec)?;
    assert!(cut.install_worlds(|_, seed| native(seed))?.is_none());
    let stale_hinge = Hinge::with_members(&spec, &cut.hinge.image, 3, spheres)?.state(&spec)?;
    let other = stale_hinge.clone();
    assert!(cut.accept_hinge(other).is_err());
    for (slot_to_replace, wrong, reason) in [
        (0, Reply::Sphere(spheres[0]), "missing restored hinge"),
        (
            0,
            Reply::Hinge(Box::new(stale_hinge)),
            "restored multi-sphere hinge differs",
        ),
        (1, Reply::Empty, "missing restored loose sphere"),
        (
            1,
            Reply::Sphere(spheres[1]),
            "restored loose sphere differs",
        ),
    ] {
        let mut reply = Some(wrong);
        let result = cut.install_worlds(|slot, seed| {
            if slot == slot_to_replace {
                Ok(reply.take().unwrap())
            } else {
                native(seed)
            }
        });
        assert!(result.err().unwrap().to_string().contains(reason));
        verify_restart(&spec, &cut)?;
    }

    cut.owners = [0, 1, 1];
    let pair = cut
        .install_worlds(|_, seed| native(seed))?
        .expect("paired receipt");
    cut.pair = Some(pair.clone());
    cut.validate(&spec)?;
    let mut stale_reaction = pair.clone();
    stale_reaction.reaction.normal_impulse += 0.125;
    let mut displaced = pair.clone();
    displaced.spheres.swap(0, 1);
    for (response, reason) in [
        (Reply::Empty, "missing sphere pair on install"),
        (
            Reply::Pair(Box::new(displaced)),
            "differs from its public state",
        ),
        (
            Reply::Pair(Box::new(stale_reaction)),
            "differs from its receipt",
        ),
    ] {
        let mut reply = Some(response);
        let result = cut.install_worlds(|slot, seed| {
            if slot == 1 {
                Ok(reply.take().unwrap())
            } else {
                native(seed)
            }
        });
        assert!(result.err().unwrap().to_string().contains(reason));
    }
    verify_restart(&spec, &cut)?;
    Ok(())
}

#[test]
fn split_agreement_checks_the_hinge_motion_and_each_included_sphere() -> Result<()> {
    let spec = approaching_pair();
    let cold = Hinge::load(&spec, None)?.state(&spec)?;
    let spheres = [
        spec.single(0).initial_sphere(),
        spec.single(1).initial_sphere(),
    ];
    let mut reference = Hinge::with_members(&spec, &cold.image, 3, spheres)?;
    reference.step()?;
    let mut driven = Hinge::with_members(&spec, &cold.image, 3, spheres)?;
    let joint = driven.joint;
    driven.edit(|b| b.add_joint_effort(joint, 0.5))?;
    driven.step()?;
    assert!(!reference.agrees_with_split(&driven, &spec, 0, spheres)?);

    let mut stale = spheres;
    // Shift the pair together. Their relative velocity, gap and reaction stay fixed,
    // so neither the hinge nor the pair's contact impulse exposes the stale pose.
    for sphere in &mut stale {
        sphere.position[1] += 1.;
    }
    let mut displaced = Hinge::with_members(&spec, &cold.image, 3, stale)?;
    displaced.step()?;
    assert_eq!(
        reference.sample(&spec)?.links,
        displaced.sample(&spec)?.links
    );
    assert!(!reference.agrees_with_split(&displaced, &spec, 0, spheres)?);
    Ok(())
}
