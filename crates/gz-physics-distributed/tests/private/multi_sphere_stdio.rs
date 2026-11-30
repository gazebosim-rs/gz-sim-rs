// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use crate::multi_sphere::test_scene::approaching_pair;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

#[derive(Clone, Copy, Debug)]
enum Fault {
    LostStep,
    HingeRole,
    HingeIdentity,
    HingeMask,
    MissingHingeImage,
    MissingPairImage,
    Torque,
    Plan,
    LooseRole,
    LooseIdentity,
    LoosePosition,
    LooseVelocity,
    UnforcedKick,
    PairRole,
    PairIdentity,
    PairKick,
    PairImpulse,
    WrongPreviewRole,
    InvalidPreview,
    OverflowPreview,
    ShiftedPreview,
    TransferFence,
    ResetFence,
    ColdReset,
}

impl Fault {
    fn operation(self, p: &mut MultiSpherePool) -> Result<()> {
        match self {
            Self::TransferFence => p.transfer(3),
            Self::ResetFence | Self::ColdReset => p.reset(),
            _ => p.advance_with_effort_at(
                p.epoch(),
                p.observation().hinge.tick,
                p.spec().hinge.joint_id,
                0.125,
            ),
        }
    }

    fn change(
        self,
        command: &Command,
        reply: Reply,
        sphere: ArticulationLinkState,
    ) -> (Delivery<Reply>, bool) {
        let wrong = match (self, command, reply) {
            (Self::LostStep, Command::Step, Reply::Hinge(_)) => return (Delivery::Close, true),
            (Self::HingeRole, Command::Step, Reply::Hinge(_))
            | (Self::Torque, Command::Torque(_), Reply::Hinge(_))
            | (Self::LooseRole, Command::Step, Reply::Sphere(_))
            | (Self::PairRole, Command::Step, Reply::Pair(_))
            | (Self::ColdReset, Command::Install(Seed::Hinge(None)), Reply::Hinge(_)) => {
                Reply::Empty
            }
            (Self::Plan, Command::Plan { .. }, _)
            | (Self::TransferFence | Self::ResetFence, Command::Fence, Reply::Empty) => {
                Reply::Sphere(sphere)
            }
            (Self::WrongPreviewRole, Command::PreviewPair, Reply::PairEndpoint(_)) => Reply::Empty,
            (Self::InvalidPreview, Command::PreviewPair, Reply::PairEndpoint(mut ends)) => {
                ends[0][1] = f64::NAN;
                Reply::PairEndpoint(ends)
            }
            (Self::OverflowPreview, Command::PreviewPair, Reply::PairEndpoint(mut ends)) => {
                ends[0][0] = f64::MAX;
                Reply::PairEndpoint(ends)
            }
            (Self::ShiftedPreview, Command::PreviewPair, Reply::PairEndpoint(mut ends)) => {
                ends[0][0] = ends[0][0].next_up();
                Reply::PairEndpoint(ends)
            }
            (Self::MissingHingeImage, Command::Step, Reply::Hinge(mut hinge)) => {
                hinge.image.clear();
                Reply::Hinge(hinge)
            }
            (Self::MissingPairImage, Command::Step, Reply::Pair(mut pair)) => {
                pair.image.clear();
                Reply::Pair(pair)
            }
            (Self::HingeIdentity, Command::Step, Reply::Hinge(mut hinge)) => {
                hinge.sample.links.swap(0, 1);
                Reply::Hinge(hinge)
            }
            (Self::HingeMask, Command::Step, Reply::Hinge(mut hinge)) => {
                hinge.sample.mask ^= 1;
                Reply::Hinge(hinge)
            }
            (Self::LooseIdentity, Command::Step, Reply::Sphere(mut s)) => {
                s.id = u64::MAX;
                Reply::Sphere(s)
            }
            (Self::LoosePosition, Command::Step, Reply::Sphere(mut s)) => {
                s.position[1] += 0.001;
                Reply::Sphere(s)
            }
            (Self::LooseVelocity, Command::Step, Reply::Sphere(mut s)) => {
                s.velocity[2] += 0.25;
                Reply::Sphere(s)
            }
            (Self::UnforcedKick, Command::Step, Reply::Sphere(mut s)) => {
                s.velocity[2] += 0.25;
                s.position[2] += 0.25 * 0.001;
                Reply::Sphere(s)
            }
            (Self::PairKick, Command::Step, Reply::Pair(mut pair)) => {
                pair.spheres[1].velocity[2] += 0.25;
                Reply::Pair(pair)
            }
            (Self::PairImpulse, Command::Step, Reply::Pair(mut pair)) => {
                pair.reaction.normal_impulse += 0.25;
                Reply::Pair(pair)
            }
            (Self::PairIdentity, Command::Step, Reply::Pair(mut pair)) => {
                pair.spheres.swap(0, 1);
                Reply::Pair(pair)
            }
            (_, _, reply) => return (Delivery::Reply(reply), false),
        };
        (Delivery::Reply(wrong), true)
    }
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to a real native child"]
fn native_role_replies_and_handoff_fences_must_match_before_the_barrier_is_published() -> Result<()>
{
    let exe = PathBuf::from(std::env::var_os("GZ_MULTI_TEST_WORKER").expect("qualified worker"));
    detached_rotating_balls_keep_their_course_across_restart(&exe)?;
    paused_torque_keeps_the_loaded_contact(&exe)?;
    a_lost_hinge_reply_must_not_hide_a_bad_pair_contact(&exe)?;
    for fault in [
        Fault::LostStep,
        Fault::HingeRole,
        Fault::HingeIdentity,
        Fault::HingeMask,
        Fault::MissingHingeImage,
        Fault::MissingPairImage,
        Fault::Torque,
        Fault::Plan,
        Fault::LooseRole,
        Fault::LooseIdentity,
        Fault::LoosePosition,
        Fault::LooseVelocity,
        Fault::UnforcedKick,
        Fault::PairRole,
        Fault::PairIdentity,
        Fault::PairKick,
        Fault::PairImpulse,
        Fault::WrongPreviewRole,
        Fault::InvalidPreview,
        Fault::OverflowPreview,
        Fault::ShiftedPreview,
        Fault::TransferFence,
        Fault::ResetFence,
        Fault::ColdReset,
    ] {
        let root = tempfile::tempdir()?;
        let directory = root.path().join("subject");
        let mut spec = approaching_pair();
        let paired = matches!(
            fault,
            Fault::PairRole
                | Fault::PairIdentity
                | Fault::PairKick
                | Fault::PairImpulse
                | Fault::MissingPairImage
                | Fault::WrongPreviewRole
                | Fault::InvalidPreview
                | Fault::OverflowPreview
                | Fault::ShiftedPreview
        );
        if !paired {
            spec.spheres[1].position[1] += 2.;
        }
        if matches!(fault, Fault::Plan) {
            let link = spec.hinge.links[0];
            spec.spheres[0].position = link.position;
            spec.spheres[0].position[1] += link.radius + spec.spheres[0].radius - 1e-4;
            spec.spheres[0].velocity = [0., -0.5, 0.];
        }
        let mut pool = MultiSpherePool::create(&exe, &directory, 4, spec)?;
        let mut reference = MultiSpherePool::create(&exe, &root.path().join("reference"), 4, spec)?;
        pool.advance()?;
        reference.advance()?;
        assert_eq!(pool.pair_image().is_some(), paired);
        let slot = if matches!(
            fault,
            Fault::LooseRole
                | Fault::LooseIdentity
                | Fault::LoosePosition
                | Fault::LooseVelocity
                | Fault::UnforcedKick
        ) || paired
        {
            pool.owners()[1]
        } else {
            pool.owners()[0]
        };
        assert!(pool.replace_worker(pool.width()).is_err());
        let pid = pool.worker_pid(slot).unwrap();
        pool.replace_worker(slot)?;
        assert_ne!(pool.worker_pid(slot).unwrap(), pid);
        let before = std::fs::read(directory.join("barrier.gzmultisphere"))?;
        let observed = *pool.observation();
        let sphere = observed.spheres[0];
        pool.slots[slot as usize].take();
        let active = Arc::new(AtomicBool::new(false));
        let fired = Arc::new(AtomicBool::new(false));
        let (armed, done) = (Arc::clone(&active), Arc::clone(&fired));
        let (peer, relay) = stdio_relay::launch(
            &exe,
            WORKER_FLAG,
            MAGIC,
            slot,
            &pool.disk.slot(slot),
            &spec,
            move |_, cmd, reply| {
                if armed.load(Ordering::Acquire) && !done.load(Ordering::Acquire) {
                    let (delivery, changed) = fault.change(cmd, reply, sphere);
                    done.store(changed, Ordering::Release);
                    return delivery;
                }
                Delivery::Reply(reply)
            },
        )?;
        pool.slots[slot as usize] = Some(peer);
        pool.rollback()?;
        active.store(true, Ordering::Release);
        let result = fault.operation(&mut pool);
        assert!(
            fired.load(Ordering::Acquire),
            "{fault:?} missed its native command"
        );
        if matches!(fault, Fault::LostStep) {
            result?;
        } else {
            assert!(result.is_err(), "{fault:?} replaced the last valid barrier");
            assert_eq!(
                worker::encode(pool.observation())?,
                worker::encode(&observed)?,
                "{fault:?}"
            );
            assert_eq!(
                std::fs::read(directory.join("barrier.gzmultisphere"))?,
                before,
                "{fault:?}"
            );
            fault.operation(&mut pool)?;
        }
        fault.operation(&mut reference)?;
        assert_eq!(
            worker::encode(pool.observation())?,
            worker::encode(reference.observation())?,
            "{fault:?}"
        );
        assert_eq!(pool.image(), reference.image());
        assert_eq!(pool.pair_image(), reference.pair_image());
        drop(pool);
        relay.join().expect("paired sphere relay panicked")?;
        let mut resumed = MultiSpherePool::resume(&exe, &directory)?;
        resumed.advance()?;
        reference.advance()?;
        assert_eq!(
            worker::encode(resumed.observation())?,
            worker::encode(reference.observation())?,
            "{fault:?}"
        );
    }
    Ok(())
}

fn detached_rotating_balls_keep_their_course_across_restart(exe: &Path) -> Result<()> {
    let temp = tempfile::tempdir()?;
    let mut spec = approaching_pair();
    spec.spheres[0].position = [-120., 150., -2.];
    spec.spheres[0].velocity = [800., -600., 0.];
    spec.spheres[1].position = [1e9, 200., -2.];
    spec.spheres[1].velocity = [-0.03125, 0.125, 0.75];
    for sphere in &mut spec.spheres {
        sphere.angular_velocity = [0.5, -0.1, 2.];
    }
    let mut pool = MultiSpherePool::create(exe, temp.path(), 4, spec)?;
    for tick in 0..8 {
        if tick == 4 {
            let before = *pool.observation();
            drop(pool);
            pool = MultiSpherePool::resume(exe, temp.path())?;
            assert!(pool.observation().same_bits(&before));
        }
        pool.advance()?;
        assert!(pool.owners()[0] != pool.owners()[1] && pool.owners()[1] != pool.owners()[2]);
        let after = &pool.observation().spheres;
        // Native caps the 1000 m/s launch at 400 m/s. The other ball covers
        // less than a millimeter per tick near the billion-meter coordinate.
        assert!((after[0].velocity[0] - 320.).abs() < 1e-10);
        assert!((after[0].velocity[1] + 240.).abs() < 1e-10);
        for (i, sphere) in after.iter().enumerate() {
            for axis in 0..3 {
                let expected = spec.spheres[i].position[axis]
                    + sphere.velocity[axis] * 0.001 * f64::from(tick + 1);
                let tolerance = 32. * f64::EPSILON * expected.abs().max(1.);
                assert!((sphere.position[axis] - expected).abs() <= tolerance);
            }
        }
    }
    Ok(())
}

fn paused_torque_keeps_the_loaded_contact(exe: &Path) -> Result<()> {
    let original = include_bytes!("../fixtures/pair-warm-v1-tick-1292.gzmultisphere");
    let root = tempfile::tempdir()?;
    let control_dir = root.path().join("direct");
    std::fs::create_dir(&control_dir)?;
    let archive = "barrier.gzmultisphere";
    std::fs::write(control_dir.join(archive), original)?;
    let mut control = MultiSpherePool::resume(exe, &control_dir)?;
    let spec = *control.spec();
    let joint = spec.hinge.joint_id;
    let prior = control.cut.hinge.clone();
    assert!(prior.sample.sphere_reaction.normal_impulse > 0.39);
    assert!(prior.sample.sphere_reaction.warmstart_normal_impulse > 0.12);
    let originally_pending = control.pending_joint_effort().unwrap();
    let torque = -originally_pending;
    control.queue_effort(joint, torque)?;
    let accepted = std::fs::read(control_dir.join(archive))?;
    assert_eq!(control.pending_joint_effort(), Some(0.));
    control.advance()?;
    let next = std::fs::read(control_dir.join(archive))?;
    control.queue_effort(joint, 0.)?;
    let neighboring_graph = control.cut.hinge.image.clone();

    type Mutation = fn(&mut HingePart, &[u8], &[u8]);
    let cases: &[(&str, Mutation)] = &[
        ("stale command", |h, old, _| h.image = old.to_vec()),
        ("different solver tick", |h, _, next| {
            h.image = next.to_vec()
        }),
        ("different native payload", |h, _, _| {
            use sha2::{Digest, Sha256};
            *h.image.last_mut().unwrap() ^= 1;
            let digest = Sha256::digest(&h.image[40..]);
            h.image[8..40].copy_from_slice(&digest);
        }),
        ("truncated command", |h, _, _| h.image.truncate(45)),
        ("foreign graph profile", |h, _, _| h.image[7] ^= 1),
        ("incorrect native checksum", |h, _, _| h.image[8] ^= 1),
        ("changed warm impulse", |h, _, _| {
            h.sample.sphere_reaction.warmstart_normal_impulse += 0.001
        }),
        ("changed friction impulse", |h, _, _| {
            h.sample.sphere_reaction.tangent_impulse[2] += 0.001
        }),
        ("changed inactive contact", |h, _, _| {
            h.sample.reactions[0][0].normal[0] = -0.0
        }),
        ("changed angular speed", |h, _, _| h.sample.qdot += 0.001),
        ("changed sphere position", |h, _, _| {
            h.sample.spheres[1].position[2] -= 0.001
        }),
        ("changed sphere membership", |h, _, _| h.sample.mask ^= 1),
    ];
    for &(fault, mutate) in cases {
        let dir = root.path().join(fault);
        std::fs::create_dir(&dir)?;
        std::fs::write(dir.join(archive), original)?;
        let mut subject = MultiSpherePool::resume(exe, &dir)?;
        let slot = subject.owners()[0];
        subject.slots[slot as usize].take();
        let active = Arc::new(AtomicBool::new(true));
        let armed = Arc::clone(&active);
        let stale = prior.image.clone();
        let other = neighboring_graph.clone();
        let (peer, relay) = stdio_relay::launch(
            exe,
            WORKER_FLAG,
            MAGIC,
            slot,
            &subject.disk.slot(slot),
            &spec,
            move |_, cmd, reply| {
                if let (Command::Torque(_), Reply::Hinge(h)) = (cmd, &reply)
                    && armed.swap(false, Ordering::AcqRel)
                {
                    let mut h = (*h).clone();
                    mutate(&mut h, &stale, &other);
                    return Delivery::Reply(Reply::Hinge(h));
                }
                Delivery::Reply(reply)
            },
        )?;
        subject.slots[slot as usize] = Some(peer);
        subject.rollback()?;
        assert!(
            subject.queue_effort(joint, torque).is_err(),
            "published {fault}"
        );
        assert!(!active.load(Ordering::Acquire));
        assert_eq!(std::fs::read(dir.join(archive))?, original.as_slice());
        assert_eq!(subject.pending_joint_effort(), Some(originally_pending));
        subject.queue_effort(joint, torque)?;
        assert_eq!(std::fs::read(dir.join(archive))?, accepted);
        drop(subject);
        relay.join().expect("paused torque relay panicked")?;
        let mut resumed = MultiSpherePool::resume(exe, &dir)?;
        resumed.replace_worker(slot)?;
        resumed.advance()?;
        assert_eq!(std::fs::read(dir.join(archive))?, next, "{fault}");
    }
    Ok(())
}

/// The atomic controller-crash campaign supplies real cuts on opposite sides of
/// a warm impact. One cut is about to merge the pair, the other to separate it.
pub(in crate::multi_sphere) fn handoff_retains_pending_torque(
    exe: &Path,
    seed: &[u8],
    drive: f64,
) -> Result<()> {
    let root = tempfile::tempdir()?;
    let archive = "barrier.gzmultisphere";
    let open = |name: &str| -> Result<(PathBuf, MultiSpherePool)> {
        let dir = root.path().join(name);
        std::fs::create_dir(&dir)?;
        std::fs::write(dir.join(archive), seed)?;
        Ok((dir.clone(), MultiSpherePool::resume(exe, &dir)?))
    };
    let (control_path, mut control) = open("control")?;
    let spec = *control.spec();
    let joint = spec.hinge.joint_id;
    let tick = control.observation().hinge.tick;
    let was_pair = control.pair_image().is_some();
    assert_eq!(control.pending_joint_effort(), Some(drive));
    control.advance_with_effort(joint, drive)?;
    assert_ne!(was_pair, control.pair_image().is_some());
    let next = std::fs::read(control_path.join(archive))?;
    let direct_speed = control.observation().hinge.qdot;
    control.advance()?;
    let following = std::fs::read(control_path.join(archive))?;
    for fault in ["wrong role", "unrequested torque"] {
        let (dir, mut subject) = open(fault)?;
        let slot = subject.owners()[0];
        subject.slots[slot as usize].take();
        let fired = Arc::new(AtomicBool::new(false));
        let used = Arc::clone(&fired);
        let worker = exe.to_path_buf();
        let proof_lease = dir.join("matched-hinge.lease");
        let (relay_peer, relay) = stdio_relay::launch(
            exe,
            WORKER_FLAG,
            MAGIC,
            slot,
            &subject.disk.slot(slot),
            &spec,
            move |_, cmd, mut reply| {
                let h = match (&cmd, &mut reply, was_pair) {
                    (Command::MergePair(_), Reply::Hinge(h), true) => h.as_mut(),
                    (Command::SplitPair, Reply::SplitPair(parts), false) => &mut parts.0,
                    _ => return Delivery::Reply(reply),
                };
                if used.swap(true, Ordering::AcqRel) {
                    return Delivery::Reply(reply);
                }
                if fault == "wrong role" {
                    return Delivery::Reply(Reply::Sphere(h.sample.spheres[0]));
                }
                // A genuine peer makes a perfectly restorable graph. Only its
                // pending torque disagrees with the controller's durable command.
                let mut peer =
                    Peer::new_profile(&worker, slot, &proof_lease, &spec, WORKER_FLAG, MAGIC)
                        .unwrap();
                let _: Reply = peer
                    .call_typed(tick, Command::Install(Seed::Hinge(Some(h.image.clone()))))
                    .unwrap();
                let Reply::Hinge(altered) = peer.call_typed(tick, Command::Torque(0.25)).unwrap()
                else {
                    panic!("missing native hinge response");
                };
                *h = *altered;
                Delivery::Reply(reply)
            },
        )?;
        subject.slots[slot as usize] = Some(relay_peer);
        subject.rollback()?;
        let result = subject.advance_with_effort(joint, drive);
        assert!(fired.load(Ordering::Acquire));
        assert!(
            result.is_err(),
            "published {fault} during handoff at {tick}; angular speed error {} rad/s",
            (subject.observation().hinge.qdot - direct_speed).abs(),
        );
        assert_eq!(std::fs::read(dir.join(archive))?, seed);
        subject.advance_with_effort(joint, drive)?;
        assert_eq!(std::fs::read(dir.join(archive))?, next);
        drop(subject);
        relay.join().expect("ownership handoff relay panicked")?;
        let mut recovered = MultiSpherePool::resume(exe, &dir)?;
        recovered.advance()?;
        assert_eq!(std::fs::read(dir.join(archive))?, following);
    }
    Ok(())
}

fn a_lost_hinge_reply_must_not_hide_a_bad_pair_contact(exe: &Path) -> Result<()> {
    let spec = approaching_pair();
    let root = tempfile::tempdir()?;
    let dir = root.path().join("faulted");
    let mut pool = MultiSpherePool::create(exe, &dir, 4, spec)?;
    let mut control = MultiSpherePool::create(exe, &root.path().join("control"), 4, spec)?;
    pool.advance()?;
    control.advance()?;
    assert!(pool.pair_image().is_some());
    let before = std::fs::read(dir.join("barrier.gzmultisphere"))?;
    let mut relays = Vec::new();
    let armed = Arc::new(AtomicBool::new(false));
    for (index, slot) in pool.owners()[..2].to_vec().into_iter().enumerate() {
        let fault = if index == 0 {
            Fault::LostStep
        } else {
            Fault::PairKick
        };
        let armed = Arc::clone(&armed);
        let mut fired = false;
        let sphere = pool.observation().spheres[0];
        pool.slots[slot as usize].take();
        let (peer, relay) = stdio_relay::launch(
            exe,
            WORKER_FLAG,
            MAGIC,
            slot,
            &pool.disk.slot(slot),
            &spec,
            move |_, cmd, reply| {
                if armed.load(Ordering::Acquire) && !fired {
                    let (next, changed) = fault.change(cmd, reply, sphere);
                    fired = changed;
                    return next;
                }
                Delivery::Reply(reply)
            },
        )?;
        relays.push(relay);
        pool.slots[slot as usize] = Some(peer);
    }
    pool.rollback()?;
    armed.store(true, Ordering::Release);
    let failure = pool
        .advance()
        .expect_err("connection loss hid an impossible contact velocity");
    assert!(failure.to_string().contains("contact impulse"), "{failure}");
    assert_eq!(std::fs::read(dir.join("barrier.gzmultisphere"))?, before);
    assert!(pool.observation().same_bits(control.observation()));
    pool.advance()?;
    control.advance()?;
    assert!(pool.observation().same_bits(control.observation()));
    assert_eq!(pool.pair_image(), control.pair_image());
    drop(pool);
    for relay in relays {
        relay.join().expect("native relay panicked")?;
    }
    Ok(())
}
