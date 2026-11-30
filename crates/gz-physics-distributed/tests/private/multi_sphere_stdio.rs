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
    PairRole,
    PairIdentity,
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
        Fault::PairRole,
        Fault::PairIdentity,
        Fault::TransferFence,
        Fault::ResetFence,
        Fault::ColdReset,
    ] {
        let root = tempfile::tempdir()?;
        let directory = root.path().join("subject");
        let mut spec = approaching_pair();
        let paired = matches!(
            fault,
            Fault::PairRole | Fault::PairIdentity | Fault::MissingPairImage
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
        let slot = if matches!(fault, Fault::LooseRole | Fault::LooseIdentity) || paired {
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
