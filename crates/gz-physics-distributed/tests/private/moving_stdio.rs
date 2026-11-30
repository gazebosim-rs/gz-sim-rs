// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::stdio_relay::Delivery;
use super::*;
use std::sync::{
    Arc,
    atomic::{AtomicBool, AtomicU8, Ordering},
};

#[derive(Clone, Copy, Debug)]
enum Fault {
    HandoffFence,
    MissingInstallation,
    ChangedPose,
    ChangedImage,
    LostInstallation,
    MissingStep,
    WrongRole,
    LostStep,
    BadRollbackFence,
    FailedRollbackInstall,
}

impl Fault {
    fn handoff(self) -> bool {
        matches!(
            self,
            Self::HandoffFence
                | Self::MissingInstallation
                | Self::ChangedPose
                | Self::ChangedImage
                | Self::LostInstallation
        )
    }
    fn operation(self, pool: &mut MovingPool) -> Result<()> {
        if self.handoff() {
            pool.transfer(1)
        } else {
            pool.advance_with_effort_at(
                pool.epoch(),
                pool.observation().hinge.tick,
                pool.spec().hinge.joint_id,
                0.125,
            )
        }
    }
    fn intercept(self, nth: u8, command: &Op, reply: Answer) -> (Delivery<Answer>, bool) {
        if nth == 0 {
            match (self, command, reply) {
                (Self::HandoffFence, Op::Fence, Answer::Empty) => {
                    (Delivery::Reply(Answer::Detached(None)), true)
                }
                (Self::LostInstallation, Op::Install(_), Answer::State(_))
                | (Self::LostStep, Op::Step, Answer::State(_)) => (Delivery::Close, true),
                (Self::MissingInstallation, Op::Install(_), Answer::State(_))
                | (
                    Self::MissingStep | Self::BadRollbackFence | Self::FailedRollbackInstall,
                    Op::Step,
                    Answer::State(_),
                ) => (Delivery::Reply(Answer::Empty), true),
                (Self::WrongRole, Op::Step, Answer::State(part)) => {
                    let Part::Joined(_, _, sphere, _) = *part else {
                        panic!("expected loaded hinge")
                    };
                    (
                        Delivery::Reply(Answer::State(Box::new(Part::Sphere(sphere)))),
                        true,
                    )
                }
                (
                    action @ (Self::ChangedPose | Self::ChangedImage),
                    Op::Install(_),
                    Answer::State(mut part),
                ) => {
                    let Part::Joined(Motion::Warm(image), _, sphere, _) = part.as_mut() else {
                        panic!("expected warm native handoff")
                    };
                    if matches!(action, Self::ChangedPose) {
                        sphere.position[0] += 0.01
                    } else {
                        *image.last_mut().unwrap() ^= 1
                    }
                    (Delivery::Reply(Answer::State(part)), true)
                }
                (_, _, reply) => (Delivery::Reply(reply), false),
            }
        } else {
            match (self, nth, command, reply) {
                (Self::BadRollbackFence, 1, Op::Fence, Answer::Empty)
                | (Self::FailedRollbackInstall, 1, Op::Install(_), Answer::State(_)) => {
                    (Delivery::Reply(Answer::Detached(None)), true)
                }
                (_, _, _, reply) => (Delivery::Reply(reply), false),
            }
        }
    }
}

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to a real native child"]
fn moving_impact_survives_delayed_handoff_receipts_and_a_failed_rollback() -> Result<()> {
    let exe = PathBuf::from(std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified worker"));
    let root = tempfile::tempdir()?;
    let spec = super::super::crash_tests::spec();
    let base = root.path().join("base");
    let mut seed = MovingPool::create(&exe, &base, 2, spec)?;
    let under_load = |p: &MovingPool| {
        p.observation()
            .reactions
            .iter()
            .any(|r| r.normal_impulse > 0. && r.warmstart_normal_impulse > 0.)
    };
    for _ in 0..600 {
        seed.advance()?;
        if under_load(&seed) {
            break;
        }
    }
    assert!(under_load(&seed), "moving sphere did not load the hinge");
    seed.queue_effort(spec.hinge.joint_id, -0.25)?;
    assert_eq!(seed.owners(), [0, 0]);
    let before = std::fs::read(base.join("barrier.gzmoving"))?;
    drop(seed);
    for fault in [
        Fault::HandoffFence,
        Fault::MissingInstallation,
        Fault::ChangedPose,
        Fault::ChangedImage,
        Fault::LostInstallation,
        Fault::MissingStep,
        Fault::WrongRole,
        Fault::LostStep,
        Fault::BadRollbackFence,
        Fault::FailedRollbackInstall,
    ] {
        let a = tempfile::tempdir_in(root.path())?;
        let b = tempfile::tempdir_in(root.path())?;
        for d in [&a, &b] {
            std::fs::write(d.path().join("barrier.gzmoving"), &before)?;
        }
        let mut pool = MovingPool::resume(&exe, a.path())?;
        let mut reference = MovingPool::resume(&exe, b.path())?;
        let source = *pool.observation();
        let target = u8::from(fault.handoff() && !matches!(fault, Fault::HandoffFence));
        pool.slots[target as usize].take();
        let armed = Arc::new(AtomicBool::new(false));
        let count = Arc::new(AtomicU8::new(0));
        let (active, hits) = (Arc::clone(&armed), Arc::clone(&count));
        let (peer, relay) = stdio_relay::launch(
            &exe,
            "--managed-moving-v1",
            MAGIC,
            target,
            &pool.disk.slot(target),
            &spec,
            move |_, op, answer| {
                if !active.load(Ordering::Acquire) {
                    return Delivery::Reply(answer);
                }
                let n = hits.load(Ordering::Acquire);
                let (delivery, changed) = fault.intercept(n, op, answer);
                if changed {
                    hits.fetch_add(1, Ordering::Release);
                }
                delivery
            },
        )?;
        pool.slots[target as usize] = Some(peer);
        pool.rollback()?;
        let before_pid = pool.worker_pid(target);
        armed.store(true, Ordering::Release);
        let result = fault.operation(&mut pool);
        if matches!(fault, Fault::LostStep | Fault::LostInstallation) {
            result?;
        } else {
            assert!(result.is_err(), "{fault:?}");
            assert_eq!(*pool.observation(), source);
            assert_eq!(std::fs::read(a.path().join("barrier.gzmoving"))?, before);
            if matches!(fault, Fault::FailedRollbackInstall) {
                assert!(pool.advance().is_err());
                drop(pool);
                pool = MovingPool::resume(&exe, a.path())?;
            }
            if matches!(fault, Fault::BadRollbackFence) {
                assert_ne!(
                    pool.worker_pid(target),
                    before_pid,
                    "unconfirmed owner survived rollback"
                );
            }
            fault.operation(&mut pool)?;
        }
        let expected = if matches!(
            fault,
            Fault::BadRollbackFence | Fault::FailedRollbackInstall
        ) {
            2
        } else {
            1
        };
        assert_eq!(count.load(Ordering::Acquire), expected, "{fault:?}");
        fault.operation(&mut reference)?;
        assert_eq!(pool.observation(), reference.observation(), "{fault:?}");
        assert_eq!(pool.image(), reference.image());
        drop(pool);
        relay.join().expect("moving relay panicked")?;
        let mut resumed = MovingPool::resume(&exe, a.path())?;
        resumed.advance()?;
        reference.advance()?;
        assert_eq!(resumed.observation(), reference.observation(), "{fault:?}");
    }
    Ok(())
}
