// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::stdio_relay::{self, Delivery};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

type Test<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;

fn fixture() -> Test<GraspTreeSpec> {
    let xml = include_str!("../../../../examples/distributed_grasp_fleet.sdf");
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        xml,
        "grasp.sdf",
        "default",
    )?;
    Ok(serde_json::from_value(serde_json::to_value(&rows[0])?)?)
}

#[derive(Clone, Copy, Debug)]
enum Fault {
    StaleTorque,
    StaleMotor,
    CommandKind,
    JointTick,
    StepKind,
    StepTick,
    DetachedKind,
    StagedState,
    FenceKind,
    ActivateKind,
    LostStep,
}
impl Fault {
    fn transfer(self) -> bool {
        matches!(
            self,
            Self::StagedState | Self::FenceKind | Self::ActivateKind
        )
    }
    fn apply(self, p: &mut SplitGraspPool, joint: u64) -> Result<()> {
        match self {
            Self::StaleTorque | Self::CommandKind | Self::JointTick => {
                p.queue_effort(joint, -0.03125)
            }
            Self::StaleMotor => p.set_velocity_motor(
                joint,
                Some(JointVelocityMotor {
                    target_velocity: 0.8,
                    max_force: 2.5,
                }),
            ),
            x if x.transfer() => p.transfer(2),
            _ => p.advance_with_payload_force(&[(joint, 0.001)], [0.01, -0.02, 0.02]),
        }
    }
}

fn relay_one(exe: &Path, p: &mut SplitGraspPool, slot: u8, fault: Fault, joint: u64) -> Test {
    let state = p
        .cut
        .mode
        .pieces(p.owners())
        .into_iter()
        .find_map(|(s, piece)| (s == slot).then_some(piece));
    let stale = state.clone();
    let armed = Arc::new(AtomicBool::new(false));
    let active = Arc::clone(&armed);
    let fired = Arc::new(AtomicBool::new(false));
    let hit = Arc::clone(&fired);
    p.slots[slot as usize].take();
    let (peer, relay) = stdio_relay::launch(
        exe,
        FLAG,
        WIRE,
        slot,
        &p.ledger.slot(slot),
        &p.spec,
        move |_, r: &Request, mut answer: Reply| {
            if active.load(Ordering::Acquire) {
                match (fault, &r.op, &mut answer) {
                    (Fault::StaleTorque, Op::Queue(..), _)
                    | (Fault::StaleMotor, Op::Motor(..), _) => {
                        answer = Reply::State(stale.clone().unwrap())
                    }
                    (Fault::CommandKind, Op::Queue(..), _)
                    | (Fault::StepKind, Op::Step { .. }, _)
                    | (Fault::DetachedKind, Op::Detach, _) => answer = Reply::Ack,
                    (
                        Fault::JointTick,
                        Op::Queue(..),
                        Reply::State(Piece::Coupled(s) | Piece::Tree(s)),
                    ) => s.state.tick += 1,
                    (Fault::StepTick, Op::Step { .. }, Reply::Advanced(t, ..)) => *t += 1,
                    (
                        Fault::StagedState,
                        Op::Stage(_),
                        Reply::State(Piece::Coupled(s) | Piece::Tree(s)),
                    ) => s.state.links[0].position[0] += 0.1,
                    (Fault::FenceKind, Op::Fence(_), _)
                    | (Fault::ActivateKind, Op::Activate(_), _) => answer = Reply::Detached(None),
                    (Fault::LostStep, Op::Step { .. }, _) => {
                        hit.store(true, Ordering::Release);
                        return Delivery::Close;
                    }
                    _ => return Delivery::Reply(answer),
                }
                hit.store(true, Ordering::Release);
            }
            Delivery::Reply(answer)
        },
    )?;
    p.slots[slot as usize] = Some(peer);
    if let Some(piece) = state {
        let digest = piece.digest();
        p.state_call(
            slot,
            p.tick(),
            p.generation(),
            Op::Stage(Seed::Install(piece)),
        )?;
        p.ack(slot, p.tick(), p.generation(), Op::Activate(digest))?;
    }
    let archive = p.ledger.archive_path(FILE);
    let before = std::fs::read(&archive)?;
    armed.store(true, Ordering::Release);
    let result = fault.apply(p, joint);
    assert!(
        fired.load(Ordering::Acquire),
        "{fault:?} was not exercised on worker {slot}"
    );
    if matches!(fault, Fault::LostStep) {
        result?;
    } else {
        assert!(result.is_err(), "published {fault:?}");
        assert_eq!(std::fs::read(archive)?, before, "{fault:?}");
    }
    relay.join().expect("native reply relay panicked")?;
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn loaded_and_separated_grasps_reject_incorrect_native_receipts_and_replay_exactly() -> Test {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    for split in [false, true] {
        let mut spec = fixture()?;
        if split {
            spec.payload.payload.position[0] += 2.;
        }
        let policy = if split {
            GraspPlacement::Adaptive { release_dwell: 1 }
        } else {
            GraspPlacement::KeepTogether
        };
        let joint = spec.payload.tree.joints[0].joint_id;
        let a = tempfile::tempdir()?;
        let b = tempfile::tempdir()?;
        let mut test = SplitGraspPool::create(&exe, a.path(), 3, spec.clone(), policy)?;
        let mut control = SplitGraspPool::create(&exe, b.path(), 3, spec, policy)?;
        for p in [&mut test, &mut control] {
            p.queue_effort(joint, 0.0625)?;
            p.advance()?;
            p.queue_effort(joint, -0.015625)?;
            assert_eq!(p.cut.mode.joined(), !split);
        }
        let owner = test.owners()[0];
        let setting = JointVelocityMotor {
            target_velocity: 0.3125,
            max_force: 0.75,
        };
        test.call(
            owner,
            test.tick(),
            test.generation(),
            Op::Motor(joint, Some(setting.into())),
        )?;
        let err = test
            .advance()
            .expect_err("accepted changed motor from split gripper worker");
        assert!(err.to_string().contains("persistent motor"), "{err}");
        assert_eq!(encode(&test.cut)?, encode(&control.cut)?);
        for (slot, fault) in [
            (owner, Fault::CommandKind),
            (owner, Fault::JointTick),
            (owner, Fault::StaleTorque),
            (owner, Fault::StaleMotor),
            (owner, Fault::StepKind),
            (owner, Fault::StepTick),
            (2, Fault::StagedState),
            (owner, Fault::FenceKind),
            (2, Fault::ActivateKind),
        ] {
            relay_one(&exe, &mut test, slot, fault, joint)?;
        }
        if split {
            let part = test.owners()[1];
            for fault in [Fault::StepKind, Fault::StepTick] {
                relay_one(&exe, &mut test, part, fault, joint)?;
            }
        }
        for fault in [Fault::StaleTorque, Fault::StaleMotor] {
            fault.apply(&mut control, joint)?;
            fault.apply(&mut test, joint)?;
        }
        let slot = test.owners()[1];
        relay_one(&exe, &mut test, slot, Fault::LostStep, joint)?;
        Fault::LostStep.apply(&mut control, joint)?;
        assert_eq!(encode(&test.cut)?, encode(&control.cut)?);
        drop(test);
        let mut resumed = SplitGraspPool::resume(&exe, a.path())?;
        resumed.advance()?;
        control.advance()?;
        assert_eq!(encode(&resumed.cut)?, encode(&control.cut)?);
    }
    let mut spec = fixture()?;
    spec.payload.payload.position[0] += 2.;
    let joint = spec.payload.tree.joints[0].joint_id;
    let d = tempfile::tempdir()?;
    let mut p = SplitGraspPool::create(
        &exe,
        d.path(),
        2,
        spec,
        GraspPlacement::Adaptive { release_dwell: 1 },
    )?;
    relay_one(&exe, &mut p, 0, Fault::DetachedKind, joint)?;
    p.advance()?;
    assert!(!p.cut.mode.joined());
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn stale_boxes_on_separate_owners_replay_the_interval_in_the_combined_solver() -> Test {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    for role in [0, 1] {
        let mut spec = fixture()?;
        spec.payload.payload.position[0] += 2.;
        spec.payload.payload.velocity = [0.25, -0.125, 0.05];
        let joint = spec.payload.tree.joints[0].joint_id;
        let d = tempfile::tempdir()?;
        let oracle = tempfile::tempdir()?;
        let mut p = SplitGraspPool::create(
            &exe,
            d.path(),
            2,
            spec.clone(),
            GraspPlacement::Adaptive { release_dwell: 1 },
        )?;
        let mut control =
            SplitGraspPool::create(&exe, oracle.path(), 2, spec, GraspPlacement::KeepTogether)?;
        for pool in [&mut p, &mut control] {
            pool.advance()?;
            pool.queue_effort(joint, 0.025)?;
        }
        assert!(!p.cut.mode.joined());
        let owner = p.owners()[role];
        p.slots[owner as usize].take();
        let (peer, relay) = stdio_relay::launch(
            &exe,
            FLAG,
            WIRE,
            owner,
            &p.ledger.slot(owner),
            &p.spec,
            move |_, _: &Request, mut answer: Reply| {
                if let Reply::Advanced(_, _, bounds) = &mut answer {
                    for b in bounds.tree.iter_mut().chain(bounds.part.iter_mut()) {
                        b.lo[0] += 8.;
                        b.hi[0] += 8.;
                    }
                }
                Delivery::Reply(answer)
            },
        )?;
        p.slots[owner as usize] = Some(peer);
        let (_, piece) = p
            .cut
            .mode
            .pieces(p.owners())
            .into_iter()
            .find(|(slot, _)| *slot == owner)
            .unwrap();
        let digest = piece.digest();
        p.state_call(
            owner,
            p.tick(),
            p.generation(),
            Op::Stage(Seed::Install(piece)),
        )?;
        p.ack(owner, p.tick(), p.generation(), Op::Activate(digest))?;
        let force = [0.2, -0.1, 0.03];
        p.advance_with_payload_force(&[], force)?;
        control.advance_with_payload_force(&[], force)?;
        assert_eq!(p.stats().rejected_previews, 1);
        assert_eq!(p.stats().joins, 1);
        assert_eq!(p.observation(), control.observation());
        assert_eq!(p.payload_state(), control.payload_state());
        assert_eq!(p.payload_reactions(), control.payload_reactions());
        drop(p);
        relay.join().expect("split collision relay panicked")?;
        let mut p = SplitGraspPool::resume(&exe, d.path())?;
        p.advance()?;
        control.advance()?;
        assert_eq!(p.observation(), control.observation());
        assert_eq!(p.payload_state(), control.payload_state());
    }
    Ok(())
}
