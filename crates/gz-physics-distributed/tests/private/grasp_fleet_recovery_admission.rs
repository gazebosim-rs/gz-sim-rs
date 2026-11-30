// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use std::{error::Error, fs};

pub(in crate::floating_tree::placement::fleet) fn held_grasps_and_owner_generations(
    worker: &Path,
    held: &[u8],
) -> std::result::Result<(), Box<dyn Error>> {
    let reference = tempfile::tempdir()?;
    let trial = tempfile::tempdir()?;
    let accepted = reference.path().join(FILE);
    let path = trial.path().join(FILE);
    fs::write(&accepted, held)?;
    let mut direct = GraspFleetPool::resume(worker, reference.path())?;
    let robot = direct.spec().assemblies[0].payload.tree.model_id;
    direct.transfer(robot, 2)?;

    for reset in [false, true] {
        if reset {
            direct.reset()?;
        }
        let intact = fs::read(&accepted)?;
        let spec = direct.spec().clone();
        let (first, second) = (
            spec.assemblies[0].payload.tree.joints[0].joint_id,
            spec.assemblies[1].payload.tree.joints[0].joint_id,
        );
        type Change = fn(&mut FleetCut);
        let corruptions: &[(&str, Change)] = &[
            ("missing most recent lease", |c| c.generation += 1),
            ("future member lease", |c| c.leases[0] = c.generation + 1),
            ("missing member lease", |c| {
                c.leases.pop();
            }),
            ("missing member owner", |c| {
                c.owners.pop();
            }),
            ("missing native member", |c| {
                c.groups.pop();
            }),
            ("unknown worker", |c| c.owners[1] = c.width),
            ("future epoch", |c| c.epoch = c.generation + 1),
            ("wrong member clock", |c| c.groups[0].state.tick += 1),
            ("foreign member graph", |c| c.groups.swap(0, 1)),
            ("held pose disagrees with native graph", |c| {
                c.groups[1].state.links[0].position[0] += 0.001
            }),
            ("held torque disagrees with native graph", |c| {
                c.groups[1].state.joints[0].pending_effort = Some(0.25)
            }),
        ];
        for &(reason, alter) in corruptions.iter().chain(reset.then_some(&(
            "lease survived epoch reset",
            (|c: &mut FleetCut| c.leases[1] = c.epoch - 1) as Change,
        ))) {
            let mut broken = direct.cut.clone();
            alter(&mut broken);
            let body = disk_codec().serialize(&(&spec, &broken))?;
            let before = [&ARCHIVE[..], &Sha256::digest(&body), &body].concat();
            fs::write(&path, &before)?;
            assert!(
                GraspFleetPool::resume(worker, trial.path()).is_err(),
                "accepted {reason}"
            );
            assert_eq!(fs::read(&path)?, before, "{reason}");
        }
        fs::write(&path, &intact)?;
        let mut recovered = GraspFleetPool::resume(worker, trial.path())?;
        assert_eq!(recovered.owners(), direct.owners());
        for _ in 0..8 {
            let e = [(first, 0.015625), (second, -0.03125)];
            recovered.advance_with_inputs(&e, &[])?;
            direct.advance_with_inputs(&e, &[])?;
            assert_eq!(fs::read(&path)?, fs::read(&accepted)?);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn packed_and_separate_fleets_reject_incomplete_batches_and_stale_paused_controls()
-> std::result::Result<(), Box<dyn Error>> {
    use crate::moving::worker::stdio_relay::{self, Delivery};
    use std::sync::atomic::{AtomicBool, Ordering};
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        include_str!("../../../../examples/distributed_grasp_fleet.sdf"),
        "fleet.sdf",
        "default",
    )?;
    let spec = GraspFleetSpec {
        assemblies: serde_json::from_value(serde_json::to_value(rows)?)?,
    };
    for placement in [GraspFleetPlacement::Packed, GraspFleetPlacement::RoundRobin] {
        let a = tempfile::tempdir()?;
        let b = tempfile::tempdir()?;
        let mut pool = GraspFleetPool::create(&exe, a.path(), 3, spec.clone(), placement)?;
        let mut control = GraspFleetPool::create(&exe, b.path(), 3, spec.clone(), placement)?;
        for p in [&mut pool, &mut control] {
            p.advance()?;
        }
        for (member, grasp) in spec.assemblies.iter().enumerate() {
            let slot = pool.cut.owners[member];
            let joint = grasp.payload.tree.joints[0].joint_id;
            let model = grasp.payload.tree.model_id;
            let motor = Some(JointVelocityMotor {
                target_velocity: 0.5,
                max_force: 1.5,
            });
            for fault in [
                "torque",
                "motor",
                "wrong member",
                "command kind",
                "clock",
                "partial batch",
                "bad page list",
                "step kind",
                "step clock",
                "fence",
            ] {
                let prior = pool.cut.groups[member].clone();
                let fired = Arc::new(AtomicBool::new(false));
                let hit = Arc::clone(&fired);
                pool.peers[slot as usize].take();
                let (peer, relay) = stdio_relay::launch(
                    &exe,
                    pool.lane.flag(),
                    pool.lane.wire(),
                    slot,
                    &pool.ledger.slot(slot),
                    &pool.spec,
                    move |_, job: &Job, mut answer: Answer| {
                        let Job::Batch(jobs) = job else {
                            return Delivery::Reply(answer);
                        };
                        let Answer::Inline(rows) = &mut answer else {
                            return Delivery::Reply(answer);
                        };
                        if let Some((idx, (_, cmd))) = jobs
                            .iter()
                            .enumerate()
                            .find(|(_, (id, _))| usize::from(*id) == member)
                        {
                            match (fault, &cmd.op, &mut rows[idx].1) {
                                ("torque", Op::Queue(..), reply)
                                | ("motor", Op::Motor(..), reply) => {
                                    *reply = Reply::State(Piece::Coupled(prior.clone()))
                                }
                                ("wrong member", Op::Queue(..), _) => {
                                    rows[idx].0 = 1 - member as u8
                                }
                                ("command kind", Op::Queue(..), reply)
                                | ("step kind", Op::Step { .. }, reply) => *reply = Reply::Ack,
                                ("clock", Op::Queue(..), Reply::State(Piece::Coupled(s))) => {
                                    s.state.tick += 1
                                }
                                ("partial batch", Op::Step { .. }, _) => {
                                    rows.remove(idx);
                                }
                                ("bad page list", Op::Step { .. }, _) => {
                                    answer = Answer::Paged(vec![7])
                                }
                                ("step clock", Op::Step { .. }, Reply::Advanced(t, ..)) => *t += 1,
                                ("fence", Op::Fence(_), reply) => *reply = Reply::Detached(None),
                                _ => return Delivery::Reply(answer),
                            }
                            hit.store(true, Ordering::Release);
                        }
                        Delivery::Reply(answer)
                    },
                )?;
                pool.peers[slot as usize] = Some(peer);
                for i in 0..pool.cut.owners.len() {
                    if pool.cut.owners[i] == slot {
                        pool.restore_member(i)?;
                    }
                }
                let before = fs::read(a.path().join(FILE))?;
                let result = match fault {
                    "partial batch" | "bad page list" | "step kind" | "step clock" => {
                        pool.advance()
                    }
                    "motor" => pool.set_velocity_motor(joint, motor),
                    "fence" => pool.transfer(model, 2),
                    _ => pool.queue_effort(joint, 0.0625),
                };
                assert!(fired.load(Ordering::Acquire), "did not exercise {fault}");
                assert!(result.is_err(), "published {fault}");
                assert_eq!(fs::read(a.path().join(FILE))?, before);
                relay.join().expect("fleet relay panicked")?;
            }
            for p in [&mut pool, &mut control] {
                p.queue_effort(joint, 0.0625)?;
                p.set_velocity_motor(joint, motor)?;
            }
        }
        drop(pool);
        let mut pool = GraspFleetPool::resume(&exe, a.path())?;
        pool.advance()?;
        control.advance()?;
        assert_eq!(
            fs::read(a.path().join(FILE))?,
            fs::read(b.path().join(FILE))?
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn a_displaced_swept_box_cannot_hide_two_approaching_payloads()
-> std::result::Result<(), Box<dyn Error>> {
    use crate::moving::worker::stdio_relay::{self, Delivery};
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        include_str!("../../../../examples/distributed_grasp_fleet.sdf"),
        "fleet.sdf",
        "default",
    )?;
    let mut spec = GraspFleetSpec {
        assemblies: serde_json::from_value(serde_json::to_value(rows)?)?,
    };
    for (i, grasp) in spec.assemblies.iter_mut().enumerate() {
        let sign = if i == 0 { -1. } else { 1. };
        grasp.payload.payload.position = [2., sign * 0.6, 0.58];
        grasp.payload.payload.velocity = [0., -sign * 50., 0.];
    }
    let dir = tempfile::tempdir()?;
    let reference = tempfile::tempdir()?;
    let path = dir.path().join(FILE);
    let mut fleet = GraspFleetPool::create(
        &exe,
        dir.path(),
        2,
        spec.clone(),
        GraspFleetPlacement::RoundRobin,
    )?;
    let mut native = CoupledGraspFleetPool::create(&exe, reference.path(), 2, spec.clone())?;
    let joint = spec.assemblies[0].payload.tree.joints[0].joint_id;
    fleet.queue_effort(joint, 0.001)?;
    native.queue_effort(joint, 0.001)?;
    let protected = loop {
        assert!(fleet.tick() < 24);
        let prior = fs::read(&path)?;
        let outcome = fleet.advance();
        if matches!(
            outcome,
            Err(ArticulationError::PossibleCrossAssemblyContact { .. })
        ) {
            break prior;
        }
        outcome?;
        native.advance()?;
    };
    for omit_skin in [false, true] {
        let source = fleet.cut.owners[0];
        drop(fleet.peers[source as usize].take());
        let (peer, relay) = stdio_relay::launch(
            &exe,
            fleet.lane.flag(),
            fleet.lane.wire(),
            source,
            &fleet.ledger.slot(source),
            &fleet.spec,
            move |_, _: &Job, mut reply: Answer| {
                if let Answer::Inline(rows) = &mut reply {
                    for (_, row) in rows {
                        if let Reply::Advanced(_, _, bounds) = row {
                            let b = bounds.part.as_mut().unwrap();
                            if omit_skin {
                                // Keep the sphere, travel and both endpoints inside the
                                // reported envelope, but omit part of Rapier's leaf skin.
                                b.lo[1] += 0.079;
                                b.hi[1] -= 0.079;
                            } else {
                                b.lo[0] += 10.;
                                b.hi[0] += 10.;
                            }
                        }
                    }
                }
                Delivery::Reply(reply)
            },
        )?;
        fleet.peers[source as usize] = Some(peer);
        fleet.restore_member(0)?;
        assert!(
            fleet.advance().is_err(),
            "separate owners advanced through the disputed bounds"
        );
        assert_eq!(fs::read(&path)?, protected);
        drop(fleet.peers[source as usize].take());
        relay.join().expect("collision relay panicked")?;
    }
    drop(fleet);
    let mut fleet = GraspFleetPool::resume(&exe, dir.path())?;
    assert!(matches!(
        fleet.advance(),
        Err(ArticulationError::PossibleCrossAssemblyContact { .. })
    ));
    for _ in 0..20 {
        native.advance()?;
        if native
            .cross_reactions()
            .iter()
            .any(|r| r.reaction.active && r.reaction.normal_impulse > 0.)
        {
            return Ok(());
        }
    }
    panic!("the continuous two-gripper solver saw no payload impact");
}
