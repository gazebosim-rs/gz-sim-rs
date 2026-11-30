// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use std::{error::Error, fs};

pub(in crate::floating_tree::cluster) fn partial_inputs_at_a_loaded_contact(
    worker: &Path,
    held: &[u8],
) -> std::result::Result<(), Box<dyn Error>> {
    let reference = tempfile::tempdir()?;
    let trial = tempfile::tempdir()?;
    let accepted = reference.path().join(FILE);
    let path = trial.path().join(FILE);
    fs::write(&accepted, held)?;
    let mut direct = CoupledGraspFleetPool::resume(worker, reference.path())?;
    reject_mismatched_contacts(worker, trial.path(), &direct)?;
    worker_control_at_impact(worker, held, false)?;
    let tick = direct.tick();
    let owner = direct.owner();
    let generation = direct.generation();
    let joint = direct.spec().assemblies[0].payload.tree.joints[0].joint_id;
    let part = direct.spec().assemblies[1].payload.payload.id;
    let force = [0.5, -0.125, 0.25];
    direct.advance()?;
    let expected = fs::read(&accepted)?;
    for (efforts, forces) in [
        (vec![(joint, 0.25); 15], vec![]),
        (vec![], vec![(part, force); 3]),
        (vec![(joint, 0.25), (u64::MAX, -0.5)], vec![]),
        (vec![(joint, 0.25), (joint, -0.5)], vec![]),
        (vec![(joint, 0.25)], vec![(u64::MAX, force)]),
        (vec![(joint, 0.25)], vec![(part, [f64::NAN, 0., 0.])]),
        (vec![], vec![(part, force), (part, force)]),
        (vec![], vec![(part, force), (u64::MAX, force)]),
    ] {
        fs::write(&path, held)?;
        let mut p = CoupledGraspFleetPool::resume(worker, trial.path())?;
        let pid = p.worker_pid(owner);
        assert!(
            p.call(owner, tick, generation, Op::Step { efforts, forces })
                .is_err()
        );
        assert_eq!(p.tick(), tick);
        assert_eq!(fs::read(&path)?, held);
        // The same process must be able to consume the original pending inputs.
        p.advance()?;
        assert_eq!(pid, p.worker_pid(owner));
        assert_eq!(
            fs::read(&path)?,
            expected,
            "rejected native command changed the next contact"
        );
    }
    let mut recovered = CoupledGraspFleetPool::resume(worker, trial.path())?;
    let dest = (owner + 1) % direct.width();
    recovered.transfer(dest)?;
    direct.transfer(dest)?;
    recovered.replace_worker(dest)?;
    for _ in 0..8 {
        recovered.advance_with_inputs(&[(joint, -0.03125)], &[(part, force)])?;
        direct.advance_with_inputs(&[(joint, -0.03125)], &[(part, force)])?;
        assert_eq!(fs::read(&path)?, fs::read(&accepted)?);
    }
    // A finite new torque may still overflow an existing finite command.
    // Cancel the large queued value before either physical solve.
    let other = recovered.spec().assemblies[1].payload.tree.joints[0].joint_id;
    recovered.queue_effort(other, f64::MAX)?;
    direct.queue_effort(other, f64::MAX)?;
    assert!(
        recovered
            .call(
                dest,
                recovered.tick(),
                recovered.generation(),
                Op::Step {
                    efforts: vec![(joint, 0.25), (other, f64::MAX)],
                    forces: vec![],
                }
            )
            .is_err()
    );
    for pool in [&mut recovered, &mut direct] {
        pool.queue_effort(other, -f64::MAX)?;
        pool.advance()?;
    }
    assert_eq!(fs::read(&path)?, fs::read(&accepted)?);
    Ok(())
}

fn reject_mismatched_contacts(
    worker: &Path,
    directory: &Path,
    direct: &CoupledGraspFleetPool,
) -> std::result::Result<(), Box<dyn Error>> {
    let path = directory.join(FILE);
    type Change = fn(&mut Cut);
    let changes: &[(&str, Change)] = &[
        ("different owners for coupled rigid bodies", |c| {
            c.owners[1] = (c.owners[0] + 1) % c.width
        }),
        ("inconsistent member clock", |c| {
            c.snapshot.members[0].tree.tick += 1
        }),
        ("missing native warm pressure", |c| c.snapshot.image = None),
        ("foreign native format", |c| {
            c.snapshot.image.as_mut().unwrap()[0] ^= 1
        }),
        ("damaged native graph", |c| {
            c.snapshot.image.as_mut().unwrap()[40] ^= 1
        }),
        ("swapped members", |c| c.snapshot.members.swap(0, 1)),
        ("wrong payload", |c| {
            c.snapshot.members[0].part.body.id = u64::MAX
        }),
        ("different joint order", |c| {
            c.snapshot.members[1].tree.joints.swap(0, 1)
        }),
        ("missing contact pair", |c| {
            c.snapshot.pairs.pop();
        }),
        ("wrong contact pair", |c| {
            c.snapshot.pairs[0].first_body = u64::MAX
        }),
        ("negative warm pressure", |c| {
            c.snapshot.pairs[0].reaction.warmstart_normal_impulse = -1.
        }),
        ("different held torque", |c| {
            c.snapshot.members[0].tree.joints[0].pending_effort = Some(0.125)
        }),
        ("different joint velocity", |c| {
            c.snapshot.members[1].tree.joints[0].qdot += 0.000125
        }),
        ("different workpiece motion", |c| {
            c.snapshot.members[0].part.body.angular_velocity[0] += 0.001
        }),
        ("different shear for the loaded pair", |c| {
            let pair = c
                .snapshot
                .pairs
                .iter_mut()
                .find(|r| r.reaction.warmstart_normal_impulse > 0.)
                .unwrap();
            pair.reaction.tangent_impulse[0] += 0.125;
        }),
    ];
    for &(reason, alter) in changes {
        let mut cut = direct.cut.clone();
        alter(&mut cut);
        let data = codec(FILE_LIMIT).serialize(&(&direct.spec, cut))?;
        let bytes = [&direct.version.archive()[..], &Sha256::digest(&data), &data].concat();
        fs::write(&path, &bytes)?;
        assert!(
            CoupledGraspFleetPool::resume(worker, directory).is_err(),
            "accepted {reason}"
        );
        assert_eq!(fs::read(&path)?, bytes, "{reason}");
    }
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn one_gripper_command_cannot_rewind_the_motor_or_move_its_neighbor()
-> std::result::Result<(), Box<dyn Error>> {
    use crate::moving::worker::stdio_relay::{self, Delivery};
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        include_str!("../../../../examples/distributed_grasp_fleet.sdf"),
        "fleet.sdf",
        "default",
    )?;
    let spec = GraspFleetSpec {
        assemblies: serde_json::from_value(serde_json::to_value(rows)?)?,
    };
    let a = tempfile::tempdir()?;
    let b = tempfile::tempdir()?;
    let mut pool = CoupledGraspFleetPool::create(&exe, a.path(), 2, spec.clone())?;
    let mut direct = CoupledGraspFleetPool::create(&exe, b.path(), 2, spec)?;
    for target in 0..2 {
        let joint = pool.spec().assemblies[target].payload.tree.joints[0].joint_id;
        let motor = Some(JointVelocityMotor {
            target_velocity: 0.375,
            max_force: 0.75,
        });
        for fault in [
            "old effort",
            "old motor",
            "neighbor",
            "motion",
            "contact",
            "clock",
            "wrong kind",
        ] {
            let slot = pool.owner();
            pool.slots[slot as usize].take();
            let prior = pool.cut.snapshot.clone();
            let (peer, relay) = stdio_relay::launch(
                &exe,
                pool.version.flag(),
                pool.version.wire(),
                slot,
                &pool.ledger.slot(slot),
                &pool.spec,
                move |_, r: &Req, answer: Answer| {
                    if !matches!(r.op, Op::Queue(..) | Op::Motor(..)) {
                        return Delivery::Reply(answer);
                    }
                    let bytes = match answer {
                        Answer::Inline(b) => b,
                        _ => panic!("expected inline cold actuator snapshot"),
                    };
                    let mut next: ClusterSnapshot = codec(SNAP_LIMIT).deserialize(&bytes).unwrap();
                    match fault {
                        "old effort" | "old motor" => next = prior.clone(),
                        "neighbor" => next.members[1 - target].tree.links[0].velocity[0] += 0.125,
                        "motion" => next.members[target].tree.links[0].position[1] += 0.01,
                        "contact" => next.members[target].part.body.velocity[2] -= 0.0625,
                        "clock" => next.tick += 1,
                        "wrong kind" => return Delivery::Reply(Answer::Ack),
                        _ => unreachable!(),
                    }
                    Delivery::Reply(Answer::Inline(codec(SNAP_LIMIT).serialize(&next).unwrap()))
                },
            )?;
            pool.slots[slot as usize] = Some(peer);
            let cut = pool.cut.clone();
            pool.install(&cut)?;
            let before = fs::read(a.path().join(FILE))?;
            let result = if fault == "old motor" {
                pool.set_velocity_motor(joint, motor)
            } else {
                pool.queue_effort(joint, 0.03125)
            };
            assert!(result.is_err(), "published {fault}");
            assert_eq!(fs::read(a.path().join(FILE))?, before);
            relay.join().expect("cluster reply relay panicked")?;
        }
        for p in [&mut pool, &mut direct] {
            p.queue_effort(joint, 0.03125)?;
            p.set_velocity_motor(joint, motor)?;
        }
    }
    drop(pool);
    let mut resumed = CoupledGraspFleetPool::resume(&exe, a.path())?;
    resumed.advance()?;
    direct.advance()?;
    assert_eq!(
        fs::read(a.path().join(FILE))?,
        fs::read(b.path().join(FILE))?
    );
    Ok(())
}

/// A real solver can be correctly authenticated yet carry controls from a
/// later paused command. Its next graph must still respect the accepted motor.
pub(in crate::floating_tree::cluster) fn worker_control_at_impact(
    worker: &Path,
    held: &[u8],
    pages: bool,
) -> std::result::Result<(), Box<dyn Error>> {
    use crate::moving::worker::stdio_relay::{self, Delivery};
    let a = tempfile::tempdir()?;
    let b = tempfile::tempdir()?;
    for dir in [&a, &b] {
        fs::write(dir.path().join(FILE), held)?;
    }
    let mut pool = CoupledGraspFleetPool::resume(worker, a.path())?;
    let mut control = CoupledGraspFleetPool::resume(worker, b.path())?;
    let slot = pool.owner();
    let joint = pool.spec().assemblies[1].payload.tree.joints[0].joint_id;
    let motor = JointVelocityMotor {
        target_velocity: 0.3125,
        max_force: 0.75,
    };
    assert_ne!(pool.velocity_motor(joint), Some(motor));
    let receipt = pool.call(
        slot,
        pool.tick(),
        pool.generation(),
        Op::Motor(joint, Some(motor.into())),
    )?;
    assert_eq!(matches!(receipt, Answer::Paged { .. }), pages);
    let prior = pool.tick();
    let wrong = pool.advance().expect_err("published an uncommanded motor");
    assert!(
        wrong
            .to_string()
            .contains("changed a persistent motor or retained a one-shot effort"),
        "{wrong}"
    );
    assert_eq!(pool.tick(), prior);
    assert_eq!(fs::read(a.path().join(FILE))?, held);
    if !pages {
        // A second real solver advances normally, then queues next-tick effort.
        // Replay its complete native snapshot as the preceding step response.
        let donor = tempfile::tempdir()?;
        fs::write(donor.path().join(FILE), held)?;
        let mut later = CoupledGraspFleetPool::resume(worker, donor.path())?;
        later.advance()?;
        later.queue_effort(joint, 0.25)?;
        let bytes = CoupledGraspFleetPool::encoded(&later.cut.snapshot)?;
        assert!(bytes.len() <= crate::paged_native::PAGE);
        pool.slots[usize::from(slot)].take();
        let (peer, relay) = stdio_relay::launch(
            worker,
            pool.version.flag(),
            pool.version.wire(),
            slot,
            &pool.ledger.slot(slot),
            &pool.spec,
            move |_, req: &Req, answer: Answer| {
                if matches!(req.op, Op::Step { .. }) {
                    assert!(matches!(answer, Answer::Inline(_)));
                    Delivery::Reply(Answer::Inline(bytes.clone()))
                } else {
                    Delivery::Reply(answer)
                }
            },
        )?;
        pool.slots[usize::from(slot)] = Some(peer);
        let cut = pool.cut.clone();
        pool.install(&cut)?;
        let wrong = pool
            .advance()
            .expect_err("published a future pending effort");
        assert!(
            wrong
                .to_string()
                .contains("changed a persistent motor or retained a one-shot effort"),
            "{wrong}"
        );
        assert_eq!(fs::read(a.path().join(FILE))?, held);
        relay.join().expect("paused torque relay panicked")?;
    } else {
        // The child has solved the interval and delivered its first native graph page.
        // Reopening must give the same answer even if immediate replacement is impossible.
        let deployment = tempfile::tempdir()?;
        let executable = deployment.path().join("physics_worker");
        let parked = deployment.path().join("parked_worker");
        fs::copy(worker, &executable)?;
        drop(pool);
        pool = CoupledGraspFleetPool::resume(&executable, a.path())?;
        for outage in [false, true] {
            pool.queue_effort(joint, 0.03125)?;
            control.queue_effort(joint, 0.03125)?;
            let before = fs::read(a.path().join(FILE))?;
            pool.slots[usize::from(slot)].take();
            let fired = Arc::new(std::sync::atomic::AtomicBool::new(false));
            let seen = Arc::clone(&fired);
            let deployed = executable.clone();
            let offline = parked.clone();
            let (peer, relay) = stdio_relay::launch(
                &executable,
                pool.version.flag(),
                pool.version.wire(),
                slot,
                &pool.ledger.slot(slot),
                &pool.spec,
                move |_, req: &Req, answer: Answer| {
                    if matches!(req.op, Op::Fetch { offset, .. } if offset as usize == crate::paged_native::PAGE)
                    {
                        assert!(matches!(answer, Answer::Page(_)));
                        seen.store(true, std::sync::atomic::Ordering::SeqCst);
                        if outage {
                            fs::rename(&deployed, &offline)
                                .expect("withdraw private worker deployment");
                        }
                        Delivery::Close
                    } else {
                        Delivery::Reply(answer)
                    }
                },
            )?;
            pool.slots[usize::from(slot)] = Some(peer);
            let cut = pool.cut.clone();
            pool.install(&cut)?;
            let result = pool.advance();
            if outage {
                assert!(
                    matches!(result, Err(ArticulationError::Io(ref e)) if e.kind() == std::io::ErrorKind::NotFound)
                );
                assert!(
                    pool.check_interval(control.epoch(), control.tick())
                        .is_err()
                );
                assert_eq!(fs::read(a.path().join(FILE))?, before);
                drop(pool);
                fs::rename(&parked, &executable)?;
                pool = CoupledGraspFleetPool::resume(&executable, a.path())?;
                assert_eq!(pool.pending_joint_effort(joint), Some(0.03125));
                pool.advance()?;
            } else {
                result?;
            }
            control.advance()?;
            assert_eq!(pool.pending_joint_effort(joint), None);
            assert_eq!(pool.cross_reactions(), control.cross_reactions());
            relay.join().expect("cluster page relay panicked")?;
            assert!(fired.load(std::sync::atomic::Ordering::SeqCst));
            assert_eq!(
                fs::read(a.path().join(FILE))?,
                fs::read(b.path().join(FILE))?
            );
        }
    }
    for _ in 0..4 {
        pool.advance()?;
        control.advance()?;
        assert_eq!(pool.cross_reactions(), control.cross_reactions());
        assert_eq!(
            fs::read(a.path().join(FILE))?,
            fs::read(b.path().join(FILE))?
        );
    }
    Ok(())
}
