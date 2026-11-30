// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use gz_physics::posture::{PostureMode, PostureSetpoint};
use std::{error::Error, fs};

type Test = std::result::Result<(), Box<dyn Error>>;

fn envelope<T: Serialize>(magic: &[u8; 8], value: &T) -> Vec<u8> {
    let body = codec(FILE_LIMIT).serialize(value).unwrap();
    [magic.as_slice(), &Sha256::digest(&body), &body].concat()
}

#[test]
#[ignore = "uses the qualified loaded humanoid and its physical worker"]
fn archived_feedback_must_match_the_command_that_drove_the_loaded_robot() -> Test {
    let worker = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let reference = tempfile::tempdir()?;
    let session = tempfile::tempdir()?;
    let reference_file = reference.path().join(FILE);
    let file = session.path().join(FILE);
    fs::copy(std::env::var("GZ_ROBOT_LOADED_CUT")?, &reference_file)?;
    let mut control = GroundedRobotPool::resume(&worker, reference.path())?;
    assert!(
        control
            .ground_reactions()
            .iter()
            .any(|r| r.normal_impulse > 0.)
    );
    let mut program = super::super::crash_tests::batch_program()?;
    program.intervals.truncate(3);
    let axis = program.law.axes[0];
    for (i, frame) in program.intervals.iter_mut().enumerate() {
        frame.targets.mode = [
            PostureMode::Balance,
            PostureMode::Posture,
            PostureMode::Passive,
        ][i];
        frame.targets.axes = vec![PostureSetpoint {
            joint_id: axis.joint_id,
            target_rad: axis.reference_rad,
            feedforward_nm: 0.125,
            direct_effort_nm: Some(if i == 0 {
                0.25
            } else {
                -2. * axis.max_effort_nm
            }),
        }];
    }
    let start = control.tick();
    let record = control
        .advance_posture_batch_at(control.epoch(), start, &program)?
        .clone();
    assert_eq!(record.receipt.intervals[0].torques[0].effort_nm, 0.25);
    assert_eq!(
        record.receipt.intervals[1].torques[0].effort_nm,
        -axis.max_effort_nm
    );
    assert!(record.receipt.intervals[2].torques.is_empty());
    let accepted = fs::read(&reference_file)?;
    let (spec, cut, _): (GroundedRobotSpec, Cut, RobotPostureRecord) =
        codec(FILE_LIMIT).deserialize(&accepted[40..])?;
    for (reason, alter) in [
        (
            "explicit torque",
            (|r| r.receipt.intervals[0].torques[0].effort_nm = 0.125)
                as fn(&mut RobotPostureRecord),
        ),
        ("saturated torque", |r| {
            r.receipt.intervals[1].torques[0].effort_nm *= 0.5
        }),
        ("target angle", |r| {
            r.receipt.intervals[0].torques[0].target_rad += 0.000001
        }),
        ("passive sample", |r| {
            r.receipt.intervals[2].center_of_mass = Some(([0.; 3], [0.; 3]))
        }),
        ("epoch", |r| r.epoch += 1),
        ("end tick", |r| r.receipt.end -= 1),
        ("input digest", |r| r.receipt.input_digest[0] ^= 1),
    ] {
        let mut different = record.clone();
        alter(&mut different);
        let bytes = envelope(&CONTROL_ARCHIVE, &(&spec, &cut, different));
        fs::write(&file, &bytes)?;
        assert!(
            GroundedRobotPool::resume(&worker, session.path()).is_err(),
            "accepted different {reason}"
        );
        assert_eq!(fs::read(&file)?, bytes);
    }
    fs::write(&file, &accepted)?;
    let mut recovered = GroundedRobotPool::resume(&worker, session.path())?;
    assert_eq!(recovered.last_posture_batch(), Some(&record));
    for _ in 0..4 {
        recovered.advance()?;
        control.advance()?;
        assert_eq!(fs::read(&file)?, fs::read(&reference_file)?);
    }
    Ok(())
}

#[test]
#[ignore = "runs the loaded humanoid through both full-page and packed physical workers"]
fn rejected_actuator_loads_preserve_the_pending_torque_and_floor_for_the_next_solve() -> Test {
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let source = fs::read(std::env::var("GZ_ROBOT_LOADED_CUT")?)?;
    let first = tempfile::tempdir()?;
    let second = tempfile::tempdir()?;
    let file = first.path().join(FILE);
    let other = second.path().join(FILE);
    fs::write(&file, &source)?;
    fs::write(&other, source)?;
    let mut p =
        GroundedRobotPool::resume_with_encoding(&exe, first.path(), RobotGraphEncoding::FullPages)?;
    let mut control =
        GroundedRobotPool::resume_with_encoding(&exe, second.path(), RobotGraphEncoding::Packed)?;
    assert_eq!(p.encoding(), RobotGraphEncoding::FullPages);
    assert_eq!(control.encoding(), RobotGraphEncoding::Packed);
    let tick = p.tick();
    let epoch = p.epoch();
    let joint = p.spec().joints[0].joint_id;
    let link = p.spec().links[0].id;
    p.queue_effort(joint, f64::MAX)?;
    let held = fs::read(&file)?;
    assert!(
        p.advance_posture_batch_at(epoch, tick, &super::super::crash_tests::batch_program()?)
            .is_err()
    );
    for (id, effort) in [
        (u64::MAX, 1.),
        (joint, f64::MAX),
        (joint, f64::INFINITY),
        (joint, f64::NAN),
    ] {
        assert!(p.queue_effort(id, effort).is_err());
    }
    for (efforts, forces) in [
        (vec![(joint, 0.); p.spec().joints.len() + 1], vec![]),
        (vec![], vec![(link, [0.; 3]); p.spec().links.len() + 1]),
        (vec![(joint, 0.), (joint, 0.)], vec![]),
        (vec![(joint, f64::MAX)], vec![]),
        (vec![], vec![(link, [0.; 3]), (link, [0.; 3])]),
        (vec![], vec![(u64::MAX, [0.; 3])]),
        (vec![], vec![(link, [0., 0., f64::NAN])]),
    ] {
        assert!(
            p.advance_with_inputs_at(epoch, tick, &efforts, &forces)
                .is_err()
        );
    }
    assert_eq!(fs::read(&file)?, held);
    drop(p);
    let mut p =
        GroundedRobotPool::resume_with_encoding(&exe, first.path(), RobotGraphEncoding::FullPages)?;
    assert_eq!(
        p.observation()
            .joints
            .iter()
            .find(|j| j.joint_id == joint)
            .unwrap()
            .pending_effort,
        Some(f64::MAX)
    );
    p.queue_effort(joint, -f64::MAX)?;
    control.queue_effort(joint, 0.)?;
    assert_eq!(fs::read(&file)?, fs::read(&other)?);
    for dt in 0..8 {
        let efforts = [(joint, 0.25)];
        let forces = [(link, [0., 0.125, 0.])];
        p.advance_with_inputs_at(epoch, tick + dt, &efforts, &forces)?;
        control.advance_with_inputs_at(epoch, tick + dt, &efforts, &forces)?;
        assert_eq!(p.ground_patches(), control.ground_patches());
        assert_eq!(fs::read(&file)?, fs::read(&other)?);
    }
    Ok(())
}

#[test]
#[ignore = "requires GZ_FLOATING_TREE_TEST_WORKER pointing to the native worker"]
fn an_interrupted_standing_robot_keeps_its_floor_contacts_and_actuator_receipt() -> Test {
    use crate::moving::worker::stdio_relay::{self, Delivery};
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let held = lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grounded-feedback/standing-batch16.gzgroundedrobot.lz4"
    ))?;
    let mut program = super::super::crash_tests::batch_program()?;
    program.intervals.truncate(2);
    for (flag, wire, encoding) in [
        (FLAG, WIRE, RobotGraphEncoding::FullPages),
        (PACKED_FLAG, PACKED_WIRE, RobotGraphEncoding::Packed),
        (CONTROL_FLAG, CONTROL_WIRE, RobotGraphEncoding::Auto),
    ] {
        let d = tempfile::tempdir()?;
        let c = tempfile::tempdir()?;
        let path = d.path().join(FILE);
        fs::write(&path, &held)?;
        fs::write(c.path().join(FILE), &held)?;
        let mut pool = GroundedRobotPool::resume_with_encoding(&exe, d.path(), encoding)?;
        let mut control = GroundedRobotPool::resume(&exe, c.path())?;
        let owner = pool.owner();
        let joint = pool.spec().joints[0].joint_id;
        assert!(
            pool.ground_reactions()
                .iter()
                .any(|r| r.normal_impulse > 0.)
        );
        assert!(!pool.ground_patches().is_empty());
        for fault in [
            "stale input",
            "reaction",
            "witness",
            "clock",
            "page",
            "wrong kind",
            "fence",
            "feedback",
            "feedback bytes",
        ] {
            if !pool.packed && matches!(fault, "stale input" | "reaction" | "witness" | "clock") {
                continue;
            }
            if pool.packed && fault == "page" {
                continue;
            }
            if flag != CONTROL_FLAG && fault.starts_with("feedback") {
                continue;
            }
            // Replace only the owner. Authenticate all setup against the old
            // cut using the real historical wire version under examination.
            drop(pool.slots.remove(owner as usize));
            let hit = Arc::new(AtomicBool::new(false));
            let observed = Arc::clone(&hit);
            let prior = pool.cut.snapshot.clone();
            let (peer, relay) = stdio_relay::launch(
                &exe,
                flag,
                wire,
                owner,
                &pool.owned_ledger().slot(owner),
                &pool.spec,
                move |_, req: &Req, mut answer: Answer| {
                    match (fault, &req.op, &mut answer) {
                        ("stale input" | "reaction" | "witness" | "clock", Op::Queue(..), _) => {
                            let Answer::Packed(block) = answer else {
                                panic!("expected a packed standing graph")
                            };
                            let mut s: Snapshot = codec(SNAP_LIMIT)
                                .deserialize(&block.open(SNAP_LIMIT).unwrap())
                                .unwrap();
                            match fault {
                                "stale input" => s = prior.clone(),
                                "reaction" => {
                                    s.reactions
                                        .iter_mut()
                                        .find(|r| r.normal_impulse > 0.)
                                        .unwrap()
                                        .warmstart_normal_impulse += 0.125
                                }
                                "witness" => s.patches[0].points[0].solver_point[0] += 0.002,
                                "clock" => s.state.tick += 1,
                                _ => unreachable!(),
                            }
                            let bytes = codec(SNAP_LIMIT).serialize(&s).unwrap();
                            answer = Answer::Packed(
                                paged_native::PackedGraph::pack(
                                    &bytes,
                                    Sha256::digest(&bytes).into(),
                                )
                                .unwrap(),
                            );
                        }
                        ("page", Op::Fetch { offset: 0, .. }, Answer::Page(bytes)) => {
                            bytes[0] ^= 1;
                        }
                        ("wrong kind", Op::Queue(..), _) => answer = Answer::Ack,
                        ("fence", Op::Fence(_), _) | ("feedback", Op::ReadPosture(_), _) => {
                            answer = Answer::Inline(vec![])
                        }
                        ("feedback bytes", Op::ReadPosture(_), Answer::Posture(bytes)) => {
                            bytes.truncate(1)
                        }
                        _ => return Delivery::Reply(answer),
                    }
                    observed.store(true, Ordering::Release);
                    Delivery::Reply(answer)
                },
            )?;
            pool.slots.insert(owner as usize, peer);
            let snap = pool.cut.snapshot.clone();
            let g = pool.generation();
            let tick = pool.tick();
            let epoch = pool.epoch();
            let h = pool.stage(owner, g, &snap, false)?;
            pool.ack(owner, tick, g, Op::Activate(h))?;
            let before = fs::read(&path)?;
            let result = match fault {
                "feedback" | "feedback bytes" => pool
                    .advance_posture_batch_at(epoch, tick, &program)
                    .map(|_| ()),
                "fence" => pool
                    .release_to_local_at(epoch, tick, [3; 32], RobotLocalInputs::default())
                    .map(|_| ()),
                _ => pool.queue_effort(joint, -0.03125),
            };
            assert!(
                hit.load(Ordering::Acquire),
                "did not exercise {flag} {fault}"
            );
            if fault == "feedback bytes" {
                // A decode I/O error is retried against a fresh owner.
                result?;
                control.advance_posture_batch_at(epoch, tick, &program)?;
            } else {
                assert!(result.is_err(), "published {flag} {fault}");
                assert_eq!(fs::read(&path)?, before);
            }
            relay.join().expect("robot reply relay panicked")?;
        }
        for p in [&mut pool, &mut control] {
            p.queue_effort(joint, -0.03125)?;
        }
        // The destination has accepted the complete native image, but acknowledges
        // a different digest. The loaded feet and the queued motor input still
        // belong to the source until the handoff is retried.
        let destination = (owner + 1) % pool.width();
        drop(pool.slots.remove(destination as usize));
        let (peer, relay) = stdio_relay::launch(
            &exe,
            flag,
            wire,
            destination,
            &pool.owned_ledger().slot(destination),
            &pool.spec,
            |_, req: &Req, mut answer: Answer| {
                if let Answer::Staged(digest) = &mut answer {
                    assert!(matches!(req.op, Op::Finish | Op::StagePacked(_)));
                    digest[0] ^= 1;
                }
                Delivery::Reply(answer)
            },
        )?;
        pool.slots.insert(destination as usize, peer);
        let before = fs::read(&path)?;
        let clock = (pool.owner(), pool.generation(), pool.tick());
        assert!(matches!(
            pool.transfer(destination),
            Err(ArticulationError::Invalid(
                "native graph upload returned different digest"
            ))
        ));
        assert_eq!((pool.owner(), pool.generation(), pool.tick()), clock);
        assert_eq!(fs::read(&path)?, before);
        relay.join().expect("robot handoff relay panicked")?;
        drop(pool);
        let mut reopened = GroundedRobotPool::resume(&exe, d.path())?;
        for p in [&mut reopened, &mut control] {
            p.transfer(destination)?;
            p.advance()?;
        }
        assert_eq!(fs::read(&path)?, fs::read(c.path().join(FILE))?);
        assert_eq!(reopened.ground_patches(), control.ground_patches());
    }
    Ok(())
}
