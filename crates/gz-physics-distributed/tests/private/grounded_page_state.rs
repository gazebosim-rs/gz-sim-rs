// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::paged_native::{PAGE, PagedWorld};

#[test]
#[ignore = "requires the real worker and the loaded 1050 ms humanoid checkpoint"]
fn an_interrupted_handoff_cannot_replace_the_loaded_source_or_replay_a_step()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let worker = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let dir = tempfile::tempdir()?;
    std::fs::copy(std::env::var("GZ_ROBOT_LOADED_CUT")?, dir.path().join(FILE))?;
    let ledger = GroundedRobotPool::ledger(dir.path(), false)?;
    let (spec, cut) = GroundedRobotPool::read(&ledger)?;
    let tick = cut.snapshot.state.tick;
    let generation = cut.generation + 1;
    assert!(
        cut.snapshot
            .reactions
            .iter()
            .any(|r| r.active && r.warmstart_normal_impulse > 0.)
    );
    let source = codec(SNAP_LIMIT).serialize(&cut.snapshot)?;
    assert!(source.len() > 2 * PAGE);
    let source_hash: [u8; 32] = Sha256::digest(&source).into();
    let mut reference = native::RobotWorld::new(&spec, tick, Some(&cut.snapshot))?;
    reference.advance(&[], &[])?;
    let expected_next = reference.capture_bytes(tick + 1)?;
    let mut peer = Peer::new_profile(&worker, 0, &ledger.slot(0), &spec, FLAG, WIRE)?;
    let mut call = |clock, generation, op| -> Result<Answer> {
        peer.call_typed(clock, Req { generation, op })
    };
    let start = || Op::Begin {
        len: source.len() as u32,
        digest: source_hash,
    };
    let first = || Op::Append {
        offset: 0,
        bytes: source[..PAGE].to_vec(),
    };
    let step = || Op::Step {
        efforts: Vec::new(),
        forces: Vec::new(),
    };

    // A controller lost after the first page can neither publish its prefix nor
    // activate the graph with the next owner's credentials.
    let packed =
        paged_native::PackedGraph::pack(&source, source_hash).expect("compressible loaded robot");
    assert!(call(tick, generation, Op::StagePacked(packed)).is_err());
    paged_native::acknowledge(call(tick, generation, start())?)?;
    paged_native::acknowledge(call(tick, generation, first())?)?;
    assert!(call(tick, generation, first()).is_err());
    assert!(call(tick, generation + 1, Op::Activate(source_hash)).is_err());
    assert!(call(tick, generation, Op::Finish).is_err());
    assert!(call(tick, generation, step()).is_err());

    let staged = paged_native::stage(
        source.clone(),
        SNAP_LIMIT,
        |op| {
            if matches!(&op, Op::Append { offset, .. } if *offset as usize == PAGE) {
                // A late Finish for an older owner or tick cannot discard this upload.
                assert!(call(tick, generation - 1, Op::Finish).is_err());
                assert!(call(tick - 1, generation, Op::Finish).is_err());
            }
            call(tick, generation, op)
        },
        || (),
    )?;
    assert_eq!(staged, source_hash);
    assert!(call(tick, generation, start()).is_err());
    assert!(call(tick + 1, generation, Op::Activate(staged)).is_err());
    paged_native::acknowledge(call(tick, generation, Op::Activate(staged))?)?;
    assert!(call(tick, generation, Op::Activate(staged)).is_err());
    assert!(call(tick, generation + 1, step()).is_err());
    assert!(call(tick, generation, Op::Private(Vec::new())).is_err());
    assert!(call(tick, generation, Op::FinishPrivate(Vec::new())).is_err());
    assert!(
        call(
            tick,
            generation,
            Op::PostureBatch {
                count: 1,
                program: Vec::new()
            }
        )
        .is_err()
    );

    let answer = call(tick, generation, step())?;
    let Answer::Paged { len, digest } = answer else {
        return Err("loaded robot did not produce a paged successor".into());
    };
    assert_eq!(len as usize, expected_next.len());
    assert_eq!(digest.as_slice(), Sha256::digest(&expected_next).as_slice());
    assert!(call(tick, generation, step()).is_err());
    assert!(call(tick + 1, generation, Op::Fetch { digest, offset: 1 }).is_err());
    let actual = paged_native::receive(
        Answer::Paged { len, digest },
        SNAP_LIMIT,
        |op| call(tick + 1, generation, op),
        || (),
    )?;
    assert_eq!(actual, expected_next);
    paged_native::acknowledge(call(tick + 1, generation, Op::Fence(digest))?)?;
    assert!(call(tick + 1, generation, step()).is_err());
    assert!(call(tick + 1, generation, start()).is_err());
    let new_generation = generation + 1;
    let restaged = paged_native::stage(
        actual,
        SNAP_LIMIT,
        |op| call(tick + 1, new_generation, op),
        || (),
    )?;
    paged_native::acknowledge(call(tick + 1, new_generation, Op::Activate(restaged))?)?;
    reference.advance(&[], &[])?;
    let answer = call(tick + 1, new_generation, step())?;
    let future = paged_native::receive(
        answer,
        SNAP_LIMIT,
        |op| call(tick + 2, new_generation, op),
        || (),
    )?;
    assert_eq!(future, reference.capture_bytes(tick + 2)?);

    // A new, packed-capable recipient can fall back to full pages after a damaged
    // compressed receipt. Late requests from the discarded attempt must leave
    // the prefix and the sender's immutable, load-bearing graph intact.
    let next_tick = tick + 2;
    let generation = new_generation + 1;
    let mut recipient =
        Peer::new_profile(&worker, 1, &ledger.slot(1), &spec, PACKED_FLAG, PACKED_WIRE)?;
    let mut submit = |tick, generation, op| -> Result<Answer> {
        recipient.call_typed(tick, Req { generation, op })
    };
    let digest: [u8; 32] = Sha256::digest(&future).into();
    let packed = || paged_native::PackedGraph::pack(&future, digest).unwrap();
    let corrupt = paged_native::PackedGraph::pack(&future, [0; 32]).unwrap();
    assert!(submit(next_tick, generation, Op::StagePacked(corrupt)).is_err());
    assert!(
        submit(
            next_tick,
            generation,
            Op::Begin {
                len: PAGE as u32,
                digest
            }
        )
        .is_err()
    );
    let staged = paged_native::stage(
        future.clone(),
        SNAP_LIMIT,
        |op| {
            if matches!(op, Op::Append {offset, ..} if offset as usize == PAGE) {
                assert!(
                    submit(
                        next_tick,
                        generation,
                        Op::Begin {
                            len: future.len() as u32,
                            digest
                        }
                    )
                    .is_err()
                );
                assert!(submit(next_tick, generation, Op::Stage(future[..PAGE].to_vec())).is_err());
                assert!(submit(next_tick, generation, Op::StagePacked(packed())).is_err());
                let delayed = || Op::Append {
                    offset: PAGE as u32,
                    bytes: future[PAGE..2 * PAGE].to_vec(),
                };
                assert!(submit(next_tick - 1, generation, delayed()).is_err());
                assert!(submit(next_tick, generation - 1, delayed()).is_err());
            }
            submit(next_tick, generation, op)
        },
        || (),
    )?;
    assert_eq!(staged, digest);
    assert!(submit(next_tick, generation, Op::StagePacked(packed())).is_err());
    paged_native::acknowledge(call(next_tick, new_generation, Op::Fence(staged))?)?;
    assert!(call(next_tick, new_generation, step()).is_err());
    paged_native::acknowledge(submit(next_tick, generation, Op::Activate(staged))?)?;
    assert!(submit(next_tick, generation, Op::Fetch { digest, offset: 0 }).is_err());
    let response = submit(next_tick, generation, step())?;
    assert!(matches!(&response, Answer::Packed(_)));
    let resumed = paged_native::receive_encoded(
        response,
        SNAP_LIMIT,
        true,
        |op| submit(next_tick + 1, generation, op),
        |_| (),
    )?;
    reference.advance(&[], &[])?;
    assert_eq!(resumed, reference.capture_bytes(next_tick + 1)?);
    assert!(
        reference
            .capture()?
            .reactions
            .iter()
            .any(|r| r.active && r.normal_impulse > 0.)
    );
    Ok(())
}

#[test]
#[ignore = "requires a loaded humanoid and the actual posture-capable worker"]
fn rejected_inputs_retain_the_last_completed_posture_readback_until_an_input_is_accepted()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let worker = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let dir = tempfile::tempdir()?;
    let file = dir.path().join(FILE);
    std::fs::copy(std::env::var("GZ_ROBOT_LOADED_CUT")?, &file)?;
    let mut p = GroundedRobotPool::resume(&worker, dir.path())?;
    let mut program = super::super::crash_tests::batch_program()?;
    program.intervals.truncate(2);
    let record = p
        .advance_posture_batch_at(p.epoch(), p.tick(), &program)?
        .clone();
    let published = std::fs::read(&file)?;
    let receipt = codec(posture::PROGRAM_LIMIT).serialize(&record.receipt)?;
    let hash = record.receipt.input_digest;
    let joint = p.spec().joints[0].joint_id;
    let body = p.spec().links[0].id;
    let owner = p.owner();
    let generation = p.generation();
    let tick = p.tick();
    for op in [
        Op::Queue(u64::MAX, 1.),
        Op::Queue(joint, f64::NAN),
        Op::Motor(joint, None),
        Op::Step {
            efforts: vec![(joint, 0.1), (joint, 0.1)],
            forces: vec![],
        },
        Op::Step {
            efforts: vec![],
            forces: vec![(u64::MAX, [1., 0., 0.])],
        },
        Op::Step {
            efforts: vec![],
            forces: vec![(body, [0., f64::NAN, 0.])],
        },
        Op::PostureBatch {
            count: 1,
            program: program.encode()?,
        },
        Op::ReadPosture([0; 32]),
        Op::Fence([0; 32]),
    ] {
        assert!(p.call(owner, tick, generation, op).is_err());
        let Answer::Posture(rows) = p.call(owner, tick, generation, Op::ReadPosture(hash))? else {
            return Err("the worker lost the completed batch proof".into());
        };
        assert_eq!(rows, receipt);
    }
    assert_eq!(std::fs::read(&file)?, published);

    let control = tempfile::tempdir()?;
    let reference_file = control.path().join(FILE);
    std::fs::write(&reference_file, published)?;
    let mut uninterrupted = GroundedRobotPool::resume(&worker, control.path())?;
    assert_eq!(uninterrupted.last_posture_batch(), Some(&record));
    p.queue_effort(joint, 0.125)?;
    uninterrupted.queue_effort(joint, 0.125)?;
    assert!(
        p.call(owner, tick, generation, Op::ReadPosture(hash))
            .is_err()
    );
    drop(p);
    let mut recovered = GroundedRobotPool::resume(&worker, dir.path())?;
    assert_eq!(recovered.last_posture_batch(), Some(&record));
    for _ in 0..8 {
        recovered.advance()?;
        uninterrupted.advance()?;
        assert_eq!(std::fs::read(&file)?, std::fs::read(&reference_file)?);
    }
    Ok(())
}

#[test]
#[ignore = "uses a real warm humanoid checkpoint to test the worker step-count boundary"]
fn a_full_worker_step_counter_rejects_the_solve_before_moving_the_loaded_robot()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let dir = tempfile::tempdir()?;
    std::fs::copy(std::env::var("GZ_ROBOT_LOADED_CUT")?, dir.path().join(FILE))?;
    let ledger = GroundedRobotPool::ledger(dir.path(), false)?;
    let (spec, cut) = GroundedRobotPool::read(&ledger)?;
    let generation = cut.generation;
    let joint = spec.joints[0].joint_id;
    for (tick, initial_steps, expected_error) in [
        (
            cut.snapshot.state.tick,
            u64::MAX,
            "native graph worker step count exhausted",
        ),
        (u64::MAX, 0, "native graph clock exhausted"),
    ] {
        let mut snapshot = cut.snapshot.clone();
        snapshot.state.tick = tick;
        let source = codec(SNAP_LIMIT).serialize(&snapshot)?;
        let mut reference = native::RobotWorld::new(&spec, tick, Some(&snapshot))?;
        let mut state = paged_native::State::<native::RobotWorld>::with_capabilities(true, true);
        let mut steps = initial_steps;
        let mut call = |tick, op| state.handle(&spec, (), tick, Req { generation, op }, &mut steps);
        let digest =
            paged_native::stage_encoded(source, SNAP_LIMIT, true, |op| call(tick, op), |_| {})?;
        paged_native::acknowledge(call(tick, Op::Activate(digest))?)?;
        let step = Op::Step {
            efforts: vec![(joint, 0.125)],
            forces: vec![],
        };
        assert!(
            matches!(call(tick, step), Err(ArticulationError::Invalid(reason)) if reason == expected_error)
        );
        reference.queue(joint, -0.0625)?;
        let after = call(tick, Op::Queue(joint, -0.0625))?;
        let actual =
            paged_native::receive_encoded(after, SNAP_LIMIT, true, |op| call(tick, op), |_| {})?;
        assert_eq!(actual, reference.capture_bytes(tick)?);
        paged_native::acknowledge(call(tick, Op::Fence(Sha256::digest(&actual).into()))?)?;
        assert_eq!(steps, initial_steps);
    }
    Ok(())
}
