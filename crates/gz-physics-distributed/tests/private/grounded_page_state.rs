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
    let generation = cut.generation;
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
    paged_native::acknowledge(call(tick, generation, start())?)?;
    paged_native::acknowledge(call(tick, generation, first())?)?;
    assert!(call(tick, generation, first()).is_err());
    assert!(call(tick, generation + 1, Op::Activate(source_hash)).is_err());
    assert!(call(tick, generation, Op::Finish).is_err());
    assert!(call(tick, generation, step()).is_err());

    let staged = paged_native::stage(
        source.clone(),
        SNAP_LIMIT,
        |op| call(tick, generation, op),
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
    Ok(())
}
