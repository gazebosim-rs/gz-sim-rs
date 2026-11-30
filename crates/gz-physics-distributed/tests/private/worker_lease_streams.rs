// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn displaced_lease_and_conflicting_receipts_require_reinstalling_the_committed_interval()
-> Result<()> {
    let exe = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let exe = Path::new(&exe);
    let dir = tempfile::tempdir()?;
    let lease = dir.path().join("slot");
    let spec = super::super::crash_tests::spec();
    let mut wrong_joint = spec;
    wrong_joint.hinge.axis = [0.; 3];
    let mut wrong_sphere = spec;
    wrong_sphere.sphere.mass = -1.;
    let spawn = |path: &Path, spec: &MovingSpec, magic| {
        Peer::new_profile(exe, 0, path, spec, "--managed-moving-v1", magic)
    };
    for (path, recipe, magic) in [
        (&lease, &wrong_joint, MAGIC),
        (&lease, &wrong_sphere, MAGIC),
        (&lease, &spec, *b"GZ2SWK02"),
        (&dir.path().join("missing/slot"), &spec, MAGIC),
    ] {
        assert!(spawn(path, recipe, magic).is_err());
    }
    let opened = OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(&lease)?;
    opened.try_lock().map_err(io::Error::other)?;
    assert!(spawn(&lease, &spec, MAGIC).is_err());
    drop(opened);

    for transport in [WorkerTransport::Pipe, WorkerTransport::LoopbackZenoh] {
        let mut peer = Peer::new(exe, 0, &lease, &spec, transport)?;
        let cold = Seed::Joined(Motion::Cold(Some(-0.25)));
        let mut reference = Resident::load(&spec, 0, &cold)?;
        let install = Op::Install(Box::new(cold));
        peer.call(0, install)?;
        reference.advance()?;
        let committed = reference.capture(&spec)?;
        let Answer::State(state) = peer.call(0, Op::Step)? else {
            panic!("expected first step receipt")
        };
        assert_eq!(encode(&*state)?, encode(&committed)?);
        // Losing the acknowledgement permits an exact replay, even though the tick
        // has advanced. A different command at that sequence cannot replace it.
        let original = Request {
            token: peer.token,
            seq: peer.seq,
            tick: 0,
            cmd: Op::Step,
        };
        let bytes = encode(&original)?;
        let receipt: Receipt<Answer> = codec()
            .deserialize(&peer.exchange(bytes.clone())?)
            .map_err(io::Error::other)?;
        assert_eq!(&receipt.digest[..], &Sha256::digest(&bytes)[..]);
        assert_eq!(receipt.steps, 1);
        let Ok(Answer::State(replay)) = receipt.answer else {
            panic!("lost a committed step")
        };
        assert_eq!(encode(&*replay)?, encode(&committed)?);
        let conflict = Request {
            cmd: Op::Torque(0.5),
            ..original
        };
        assert!(peer.exchange(encode(&conflict)?).is_err());
        drop(peer);
        let mut peer = Peer::new(exe, 0, &lease, &spec, transport)?;
        let Part::Joined(image, ..) = committed else {
            panic!("expected joined motion")
        };
        peer.call(1, Op::Install(Box::new(Seed::Joined(image))))?;
        reference.advance()?;
        let Answer::State(resumed) = peer.call(1, Op::Step)? else {
            panic!("expected resumed step")
        };
        assert_eq!(encode(&*resumed)?, encode(&reference.capture(&spec)?)?);
    }
    Ok(())
}
