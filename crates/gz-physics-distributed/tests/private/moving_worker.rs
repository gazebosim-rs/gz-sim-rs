// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn leased_worker_recovers_its_exact_attached_state_after_rejected_barriers() -> Result<()> {
    let exe = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let dir = tempfile::tempdir()?;
    let spec = super::super::crash_tests::spec();
    let mut peer = Peer::new(
        Path::new(&exe),
        0,
        &dir.path().join("moving.lease"),
        &spec,
        WorkerTransport::Pipe,
    )?;
    let cold = || Seed::Joined(Motion::Cold(Some(1.25)));
    let mut reference = Resident::load(&spec, 0, &cold())?;
    let install = |seed| Op::Install(Box::new(seed));

    // Staged parallel dispatch owns a single receipt until the caller collects it.
    let pending = peer.submit(0, install(cold()))?;
    assert!(peer.submit(0, Op::Step).is_err());
    let Answer::State(initial) = peer.collect(pending)? else {
        panic!("missing initial physical state");
    };
    assert_eq!(encode(&*initial)?, encode(&reference.capture(&spec)?)?);
    assert!(
        peer.call_before::<_, Answer>(0, Op::Step, Some(Instant::now()))
            .is_err()
    );
    assert_eq!(peer.steps, 0);

    // A duplicated installation or a misplaced step fences the private physics world.
    assert!(peer.call(0, install(cold())).is_err());
    assert!(peer.call(0, Op::Step).is_err());
    peer.call(0, install(cold()))?;
    assert!(peer.call(1, Op::Step).is_err());
    for wrong_seed in [Seed::Hinge(Motion::Cold(None)), cold()] {
        assert!(peer.call(1, install(wrong_seed)).is_err());
    }
    let origin = spec.initial_sphere();
    let mut other = origin;
    other.id = spec.hinge.links[0].id;
    assert!(peer.call(0, install(Seed::Sphere(other))).is_err());
    other = origin;
    other.position[1] += 0.01;
    assert!(peer.call(0, install(Seed::Sphere(other))).is_err());

    peer.call(0, install(cold()))?;
    peer.withhold = true;
    let Answer::State(first) = peer.call(0, Op::Step)? else {
        panic!("missing first attached step");
    };
    reference.advance()?;
    assert_eq!(peer.steps, 1);
    assert_eq!(encode(&*first)?, encode(&reference.capture(&spec)?)?);
    let Part::Joined(image, ..) = *first else {
        panic!("worker split the attached checkpoint");
    };
    assert!(peer.call(0, Op::Step).is_err());
    peer.call(1, install(Seed::Joined(image)))?;
    let Answer::State(second) = peer.call(1, Op::Step)? else {
        panic!("missing resumed attached step");
    };
    reference.advance()?;
    assert_eq!(peer.steps, 2);
    assert_eq!(encode(&*second)?, encode(&reference.capture(&spec)?)?);
    Ok(())
}
