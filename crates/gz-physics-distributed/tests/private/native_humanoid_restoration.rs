// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn humanoid_mixed_limited_and_free_joints_restore_their_loaded_native_state()
-> std::result::Result<(), Box<dyn std::error::Error>> {
    let archive = lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grounded-feedback/standing-batch16.gzgroundedrobot.lz4"
    ))?;
    let mut spec: GroundedRobotSpec = bincode::deserialize_from(&archive[40..])?;
    let joint = spec.joints[0].joint_id;
    spec.limits.retain(|l| l.joint_id != joint);
    spec.joints[0].axis = spec.joints[0].axis.map(|v| -v);
    spec.ground.link_id = 100_001;
    let stopped = spec.limits[0].joint_id;
    for axis in [joint, stopped] {
        let mut invalid = spec.clone();
        invalid
            .joints
            .iter_mut()
            .find(|j| j.joint_id == axis)
            .unwrap()
            .axis = [0.; 3];
        assert!(RobotWorld::new(&invalid, 0, None).is_err());
    }
    let mut direct = RobotWorld::new(&spec, 0, None)?;
    direct.queue(joint, 0.0625)?;
    let cold = direct.capture_bytes(0)?;
    let mut restored = RobotWorld::restore_bytes(&spec, (), 0, &cold)?;
    for tick in 1..=60 {
        for w in [&mut direct, &mut restored] {
            w.advance(&[(joint, 0.003)], &[])?;
        }
        assert_eq!(direct.capture_bytes(tick)?, restored.capture_bytes(tick)?);
    }
    let tick = 60;
    direct.queue(joint, 0.25)?;
    let snap = direct.capture()?;
    assert!(snap.reactions.iter().any(|r| r.normal_impulse > 0.));
    let warm = direct.capture_bytes(tick)?;
    // A historical writer encoded this opaque field as a sequence of u8 values.
    for bytes in [&cold, &warm] {
        let snapshot: Snapshot = codec(SNAP_LIMIT).deserialize(bytes)?;
        let legacy = (
            &snapshot.state,
            &snapshot.reactions,
            &snapshot.patches,
            &snapshot.image,
        );
        assert_eq!(codec(SNAP_LIMIT).serialize(&legacy)?, *bytes);
        assert_eq!(codec(bytes.len()).serialize(&snapshot)?, *bytes);
        assert!(matches!(
            *codec(bytes.len() - 1).serialize(&snapshot).unwrap_err(),
            bincode::ErrorKind::SizeLimit
        ));
    }
    assert!(RobotWorld::restore_bytes(&spec, (), tick + 1, &warm).is_err());
    assert!(direct.capture_bytes(tick + 1).is_err());
    let mut pose = snap.clone();
    pose.state.links[0].position[1] += 0.0002;
    let bad = codec(SNAP_LIMIT).serialize(&pose)?;
    assert!(RobotWorld::restore_bytes(&spec, (), tick, &bad).is_err());
    let mut invalid = snap.clone();
    *invalid.image.as_mut().unwrap().last_mut().unwrap() ^= 1;
    assert!(
        RobotWorld::restore_bytes(&spec, (), tick, &codec(SNAP_LIMIT).serialize(&invalid)?)
            .is_err()
    );
    let truncated = &warm[..warm.len() - 1];
    let error = codec(SNAP_LIMIT)
        .deserialize::<Snapshot>(truncated)
        .err()
        .unwrap();
    let bincode::ErrorKind::Io(error) = *error else {
        panic!("expected a truncated image");
    };
    assert_eq!(error.kind(), io::ErrorKind::UnexpectedEof);
    assert_eq!(
        error.to_string(),
        io::Error::from(io::ErrorKind::UnexpectedEof).to_string()
    );
    assert!(RobotWorld::restore_bytes(&spec, (), tick, truncated).is_err());
    let mut restored = RobotWorld::restore_bytes(&spec, (), tick, &warm)?;
    let body = spec.links[0].id;
    for (efforts, forces) in [
        (vec![(joint, 0.5)], vec![(u64::MAX, [0.; 3])]),
        (vec![(u64::MAX, 0.5)], vec![]),
        (vec![(joint, 0.5); spec.joints.len() + 1], vec![]),
        (vec![(joint, 0.5)], vec![(body, [0.; 3]), (body, [1.; 3])]),
    ] {
        assert!(restored.advance(&efforts, &forces).is_err());
        assert_eq!(restored.capture_bytes(tick)?, warm);
    }
    for i in 1..=4 {
        direct.advance(&[], &[(body, [0.03, 0., 0.])])?;
        restored.advance(&[], &[(body, [0.03, 0., 0.])])?;
        assert_eq!(
            restored.capture_bytes(tick + i)?,
            direct.capture_bytes(tick + i)?
        );
    }
    Ok(())
}
