// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn moving_the_directory_at_rename_keeps_the_warm_hinge_and_pending_torque() -> Result<()> {
    let parent = tempfile::tempdir()?;
    let original = parent.path().join("session");
    let moved = parent.path().join("saved-session");
    let ledger = Ledger::lock(&original, true)?;
    let mut spec = native::tests::spec();
    spec.ground = Some(ArticulationGroundSpec {
        link_id: 2,
        gravity_z: -9.81,
        height: 0.84,
        size: [6., 4.],
    });
    for link in &mut spec.links {
        link.velocity[2] = -0.08;
    }
    let mut native = NativeArticulation::new(&spec)?;
    for _ in 0..4 {
        native.advance()?;
    }
    assert!(
        native
            .observe()
            .ground_reactions
            .unwrap()
            .iter()
            .any(|r| r.active && r.normal_impulse > 0. && r.warmstart_normal_impulse > 0.)
    );
    let mut cut = Cut {
        width: 2,
        owner: 0,
        generation: 0,
        epoch: 0,
        spec,
        observation: native.observe(),
        image: native.capture()?,
        pending_effort: None,
    };
    ledger.publish(&cut)?;
    native.effort(spec.joint_id, -0.375)?;
    cut.image = native.capture()?;
    cut.observation = native.observe();
    let bytes = bincode::options()
        .with_fixint_encoding()
        .serialize(&cut)
        .unwrap();
    ledger.publish_bytes(&ledger.path(), GROUND_MAGIC, &bytes, |edge| {
        if edge == "before-rename" {
            fs::rename(&original, &moved).unwrap();
        }
    })?;
    assert!(!original.try_exists()?);
    assert!(!moved.join("barrier.pending.gzhinge").try_exists()?);
    drop(ledger);
    let reopened = Ledger::lock_existing(&moved)?;
    let saved = reopened.read()?;
    assert_eq!(saved.pending_effort, Some(-0.375));
    let mut restored =
        NativeArticulation::restore(&saved.spec, saved.observation.tick, &saved.image)?;
    native.advance()?;
    restored.advance()?;
    assert_eq!(restored.observe(), native.observe());
    assert_eq!(restored.capture()?, native.capture()?);
    Ok(())
}
