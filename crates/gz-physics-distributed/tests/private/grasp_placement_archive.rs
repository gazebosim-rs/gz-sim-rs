// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::{codec, encode};
use bincode::Options;

pub(super) fn placement_history(exe: &Path, initial: &[u8], loaded: &[u8]) -> TestResult {
    for (variant, fixture) in [(0, initial), (1, loaded), (2, loaded), (3, loaded)] {
        let (spec, mut cut): (GraspTreeSpec, Cut) = codec().deserialize(&fixture[40..])?;
        match variant {
            0 | 1 => cut.streak = 1,
            2 => {
                cut.stats.split_steps = 1;
                assert_eq!(cut.stats.splits, 0);
            }
            _ => {
                cut.policy = GraspPlacement::KeepTogether;
                cut.stats.splits = 1;
                cut.stats.joins = 1;
                cut.stats.rejected_previews = 1;
                cut.generation = 2;
            }
        }
        let payload = encode(&(spec, cut))?;
        let bytes = [
            ARCHIVE.as_slice(),
            Sha256::digest(&payload).as_slice(),
            &payload,
        ]
        .concat();
        let dir = tempfile::tempdir()?;
        let path = dir.path().join(FILE);
        fs::write(&path, &bytes)?;
        assert!(
            SplitGraspPool::resume(exe, dir.path()).is_err(),
            "accepted impossible placement {variant}"
        );
        assert_eq!(fs::read(&path)?, bytes);
    }
    let dir = tempfile::tempdir()?;
    let path = dir.path().join(FILE);
    fs::write(&path, loaded)?;
    let (spec, cut): (GraspTreeSpec, Cut) = codec().deserialize(&loaded[40..])?;
    assert!(
        SplitGraspPool::open_scene(exe, dir.path(), Some(7), spec.clone(), cut.policy).is_err()
    );
    assert!(
        SplitGraspPool::open_scene(
            exe,
            dir.path(),
            None,
            spec.clone(),
            GraspPlacement::KeepTogether
        )
        .is_err()
    );
    let mut wrong = spec.clone();
    wrong.payload.payload.mass *= 1.5;
    assert!(SplitGraspPool::open_scene(exe, dir.path(), None, wrong, cut.policy).is_err());
    assert!(SplitGraspPool::create(exe, dir.path(), cut.width, spec.clone(), cut.policy).is_err());
    assert_eq!(fs::read(&path)?, loaded);
    let mut recovered = SplitGraspPool::open_scene(exe, dir.path(), None, spec, cut.policy)?;
    let control_dir = tempfile::tempdir()?;
    fs::write(control_dir.path().join(FILE), loaded)?;
    let mut reference = SplitGraspPool::resume(exe, control_dir.path())?;
    assert_eq!(recovered.spec().digest(), reference.spec().digest());
    let initial_owners = recovered.owners();
    assert!(recovered.transfer_payload(recovered.width()).is_err());
    assert!(recovered.replace_worker(recovered.width()).is_err());
    assert!(
        recovered
            .advance_with_effort_at(1, recovered.tick(), 99, 1.)
            .is_err()
    );
    assert!(
        recovered
            .advance_with_payload_force(&[], [f64::INFINITY, 0., 0.])
            .is_err()
    );
    assert_eq!(recovered.owners(), initial_owners);
    assert_eq!(fs::read(&path)?, loaded);
    recovered.replace_worker(initial_owners[0])?;
    let new_owner = (initial_owners[0] + 1) % recovered.width();
    // The coupled payload follows the tree even when the transfer is addressed to the part.
    recovered.transfer_payload(new_owner)?;
    reference.transfer_payload(new_owner)?;
    assert_eq!(recovered.owners(), [new_owner; 2]);
    for _ in 0..4 {
        recovered.advance_with_payload_force(&[], force(recovered.tick()))?;
        reference.advance_with_payload_force(&[], force(reference.tick()))?;
        assert_eq!(recovered.payload_reactions(), reference.payload_reactions());
        assert_eq!(fs::read(&path)?, fs::read(control_dir.path().join(FILE))?);
    }
    Ok(())
}
