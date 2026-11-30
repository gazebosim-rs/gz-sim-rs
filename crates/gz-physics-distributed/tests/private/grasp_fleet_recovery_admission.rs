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
