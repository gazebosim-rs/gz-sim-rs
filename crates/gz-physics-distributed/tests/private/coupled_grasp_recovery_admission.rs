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
