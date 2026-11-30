// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn lost_gripper_owner_and_missing_replacement_preserve_loaded_contact_and_pending_torque()
-> Result<()> {
    let session = tempfile::tempdir()?;
    let oracle = tempfile::tempdir()?;
    let deployment = tempfile::tempdir()?;
    let executable = deployment.path().join("physics_worker");
    let parked = deployment.path().join("parked_worker");
    fs::copy(exe(), &executable)?;
    let archive = session.path().join(FILE);
    fs::write(
        &archive,
        lz4_flex::decompress_size_prepended(include_bytes!(
            "../fixtures/grasp-promotion-500.gzadaptivegraspfleet.lz4"
        ))?,
    )?;
    let mut p = AdaptiveGraspFleetPool::resume(&executable, session.path())?;
    let recipe = p.spec().clone();
    let joint = recipe.assemblies[0].payload.tree.joints[0].joint_id;
    let forces = yload(&recipe, 4., 0.03);
    let mut control = CoupledGraspFleetPool::create(exe(), oracle.path(), 2, recipe)?;
    assert_eq!(p.tick(), 500);
    for _ in 0..p.tick() {
        control.queue_effort(joint, 0.0002)?;
        control.advance_with_inputs(&[], &forces)?;
    }
    // The captured frame already contains the next torque at tick 500.
    control.queue_effort(joint, 0.0002)?;
    while !p.cross_reactions().iter().any(|pair| {
        pair.reaction.normal_impulse > 0. && pair.reaction.warmstart_normal_impulse > 0.
    }) {
        assert!(p.tick() < 600, "grippers did not form a warm contact");
        if p.tick() > 500 {
            p.queue_effort(joint, 0.0002)?;
            control.queue_effort(joint, 0.0002)?;
        }
        p.advance_with_inputs(&[], &forces)?;
        control.advance_with_inputs(&[], &forces)?;
    }

    #[derive(Debug)]
    enum Operation {
        AddTorque,
        SetMotor,
        AdvanceWithLoad,
    }
    let motor = Some(JointVelocityMotor {
        target_velocity: 0.3,
        max_force: 0.2,
    });
    let extra = [(joint, -0.0001)];
    for operation in [
        Operation::AddTorque,
        Operation::SetMotor,
        Operation::AdvanceWithLoad,
    ] {
        p.queue_effort(joint, 0.0002)?;
        control.queue_effort(joint, 0.0002)?;
        compare(&p, &control)?;
        let epoch = p.epoch();
        let tick = p.tick();
        let owners = p.owners().to_vec();
        let generation = p.generation();
        let before = fs::read(&archive)?;
        assert_eq!(p.pending_joint_effort(joint), Some(0.0002));

        fs::rename(&executable, &parked)?;
        kill(p.worker_pid(owners[0]).unwrap())?;
        let failed = match operation {
            Operation::AddTorque => p.queue_effort(joint, 0.0004),
            Operation::SetMotor => p.set_velocity_motor(joint, motor),
            Operation::AdvanceWithLoad => p.advance_with_inputs_at(epoch, tick, &extra, &forces),
        };
        assert!(
            matches!(failed, Err(ArticulationError::Io(ref e)) if e.kind() == std::io::ErrorKind::NotFound),
            "{operation:?}: {failed:?}"
        );
        assert!(matches!(
            p.advance(),
            Err(ArticulationError::Invalid("reopen the fenced session"))
        ));
        assert_eq!(fs::read(&archive)?, before);
        assert_eq!(p.worker_pid(owners[0]), None);
        compare(&p, &control)?;
        drop(p);
        assert!(
            matches!(AdaptiveGraspFleetPool::resume(&executable, session.path()), Err(ArticulationError::Io(ref e)) if e.kind() == std::io::ErrorKind::NotFound)
        );
        fs::rename(&parked, &executable)?;
        p = AdaptiveGraspFleetPool::resume(&executable, session.path())?;
        assert_eq!(p.owners(), owners);
        assert_eq!(p.generation(), generation);
        assert_eq!(p.pending_joint_effort(joint), Some(0.0002));
        compare(&p, &control)?;
        match operation {
            Operation::AddTorque => {
                p.queue_effort(joint, 0.0004)?;
                control.queue_effort(joint, 0.0004)?;
            }
            Operation::SetMotor => {
                p.set_velocity_motor(joint, motor)?;
                control.set_velocity_motor(joint, motor)?;
            }
            Operation::AdvanceWithLoad => {}
        }
        compare(&p, &control)?;
        p.advance_with_inputs_at(epoch, tick, &extra, &forces)?;
        control.advance_with_inputs(&extra, &forces)?;
        compare(&p, &control)?;
        assert_eq!(p.tick(), tick + 1);
        assert_eq!(p.pending_joint_effort(joint), None);
        assert!(
            p.cross_reactions()
                .iter()
                .any(|r| r.reaction.normal_impulse > 0.)
        );
    }
    Ok(())
}
