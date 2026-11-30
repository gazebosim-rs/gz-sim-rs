// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use super::*;
use std::{error::Error, fs};

#[derive(Clone, Copy, Debug)]
enum Failure {
    WorkerReplacement,
    CheckpointPublication,
}

#[test]
#[ignore = "uses the real independent and coupled gripper workers"]
fn a_failed_owner_or_checkpoint_fences_the_interval_and_retains_the_pending_effort()
-> std::result::Result<(), Box<dyn Error>> {
    let stock = PathBuf::from(std::env::var_os("GZ_FLOATING_TREE_TEST_WORKER").unwrap());
    let xml = include_str!("../../../../examples/distributed_grasp_fleet.sdf");
    let close = xml
        .replace("-0.95 0.58", "-0.28 0.58")
        .replace(" 0.95 0.58", " 0.28 0.58")
        .replace("-0.946 0.58", "-0.276 0.58")
        .replace(" 0.954 0.58", " 0.284 0.58");
    for (scene, coupled) in [(xml, false), (&close, true)] {
        let groups = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
            scene,
            "recovery.sdf",
            "default",
        )?;
        let spec = GraspFleetSpec {
            assemblies: serde_json::from_value(serde_json::to_value(groups)?)?,
        };
        for fault in [Failure::WorkerReplacement, Failure::CheckpointPublication] {
            check_recovery(&stock, &spec, coupled, fault)?;
        }
    }
    Ok(())
}

fn check_recovery(
    stock: &Path,
    recipe: &GraspFleetSpec,
    coupled: bool,
    fault: Failure,
) -> std::result::Result<(), Box<dyn Error>> {
    let dir = tempfile::tempdir()?;
    let twin = tempfile::tempdir()?;
    let exe = dir.path().join("physics_worker");
    fs::copy(stock, &exe)?;
    let mut fleet = AdaptiveGraspFleetPool::create(&exe, dir.path(), 2, recipe.clone())?;
    assert_eq!(fleet.is_coupled(), coupled);
    fleet.advance()?;
    let joint = recipe.assemblies[0].payload.tree.joints[0].joint_id;
    fleet.queue_effort(joint, 0.03125)?;
    let file = dir.path().join(FILE);
    let reference = twin.path().join(FILE);
    fs::copy(&file, &reference)?;
    let mut control = AdaptiveGraspFleetPool::resume(stock, twin.path())?;
    let owner = fleet.owners()[0];
    // A bad slot does not invalidate the live graph.
    assert!(fleet.replace_worker(fleet.width()).is_err());
    fleet.check_interval(0, 1)?;
    match fault {
        Failure::WorkerReplacement => {
            fs::remove_file(&exe)?;
            assert!(fleet.replace_worker(owner).is_err());
            assert_eq!(fleet.worker_pid(owner), None);
        }
        Failure::CheckpointPublication => {
            let staging = dir.path().join("barrier.pending.gzhinge");
            fs::create_dir(&staging)?;
            assert!(matches!(
                fleet.advance(),
                Err(ArticulationError::Publication(_))
            ));
            fs::remove_dir(staging)?;
        }
    }
    assert!(
        matches!(
            fleet.check_interval(0, 1),
            Err(ArticulationError::Invalid("reopen the fenced session"))
        ),
        "coupled={coupled} {fault:?} admitted an interval"
    );
    assert!(fleet.advance_with_inputs_at(0, 1, &[], &[]).is_err());
    assert!(fleet.queue_effort(joint, -0.03125).is_err());
    assert!(fleet.reset().is_err());
    assert_eq!(fleet.pending_joint_effort(joint), Some(0.03125));
    assert_eq!(fs::read(&file)?, fs::read(&reference)?);
    drop(fleet);

    let mut recovered = AdaptiveGraspFleetPool::resume(stock, dir.path())?;
    assert_eq!(recovered.pending_joint_effort(joint), Some(0.03125));
    for tick in 1..=8 {
        recovered.advance_with_inputs_at(0, tick, &[], &[])?;
        control.advance_with_inputs_at(0, tick, &[], &[])?;
        assert_eq!(recovered.pending_joint_effort(joint), None);
        assert_eq!(fs::read(&file)?, fs::read(&reference)?);
    }
    Ok(())
}
