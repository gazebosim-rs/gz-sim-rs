// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! An acknowledged input and the last committed interval survive an unavailable replacement binary.
#![cfg(target_os = "linux")]
use gz_physics_distributed::{
    articulation::{ArticulationError, ArticulationPool},
    floating_tree::{
        AdaptiveGraspFleetPool, CoupledGraspFleetPool, GraspFleetPlacement, GraspFleetPool,
        GraspFleetSpec, GraspPlacement, GraspTreePool, SplitGraspPool,
    },
    moving::MovingPool,
    multi_sphere::MultiSpherePool,
};
use gz_sim_scene::distributed_hinge::{
    distributed_grasp_fleet_specs, distributed_moving_hinge_spec, distributed_multi_sphere_spec,
};
use std::{error::Error, fs, path::Path};
type Test = Result<(), Box<dyn Error>>;
type Operation<T> = Result<T, ArticulationError>;
const WORKER: &str = env!("CARGO_BIN_EXE_physics_worker");
#[derive(Clone, Copy, Debug)]
enum Command {
    Step,
    Queue,
    Transfer,
    Reset,
    Replace,
}

fn unavailable<P>(
    archive: &str,
    create: impl Fn(&Path, &Path) -> Operation<P>,
    resume: impl Fn(&Path, &Path) -> Operation<P>,
    pids: impl Fn(&P) -> Vec<u32>,
    apply: impl Fn(&mut P, Command) -> Operation<()>,
) -> Test {
    let files = tempfile::tempdir()?;
    let exe = files.path().join("physics_worker");
    let staged = files.path().join("replacement");
    // Work on a private pathname. The original executable remains available to the control.
    if fs::hard_link(WORKER, &exe).is_err() {
        fs::copy(WORKER, &exe)?;
    }
    let direct_dir = files.path().join("control");
    let recovery_dir = files.path().join("recovered");
    let mut direct = create(Path::new(WORKER), &direct_dir)?;
    apply(&mut direct, Command::Queue)?;
    apply(&mut direct, Command::Step)?;
    apply(&mut direct, Command::Queue)?;
    let committed = fs::read(direct_dir.join(archive))?;
    apply(&mut direct, Command::Step)?;
    let expected = fs::read(direct_dir.join(archive))?;
    assert_ne!(committed, expected);
    fs::create_dir(&recovery_dir)?;
    let path = recovery_dir.join(archive);
    for command in [
        Command::Step,
        Command::Queue,
        Command::Transfer,
        Command::Reset,
        Command::Replace,
    ] {
        fs::write(&path, &committed)?;
        let mut pool = resume(&exe, &recovery_dir)?;
        // A worker host is retired during redeployment. Pin each live child
        // before terminating it so PID reuse cannot target another process.
        use rustix::process::{Pid, PidfdFlags, Signal, pidfd_open, pidfd_send_signal};
        let live = pids(&pool);
        assert!(!live.is_empty());
        for id in live {
            let child = pidfd_open(Pid::from_raw(id as i32).unwrap(), PidfdFlags::empty())?;
            pidfd_send_signal(child, Signal::KILL)?;
        }
        fs::rename(&exe, &staged)?;
        let result = apply(&mut pool, command);
        assert!(
            result.is_err(),
            "{archive} unexpectedly completed {command:?}"
        );
        assert_eq!(fs::read(&path)?, committed, "{archive} {command:?}");
        drop(pool);
        assert!(resume(&exe, &recovery_dir).is_err());
        assert_eq!(fs::read(&path)?, committed);
        fs::rename(&staged, &exe)?;
        let mut resumed = resume(&exe, &recovery_dir)?;
        apply(&mut resumed, Command::Step)?;
        assert_eq!(
            fs::read(&path)?,
            expected,
            "{archive} resumed a different physical state following {command:?}"
        );
    }
    Ok(())
}

#[test]
fn an_unavailable_replacement_preserves_owned_inputs_and_the_next_native_solve() -> Test {
    macro_rules! profile {
        ($pool:ty, $archive:literal,$create:expr,$joint:expr,$transfer:expr) => {
            unavailable(
                $archive,
                $create,
                <$pool>::resume,
                |p| (0..8).filter_map(|s| p.worker_pid(s)).collect(),
                |p, cmd| match cmd {
                    Command::Step => p.advance(),
                    Command::Queue => p.queue_effort($joint, 0.0625),
                    Command::Transfer => $transfer(p),
                    Command::Reset => p.reset(),
                    Command::Replace => p.replace_worker(0),
                },
            )?;
        };
    }
    let moving = distributed_moving_hinge_spec(
        include_str!("../../../examples/distributed_hinge_impact.sdf"),
        "moving.sdf",
        "default",
    )?;
    let spheres = distributed_multi_sphere_spec(
        include_str!("../../../examples/distributed_hinge_two_spheres.sdf"),
        "pair.sdf",
        "default",
    )?;
    let fleet = GraspFleetSpec {
        assemblies: distributed_grasp_fleet_specs(
            include_str!("../../../examples/distributed_grasp_fleet.sdf"),
            "fleet.sdf",
            "default",
        )?,
    };
    let grasp = &fleet.assemblies[0];
    let joint = grasp.payload.tree.joints[0].joint_id;
    let model = grasp.payload.tree.model_id;
    profile!(
        ArticulationPool,
        "barrier.gzhinge",
        |e, d| ArticulationPool::create(e, d, 3, moving.hinge),
        moving.hinge.joint_id,
        |p: &mut ArticulationPool| p.transfer(2)
    );
    profile!(
        MovingPool,
        "barrier.gzmoving",
        |e, d| MovingPool::create(e, d, 3, moving),
        moving.hinge.joint_id,
        |p: &mut MovingPool| p.transfer(2)
    );
    profile!(
        MultiSpherePool,
        "barrier.gzmultisphere",
        |e, d| MultiSpherePool::create(e, d, 4, spheres),
        spheres.hinge.joint_id,
        |p: &mut MultiSpherePool| p.transfer(3)
    );
    profile!(
        GraspTreePool,
        "barrier.gzgrasptree",
        |e, d| GraspTreePool::create(e, d, 3, grasp.clone()),
        joint,
        |p: &mut GraspTreePool| p.transfer(2)
    );
    profile!(
        SplitGraspPool,
        "barrier.gzsplitgrasp",
        |e, d| SplitGraspPool::create(e, d, 3, grasp.clone(), GraspPlacement::KeepTogether),
        joint,
        |p: &mut SplitGraspPool| p.transfer(2)
    );
    profile!(
        GraspFleetPool,
        "barrier.gzgraspfleet",
        |e, d| GraspFleetPool::create(e, d, 3, fleet.clone(), GraspFleetPlacement::RoundRobin),
        joint,
        |p: &mut GraspFleetPool| p.transfer(model, 2)
    );
    profile!(
        CoupledGraspFleetPool,
        "barrier.gzgraspcluster",
        |e, d| CoupledGraspFleetPool::create(e, d, 3, fleet.clone()),
        joint,
        |p: &mut CoupledGraspFleetPool| p.transfer(2)
    );
    profile!(
        AdaptiveGraspFleetPool,
        "barrier.gzadaptivegraspfleet",
        |e, d| AdaptiveGraspFleetPool::create(e, d, 3, fleet.clone()),
        joint,
        |p: &mut AdaptiveGraspFleetPool| p.transfer(model, 2)
    );
    Ok(())
}
