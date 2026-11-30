// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_physics_gpu::{
    GpuError, ParallelGripperBatch, PlanarArmBatch, RobotPairAction, RobotPairBatch, RobotPairLane,
    simulation::{BatchTiming, robot_pair_simulation},
};
use std::error::Error;

#[allow(dead_code)]
#[path = "../../examples/support/planar_arm/reference.rs"]
mod arm;
#[path = "../../examples/support/parallel_gripper/fixture.rs"]
mod gripper;

#[test]
#[ignore = "requires the explicitly qualified f64 Vulkan implementation"]
fn paired_actions_are_atomic_and_match_two_independent_solvers_after_reset()
-> Result<(), Box<dyn Error>> {
    let adapter = std::env::var("GZ_GPU_ADAPTER")?;
    let seeds = [
        RobotPairLane {
            arm: arm::fixture(0),
            gripper: gripper::fixture(0.08, 0.6, false),
        },
        RobotPairLane {
            arm: arm::fixture(1),
            gripper: gripper::fixture(0.2, 0., true),
        },
    ];
    let mut mixed = robot_pair_simulation(&adapter, seeds.to_vec())?;
    let mut arms = PlanarArmBatch::new(&adapter, seeds.iter().map(|p| p.arm).collect())?;
    let mut grips = ParallelGripperBatch::new(&adapter, seeds.iter().map(|p| p.gripper).collect())?;
    let actions = [
        RobotPairAction {
            arm_angles: [0.8, -0.54],
            gripper_positions: [0.028, -0.022, 0.022],
        },
        RobotPairAction {
            arm_angles: [-0.14, 0.48],
            gripper_positions: [0.15, -0.05, 0.05],
        },
    ];
    let mut first_epoch = Vec::new();
    for epoch in 0..2 {
        for tick in 0..6 {
            let mut batch = mixed.world_mut().resource_mut::<RobotPairBatch>();
            if tick == 0 {
                let before = bytemuck::cast_slice::<_, u8>(batch.lanes()).to_vec();
                assert!(matches!(
                    batch.set_robot_targets(&actions[..1]),
                    Err(GpuError::RobotPairActionCount {
                        expected: 2,
                        actual: 1
                    })
                ));
                let mut bad = actions;
                bad[1].arm_angles[0] = f64::NAN;
                assert!(matches!(
                    batch.set_robot_targets(&bad),
                    Err(GpuError::InvalidArmTarget(1))
                ));
                bad = actions;
                bad[1].gripper_positions[2] = f64::INFINITY;
                assert!(matches!(
                    batch.set_robot_targets(&bad),
                    Err(GpuError::InvalidGripperTarget(1))
                ));
                assert_eq!(before, bytemuck::cast_slice::<_, u8>(batch.lanes()));
            }
            batch.set_robot_targets(&actions)?;
            for (lane, action) in actions.iter().enumerate() {
                arms.set_target_angles(lane, action.arm_angles)?;
                grips.set_targets(lane, action.gripper_positions)?;
            }
            mixed.step_exact(1)?;
            arms.step()?;
            grips.step()?;
            let batch = mixed.world().resource::<RobotPairBatch>();
            for (index, lane) in batch.lanes().iter().enumerate() {
                assert_eq!(
                    bytemuck::bytes_of(&lane.arm),
                    bytemuck::bytes_of(&arms.lanes()[index])
                );
                assert_eq!(
                    bytemuck::bytes_of(&lane.gripper),
                    bytemuck::bytes_of(&grips.lanes()[index])
                );
            }
            let state = bytemuck::cast_slice::<_, u8>(batch.lanes());
            if epoch == 0 {
                first_epoch.push(state.to_vec());
            } else {
                assert_eq!(state, first_epoch[tick]);
            }
            let transfer = mixed
                .world()
                .resource::<BatchTiming>()
                .last
                .as_ref()
                .unwrap();
            assert_eq!(transfer.uploaded_bytes > 0, tick == 0);
        }
        mixed.reset()?;
        arms.reset();
        grips.reset();
        assert_eq!(
            bytemuck::cast_slice::<_, u8>(mixed.world().resource::<RobotPairBatch>().lanes()),
            bytemuck::cast_slice::<_, u8>(&seeds)
        );
    }
    Ok(())
}
