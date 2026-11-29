// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Two independent robot kernels sharing a resident record, dispatch and observation fence.
use crate::{
    GpuError, ParallelGripperLane, PlanarArmLane, ResidentBatch, STEP, kernel, parallel_gripper,
    planar_arm,
};
use bytemuck::{Pod, Zeroable};

/// One two-revolute arm and one three-prismatic gripper. Their coordinate systems are independent.
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
#[repr(C)]
pub struct RobotPairLane {
    pub arm: PlanarArmLane,
    pub gripper: ParallelGripperLane,
}

/// Commands use relative joint angles (rad) and absolute lift/left/right coordinates (m).
#[derive(Clone, Copy)]
pub struct RobotPairAction {
    pub arm_angles: [f64; 2],
    pub gripper_positions: [f64; 3],
}

pub type RobotPairBatch = ResidentBatch<RobotPairLane>;
const WIDTH: usize = planar_arm::WIDTH + parallel_gripper::WIDTH;
const _: () = assert!(size_of::<RobotPairLane>() == WIDTH * 8);

impl RobotPairBatch {
    pub fn new(adapter: &str, lanes: Vec<RobotPairLane>) -> Result<Self, GpuError> {
        Self::new_profile(
            adapter,
            lanes,
            |l| l.arm.valid() && l.gripper.valid(),
            module,
            None,
        )
    }

    /// Validate all rows before updating either robot. Unchanged commands leave state resident.
    pub fn set_robot_targets(&mut self, actions: &[RobotPairAction]) -> Result<(), GpuError> {
        if actions.len() != self.committed.len() {
            return Err(GpuError::RobotPairActionCount {
                expected: self.committed.len(),
                actual: actions.len(),
            });
        }
        for (i, (lane, action)) in self.committed.iter().zip(actions).enumerate() {
            if !action.arm_angles.iter().all(|a| a.is_finite()) {
                return Err(GpuError::InvalidArmTarget(i));
            }
            if !lane.gripper.accepts_target(action.gripper_positions) {
                return Err(GpuError::InvalidGripperTarget(i));
            }
        }
        for (lane, action) in self.committed.iter_mut().zip(actions) {
            let target = action.arm_angles.map(|q| {
                let (s, c) = q.sin_cos();
                [c, s]
            });
            self.upload_needed |=
                bytemuck::bytes_of(&lane.arm.target) != bytemuck::bytes_of(&target);
            lane.arm.target = target;
            self.upload_needed |= lane.gripper.update_target(action.gripper_positions);
        }
        Ok(())
    }
}

fn module() -> naga::Module {
    let step = STEP.as_secs_f64();
    kernel::build::<WIDTH, 28>(&[step, 0., 1., 0.5, step / 4.], |lane, c| {
        let arm = planar_arm::tick(&lane[..planar_arm::WIDTH], &c[..4]);
        let grip = parallel_gripper::tick(
            std::array::from_fn(|i| lane[planar_arm::WIDTH + i]),
            &[c[4], c[1], c[2], c[3]],
        );
        std::array::from_fn(|i| {
            if i < arm.len() {
                arm[i]
            } else {
                let (word, value) = grip[i - arm.len()];
                (planar_arm::WIDTH + word, value)
            }
        })
    })
}
