// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_gpu::{GpuError, ParallelGripperBatch, PlanarArmBatch};

pub fn reject_actions(batch: &mut RobotPairBatch, seeds: &[RobotPairLane]) -> Result<()> {
    let mut commands: Vec<_> = (0..seeds.len()).map(|i| action(i, 400)).collect();
    assert!(matches!(
        batch.set_robot_targets(&commands[1..]),
        Err(GpuError::RobotPairActionCount { .. })
    ));
    commands.last_mut().unwrap().arm_angles[1] = f64::NAN;
    assert!(
        matches!(batch.set_robot_targets(&commands),Err(GpuError::InvalidArmTarget(i)) if i==seeds.len()-1)
    );
    *commands.last_mut().unwrap() = action(0, 400);
    commands.last_mut().unwrap().gripper_positions[0] = 3.;
    assert!(
        matches!(batch.set_robot_targets(&commands),Err(GpuError::InvalidGripperTarget(i)) if i==seeds.len()-1)
    );
    assert_eq!(
        bytemuck::cast_slice::<_, u8>(batch.lanes()),
        bytemuck::cast_slice::<_, u8>(seeds)
    );
    Ok(())
}

pub fn physical(
    adapter: &str,
    seeds: &[RobotPairLane],
    ids: [usize; 5],
    history: &[[RobotPairLane; 5]],
) -> Result<Value> {
    let mut arms = PlanarArmBatch::new(adapter, ids.iter().map(|&i| seeds[i].arm).collect())?;
    let mut grips =
        ParallelGripperBatch::new(adapter, ids.iter().map(|&i| seeds[i].gripper).collect())?;
    let mut refs = ids.map(|id| {
        (
            arm_native::Native::new(&seeds[id].arm),
            grip_native::Native::new(&seeds[id].gripper, 16),
        )
    });
    let mut tip_error = [0f64; 5];
    let mut path_error = [0f64; 5];
    let mut normals = [[[0.; 3]; 2]; 5];
    let mut held = [[[0.; 2]; 2]; 5];
    for (n, frame) in history.iter().enumerate() {
        let tick = n + 1;
        for (j, id) in ids.into_iter().enumerate() {
            let cmd = action(id, tick);
            arms.set_target_angles(j, cmd.arm_angles)?;
            grips.set_targets(j, cmd.gripper_positions)?;
        }
        arms.step()?;
        grips.step()?;
        for (j, pair) in frame.iter().enumerate() {
            assert_eq!(
                bytemuck::bytes_of(&pair.arm),
                bytemuck::bytes_of(&arms.lanes()[j])
            );
            assert_eq!(
                bytemuck::bytes_of(&pair.gripper),
                bytemuck::bytes_of(&grips.lanes()[j])
            );
            let (arm, grip) = &mut refs[j];
            arm.step(&pair.arm);
            let (normal, _) = grip.step(&pair.gripper);
            let distance = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
            tip_error[j] = tip_error[j].max(distance(arm.tip(&pair.arm), pair.arm.points()[1]));
            let native_pos = grip.state().1;
            path_error[j] = path_error[j].max(distance(native_pos, pair.gripper.ball));
            for (sum, impulse) in normals[j]
                .iter_mut()
                .zip([pair.gripper.normal_impulse, normal])
            {
                for (v, add) in sum.iter_mut().zip(impulse) {
                    *v += add;
                }
            }
            if tick == 600 {
                held[j] = [pair.gripper.ball, native_pos];
            }
        }
    }
    let mut rows = Vec::new();
    for (j, id) in ids.into_iter().enumerate() {
        let clearances = held[j].map(|p| p[1] - seeds[id].gripper.radius);
        assert!(
            tip_error[j] < 0.003 && path_error[j] < 0.012,
            "native pose mismatch at row {id}: {} {}",
            tip_error[j],
            path_error[j]
        );
        assert!(
            clearances.iter().all(|z| (*z > 0.08) == (id % 4 < 2)),
            "native/GPU hold classification at {id}"
        );
        rows.push(json!({"row":id,"arm_tip_max_error_m":tip_error[j],"gripper_ball_max_error_m":path_error[j],"held_clearance_m_gpu_native":clearances,"normal_impulse_ns_gpu_native":normals[j]}));
    }
    Ok(json!(rows))
}
