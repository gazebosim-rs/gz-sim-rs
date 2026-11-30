// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Match the fused population with the two independently scheduled Bevy physics worlds.
use super::*;
use gz_physics_gpu::{
    ParallelGripperBatch, PlanarArmBatch,
    simulation::{install_parallel_gripper, planar_arm_simulation},
};

pub fn compare(adapter: &str, seeds: &[RobotPairLane], mixed_digest: &Value) -> Result<Value> {
    let mut arms = planar_arm_simulation(adapter, seeds.iter().map(|p| p.arm).collect())?;
    let mut grips = gz_sim_core::Simulation::new(gz_physics_gpu::STEP)?;
    install_parallel_gripper(
        &mut grips,
        ParallelGripperBatch::new(adapter, seeds.iter().map(|p| p.gripper).collect())?,
    )?;
    let mut observed = seeds.to_vec();
    let mut previous: Vec<_> = (0..seeds.len()).map(|i| action(i, 0)).collect();
    let mut durations = Vec::new();
    let mut stream = Sha256::new();
    let mut sent = 0;
    let mut received = 0;
    for tick in 1..=TICKS {
        let start = Instant::now();
        let mut arm = arms.world_mut().resource_mut::<PlanarArmBatch>();
        let mut grip = grips.world_mut().resource_mut::<ParallelGripperBatch>();
        for (i, last) in previous.iter_mut().enumerate() {
            let command = action(i, tick);
            if tick == 1 || command.arm_angles != last.arm_angles {
                arm.set_target_angles(i, command.arm_angles)?;
            }
            if tick == 1 || command.gripper_positions != last.gripper_positions {
                grip.set_targets(i, command.gripper_positions)?;
            }
            *last = command;
        }
        arms.step_exact(1)?;
        grips.step_exact(1)?;
        let arm = arms.world().resource::<PlanarArmBatch>().lanes();
        let grip = grips.world().resource::<ParallelGripperBatch>().lanes();
        for ((pair, &a), &g) in observed.iter_mut().zip(arm).zip(grip) {
            *pair = RobotPairLane { arm: a, gripper: g };
        }
        stream.update(bytemuck::cast_slice::<_, u8>(&observed));
        durations.push(start.elapsed().as_nanos() as u64);
        for sim in [&arms, &grips] {
            let m = sim.world().resource::<BatchTiming>().last.unwrap();
            sent += m.uploaded_bytes;
            received += m.readback_bytes;
        }
    }
    let hash = format!("{:x}", stream.finalize());
    assert_eq!(mixed_digest, &hash);
    let seconds = durations.iter().sum::<u64>() as f64 * 1e-9;
    Ok(
        json!({"seconds":seconds,"robot_steps_s":(seeds.len()*2*TICKS) as f64/seconds,
        "observed":quantiles(durations),"dense_stream_sha256":hash,"uploaded_bytes":sent,"readback_bytes":received}),
    )
}
