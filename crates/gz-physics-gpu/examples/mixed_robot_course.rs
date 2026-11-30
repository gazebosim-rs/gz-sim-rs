// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Run one observed Bevy/Vulkan batch of independent arms and grippers.
use gz_physics_gpu::{
    ParallelGripperLane, RobotPairAction, RobotPairBatch, RobotPairLane,
    simulation::{BatchTiming, robot_pair_simulation},
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    error::Error,
    fs,
    io::{BufWriter, Write},
    path::Path,
    time::Instant,
};
#[path = "support/planar_arm/native.rs"]
mod arm_native;
#[path = "support/robot_pair/checks.rs"]
mod checks;
#[path = "support/parallel_gripper/fixture.rs"]
mod grip;
#[path = "support/parallel_gripper/native.rs"]
mod grip_native;
#[path = "support/planar_arm/reference.rs"]
#[allow(dead_code)]
mod reference;
#[path = "support/robot_pair/separate.rs"]
mod separate;
#[path = "support/robot_pair/view.rs"]
mod view;
const TICKS: usize = 800;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
fn initial(i: usize) -> RobotPairLane {
    RobotPairLane {
        arm: reference::fixture(i),
        gripper: grip::fixture(
            [0.08, 0.20, 0.12, 0.08][i % 4],
            if i % 4 == 2 { 0. } else { 0.6 },
            i % 4 == 3,
        ),
    }
}
fn action(i: usize, tick: usize) -> RobotPairAction {
    let reverse = tick >= 300 + i % 13;
    let open = i % 4 == 3 || tick >= 630 + i % 11;
    RobotPairAction {
        arm_angles: if reverse {
            [-0.14, 0.48 + 0.02 * (i % 5) as f64]
        } else {
            [0.8 + 0.04 * (i % 4) as f64, -0.54]
        },
        gripper_positions: [
            if tick >= 200 + i % 7 { 0.15 } else { 0.028 },
            if open { -0.05 } else { -0.022 },
            if open { 0.05 } else { 0.022 },
        ],
    }
}
fn quantiles(mut ns: Vec<u64>) -> Value {
    ns.sort_unstable();
    json!({"p50_ns":ns[ns.len().div_ceil(2)-1],"p95_ns":ns[(95*ns.len()).div_ceil(100)-1],"p99_ns":ns[(99*ns.len()).div_ceil(100)-1]})
}
fn run(adapter: &str, pairs: usize, output: &Path) -> Result<()> {
    if !(4..=1024).contains(&pairs) || output.exists() {
        return Err("use 4–1024 robot pairs and a fresh output directory".into());
    }
    let staging = tempfile::tempdir_in(
        output
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new(".")),
    )?;
    let dir = staging.path();
    let seeds: Vec<_> = (0..pairs).map(initial).collect();
    let mut sim = robot_pair_simulation(adapter, seeds.clone())?;
    let device = sim
        .world()
        .resource::<RobotPairBatch>()
        .device_info()
        .clone();
    checks::reject_actions(
        sim.world_mut().resource_mut::<RobotPairBatch>().as_mut(),
        &seeds,
    )?;
    let mut invalid = seeds[0];
    invalid.arm.length[0] = 0.;
    assert!(matches!(
        RobotPairBatch::new(adapter, vec![invalid]),
        Err(gz_physics_gpu::GpuError::InvalidLane(0))
    ));
    invalid = seeds[0];
    invalid.gripper.radius = 0.;
    assert!(matches!(
        RobotPairBatch::new(adapter, vec![invalid]),
        Err(gz_physics_gpu::GpuError::InvalidLane(0))
    ));
    sim.tick()?;
    assert!(sim.elapsed().is_zero() && sim.world().resource::<BatchTiming>().last.is_none());
    let mut epochs = Vec::new();
    let ids = [0, 1, 2, 3, pairs - 1];
    let mut history = Vec::new();
    let mut capture = view::Capture::default();
    let mut csv = BufWriter::new(fs::File::create(dir.join("timings.csv"))?);
    writeln!(
        csv,
        "epoch,tick,observed_ns,dispatch_ns,copy_ns,upload_ns,wait_map_ns,uploaded_bytes,readback_bytes"
    )?;
    let mut actions: Vec<_> = (0..pairs).map(|i| action(i, 1)).collect();
    for epoch in 0..2 {
        if epoch > 0 {
            sim.reset()?;
        }
        let batch = sim.world().resource::<RobotPairBatch>();
        assert_eq!(
            bytemuck::cast_slice::<_, u8>(batch.lanes()),
            bytemuck::cast_slice::<_, u8>(&seeds)
        );
        if epoch == 0 {
            capture.sample(0, &seeds);
        }
        let mut stream = Sha256::new();
        let mut durations = Vec::new();
        let mut sent = 0;
        let mut received = 0;
        let mut dispatch = Vec::new();
        let mut hold_ticks = 0;
        for tick in 1..=TICKS {
            let start = Instant::now();
            for (i, command) in actions.iter_mut().enumerate() {
                *command = action(i, tick);
            }
            sim.world_mut()
                .resource_mut::<RobotPairBatch>()
                .set_robot_targets(&actions)?;
            sim.step_exact(1)?;
            let batch = sim.world().resource::<RobotPairBatch>();
            stream.update(bytemuck::cast_slice::<_, u8>(batch.lanes()));
            let ns = start.elapsed().as_nanos() as u64;
            let m = sim.world().resource::<BatchTiming>().last.unwrap();
            durations.push(ns);
            sent += m.uploaded_bytes;
            received += m.readback_bytes;
            hold_ticks += usize::from(m.uploaded_bytes == 0);
            if let Some(t) = m.gpu_dispatch {
                dispatch.push(t.as_nanos() as u64);
            }
            writeln!(
                csv,
                "{epoch},{tick},{ns},{},{},{},{},{},{}",
                m.gpu_dispatch.unwrap_or_default().as_nanos(),
                m.gpu_copy.unwrap_or_default().as_nanos(),
                m.upload.as_nanos(),
                m.wait_map.as_nanos(),
                m.uploaded_bytes,
                m.readback_bytes
            )?;
            if epoch == 0 {
                history.push(ids.map(|id| batch.lanes()[id]));
                if tick % 20 == 0 {
                    capture.sample(tick, batch.lanes());
                }
            }
        }
        let seconds = durations.iter().sum::<u64>() as f64 * 1e-9;
        epochs.push(json!({"seconds":seconds, "robot_steps_s":(2*pairs*TICKS) as f64/seconds,
            "observed":quantiles(durations),"dispatch":(!dispatch.is_empty()).then(||quantiles(dispatch)), "resident_ticks":hold_ticks,"uploaded_bytes":sent,"readback_bytes":received,
            "dense_stream_sha256":format!("{:x}",stream.finalize())}));
    }
    csv.flush()?;
    assert_eq!(
        epochs[0]["dense_stream_sha256"],
        epochs[1]["dense_stream_sha256"]
    );
    let separate = separate::compare(adapter, &seeds, &epochs[0]["dense_stream_sha256"])?;
    let native = checks::physical(adapter, &seeds, ids, &history)?;
    capture.write(dir)?;
    let report = json!({"pairs":pairs,"independent_robots":pairs*2,"public_ticks":TICKS,"adapter":device.name,"backend":device.backend,"driver":device.driver_info,"workgroups":device.workgroups,"physical_bytes":device.state_bytes,"allocated_buffer_bytes":device.allocated_buffer_bytes,"epochs":epochs,"reference":native,"separate_bevy_worlds":separate});
    fs::write(dir.join("result.json"), serde_json::to_vec_pretty(&report)?)?;
    fs::rename(dir, output)?;
    println!("{report}");
    Ok(())
}
fn main() -> Result<()> {
    let args = std::env::args().skip(1).collect::<Vec<_>>();
    let [adapter, count, output] = args.as_slice() else {
        return Err("usage: mixed_robot_course ADAPTER PAIRS FRESH_DIRECTORY".into());
    };
    run(adapter, count.parse()?, Path::new(output))
}
