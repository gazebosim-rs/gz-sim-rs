// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Slow, level walking with the free-base humanoid. The SDF plugin sets joint
//! efforts in Bevy PreStep. Nothing in this recorder edits poses or velocities.
//! All paired foot measurements are [left, right], in world axes (+X forward).
use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::Parser;
use glam::DVec3;
use gz_physics::{BodyId, PhysicsBackend};
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BodyHandle, Name, PhysicsEngine, joint_posture::JointPostures, load_world_with_sdf_step,
    model_fidelity, reset_loaded_world, set_model_fidelity,
};
use serde::Serialize;
use std::{
    error::Error,
    fs::{self, File},
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::Duration,
};

#[path = "walking_robot/sensors.rs"]
mod sensors;
#[path = "walking_robot/strides.rs"]
mod strides;
#[cfg(test)]
#[path = "walking_robot/tests.rs"]
mod tests;
use sensors::{Robot, Sample};
use strides::Report;

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const BASE: &str = include_str!("../../../examples/humanoid_stand.sdf");
const STEPS: usize = 6;
const CYCLE: usize = 7000;
const TICKS: usize = CYCLE * STEPS + 2000;
const FRAME_PERIOD: usize = 50;
const LENGTH: f64 = 0.095;
// One newton of average vertical support over a 1 ms public interval.
const LOADED_NS: f64 = 0.001;

#[derive(Parser)]
#[command(about = "Walk three strides on a level floor and repeat after a world reset")]
struct Args {
    /// Fresh output directory for world.sdf, result.json, trace.jsonl and replay/.
    output: PathBuf,
}

fn world() -> String {
    // The standing gains excite a tick-to-tick roll oscillation when the
    // light foot is unloaded. Tune just the two ankle roll axes for swing.
    let robot = BASE.replace(
        r#"ankle_roll" reference="0" stiffness="800" damping="16""#,
        r#"ankle_roll" reference="0" stiffness="800" damping="6""#,
    );
    let gait = format!(
        concat!(
            "      <footsteps motion=\"walk\" lateral_m=\"0.100\" length_m=\"{}\" count=\"{}\" ",
            "placement_feedback=\"true\" support_relative=\"true\" recovery_landing=\"true\" ",
            "heading_gain=\"0.15\" lateral_correction_limit_m=\"0.014\"/>\n      <balance "
        ),
        LENGTH, STEPS,
    );
    robot.replace("      <balance ", &gait)
}
fn load(xml: &str) -> Result<Simulation> {
    Ok(load_world_with_sdf_step(
        xml,
        "walking_robot.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?)
}
impl Robot {
    fn bind(sim: &mut Simulation) -> Result<Self> {
        let robot = Self::bind_on(sim, &[])?;
        if sim.epoch() == 0 {
            sim.world_mut()
                .resource_mut::<PhysicsBackend>()
                .downcast_mut::<MultiFidelityBackend>()
                .ok_or("missing local physics")?
                .refine_foot_landings(&robot.feet, robot.grounds[0], 4)?;
        }
        Ok(robot)
    }
}
fn walk(
    sim: &mut Simulation,
    ticks: usize,
    mut record: impl FnMut(&Simulation, Sample) -> Result<()>,
) -> Result<()> {
    let robot = Robot::bind(sim)?;
    for tick in 0..=ticks {
        if tick > 0 {
            sim.step_exact(1)?;
        }
        record(sim, robot.sample(sim, tick)?)?;
    }
    Ok(())
}
fn run(output: &Path) -> Result<(Report, Vec<Sample>)> {
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    fs::create_dir(output)?;
    let xml = world();
    let sdf = sdformat::load_str(&xml, "walking_robot.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml)?;
    let mut trace = Vec::with_capacity(TICKS + 1);
    let mut frames = Vec::new();
    walk(&mut sim, TICKS, |sim, s| {
        if s.tick.is_multiple_of(FRAME_PERIOD) {
            frames.push(gz_sim_cli::primitive_frame(
                sim,
                &sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        trace.push(s);
        Ok(())
    })?;
    let mut report = Report::measure(&trace)?;
    reset_loaded_world(&mut sim, |_| ())?;
    walk(&mut sim, TICKS, |_, s| trace[s.tick].verify_repeat(&s))?;
    report.reset_verified = true;
    fs::write(output.join("world.sdf"), xml)?;
    let mut out = BufWriter::new(File::create(output.join("trace.jsonl"))?);
    for sample in trace.iter().step_by(FRAME_PERIOD) {
        serde_json::to_writer(&mut out, sample)?;
        out.write_all(b"\n")?;
    }
    out.flush()?;
    gz_sim_cli::export_archive(&output.join("replay"), Default::default(), frames)?;
    serde_json::to_writer_pretty(File::create(output.join("result.json"))?, &report)?;
    Ok((report, trace))
}

fn main() -> Result<()> {
    let args = Args::parse();
    let (report, _) = run(&args.output)?;
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
