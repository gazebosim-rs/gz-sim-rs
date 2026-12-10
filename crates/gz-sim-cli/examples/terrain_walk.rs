// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Six dynamic steps over finite terrain with a deterministic restart.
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

#[path = "terrain_walk/course.rs"]
mod course;
#[path = "terrain_walk/measure.rs"]
mod measure;
#[path = "walking_robot/sensors.rs"]
mod sensors;
use course::*;
use measure::{Frame, Report};
use sensors::{Robot, Sample};
use std::time::Instant;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const BASE: &str = include_str!("../../../examples/humanoid_stand.sdf");
const STEPS: usize = 6;
const CYCLE: usize = 3000;
const TICKS: usize = CYCLE * STEPS + 2000;
const FRAME_PERIOD: usize = 50;
const LENGTH: f64 = 0.095;
// One newton of average vertical support over a 1 ms public interval.
const LOADED_NS: f64 = 0.001;

#[derive(Parser)]
#[command(about = "Walk on six terrain courses, then verify each after reset")]
struct Args {
    /// Fresh output directory with one recording per course.
    output: PathBuf,
    /// Select a single course.
    #[arg(long)]
    course: Option<Course>,
    /// Print wall time per physics tick separately from the recordings.
    #[arg(long)]
    benchmark: bool,
}
fn load(xml: &str) -> Result<Simulation> {
    Ok(load_world_with_sdf_step(
        xml,
        "terrain_walk.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?)
}

fn bind(sim: &mut Simulation, course: Course) -> Result<(Robot, u64)> {
    let world = sim.world_mut();
    let mut query = world.query::<(&Name, &EntityId, Option<&BodyHandle>)>();
    let mut named = |name: &str| {
        query
            .iter(world)
            .find(|(n, _, _)| n.0 == name)
            .ok_or_else(|| format!("missing {name}"))
    };
    let floor = named("default::floor")?.1.get();
    let mut extra = Vec::new();
    for i in 1..course.decks().len() {
        extra.push(
            named(&format!("default::tile{i}::ground"))?
                .2
                .ok_or("missing support")?
                .id(),
        );
    }
    let robot = Robot::bind_on(sim, &extra)?;
    // The SDF reset restores the integration parameters captured at load.
    // Install the experiment's solver settings at the start of each epoch.
    {
        let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
        let native = backend
            .downcast_mut::<MultiFidelityBackend>()
            .ok_or("missing local physics")?;
        native.set_contact_linear_slop(0.0001)?;
        native.set_static_contact_frequency_hz(240.)?;
        native.refine_terrain_landings(&robot.feet, &robot.grounds, 4)?;
    }
    Ok((robot, floor))
}

fn walk(
    sim: &mut Simulation,
    course: Course,
    ticks: usize,
    benchmark: bool,
    mut record: impl FnMut(&Simulation, Frame) -> Result<()>,
) -> Result<()> {
    let (robot, floor) = bind(sim, course)?;
    let mut costs = Vec::new();
    for tick in 0..=ticks {
        if course == Course::Drop && tick == DROP_TICK + 1 {
            let mut state = gz_sim_scene::model_state(sim, floor)?;
            state.translation[2] -= DROP_M;
            gz_sim_scene::set_model_state(sim, floor, state)?;
        }
        if tick > 0 {
            let start = benchmark.then(Instant::now);
            sim.step_exact(1)?;
            if let Some(start) = start {
                costs.push(start.elapsed().as_nanos());
            }
        }
        record(sim, Frame::observe(sim, &robot, tick)?)?;
    }
    if !costs.is_empty() {
        costs.sort_unstable();
        eprintln!(
            "{} {} ticks, p50 {} ns, p95 {} ns, p99 {} ns, total {} ns",
            course.name(),
            ticks,
            costs[(ticks - 1) / 2],
            costs[(95 * ticks).div_ceil(100) - 1],
            costs[(99 * ticks).div_ceil(100) - 1],
            costs.iter().sum::<u128>()
        );
    }
    Ok(())
}

fn run(output: &Path, course: Course, benchmark: bool) -> Result<(Report, Vec<Frame>)> {
    let output = output.join(course.name());
    fs::create_dir(&output)?;
    let xml = course.world();
    let sdf = sdformat::load_str(&xml, "terrain_walk.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml)?;
    let mut trace = Vec::with_capacity(TICKS + 1);
    let mut frames = Vec::new();
    walk(&mut sim, course, TICKS, benchmark, |sim, s| {
        if s.robot.tick.is_multiple_of(FRAME_PERIOD) {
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
    let mut report = Report::measure(course, &trace)?;
    reset_loaded_world(&mut sim, |_| ())?;
    walk(&mut sim, course, TICKS, false, |_, s| {
        trace[s.robot.tick].verify_repeat(&s)
    })?;
    report.reset_verified = true;
    save(&output, &xml, &trace, frames, &report)?;
    Ok((report, trace))
}

fn save(
    output: &Path,
    xml: &str,
    trace: &[Frame],
    frames: Vec<(String, String)>,
    report: &Report,
) -> Result<()> {
    fs::write(output.join("world.sdf"), xml)?;
    let mut out = BufWriter::new(File::create(output.join("trace.jsonl"))?);
    write_trace(&mut out, trace)?;
    gz_sim_cli::export_archive(&output.join("replay"), Default::default(), frames)?;
    serde_json::to_writer_pretty(File::create(output.join("result.json"))?, report)?;
    Ok(())
}

fn write_trace(mut out: impl Write, trace: &[Frame]) -> Result<()> {
    for sample in trace.iter().step_by(FRAME_PERIOD) {
        serde_json::to_writer(&mut out, sample)?;
        out.write_all(b"\n")?;
    }
    out.flush()?;
    Ok(())
}
fn main() -> Result<()> {
    execute(Args::parse())
}

fn execute(args: Args) -> Result<()> {
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    fs::create_dir(&args.output)?;
    for course in args.course.map_or_else(|| ALL.to_vec(), |c| vec![c]) {
        let (report, _) = run(&args.output, course, args.benchmark)?;
        println!("{}", serde_json::to_string_pretty(&report)?);
    }
    Ok(())
}

#[cfg(test)]
#[path = "terrain_walk/tests.rs"]
mod tests;
