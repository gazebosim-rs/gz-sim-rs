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
#[cfg(test)]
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
    /// Generate an unseen step course for each seed and compare sensed and fixed gaits.
    #[arg(long, value_name = "U64", conflicts_with = "course")]
    unseen_seed: Vec<u64>,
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
        if matches!(course, Course::Unseen { .. }) {
            // PreStep computes its placement on the first tick of each cycle.
            let samples = costs
                .iter()
                .step_by(CYCLE)
                .take(course.step_count())
                .collect::<Vec<_>>();
            eprintln!(
                "{} first tick of each placement, ns {samples:?}",
                course.name()
            );
        }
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
    simulate(output, course, benchmark, course.world())
}

fn simulate(
    output: &Path,
    course: Course,
    benchmark: bool,
    xml: String,
) -> Result<(Report, Vec<Frame>)> {
    let output = output.join(course.name());
    fs::create_dir(&output)?;
    // Leave the starting geometry available even if a generated walk fails.
    if matches!(course, Course::Unseen { .. }) {
        fs::write(output.join("world.sdf"), &xml)?;
    }
    let sdf = sdformat::load_str(&xml, "terrain_walk.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml)?;
    let mut trace = Vec::with_capacity(course.ticks() + 1);
    let mut frames = Vec::new();
    let walked = walk(&mut sim, course, course.ticks(), benchmark, |sim, s| {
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
    });
    let measured = walked.and_then(|()| {
        let mut report = Report::measure(course, &trace)?;
        reset_loaded_world(&mut sim, |_| ())?;
        walk(&mut sim, course, course.ticks(), false, |_, sample| {
            trace[sample.robot.tick].verify_repeat(&sample)
        })?;
        report.reset_verified = true;
        Ok(report)
    });
    let report = match measured {
        Ok(report) => report,
        Err(err) => {
            if matches!(course, Course::Unseen { .. }) && !frames.is_empty() {
                save_recording(&output, &trace, frames)?;
            }
            return Err(err);
        }
    };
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
    save_recording(output, trace, frames)?;
    serde_json::to_writer_pretty(File::create(output.join("result.json"))?, report)?;
    Ok(())
}

fn save_recording(output: &Path, trace: &[Frame], frames: Vec<(String, String)>) -> Result<()> {
    let mut out = BufWriter::new(File::create(output.join("trace.jsonl"))?);
    write_trace(&mut out, trace)?;
    gz_sim_cli::export_archive(&output.join("replay"), Default::default(), frames)?;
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
    if args
        .unseen_seed
        .iter()
        .enumerate()
        .any(|(i, seed)| args.unseen_seed[..i].contains(seed))
    {
        return Err("each unseen seed must be unique".into());
    }
    fs::create_dir(&args.output)?;
    if !args.unseen_seed.is_empty() {
        return compare_seeds(
            &args.output,
            &args.unseen_seed,
            args.benchmark,
            Course::world,
        );
    }
    for course in args.course.map_or_else(|| ALL.to_vec(), |c| vec![c]) {
        let (report, _) = run(&args.output, course, args.benchmark)?;
        println!("{}", serde_json::to_string_pretty(&report)?);
    }
    Ok(())
}

fn compare_seeds(
    output: &Path,
    seeds: &[u64],
    benchmark: bool,
    world: fn(Course) -> String,
) -> Result<()> {
    let mut failures = Vec::new();
    for &seed in seeds {
        let path = output.join(format!("seed-{seed}"));
        fs::create_dir(&path)?;
        let mut pair = Vec::new();
        for sensed in [false, true] {
            let course = Course::Unseen { seed, sensed };
            match simulate(&path, course, benchmark, world(course)) {
                Ok((report, trace)) => {
                    println!("{}", serde_json::to_string_pretty(&report)?);
                    pair.push((report, trace[0].clone()));
                }
                Err(err) => {
                    let reason = format!("seed {seed} {}: {err}", course.name());
                    fs::write(path.join(course.name()).join("failure.txt"), &reason)?;
                    failures.push(reason);
                }
            }
        }
        if let [(fixed, start_fixed), (sensed, start_sensed)] = pair.as_slice() {
            start_fixed.verify_repeat(start_sensed)?;
            let output = Report::compare_landings(fixed, sensed)?;
            serde_json::to_writer_pretty(File::create(path.join("comparison.json"))?, &output)?;
        }
    }
    if !failures.is_empty() {
        return Err(failures.join("\n").into());
    }
    Ok(())
}

#[cfg(test)]
#[path = "terrain_walk/tests.rs"]
mod tests;
