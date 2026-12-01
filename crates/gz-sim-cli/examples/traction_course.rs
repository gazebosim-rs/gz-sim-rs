// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Drive a stock differential-drive robot across finite surfaces and measure loaded wheel slip.
#![allow(deprecated)]
use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::{Parser, ValueEnum};
use glam::{DQuat, DVec2, DVec3};
use gz_physics::{BodyId, PhysicsBackend};
use gz_physics_multifidelity::MultiFidelityBackend;
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, set_diff_drive_command};
use serde::Serialize;
use serde_json::{Value, json};
use std::{
    error::Error,
    fs::{self, File},
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::Instant,
};
#[path = "traction_course/braking.rs"]
mod braking;
#[path = "traction_course/course.rs"]
mod course;
#[path = "traction_course/sensing.rs"]
mod sensing;
#[path = "traction_course/turn_stop.rs"]
mod turn_stop;
use sensing::{Rig, Sample};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const END: u64 = 6500;

#[derive(Clone, Copy, Debug, ValueEnum, PartialEq, Eq, Serialize, serde::Deserialize)]
#[serde(rename_all = "kebab-case")]
enum Surface {
    Dry,
    Ice,
    LeftIce,
    RightIce,
    DryToIce,
    IceToDry,
    Stand,
}
#[derive(Clone, Copy, Debug, ValueEnum, PartialEq, Eq, Serialize, serde::Deserialize)]
#[serde(rename_all = "kebab-case")]
enum Motion {
    Forward,
    Reverse,
    Turn,
}

#[derive(Parser)]
struct Args {
    /// Fresh directory for the SDF, millisecond observations, outcome and gz-web-rs replay.
    output: PathBuf,
    #[arg(long, value_enum, default_value = "dry-to-ice")]
    surface: Surface,
    #[arg(long, value_enum, default_value = "forward")]
    motion: Motion,
    /// Cap drive commands when the measured loaded wheel is sliding.
    #[arg(long)]
    governor: bool,
    /// Two 0.5 ms physics and motor updates for each 1 ms external decision.
    #[arg(long)]
    half_step: bool,
    /// Reset the running simulator and compare every physical observation.
    #[arg(long)]
    verify_reset: bool,
    #[arg(long,default_value_t=1,value_parser=clap::value_parser!(u16).range(1..=64))]
    threads: u16,
    #[command(subcommand)]
    study: Option<braking::Study>,
}

struct Trial {
    samples: Vec<Sample>,
    frames: Vec<(String, String)>,
    costs: Vec<u64>,
}
fn advance(
    sim: &mut Simulation,
    rig: &Rig,
    end_ms: u64,
    command: [f64; 2],
    half: bool,
) -> Result<Sample> {
    set_diff_drive_command(sim, rig.id, command[0], command[1])?;
    sim.step_exact(1)?;
    let first = rig.observe(sim, end_ms)?;
    if half {
        sim.step_exact(1)?;
        let mut end = rig.observe(sim, end_ms)?;
        sensing::combine(&first, &mut end);
        Ok(end)
    } else {
        Ok(first)
    }
}

fn drive(sim: &mut Simulation, sdf: &sdformat::Sdf, args: &Args, record: bool) -> Result<Trial> {
    let rig = Rig::bind(sim)?;
    let mut samples = Vec::with_capacity(END as usize + 1);
    let mut frames = Vec::new();
    let mut costs = Vec::new();
    let mut s = rig.observe(sim, 0)?;
    for ms in 0..=END {
        if record && ms % 50 == 0 {
            frames.push(gz_sim_cli::primitive_frame(
                sim,
                sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        let command = course::command(course::demand(args.motion, ms), &s, args.governor);
        s.command = command;
        samples.push(s);
        if ms == END {
            break;
        }
        let start = Instant::now();
        s = advance(sim, &rig, ms + 1, command, args.half_step)?;
        costs.push(start.elapsed().as_nanos() as u64);
    }
    Ok(Trial {
        samples,
        frames,
        costs,
    })
}

fn summarize(args: &Args, trace: &[Sample]) -> Value {
    let first = &trace[0];
    let last = &trace[END as usize];
    let brake = &trace[3500];
    let xy = |s: &Sample| DVec2::from(s.axle_m);
    let mut slip = [0.; 2];
    let mut normal = [0.; 2];
    let mut exit = [None; 2];
    let mut err = 0_f64;
    let mut limited = 0;
    let mut path = 0.;
    let mut braking = 0.;
    for (prev, s) in trace.iter().zip(&trace[1..]) {
        let dist = xy(s).distance(xy(prev));
        path += dist;
        if s.ms > 3500 {
            braking += dist;
        }
        if prev.command != course::demand(args.motion, prev.ms) {
            limited += 1;
        }
        for i in 0..2 {
            let w = s.wheels[i];
            slip[i] += w.slip_m_s * 0.001;
            normal[i] += w.normal_ns;
            if w.exit_load_ns > 0.0001 && exit[i].is_none() {
                exit[i] = Some(s.ms);
            }
        }
        // Compare only at an actual encoder publication timestamp, in the initial axle frame.
        if s.encoder_ms == s.ms {
            let delta = xy(s) - xy(first);
            let q = DVec2::from_angle(-first.yaw_rad).rotate(delta);
            err = err.max(q.distance(DVec2::new(s.encoder_pose[0], s.encoder_pose[1])));
        }
    }
    let stop = trace[3500..]
        .windows(100)
        .find(|w| w.iter().all(|s| s.speed_m_s < 0.01))
        .map(|w| w[0].ms - 3500);
    json!({"surface":args.surface,"motion":args.motion,"governor":args.governor,"physics_step_ms":if args.half_step{0.5}else{1.},
        "loaded_slip_path_m":slip,"wheel_normal_impulse_ns":normal,"first_exit_load_ms":exit,
        "limited_ticks":limited,"axle_path_m":path,"braking_path_m":braking,"brake_forward_m_s":brake.forward_m_s,
        "stop_after_brake_ms":stop,"final_axle_displacement_m":(xy(last)-xy(first)).to_array(),
        "final_yaw_rad":last.yaw_rad-first.yaw_rad,"peak_encoder_position_error_m":err})
}

fn run(args: Args) -> Result<()> {
    if args.output.exists() {
        return Err("output already exists".into());
    }
    let parent = args
        .output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    let out = staging.path();
    ComputeTaskPool::get_or_init(|| {
        TaskPoolBuilder::new()
            .num_threads(usize::from(args.threads))
            .build()
    });
    let report = execute(&args, out, &course::world(&args))?;
    fs::create_dir(&args.output)?;
    fs::rename(out, &args.output)?;
    println!("{report}");
    Ok(())
}

fn verify_repeat(a: &[Sample], b: &[Sample]) -> Result<()> {
    if a.len() != b.len() {
        return Err("reset trial ended at a different time".into());
    }
    if let Some(i) = a.iter().zip(b).position(|(a, b)| a != b) {
        return Err(format!("public observations differ after reset at tick {i}").into());
    }
    Ok(())
}

fn execute(args: &Args, out: &Path, xml: &str) -> Result<Value> {
    let sdf = sdformat::load_str(xml, "traction.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        xml,
        "traction.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    if let Some(study) = &args.study {
        return braking::execute(study, args, out, xml, &sdf, &mut sim);
    }
    let mut trial = drive(&mut sim, &sdf, args, true)?;
    if args.verify_reset {
        sim.reset()?;
        let repeat = drive(&mut sim, &sdf, args, false)?;
        verify_repeat(&trial.samples, &repeat.samples)?;
    }
    fs::write(out.join("world.sdf"), xml)?;
    let mut writer = BufWriter::new(File::create(out.join("trace.jsonl"))?);
    for s in &trial.samples {
        serde_json::to_writer(&mut writer, s)?;
        writer.write_all(b"\n")?;
    }
    writer.flush()?;
    let report = summarize(args, &trial.samples);
    fs::write(out.join("result.json"), serde_json::to_vec_pretty(&report)?)?;
    trial.costs.sort_unstable();
    let percentile = |p: usize| trial.costs[(trial.costs.len() * p).div_ceil(100) - 1];
    fs::write(
        out.join("timings.json"),
        serde_json::to_vec_pretty(&json!({"p95_ns":percentile(95),"p99_ns":percentile(99)}))?,
    )?;
    gz_sim_cli::export_archive(&out.join("replay"), Default::default(), trial.frames)?;
    Ok(report)
}
fn main() -> Result<()> {
    run(Args::parse())
}

#[cfg(test)]
#[path = "traction_course/tests.rs"]
mod tests;
