// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measure load-dependent slip from a suspended gripper with independent Vulkan and Rapier solves.
use clap::Parser;
use gz_physics_gpu::{FinitePad, ParallelGripperBatch, ParallelGripperLane};
use gz_sim_scene::{
    PhysicsEngine, WorldLoadOptions,
    gpu_scene::parallel_gripper::{observations, set_population_targets},
    load_world_on_adapter,
};
use serde_json::{Value, json};
use std::{
    error::Error,
    fs,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::Instant,
};
#[path = "gripper_slip_course/compliant.rs"]
mod compliant;
#[path = "gripper_slip_course/fixture.rs"]
mod fixture;
#[path = "gripper_slip_course/metrics.rs"]
mod metrics;
#[path = "gripper_slip_course/reference.rs"]
mod reference;
use fixture::{CASES, Case, END, START};
use metrics::{Sample, measure, quantile};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Parser)]
struct Args {
    /// Exact hardware Vulkan adapter name.
    adapter: String,
    /// Fresh directory for SDFs, observations, independent references and recordings.
    output: PathBuf,
    /// Run one named fixture. Omitting this runs the entire course.
    #[arg(long)]
    case: Option<String>,
    /// Rapier substeps per public millisecond.
    #[arg(long,default_value_t=16,value_parser=clap::value_parser!(u32).range(1..=128))]
    cpu_substeps: u32,
    /// Use the previously shipped free-prediction position update.
    #[arg(long)]
    legacy: bool,
    /// Frequency (Hz) of the CPU normal-contact response between moving bodies.
    #[arg(long,value_parser=clap::value_parser!(u32).range(1..=10000))]
    cpu_contact_hz: Option<u32>,
    /// Per-pad normal stiffness in N/m. Use together with --pad-damping.
    #[arg(long, requires = "pad_damping", conflicts_with = "legacy")]
    pad_stiffness: Option<f64>,
    /// Per-pad normal dashpot damping in N s/m.
    #[arg(long, requires = "pad_stiffness")]
    pad_damping: Option<f64>,
    /// Independent direct-force reference subdivisions per millisecond for finite-pad cases.
    #[arg(long, default_value_t=64, value_parser=clap::value_parser!(u32).range(4..=1024))]
    pad_substeps: u32,
}
fn run_case(args: &Args, case: Case, dir: &Path) -> Result<Value> {
    fs::create_dir(dir)?;
    let mut source = case.sdf();
    let pad = args
        .pad_stiffness
        .zip(args.pad_damping)
        .map(|(stiffness_n_m, damping_ns_m)| FinitePad {
            stiffness_n_m,
            damping_ns_m,
        });
    if let Some(m) = pad {
        source = source.replace("filename=\"gz-sim-gpu-batch-system\"", &format!(
            "filename=\"gz-sim-gpu-batch-system\" pad_stiffness_n_m=\"{}\" pad_damping_ns_m=\"{}\"", m.stiffness_n_m, m.damping_ns_m));
    } else if !args.legacy {
        source = source.replace(
            "filename=\"gz-sim-gpu-batch-system\"",
            "filename=\"gz-sim-gpu-batch-system\" grip_position_update=\"centered\"",
        );
    }
    fs::write(dir.join("world.sdf"), &source)?;
    let sdf = sdformat::load_str(&source, "slip.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_on_adapter(
        &source,
        "slip.sdf",
        "default",
        &sdformat::NoResources,
        WorldLoadOptions {
            engine: PhysicsEngine::GpuBatch,
            step: None,
            noise_seed: [0; 32],
            distributed_worker: None,
        },
        Some(&args.adapter),
    )?;
    let info = sim
        .world()
        .resource::<ParallelGripperBatch>()
        .device_info()
        .clone();
    let lane = *observations(&sim)?.next().unwrap().1;
    let mut cpu = match args.cpu_contact_hz {
        None => reference::Native::new(&lane, args.cpu_substeps as usize),
        Some(hz) => reference::Native::with_contact_frequency(
            &lane,
            args.cpu_substeps as usize,
            Some(f64::from(hz)),
        ),
    };
    let initial = Sample {
        pad_z_m: lane.position[0],
        jaw_x_m: [lane.position[1], lane.position[2]],
        ball_m: lane.ball,
        normal_ns: [0.; 3],
        upward_pad_ns: 0.,
    };
    let (q, b) = cpu.state();
    assert!(
        lane.position
            .into_iter()
            .zip(q)
            .all(|(a, b)| (a - b).abs() < 1e-15)
    );
    assert_eq!(lane.ball, b);
    assert_eq!((lane.friction[0], lane.ball_mass), (case.mu, case.mass));
    let mut direct = pad.map(|m| compliant::Reference::new(&lane, m));
    let mut compliant_samples = vec![initial];
    let mut histories = [
        vec![initial],
        vec![Sample {
            pad_z_m: q[0],
            jaw_x_m: [q[1], q[2]],
            ball_m: b,
            ..initial
        }],
    ];
    let first = gz_sim_cli::primitive_frame(&sim, &sdf, "default", 1)?;
    let mut cpu_frames = vec![cpu.frame(&first)?];
    let mut frames = vec![first];
    let mut trace = BufWriter::new(fs::File::create(dir.join("trace.jsonl"))?);
    let mut costs = [Vec::new(), Vec::new()];
    let mut max_path_error = 0_f64;
    let mut max_reaction_error = 0_f64;
    for tick in 1..=END {
        let action = case.action(tick);
        let start = Instant::now();
        set_population_targets(&mut sim, &[action])?;
        sim.step_exact(1)?;
        let l = *observations(&sim)?.next().unwrap().1;
        let gpu = Sample {
            pad_z_m: l.position[0],
            jaw_x_m: [l.position[1], l.position[2]],
            ball_m: l.ball,
            normal_ns: l.normal_impulse,
            upward_pad_ns: l.support_impulse.iter().sum(),
        };
        costs[0].push(start.elapsed().as_nanos() as u64);
        // Only the externally prescribed motor targets change between native steps.
        let inputs = ParallelGripperLane {
            target: l.target,
            ..lane
        };
        let start = Instant::now();
        let (normal_ns, upward_pad_ns) = cpu.step(&inputs);
        let (q, ball_m) = cpu.state();
        let native = Sample {
            pad_z_m: q[0],
            jaw_x_m: [q[1], q[2]],
            ball_m,
            normal_ns,
            upward_pad_ns,
        };
        costs[1].push(start.elapsed().as_nanos() as u64);
        max_path_error =
            max_path_error.max((gpu.ball_m[0] - ball_m[0]).hypot(gpu.ball_m[1] - ball_m[1]));
        max_reaction_error = max_reaction_error.max((gpu.upward_pad_ns - upward_pad_ns).abs());
        histories[0].push(gpu);
        histories[1].push(native);
        let mut row = json!({"tick":tick,"action_m":action,"gpu":gpu,"cpu":native});
        if let Some(reference) = &mut direct {
            let sample = reference.step(&inputs, args.pad_substeps);
            row["direct_pad_cpu"] = json!(sample);
            compliant_samples.push(sample);
        }
        serde_json::to_writer(&mut trace, &row)?;
        writeln!(trace)?;
        if tick % 10 == 0 {
            let frame =
                gz_sim_cli::primitive_frame(&sim, &sdf, "default", frames.len() as u64 + 1)?;
            cpu_frames.push(cpu.frame(&frame)?);
            frames.push(frame);
        }
    }
    trace.flush()?;
    gz_sim_cli::export_archive(&dir.join("replay"), Default::default(), frames)?;
    gz_sim_cli::export_archive(&dir.join("cpu-replay"), Default::default(), cpu_frames)?;
    let [gpu, cpu] = histories.each_ref().map(|rows| measure(rows));
    let timing = costs.map(
        |ns| json!({"p50_ns":quantile(&ns,50),"p95_ns":quantile(&ns,95),"p99_ns":quantile(&ns,99)}),
    );
    let mut result = json!({"case":case.name,"legacy":args.legacy,"adapter":info.name,"backend":info.backend,"mass_kg":case.mass,"mu":case.mu,"cpu_contact_hz":args.cpu_contact_hz.unwrap_or(30),"final_nominal_jaw_n":case.jaw_n,
        "ramp_ms":case.ramp_ms,"reclose_tick":case.catch,"open":case.open,"change_tick":START,"public_ticks":END,"cpu_substeps":args.cpu_substeps,
        "gpu":gpu,"cpu":cpu,"max_ball_path_difference_m":max_path_error,"max_tick_upward_pad_difference_ns":max_reaction_error,
        "timing_gpu_cpu":timing});
    if let Some(m) = pad {
        result["finite_pad"] = json!({"stiffness_n_m":m.stiffness_n_m,"damping_ns_m":m.damping_ns_m,
            "direct_cpu_substeps":args.pad_substeps, "direct_cpu":measure(&compliant_samples),
            "comparison":compliant::comparison(&histories[0], &compliant_samples, m, case)});
    }
    fs::write(dir.join("result.json"), serde_json::to_vec_pretty(&result)?)?;
    Ok(result)
}
fn main() -> Result<()> {
    let args = Args::parse();
    if args.output.try_exists()? {
        return Err("output directory already exists".into());
    }
    let cases = CASES
        .iter()
        .chain(fixture::STATIC.iter().filter(|_| args.case.is_some()))
        .filter(|c| args.case.as_ref().is_none_or(|s| s == c.name))
        .collect::<Vec<_>>();
    if cases.is_empty() {
        return Err("unknown case".into());
    }
    let parent = args
        .output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    let mut summary = Vec::new();
    for case in cases {
        summary.push(run_case(&args, *case, &staging.path().join(case.name))?);
    }
    fs::write(
        staging.path().join("summary.json"),
        serde_json::to_vec_pretty(&summary)?,
    )?;
    fs::create_dir(&args.output)?;
    fs::rename(staging.path(), &args.output)?;
    Ok(())
}
