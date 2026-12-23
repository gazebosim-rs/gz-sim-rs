// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Drive, sense, stop, reset and record a bounded local Rapier-backed wheel course.
use clap::Parser;
use gz_sim_cli::wheel_course::{Course, Result, WORLD, validate};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::PathBuf,
    time::Duration,
};

#[derive(Parser)]
#[command(
    about = "Run the lidar-stopped wheel course twice across reset; write gzweb recordings and timestamped observations"
)]
struct Args {
    /// New directory; existing output is never overwritten.
    output: PathBuf,
    /// Move the wall without changing the controller (metres from the initial robot).
    #[arg(long, default_value_t = 2.8)]
    obstacle_x: f64,
}
fn main() -> Result<()> {
    let args = Args::parse();
    if !args.obstacle_x.is_finite() || !(2.0..=2.8).contains(&args.obstacle_x) {
        return Err("--obstacle-x must be in 2.0..=2.8 metres".into());
    }
    bevy_tasks::ComputeTaskPool::get_or_init(|| {
        bevy_tasks::TaskPoolBuilder::new().num_threads(1).build()
    });
    let xml = WORLD.replace("2.8 0 0.6", &format!("{} 0 0.6", args.obstacle_x));
    let sdf = sdformat::load_str(&xml, "wheel_course.sdf", &sdformat::NoResources)?;
    let mut course = Course::new(&xml)?;
    std::fs::create_dir(&args.output)?;
    std::fs::write(args.output.join("world.sdf"), &xml)?;
    let visuals = gz_sim_cli::ArchiveVisuals::new(&course.simulation)?.with_viewer_lighting(true);
    let mut baseline = None;
    let mut stop_times = Vec::new();
    for epoch in 0..2 {
        let mut frames = vec![visuals.frame(&course.simulation, &sdf, "default", 1)?];
        let mut trace = Vec::new();
        let mut output = BufWriter::new(File::create_new(
            args.output.join(format!("observations-{epoch}.jsonl")),
        )?);
        for step in 1..=8000 {
            let observation = course.advance()?;
            serde_json::to_writer(&mut output, &observation)?;
            writeln!(output)?;
            trace.push(observation);
            if step % 20 == 0 {
                frames.push(visuals.frame(
                    &course.simulation,
                    &sdf,
                    "default",
                    frames.len() as u64 + 1,
                )?);
            }
        }
        output.flush()?;
        stop_times.push(validate(&trace, args.obstacle_x - 0.15)?);
        if baseline.as_ref().is_some_and(|prior| prior != &trace) {
            return Err("reset did not reproduce the recorded observations".into());
        }
        baseline = Some(trace);
        gz_sim_cli::export_archive_at(
            &args.output.join(format!("epoch-{epoch}")),
            visuals.files(),
            course.simulation.epoch(),
            Duration::ZERO,
            frames,
        )?;
        if epoch == 0 {
            course.reset()?;
        }
    }
    let result = serde_json::json!({"passed":true,"epochs":2,"stop_milliseconds":stop_times,"obstacle_x_m":args.obstacle_x,"reset_observations_equal":true,"final_observation":baseline.as_ref().and_then(|trace|trace.last())});
    std::fs::write(
        args.output.join("result.json"),
        serde_json::to_vec_pretty(&result)?,
    )?;
    println!("{result}");
    Ok(())
}
