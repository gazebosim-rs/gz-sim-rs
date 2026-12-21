// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Walk finite terrain, compare sensed foot placements, and reproduce each native run after reset.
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

#[path = "terrain_walk/changed.rs"]
mod changed;
#[path = "terrain_walk/comparison_view.rs"]
mod comparison_view;
#[path = "terrain_walk/course.rs"]
mod course;
#[path = "walking_robot/ground_reactions.rs"]
mod ground_reactions;
#[path = "terrain_walk/measure.rs"]
mod measure;
#[path = "walking_robot/recontact_sample.rs"]
mod recontact_sample;
#[path = "walking_robot/sensors.rs"]
mod sensors;
#[path = "soft_replay/mod.rs"]
mod soft_replay;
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
#[command(about = "Walk terrain courses and verify robot motion and ground contact after reset")]
struct Args {
    /// Fresh output directory with one recording per course.
    output: PathBuf,
    /// Build a synchronized millisecond replay from two return-peak probe directories.
    #[arg(long, action = clap::ArgAction::Set, num_args = 2, value_names = ["SHIPPING", "CANDIDATE"],
        conflicts_with_all = ["course", "landing_course", "landing_pair", "benchmark", "baseline_first", "tracked_first"])]
    compare_return_peak: Vec<PathBuf>,
    /// Show the landing foot load and the first 30 ms of sustained support.
    #[arg(long, requires = "compare_return_peak")]
    show_support: bool,
    /// Select a single course.
    #[arg(long)]
    course: Option<Course>,
    /// Generate an unseen step course for each seed and compare sensed and fixed gaits.
    #[arg(
        long,
        value_name = "U64",
        conflicts_with = "course",
        group = "landing_course"
    )]
    unseen_seed: Vec<u64>,
    /// Compare the original sensed walker with late-swing touchdown tracking.
    #[arg(long, requires = "unseen_seed", group = "landing_pair")]
    track_touchdown: bool,
    /// Compare tracked feet with a controller that cushions touchdown.
    #[arg(
        long,
        conflicts_with = "course",
        group = "landing_pair",
        requires = "landing_course"
    )]
    soft_touchdown: bool,
    /// Compare the softer gait with a load-guided transfer onto the landing foot.
    #[arg(long, group = "landing_pair", requires = "landing_course")]
    planted_transfer: bool,
    /// Compare weight transfer with motor cushioning when a foot loses contact and lands again.
    #[arg(long, group = "landing_pair", requires = "landing_course")]
    cushion_recontact: bool,
    /// Add one to four moving placements after the original eight-step course (one by default).
    #[arg(long, value_name = "EXTRA_STEPS", num_args = 0..=1, require_equals = true, default_missing_value = "1",
        value_parser = clap::value_parser!(u8).range(1..=4), requires_all = ["unseen_seed", "cushion_recontact"])]
    follow_through: Option<u8>,
    /// Record full-rate world-space normal and friction impulses per foot/support pair.
    #[arg(long, requires = "cushion_recontact")]
    ground_reactions: bool,
    /// Run the tracked walker first, or the softened walker for planted-transfer trials.
    #[arg(long, requires = "landing_pair")]
    tracked_first: bool,
    /// Run the baseline first in a planted or cushioned comparison.
    #[arg(long, requires = "landing_pair", conflicts_with_all = ["tracked_first", "soft_touchdown", "track_touchdown"])]
    baseline_first: bool,
    /// Recheck a landing patch after a 6 mm rise, 3 mm drop, or unchanged control.
    #[arg(long, conflicts_with_all = ["unseen_seed","course"],group="landing_course")]
    tread_change: Option<TreadChange>,
    /// Print wall time per physics tick separately from the recordings.
    #[arg(long)]
    benchmark: bool,
}
#[path = "terrain_walk/physics.rs"]
mod physics;
use physics::{bind, load};

#[derive(Clone, Copy, Default)]
struct WalkOptions {
    follow_through: Option<u8>,
    benchmark: bool,
    ground_reactions: bool,
}

fn walk(
    sim: &mut Simulation,
    course: Course,
    ticks: usize,
    options: WalkOptions,
    mut record: impl FnMut(&Simulation, Frame) -> Result<()>,
) -> Result<Option<StepTiming>> {
    let (robot, floor) = bind(sim, course)?;
    if options.ground_reactions {
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .downcast_mut::<MultiFidelityBackend>()
            .ok_or("missing local physics")?
            .set_record_foot_reactions(true)?;
    }
    let mut costs = Vec::new();
    for tick in 0..=ticks {
        if tick == changed::EDIT_MS + 1
            && let Some(change) = course.tread_change()
        {
            changed::edit(sim, change)?;
        }
        if course == Course::Drop && tick == DROP_TICK + 1 {
            let mut state = gz_sim_scene::model_state(sim, floor)?;
            state.translation[2] -= DROP_M;
            gz_sim_scene::set_model_state(sim, floor, state)?;
        }
        if tick > 0 {
            let start = options.benchmark.then(Instant::now);
            sim.step_exact(1)?;
            if let Some(start) = start {
                costs.push(start.elapsed().as_nanos());
            }
        }
        record(sim, Frame::observe(sim, &robot, tick)?)?;
    }
    Ok(StepTiming::measure(costs, course))
}

#[derive(Debug, Serialize)]
struct StepTiming {
    ticks: usize,
    p50_ns: u128,
    p95_ns: u128,
    p99_ns: u128,
    total_ns: u128,
    placement_ticks_ns: Vec<u128>,
}

impl StepTiming {
    fn measure(mut costs: Vec<u128>, course: Course) -> Option<Self> {
        let ticks = costs.len();
        if ticks == 0 {
            return None;
        }
        let placement_ticks_ns = costs
            .iter()
            .step_by(CYCLE)
            .take(course.step_count())
            .copied()
            .collect();
        costs.sort_unstable();
        Some(Self {
            ticks,
            p50_ns: costs[(ticks - 1) / 2],
            p95_ns: costs[(95 * ticks).div_ceil(100) - 1],
            p99_ns: costs[(99 * ticks).div_ceil(100) - 1],
            total_ns: costs.iter().sum(),
            placement_ticks_ns,
        })
    }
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
    simulate_capturing(
        output,
        course,
        WalkOptions {
            benchmark,
            ..Default::default()
        },
        xml,
        Pair::Fixed,
        |_, _, _| Ok(()),
    )
}

fn simulate_capturing(
    output: &Path,
    course: Course,
    options: WalkOptions,
    xml: String,
    comparison: Pair,
    capture: impl FnOnce(&Report, &[Frame], &[(String, String)]) -> Result<()>,
) -> Result<(Report, Vec<Frame>)> {
    let output = output.join(course.name());
    fs::create_dir(&output)?;
    // Leave the starting geometry available even if a generated walk fails.
    if course.senses_terrain().is_some() {
        fs::write(output.join("world.sdf"), &xml)?;
    }
    let sdf = sdformat::load_str(&xml, "terrain_walk.sdf", &sdformat::NoResources)?;
    let mut sim = load(&xml)?;
    let mut trace = Vec::with_capacity(course.ticks() + 1);
    let mut frames = Vec::new();
    let walked = walk(&mut sim, course, course.ticks(), options, |sim, s| {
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
    if matches!(comparison, Pair::Soft | Pair::Planted | Pair::Cushioned) {
        let out = BufWriter::new(File::create(output.join("contact-loads.jsonl"))?);
        measure::write_loads(out, &trace, comparison)?;
    }
    let measured = walked.and_then(|timing| {
        if let Some(timing) = timing {
            eprintln!("{} {timing:?}", course.name());
            serde_json::to_writer_pretty(File::create(output.join("timing.json"))?, &timing)?;
        }
        let mut report = Report::measure(course, &trace)?;
        reset_loaded_world(&mut sim, |_| ())?;
        walk(
            &mut sim,
            course,
            course.ticks(),
            WalkOptions {
                benchmark: false,
                ..options
            },
            |_, sample| trace[sample.robot.tick].verify_repeat(&sample),
        )?;
        report.reset_verified = true;
        Ok(report)
    });
    let report = match measured {
        Ok(report) => report,
        Err(err) => {
            if course.senses_terrain().is_some() && !frames.is_empty() {
                save_recording(&output, &trace, frames)?;
            }
            return Err(err);
        }
    };
    let comparison = capture(&report, &trace, &frames);
    save(&output, &xml, &trace, frames, &report)?;
    comparison?;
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
    if report.is_generated() {
        let file = BufWriter::new(File::create(output.join("touchdowns.jsonl"))?);
        report.write_touchdowns(file, trace)?;
    }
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
    if let [shipping, candidate] = args.compare_return_peak.as_slice() {
        return comparison_view::return_peak::write(
            &args.output,
            shipping,
            candidate,
            args.show_support,
        );
    }
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    if args
        .unseen_seed
        .iter()
        .enumerate()
        .any(|(i, seed)| args.unseen_seed[..i].contains(seed))
    {
        return Err("each unseen seed must be unique".into());
    }
    let comparison = if args.cushion_recontact {
        Pair::Cushioned
    } else if args.planted_transfer {
        Pair::Planted
    } else if args.soft_touchdown {
        Pair::Soft
    } else if args.track_touchdown {
        Pair::Tracking
    } else {
        Pair::Fixed
    };
    fs::create_dir(&args.output)?;
    let options = WalkOptions {
        follow_through: args.follow_through,
        benchmark: args.benchmark,
        ground_reactions: args.ground_reactions,
    };
    if let Some(change) = args.tread_change {
        let soft = Course::ChangingSoft { change };
        let courses = match comparison {
            Pair::Cushioned => [
                Course::ChangingPlanted { change },
                Course::ChangingCushioned { change },
            ],
            Pair::Planted => [soft, Course::ChangingPlanted { change }],
            Pair::Soft => [
                Course::Changing {
                    change,
                    refresh: true,
                },
                soft,
            ],
            _ => return changed::compare(&args.output, change, args.benchmark),
        };
        return compare_pair(
            &args.output,
            courses,
            comparison,
            args.tracked_first || args.baseline_first,
            options,
            Course::world,
        );
    }
    if !args.unseen_seed.is_empty() {
        return compare_seeds(
            &args.output,
            &args.unseen_seed,
            options,
            comparison,
            args.tracked_first || args.baseline_first,
            Course::world,
        );
    }
    for course in args.course.map_or_else(|| ALL.to_vec(), |c| vec![c]) {
        let (report, _) = run(&args.output, course, args.benchmark)?;
        println!("{}", serde_json::to_string_pretty(&report)?);
    }
    Ok(())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pair {
    Fixed,
    Tracking,
    Soft,
    Planted,
    Cushioned,
}

fn compare_seeds(
    output: &Path,
    seeds: &[u64],
    options: WalkOptions,
    pair: Pair,
    tracked_first: bool,
    world: fn(Course) -> String,
) -> Result<()> {
    let mut failures = Vec::new();
    for &seed in seeds {
        let path = output.join(format!("seed-{seed}"));
        fs::create_dir(&path)?;
        let sensed = Course::Unseen { seed, sensed: true };
        let courses = match pair {
            Pair::Fixed => [
                Course::Unseen {
                    seed,
                    sensed: false,
                },
                sensed,
            ],
            Pair::Tracking => [sensed, Course::Tracked { seed }],
            Pair::Soft => [Course::Tracked { seed }, Course::Softened { seed }],
            Pair::Cushioned => [false, true].map(|cushioned| match options.follow_through {
                Some(extra_steps) => Course::FollowThrough {
                    seed,
                    cushioned,
                    extra_steps,
                },
                None if cushioned => Course::Cushioned { seed },
                None => Course::Planted { seed },
            }),
            Pair::Planted => [Course::Softened { seed }, Course::Planted { seed }],
        };
        if let Err(e) = compare_pair(&path, courses, pair, tracked_first, options, world) {
            failures.extend(
                e.to_string()
                    .lines()
                    .map(|reason| format!("seed {seed} {reason}")),
            );
        }
    }
    if failures.is_empty() {
        Ok(())
    } else {
        Err(failures.join("\n").into())
    }
}

fn compare_pair(
    path: &Path,
    mut courses: [Course; 2],
    pair: Pair,
    tracked_first: bool,
    options: WalkOptions,
    world: fn(Course) -> String,
) -> Result<()> {
    let mut outcomes = Vec::new();
    let mut failures = Vec::new();
    let mut lanes = Vec::new();
    // Tracked is the candidate in the old comparison and the baseline in the soft comparison.
    let reverse = match pair {
        Pair::Soft | Pair::Planted | Pair::Cushioned => !tracked_first,
        _ => tracked_first,
    };
    if reverse {
        courses.reverse();
    }
    for course in courses {
        let trial = simulate_capturing(
            path,
            course,
            options,
            world(course),
            pair,
            |report, trace, frames| {
                if let Some(change) = course.tread_change() {
                    changed::first_reading(trace, change)?;
                }
                if pair != Pair::Fixed {
                    let mut views = comparison_view::capture(report, trace, frames)?;
                    if pair == Pair::Cushioned {
                        comparison_view::add_impact_history(
                            &mut views,
                            report,
                            trace,
                            course.step_count(),
                        );
                    }
                    lanes.push(views);
                }
                Ok(())
            },
        );
        match trial {
            Ok((report, trace)) => {
                println!("{}", serde_json::to_string_pretty(&report)?);
                outcomes.push((report, trace[0].clone()));
            }
            Err(err) => {
                let reason = format!("{}: {err}", course.name());
                fs::write(path.join(course.name()).join("failure.txt"), &reason)?;
                failures.push(reason);
            }
        }
    }
    if !failures.is_empty() {
        return Err(failures.join("\n").into());
    }
    if reverse {
        outcomes.reverse();
        lanes.reverse();
    }
    let [(base, start), (candidate, other_start)] = outcomes.as_slice() else {
        unreachable!("two successful runs")
    };
    start.verify_repeat(other_start)?;
    if let [a, b] = lanes.as_slice() {
        comparison_view::write(&path.join("comparison-replay"), a, b, pair)?;
    } else {
        let result = Report::compare_landings(base, candidate)?;
        serde_json::to_writer_pretty(File::create(path.join("comparison.json"))?, &result)?;
    }
    Ok(())
}

#[cfg(test)]
#[path = "terrain_walk/tests.rs"]
mod tests;

#[cfg(test)]
#[path = "terrain_walk/coverage_tests.rs"]
mod coverage_tests;
