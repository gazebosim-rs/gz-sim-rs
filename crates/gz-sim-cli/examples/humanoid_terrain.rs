// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Torque-controlled humanoid stepping from the floor onto a measured finite support.
#![allow(deprecated)]

use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::Parser;
use glam::{DQuat, DVec3};
use gz_physics::{BodyId, JointId, PhysicsBackend};
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BodyHandle, Name, PhysicsEngine, joint_posture::JointPostures, load_world_with_sdf_step,
    model_fidelity, set_model_fidelity,
};
use serde::Serialize;
use std::{
    error::Error,
    fs::File,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
};
#[path = "humanoid_terrain/error_control.rs"]
mod error_control;
#[path = "humanoid_terrain/landing.rs"]
mod landing;
#[path = "humanoid_terrain/placement.rs"]
mod placement;
#[path = "humanoid_terrain/pressure.rs"]
mod pressure;
#[path = "humanoid_terrain/pressure_view.rs"]
mod pressure_view;
#[path = "humanoid_terrain/reference.rs"]
mod reference;
#[path = "humanoid_terrain/transfer.rs"]
mod transfer;
use placement::Placement;
type Result<T> = std::result::Result<T, Box<dyn Error>>;
const BASE: &str = include_str!("../../../examples/humanoid_stand.sdf");
const EDGE: f64 = 0.160;
const SOLE_HALF: [f64; 3] = [0.1275, 0.058, 0.05];
#[derive(Parser)]
struct Args {
    /// Fresh directory for result.json, the complete 1 ms trace and native replay.
    output: PathBuf,
    /// Platform rise in millimeters, from 0 to 80 with up to three decimal places.
    #[arg(long, default_value = "5", value_parser = parse_height)]
    height_mm: f64,
    /// Signed lateral force at the chest in world Y.
    #[arg(long, default_value_t = 0., allow_hyphen_values = true)]
    push_n: f64,
    #[arg(long, default_value_t = 3380)]
    push_at: u64,
    #[arg(long, default_value_t = 80)]
    push_ticks: u64,
    #[arg(long,default_value_t=4,value_parser=clap::value_parser!(u16).range(1..=16))]
    steps: u16,
    #[arg(long,default_value_t=30000,value_parser=clap::value_parser!(u64).range(1..=120000))]
    ticks: u64,
    /// Explicitly require ordinary dynamic ownership throughout the trial.
    #[arg(long)]
    continuous: bool,
    #[arg(long,default_value_t=1,value_parser=clap::value_parser!(u32).range(1..=16))]
    reference_substeps: u32,
    /// Scale the five local error tolerances and compare nested grids after sampling inputs.
    #[arg(long,requires="continuous",conflicts_with_all=["auto_landing","auto_transfer","pressure_transfer","landing_window"])]
    error_control: Option<f64>,
    /// Apply step doubling only in START..END. Outside use the fixed reference grid.
    #[arg(long, requires = "error_control")]
    error_window: Option<landing::Window>,
    /// Maximum native substeps under error control (power of two, default 16).
    #[arg(long, requires = "error_control")]
    error_limit: Option<u32>,
    /// Refine only advancing solves in [start, end), measured in public clock ticks.
    #[arg(long, conflicts_with_all = ["auto_landing","auto_transfer"])]
    landing_window: Option<landing::Window>,
    /// Override the fixed grid inside the landing window, keeping reference-substeps outside.
    #[arg(long,requires_all=["landing_window","continuous"])]
    window_substeps: Option<u32>,
    /// Refine near an airborne foot approaching the terrain and through its first 10 ms of load.
    #[arg(long)]
    auto_landing: bool,
    /// Refine a threatened lateral transfer from single support until both feet share the load.
    #[arg(long, conflicts_with = "auto_landing")]
    auto_transfer: bool,
    /// Retain fine contact during a moving weight transfer while load lies near a sole edge.
    #[arg(long, conflicts_with_all = ["auto_transfer", "auto_landing", "landing_window"])]
    pressure_transfer: bool,
    /// Record contact-point loads and both feet's centers of pressure in pressure.jsonl and the replay.
    #[arg(long)]
    foot_pressure: bool,
    /// Write per-step wall-clock timing percentiles separately from deterministic results.
    #[arg(long)]
    timings: bool,
    #[arg(long,default_value_t=1,value_parser=clap::value_parser!(u16).range(1..=64))]
    threads: u16,
}

fn parse_height(raw: &str) -> std::result::Result<f64, &'static str> {
    let value = raw.strip_prefix('+').unwrap_or(raw);
    let (whole, fraction) = value.split_once('.').unwrap_or((value, ""));
    if whole.is_empty()
        || fraction.len() > 3
        || !whole
            .bytes()
            .chain(fraction.bytes())
            .all(|c| c.is_ascii_digit())
    {
        return Err("expected millimeters with up to three decimal places");
    }
    value
        .parse::<f64>()
        .ok()
        .filter(|h| *h <= 80.)
        .ok_or("platform height exceeds 80 mm")
}

// Existing whole-millimeter reports are read by integer-only consumers.
fn serialize_height<S: serde::Serializer>(
    height: &f64,
    serializer: S,
) -> std::result::Result<S::Ok, S::Error> {
    if height.fract() == 0. {
        serializer.serialize_u16(*height as u16)
    } else {
        serializer.serialize_f64(*height)
    }
}

fn course(args: &Args) -> Result<String> {
    let end = args
        .push_at
        .checked_add(args.push_ticks)
        .ok_or("push interval overflow")?;
    if !args.push_n.is_finite() || args.push_n != 0. && (args.push_ticks == 0 || end > args.ticks) {
        return Err("specify a finite push wholly contained in the trial".into());
    }
    if args.reference_substeps != 1 && !args.continuous {
        return Err("reference substeps require --continuous".into());
    }
    let footsteps = format!(
        concat!(
            "      <footsteps motion=\"walk\" lateral_m=\"0.100\" length_m=\"0.095\" ",
            "count=\"{}\" placement_feedback=\"true\" support_relative=\"true\" ",
            "recovery_landing=\"true\"/>\n      <balance ",
        ),
        args.steps,
    );
    landing::validate(args)?;
    let mut xml = BASE.replace("      <balance ", &footsteps);
    if args.height_mm > 0. {
        let height = args.height_mm * 0.001;
        let deck = format!(
            concat!(
                r#"<model name="sill"><static>true</static><link name="top">"#,
                "<pose>{center_x} 0 {center_z} 0 0 0</pose>",
                r#"<collision name="deck"><geometry><box><size>1.2 1 {height}</size>"#,
                r#"</box></geometry></collision><visual name="deck">"#,
                "<geometry><box><size>1.2 1 {height}</size></box></geometry>",
                "<material><diffuse>0.89 0.48 0.09 1</diffuse></material>",
                "</visual></link></model></world>",
            ),
            center_x = EDGE + 0.6,
            center_z = height * 0.5,
            height = height,
        );
        xml = xml.replace("</world>", &deck);
    }
    if args.push_n != 0. {
        let push = format!(
            r#"<plugin filename="gz-sim-scheduled-link-force-system" name="gz::sim::systems::ScheduledLinkForce"><force link="default::humanoid::chest" begin_tick="{}" end_tick="{end}" xyz="0 {} 0"/></plugin>"#,
            args.push_at, args.push_n
        );
        xml = xml.replace("</world>", &(push + "</world>"));
    }
    Ok(xml)
}

#[path = "humanoid_terrain/observation.rs"]
mod observation;
use observation::{Robot, Sample};

#[derive(Default, Serialize)]
struct ResultData {
    #[serde(serialize_with = "serialize_height")]
    height_mm: f64,
    push_n: f64,
    push_at: u64,
    push_ticks: u64,
    steps: u16,
    continuous: bool,
    reference_substeps: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    foot_pressure_policy: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    error_control: Option<error_control::Summary>,
    #[serde(skip_serializing_if = "Option::is_none")]
    window_substeps: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    override_window: Option<landing::Window>,
    dynamic_solves: u64,
    first_sill_load_tick: [Option<u64>; 2],
    first_fall: Option<u64>,
    placements: Vec<Placement>,
    crossed: bool,
    recovered: bool,
    terminal_double_support_ticks: u64,
    peak_tilt_rad: f64,
    max_joint_limit_excursion_rad: f64,
    loaded_slip_path_m: [f64; 2],
    peak_foot_vertical_impulse_ns: [f64; 2],
    last: Sample,
}
impl ResultData {
    fn update(&mut self, s: Sample) -> bool {
        let mut event = false;
        if self.first_fall.is_none() && s.fallen() {
            self.first_fall = Some(s.tick);
            event = true;
        }
        self.peak_tilt_rad = self.peak_tilt_rad.max(s.tilt_rad);
        self.max_joint_limit_excursion_rad = self
            .max_joint_limit_excursion_rad
            .max(s.max_joint_limit_excursion_rad);
        for i in 0..2 {
            let up = s.floor_impulse_ns[i] + s.sill_impulse_ns[i];
            self.peak_foot_vertical_impulse_ns[i] = self.peak_foot_vertical_impulse_ns[i].max(up);
            self.loaded_slip_path_m[i] += s.slip_speed_m_s[i] * 0.001;
            if self.first_sill_load_tick[i].is_none() && s.sill_impulse_ns[i] > 0.001 {
                self.first_sill_load_tick[i] = Some(s.tick);
                event = true;
            }
        }
        let stride = (s.tick / 7000) as usize;
        if let Some(placement) = self.placements.get_mut(stride) {
            placement.observe(s.tick % 7000, stride % 2, &s);
        }
        self.crossed = (0..2).all(|i| {
            s.rear_sole_x_m[i] > EDGE && (self.height_mm == 0. || s.sill_impulse_ns[i] > 0.001)
        });
        let balanced = (0..2).all(|i| s.floor_impulse_ns[i] + s.sill_impulse_ns[i] > 0.010);
        if balanced && s.tilt_rad < 0.15 && DVec3::from(s.velocity_m_s).length() < 0.05 {
            self.terminal_double_support_ticks += 1;
        } else {
            self.terminal_double_support_ticks = 0;
        }
        self.recovered = self.first_fall.is_none()
            && self.crossed
            && self.placements.iter().all(|p| p.landing_tick.is_some())
            && self.terminal_double_support_ticks >= 500;
        self.last = s;
        event
    }
}
fn run(args: &Args, dir: &Path) -> Result<ResultData> {
    let xml = course(args)?;
    std::fs::write(dir.join("world.sdf"), &xml)?;
    let sdf = sdformat::load_str(&xml, "humanoid_terrain.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        &xml,
        "humanoid_terrain.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let robot = Robot::bind(&sim, args.height_mm > 0.)?;
    let measure_pressure = args.foot_pressure || args.pressure_transfer;
    if measure_pressure {
        sim.world_mut()
            .insert_resource(robot.pressure_sensor(args.foot_pressure, args.pressure_transfer));
    }
    let mut pressure_output = if args.foot_pressure {
        Some(BufWriter::new(File::create(dir.join("pressure.jsonl"))?))
    } else {
        None
    };
    let mut pressure_markers = pressure_view::Markers::default();
    let mut errors = if let Some(control) = error_control::Control::new(args)? {
        sim.world_mut().insert_resource(control);
        Some(BufWriter::new(File::create(dir.join("step-errors.jsonl"))?))
    } else {
        None
    };
    reference::configure(
        &mut sim,
        args.window_substeps.unwrap_or(args.reference_substeps),
    )?;
    if args.continuous {
        set_model_fidelity(&mut sim, robot.id, ArticulationTier::Dynamic)?;
    }
    let mut report = ResultData {
        placements: (0..args.steps).map(|_| Placement::default()).collect(),
        height_mm: args.height_mm,
        push_n: args.push_n,
        push_at: args.push_at,
        push_ticks: args.push_ticks,
        steps: args.steps,
        continuous: args.continuous,
        reference_substeps: args.reference_substeps,
        window_substeps: args.window_substeps,
        override_window: args.window_substeps.and(args.landing_window),
        foot_pressure_policy: measure_pressure.then(|| pressure::policy(args)),
        ..Default::default()
    };
    let mut trace = BufWriter::new(File::create(dir.join("trace.jsonl"))?);
    let mut frames = Vec::new();
    let mut schedule = landing::Schedule::default();
    let mut last_cuts = 1;
    let mut costs = Vec::new();
    for tick in 0..=args.ticks {
        if model_fidelity(&sim, robot.id)? != ArticulationTier::Dynamic {
            return Err("walking robot lost its dynamic owner".into());
        }
        let s = robot.observe(&sim, tick, last_cuts > 1)?;
        serde_json::to_writer(&mut trace, &s)?;
        trace.write_all(b"\n")?;
        let cop = if let Some(output) = &mut pressure_output {
            let sensor = sim.world().resource::<pressure::FootPressure>();
            let record = sensor.record(&s);
            serde_json::to_writer(&mut *output, &record)?;
            output.write_all(b"\n")?;
            Some(record.cop_world_m)
        } else {
            None
        };
        let event = report.update(s);
        if landing::record_frame(args, tick, last_cuts, event, frames.len()) {
            let mut frame =
                gz_sim_cli::primitive_frame(&sim, &sdf, "default", frames.len() as u64 + 1)?;
            if let Some(cop) = cop {
                pressure_markers.annotate(&mut frame, cop)?;
            }
            frames.push(frame);
        }
        if tick < args.ticks {
            let start = args.timings.then(std::time::Instant::now);
            let cuts = schedule.next(args, &robot, &sim, &report.last)?;
            if args.reference_substeps > 1 || args.window_substeps.is_some() {
                sim.world_mut().resource_mut::<reference::Cuts>().0 = cuts;
            }
            sim.step_exact(1)?;
            let elapsed = start.map(|s| s.elapsed().as_nanos() as u64);
            let cuts = if let Some(out) = &mut errors {
                sim.world_mut()
                    .resource_mut::<error_control::Control>()
                    .record(out, tick, cuts)?
            } else {
                cuts
            };
            if let Some(ns) = elapsed {
                costs.push((cuts, ns));
            }
            last_cuts = cuts;
            report.dynamic_solves += 1;
        }
    }
    trace.flush()?;
    if let Some(mut out) = errors {
        out.flush()?;
        report.error_control = sim
            .world_mut()
            .remove_resource::<error_control::Control>()
            .map(|v| v.summary);
    }
    if let Some(mut output) = pressure_output {
        output.flush()?;
    }
    if args.auto_landing
        || args.auto_transfer
        || args.pressure_transfer
        || args.landing_window.is_some()
    {
        serde_json::to_writer_pretty(File::create(dir.join("landing.json"))?, &schedule)?;
    }
    if args.timings {
        serde_json::to_writer_pretty(
            File::create(dir.join("timings.json"))?,
            &landing::timings(&costs),
        )?;
    }
    gz_sim_cli::export_archive(&dir.join("replay"), Default::default(), frames)?;
    File::create(dir.join("result.json"))?.write_all(&serde_json::to_vec_pretty(&report)?)?;
    Ok(report)
}
fn publish(args: Args) -> Result<()> {
    ComputeTaskPool::get_or_init(|| {
        TaskPoolBuilder::new()
            .num_threads(usize::from(args.threads))
            .build()
    });
    if args.output.try_exists()? {
        return Err("output directory already exists".into());
    }
    let parent = args
        .output
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let staging = tempfile::tempdir_in(parent)?;
    let report = run(&args, staging.path())?;
    std::fs::create_dir(&args.output)?;
    std::fs::rename(staging.path(), &args.output)?;
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}

fn main() -> Result<()> {
    publish(Args::parse())
}

#[cfg(test)]
#[path = "humanoid_terrain/tests.rs"]
mod tests;

#[cfg(test)]
#[path = "humanoid_terrain/balance_tests.rs"]
mod balance_tests;
