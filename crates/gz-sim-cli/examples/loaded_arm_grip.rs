// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Weigh and accelerate centered parcels with two opposed, force-controlled fingers.
#[path = "closed_loop_carry/payload.rs"]
mod payload;
// The released rig also supplies recovery and fine-clock controls to the other gripper courses.
#[allow(dead_code, unused_imports)]
#[path = "regrasp_setdown/rig.rs"]
mod rig;

use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::Parser;
use gz_sim_core::Simulation;
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use serde::Serialize;
use std::{
    error::Error,
    fs,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    time::Duration,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const GRAVITY: f64 = 9.81;
const ACCELERATION: f64 = 2.;
const MU: f64 = 0.5;
// The centered parcel presents 20 x 24 mm to each pad while the two faces fully overlap.
const FACE_M2: f64 = 0.020 * 0.024;
const ARM_MASS: f64 = 0.4 + 2. * 0.08;
const LIFT: u32 = 500;
const PRELOAD: u32 = 750;
const RELEASE: u32 = 1350;
const END: u32 = 2300;
const SUSTAIN: usize = 5;

#[derive(Parser)]
struct Args {
    /// A new directory for the SDFs, force traces and native gz-web-rs recordings.
    output: PathBuf,
    /// Reset each native world and compare every physical and actuator observation.
    #[arg(long)]
    verify_reset: bool,
}

#[derive(Clone, Copy)]
enum Trial {
    Steady,
    Drop,
    Slip,
    Hold,
    Release,
}

impl Trial {
    fn name(self) -> &'static str {
        match self {
            Self::Steady => "steady",
            Self::Drop => "drop",
            Self::Slip => "slip",
            Self::Hold => "hold",
            Self::Release => "release",
        }
    }

    fn acceleration(self, boundary: u32) -> f64 {
        if matches!(self, Self::Steady) && boundary >= PRELOAD {
            0.
        } else {
            ACCELERATION
        }
    }

    fn end(self) -> u32 {
        if matches!(self, Self::Release) {
            2700
        } else {
            END
        }
    }

    fn fraction(self) -> f64 {
        match self {
            Self::Drop => 0.25,
            Self::Slip | Self::Steady => 0.95,
            Self::Hold => 1.05,
            Self::Release => 1.5,
        }
    }
}

fn centered_world(mass: f64) -> Result<String> {
    let mut xml = rig::world(0.2, false, 0., 0., 0.19, false)?.replace(
        "<!-- The two half-width slabs weigh 40 g on the left and 160 g on the right. -->",
        "<!-- Uniform-density centered parcel. -->",
    );
    set_centered_inertia(&mut xml, mass)?;
    Ok(xml)
}

fn set_centered_inertia(xml: &mut String, mass: f64) -> Result<()> {
    let parsed = roxmltree::Document::parse(xml)?;
    let inertial = parsed
        .descendants()
        .find(|n| n.has_tag_name("model") && n.attribute("name") == Some("parcel"))
        .and_then(|parcel| parcel.descendants().find(|n| n.has_tag_name("inertial")))
        .ok_or("released carry fixture requires a rigid parcel")?;
    let [x, y, z]: [f64; 3] = [0.030, 0.020, 0.024];
    let [ixx, iyy, izz] = [y * y + z * z, x * x + z * z, x * x + y * y].map(|sum| mass * sum / 12.);
    xml.replace_range(inertial.range(), &format!(
        "<inertial><mass>{mass}</mass><inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia></inertial>"));
    Ok(())
}

#[derive(Clone, Serialize, PartialEq)]
struct Sample {
    tick: u32,
    pad_z_m: f64,
    pad_vz_m_s: f64,
    parcel_z_m: f64,
    parcel_vz_m_s: f64,
    normal_n: [f64; 2],
    vertical_n: [f64; 2],
    receiver_n: f64,
    other_vertical_n: f64,
    jaw_command_n: f64,
    lift_command_n: f64,
}

impl Sample {
    fn from_reading(tick: u32, r: rig::Reading, jaw_command_n: f64, lift_command_n: f64) -> Self {
        Self {
            tick,
            pad_z_m: r.pad_z,
            pad_vz_m_s: r.pad_v,
            parcel_z_m: r.parcel_com[2],
            parcel_vz_m_s: r.parcel_velocity[2],
            normal_n: r.jaw,
            vertical_n: r.pad_vertical,
            receiver_n: r.receiver_vertical,
            other_vertical_n: r.other_vertical,
            jaw_command_n,
            lift_command_n,
        }
    }

    fn relative_height(&self) -> f64 {
        self.parcel_z_m - self.pad_z_m
    }
}

struct Episode {
    trace: Vec<Sample>,
    frames: Vec<(String, String)>,
}

fn lift_load(mass: f64) -> f64 {
    mass * (GRAVITY + ACCELERATION)
}

fn jaw_force(case: Trial, mass: f64, boundary: u32) -> f64 {
    if matches!(case, Trial::Release) && boundary >= RELEASE {
        return -3.5;
    }
    let ratio = if boundary < PRELOAD {
        2.
    } else {
        case.fraction()
    };
    ratio * lift_load(mass) / (2. * MU)
}

fn episode(
    case: Trial,
    mass: f64,
    sim: &mut Simulation,
    sdf: &sdformat::Sdf,
    visual: &gz_sim_cli::ArchiveVisuals,
    record: bool,
) -> Result<Episode> {
    let rig = rig::Rig::with_offset(sim, 0.);
    let mut trace = Vec::with_capacity(case.end() as usize + 1);
    let mut frames = Vec::new();
    trace.push(Sample::from_reading(0, rig.read(sim), 0., 0.));
    if record {
        frames.push(visual.frame(sim, sdf, "default", 1)?);
    }
    for tick in 1..=case.end() {
        let boundary = tick - 1;
        let jaw = jaw_force(case, mass, boundary);
        let lift = if boundary >= LIFT {
            (ARM_MASS + mass) * (GRAVITY + case.acceleration(boundary))
        } else {
            0.
        };
        rig.drive(sim, [jaw; 2], lift)?;
        sim.step_exact(1)?;
        trace.push(Sample::from_reading(tick, rig.read(sim), jaw, lift));
        if record && tick % 10 == 0 {
            frames.push(visual.frame(sim, sdf, "default", frames.len() as u64 + 1)?);
        }
    }
    Ok(Episode { trace, frames })
}

#[derive(Serialize)]
struct Report {
    name: String,
    mass_kg: f64,
    mu: f64,
    nominal_area_m2: f64,
    gravity_m_s2: f64,
    acceleration_m_s2: f64,
    dt_s: f64,
    lift_tick: u32,
    preload_tick: u32,
    release_tick: Option<u32>,
    command_per_finger_n: f64,
    predicted_per_finger_n: f64,
    nominal_pressure_pa: f64,
    mean_normal_n: [f64; 2],
    mean_nominal_pressure_pa: [f64; 2],
    mean_force_window_ticks: [u32; 2],
    pad_speed_at_preload_m_s: f64,
    max_relative_drop_m: f64,
    slip_tick: Option<u32>,
    loss_tick: Option<u32>,
    landing_tick: Option<u32>,
    outcome: &'static str,
}

fn first_sustained(rows: &[Sample], predicate: impl Fn(&Sample) -> bool) -> Option<u32> {
    rows.windows(SUSTAIN)
        .find(|w| w.iter().all(&predicate))
        .map(|w| w[0].tick)
}

fn summarize(name: String, case: Trial, mass: f64, trace: &[Sample]) -> Report {
    let baseline = trace[PRELOAD as usize].relative_height();
    let measured = &trace[PRELOAD as usize + 1..];
    let release_tick = matches!(case, Trial::Release).then_some(RELEASE);
    let before_release = &trace[PRELOAD as usize + 1..=release_tick.unwrap_or(END) as usize];
    let drop = |s: &Sample| baseline - s.relative_height();
    let slip_tick = first_sustained(before_release, |s| {
        drop(s) >= 0.0005 && s.pad_vz_m_s - s.parcel_vz_m_s >= 0.003
    });
    let loss_tick = first_sustained(measured, |s| s.normal_n.iter().all(|&n| n < 0.005));
    let landing_tick = first_sustained(measured, |s| s.receiver_n > 0.10 * mass * GRAVITY);
    let outcome = match (release_tick, loss_tick, slip_tick) {
        (Some(open), Some(loss), None) if loss > open => "released",
        (_, Some(_), _) => "dropped",
        (_, _, Some(_)) => "slipped",
        _ => "held",
    };
    // Average 20–40 ms after reducing the jaw command, before a falling parcel leaves the jaws.
    let window = &trace[(PRELOAD + 101) as usize..=(PRELOAD + 200) as usize];
    let mean_normal_n = std::array::from_fn(|i| {
        window.iter().map(|s| s.normal_n[i]).sum::<f64>() / window.len() as f64
    });
    let command_per_finger_n = jaw_force(case, mass, PRELOAD);
    Report {
        name,
        mass_kg: mass,
        mu: MU,
        nominal_area_m2: FACE_M2,
        gravity_m_s2: GRAVITY,
        acceleration_m_s2: case.acceleration(PRELOAD),
        dt_s: rig::DT.as_secs_f64(),
        lift_tick: LIFT,
        preload_tick: PRELOAD,
        release_tick,
        command_per_finger_n,
        predicted_per_finger_n: mass * (GRAVITY + case.acceleration(PRELOAD)) / (2. * MU),
        nominal_pressure_pa: command_per_finger_n / FACE_M2,
        mean_normal_n,
        mean_nominal_pressure_pa: mean_normal_n.map(|n| n / FACE_M2),
        mean_force_window_ticks: [window[0].tick, window[window.len() - 1].tick],
        pad_speed_at_preload_m_s: trace[PRELOAD as usize].pad_vz_m_s,
        max_relative_drop_m: before_release.iter().map(drop).fold(0., f64::max),
        slip_tick,
        loss_tick,
        landing_tick,
        outcome,
    }
}

fn validate(case: Trial, report: &Report) -> Result<()> {
    let landed = report.landing_tick.is_some();
    let expected = match case {
        Trial::Hold | Trial::Steady => report.outcome == "held" && !landed,
        Trial::Slip => report.outcome == "slipped" && !landed,
        Trial::Drop => report.outcome == "dropped" && landed,
        Trial::Release => report.outcome == "released" && landed,
    };
    // The common approach accelerates for 50 ms before the preload changes.
    // Reject stationary grasp trials or a simulated load unrelated to the motor effort.
    if !expected
        || !(0.098..=0.102).contains(&report.pad_speed_at_preload_m_s)
        || report
            .mean_normal_n
            .iter()
            .any(|&n| !(0.97..=1.03).contains(&(n / report.command_per_finger_n)))
    {
        return Err(format!(
            "{}: failed moving grasp checks: {}",
            report.name,
            serde_json::to_string(report)?
        )
        .into());
    }
    Ok(())
}

fn run_case(out: &Path, grams: u32, case: Trial, reset: bool) -> Result<Report> {
    let name = format!("{grams}g-{}", case.name());
    let dir = out.join(&name);
    fs::create_dir(&dir)?;
    let mass = f64::from(grams) * 0.001;
    let xml = centered_world(mass)?;
    simulate_case(&dir, name, case, mass, &xml, reset)
}

fn verify_repeat(expected: &[Sample], actual: &[Sample]) -> Result<()> {
    if expected.len() != actual.len() {
        return Err("reset trace length changed".into());
    }
    if let Some(tick) = expected.iter().zip(actual).position(|(a, b)| a != b) {
        return Err(format!("reset diverged at tick {tick}").into());
    }
    Ok(())
}

fn write_trace(mut writer: impl Write, trace: &[Sample]) -> Result<()> {
    for sample in trace {
        serde_json::to_writer(&mut writer, sample)?;
        writer.write_all(b"\n")?;
    }
    Ok(writer.flush()?)
}

fn simulate_case(
    dir: &Path,
    name: String,
    case: Trial,
    mass: f64,
    xml: &str,
    reset: bool,
) -> Result<Report> {
    let sdf = sdformat::load_str(xml, "world.sdf", &sdformat::NoResources)?;
    let mut sim = load_world_with_sdf_step(
        xml,
        "world.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let visual = gz_sim_cli::ArchiveVisuals::new(&sim)?;
    if sim.step_duration() != rig::DT {
        return Err("carry fixture clock changed".into());
    }
    let e = episode(case, mass, &mut sim, &sdf, &visual, true)?;
    let report = summarize(name, case, mass, &e.trace);
    validate(case, &report)?;
    gz_sim_cli::export_archive_at(
        &dir.join("replay"),
        visual.files(),
        sim.epoch(),
        Duration::ZERO,
        e.frames,
    )?;
    if reset {
        sim.reset()?;
        let repeat = episode(case, mass, &mut sim, &sdf, &visual, false)?;
        verify_repeat(&e.trace, &repeat.trace)?;
    }
    write_trace(
        BufWriter::new(fs::File::create(dir.join("trace.jsonl"))?),
        &e.trace,
    )?;
    fs::write(dir.join("world.sdf"), xml)?;
    fs::write(dir.join("result.json"), serde_json::to_vec_pretty(&report)?)?;
    Ok(report)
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
    let temp = tempfile::tempdir_in(parent)?;
    let mut reports = Vec::new();
    for grams in [100, 200, 400] {
        for case in [Trial::Drop, Trial::Slip, Trial::Hold, Trial::Release] {
            reports.push(run_case(temp.path(), grams, case, args.verify_reset)?);
        }
    }
    reports.push(run_case(
        temp.path(),
        200,
        Trial::Steady,
        args.verify_reset,
    )?);
    let summary = serde_json::json!({"cases":reports,"verified_reset":args.verify_reset});
    fs::write(
        temp.path().join("result.json"),
        serde_json::to_vec_pretty(&summary)?,
    )?;
    fs::create_dir(&args.output)?;
    fs::rename(temp.path(), &args.output)?;
    println!("{}", serde_json::to_string_pretty(&summary)?);
    Ok(())
}

fn main() -> Result<()> {
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    run(Args::parse())
}

#[cfg(test)]
#[path = "loaded_arm_grip/tests.rs"]
mod tests;
