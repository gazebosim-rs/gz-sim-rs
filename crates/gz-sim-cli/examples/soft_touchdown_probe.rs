// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measure how changing one swing or weight transfer redistributes native ground impulses.
use bevy_tasks::{ComputeTaskPool, TaskPoolBuilder};
use clap::Parser;
use glam::DVec3;
use gz_physics::{BodyId, PhysicsBackend};
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BodyHandle, Name, PhysicsEngine, joint_posture::JointPostures, load_world_with_sdf_step,
    model_fidelity, set_model_fidelity,
};
use serde::Serialize;
use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    time::Duration,
};

#[path = "soft_touchdown_probe/contact.rs"]
mod contact;
#[path = "verify_footholds/soft/continuity.rs"]
mod continuity;
#[allow(dead_code)]
#[path = "terrain_walk/course.rs"]
mod course;
#[path = "walking_robot/ground_reactions.rs"]
mod ground_reactions;
#[path = "soft_touchdown_probe/peak.rs"]
mod peak;
#[path = "terrain_walk/physics.rs"]
mod physics;
#[path = "soft_touchdown_probe/planted.rs"]
mod planted;
#[path = "soft_touchdown_probe/recontact.rs"]
mod recontact;
#[path = "walking_robot/recontact_sample.rs"]
mod recontact_sample;
#[path = "terrain_landing_probe/recording.rs"]
mod recording;
#[path = "walking_robot/sensors.rs"]
mod sensors;
#[path = "verify_footholds/soft/transfer.rs"]
mod transfer;
#[path = "soft_touchdown_probe/vectors.rs"]
mod vectors;
use contact::{Observation, Window};
use course::*;
use sensors::{Robot, Sample};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const BASE: &str = include_str!("../../../examples/humanoid_stand.sdf");
const STEPS: usize = 6;
const CYCLE: usize = 3000;
const LENGTH: f64 = 0.095;
const LOADED_NS: f64 = 0.001;

#[derive(Parser)]
#[command(about = "Compare two gait policies from identical native robot states")]
struct Args {
    /// Fresh directory for two paired native recordings and their 1 ms ground reactions.
    output: PathBuf,
    /// Keep the softer approach and enable planted transfer after the first ground load.
    #[arg(long)]
    planted_transfer: bool,
    /// Keep planted transfer through first loss of load, then change this step only.
    #[arg(long, group = "return_cases", conflicts_with = "planted_transfer")]
    return_impact: bool,
    /// Record a matched return on the selected terrain (default 1559, step eight).
    #[arg(long, value_enum, num_args = 0..=1, require_equals = true,
        group = "return_cases", default_missing_value = "1559", conflicts_with_all = ["return_impact", "planted_transfer"])]
    return_peak: Option<peak::CaseId>,
    /// Record world-space normal and friction impulses and compare with body momentum.
    #[arg(long, requires = "return_cases")]
    ground_reactions: bool,
    /// Check the incoming state and compare with an earlier --return-peak result.json.
    #[arg(long, requires = "return_peak")]
    reference: Option<PathBuf>,
}

#[derive(Clone, Copy)]
enum Change {
    Approach,
    Transfer,
    Return,
}

struct Trial {
    native: Vec<Sample>,
    rows: Vec<Observation>,
    liftoff: usize,
    landing: usize,
}
impl Trial {
    fn first(&self) -> usize {
        self.rows[0].tick_ms
    }
    fn state(&self, tick: usize) -> &Sample {
        &self.native[tick - self.first()]
    }
    fn landing_report(&self, common: usize, side: usize) -> Result<serde_json::Value> {
        let (a, b) = (self.landing - self.first(), common - self.first());
        Ok(serde_json::json!({
            "landing_ms":self.landing,"incoming":self.rows[a-1],"first_loaded":self.rows[a],
            "touchdown_error_m":self.rows[a].foot_positions_m[side][0]-self.rows[a].target_x_m.ok_or("missing current target")?,
            "first_20_ms":Window::measure(&self.rows,a,20,side)?,
            "first_100_ms":Window::measure(&self.rows,a,100,side)?,
            "common_100_ms":Window::measure(&self.rows,b,100,side)?,
            "lift_to_landing_ms":self.landing-self.liftoff,
        }))
    }
}

#[cfg(test)]
fn simulate(
    path: &Path,
    course: Course,
    step: usize,
    reference: Option<(Change, &Trial)>,
) -> Result<Trial> {
    record_trial(path, course, step, reference, None, false)
}

fn record_trial(
    path: &Path,
    course: Course,
    step: usize,
    reference: Option<(Change, &Trial)>,
    mut peak: Option<&mut peak::Capture>,
    ground_reactions: bool,
) -> Result<Trial> {
    let xml = course.world();
    let sdf = sdformat::load_str(&xml, "soft_touchdown_probe.sdf", &sdformat::NoResources)?;
    let mut sim = physics::load(&xml)?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    if ground_reactions {
        vectors::enable(&mut sim)?;
    }
    let side = 1 - (step - 1) % 2;
    let split = reference
        .map(|(change, trial)| -> Result<_> {
            let tick = match change {
                Change::Approach => trial.liftoff,
                Change::Transfer => trial.landing,
                Change::Return => recontact::first_unload(trial, side)?,
            };
            Ok((tick, change, trial))
        })
        .transpose()?;
    let start = (step - 1) * CYCLE;
    fs::create_dir(path)?;
    fs::write(path.join("world.sdf"), xml)?;
    let mut rows = Vec::with_capacity(CYCLE);
    let mut native = Vec::with_capacity(CYCLE);
    let mut frames = Vec::new();
    for tick in 0..start + CYCLE {
        if tick == physics::EDIT_MS + 1
            && let Some(change) = course.tread_change()
        {
            physics::edit(&mut sim, change)?;
        }
        if tick > 0 {
            sim.step_exact(1)?;
        }
        let period = if tick < start { 50 } else { 5 };
        let capture = if let Some(capture) = &peak {
            capture.clip().contains(&tick)
        } else {
            tick % period == 0
        };
        if capture {
            frames.push(gz_sim_cli::primitive_frame(
                &sim,
                &sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        if tick < start && peak.is_none() {
            continue;
        }
        let sample = robot.sample(&sim, tick)?;
        if let Some(capture) = peak.as_deref_mut() {
            capture.observe(&sim, &sample)?;
        }
        if tick < start {
            continue;
        }
        let mut row = Observation::read(&sim, &robot, &sample)?;
        if course.planted() {
            row.support_points = Some(recontact::support_points(&sim, &robot)?);
        }
        if ground_reactions {
            row.ground_reactions = Some(vectors::read(&sim, &robot, sample.floor_impulse_ns)?);
        }
        rows.push(row);
        if let Some((split_tick, change, reference)) = split
            && tick <= split_tick
        {
            // The native digest covers all 31 link poses and twists, all 30 joint
            // states and commands. Also match measured reactions and both feet.
            reference.state(tick).verify_repeat(&sample)?;
            if tick == split_tick {
                let index = u16::try_from(step - 1)?;
                let mut postures = sim.world_mut().resource_mut::<JointPostures>();
                let gait = postures.get_mut(robot.id).ok_or("missing dynamic gait")?;
                match change {
                    Change::Approach => {
                        if sample.loaded[side] || !sample.loaded[1 - side] {
                            return Err("invalid airborne intervention".into());
                        }
                        gait.set_soft_touchdown_for_step(index, true)?;
                    }
                    Change::Transfer => {
                        if !sample.loaded[side] || !sample.loaded[1 - side] {
                            return Err("missing double support at touchdown".into());
                        }
                        gait.set_planted_transfer_for_step(index, true)?;
                    }
                    Change::Return => gait.set_recontact_cushion_for_step(index, true)?,
                }
            }
        }
        native.push(sample);
    }
    let (liftoff, landing) = contact::flight(&rows, side)?;
    if let Some(capture) = peak {
        recording::save_at(
            path,
            &rows,
            frames,
            Duration::from_millis(*capture.clip().start() as u64),
        )?;
    } else {
        recording::save(path, &rows, frames)?;
    }
    Ok(Trial {
        native,
        rows,
        liftoff,
        landing,
    })
}

// Tracked references from the terrain-walking experiment. On the development
// course step four had the largest 20 ms reaction; 1601/6 was a prior hard landing.
struct Case {
    course: Course,
    step: usize,
    first_load_ms: usize,
    impulse_1ms_ns: f64,
    impulse_20ms_ns: f64,
}
const CASES: [Case; 2] = [
    Case {
        course: Course::Tracked { seed: 73 },
        step: 4,
        first_load_ms: 11081,
        impulse_1ms_ns: 1.534492533514195,
        impulse_20ms_ns: 5.043125000241745,
    },
    Case {
        course: Course::Tracked { seed: 1601 },
        step: 6,
        first_load_ms: 17051,
        impulse_1ms_ns: 2.946250491743225,
        impulse_20ms_ns: 10.379355240681406,
    },
];
impl Case {
    fn verify_baseline(&self, landing: usize, first: f64, twenty: f64) -> Result<()> {
        let matches_expected = |x: f64, expected: f64| (x - expected).abs() <= 1e-11;
        if landing != self.first_load_ms
            || !matches_expected(first, self.impulse_1ms_ns)
            || !matches_expected(twenty, self.impulse_20ms_ns)
        {
            return Err(
                "baseline did not reproduce the historical landing clock and impulses".into(),
            );
        }
        Ok(())
    }
}

fn first_change(baseline: &Trial, changed: &Trial, split: usize) -> Result<usize> {
    if baseline.liftoff != changed.liftoff {
        return Err("matched liftoff not reproduced".into());
    }
    let tick = baseline
        .native
        .iter()
        .zip(&changed.native)
        .position(|(a, b)| a != b)
        .ok_or("command had no native effect")?
        + baseline.first();
    if tick <= split {
        return Err("native trajectory changed before intervention".into());
    }
    Ok(tick)
}

fn compare_approaches(tracked: &Trial, soft: &Trial) -> Result<(usize, usize)> {
    let first_change = first_change(tracked, soft, tracked.liftoff)?;
    let first_soft = soft
        .rows
        .iter()
        .find(|r| r.soft_height_adjustment_m.is_some())
        .ok_or("no softened approach telemetry")?
        .tick_ms;
    if tracked
        .rows
        .iter()
        .any(|r| r.soft_height_adjustment_m.is_some())
        || first_soft <= tracked.liftoff
        || first_soft > first_change
    {
        return Err("incoming trajectories differ before the softened approach".into());
    }
    Ok((first_change, first_soft))
}

fn probe(output: &Path, case: &Case, ground_reactions: bool) -> Result<serde_json::Value> {
    let step = case.step;
    let course = case.course;
    let (seed, change, candidate) = match course {
        Course::Tracked { seed } => (Some(seed), Change::Approach, "softened"),
        Course::Softened { seed } => (Some(seed), Change::Transfer, "planted"),
        Course::Planted { seed } => (Some(seed), Change::Return, "cushioned"),
        Course::ChangingPlanted {
            change: TreadChange::Lower,
        } => (None, Change::Return, "cushioned"),
        _ => return Err("unsupported probe course".into()),
    };
    let label = seed.map_or_else(|| "lower".to_owned(), |s| format!("seed-{s}"));
    let dir = output.join(format!("{label}-step-{step}"));
    fs::create_dir(&dir)?;
    let baseline = course.name();
    let original = record_trial(
        &dir.join(baseline),
        course,
        step,
        None,
        None,
        ground_reactions,
    )?;
    let i = original.landing - original.first();
    let side = 1 - (step - 1) % 2;
    case.verify_baseline(
        original.landing,
        original.rows[i].vertical_ground_impulses_ns[side],
        Window::measure(&original.rows, i, 20, side)?.impulses_ns[side],
    )?;
    let altered = record_trial(
        &dir.join(candidate),
        course,
        step,
        Some((change, &original)),
        None,
        ground_reactions,
    )?;
    let report = match change {
        Change::Approach => {
            comparison(seed.expect("tracked seed"), step, side, &original, &altered)
        }
        Change::Transfer => planted::comparison(case, side, &original, &altered),
        Change::Return => recontact::comparison(&label, step, side, &original, &altered),
    }?;
    fs::write(dir.join("comparison.json"), format!("{report:#}"))?;
    Ok(report)
}

fn comparison(
    seed: u64,
    step: usize,
    side: usize,
    tracked: &Trial,
    soft: &Trial,
) -> Result<serde_json::Value> {
    let (first_change, first_soft) = compare_approaches(tracked, soft)?;
    let common = tracked.landing.min(soft.landing);
    Ok(
        serde_json::json!({"seed":seed,"step":step,"swing_foot":side,
        "liftoff_ms":tracked.liftoff,"last_identical_native_ms":first_change-1,
        "first_soft_height_command_ms":first_soft,
        "first_changed_native_ms":first_change,"incoming_at_liftoff":tracked.rows[tracked.liftoff-tracked.first()],
        "common_window_start_ms":common, "tracked":tracked.landing_report(common,side)?,"softened":soft.landing_report(common,side)?}),
    )
}
fn main() -> Result<()> {
    let Args {
        output,
        planted_transfer,
        return_impact,
        return_peak,
        ground_reactions,
        reference,
    } = Args::parse();
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    if let Some(case) = return_peak {
        return peak::run(&output, case, reference.as_deref(), ground_reactions);
    }
    let selection = if return_impact {
        &recontact::CASES
    } else if planted_transfer {
        &planted::CASES
    } else {
        &CASES
    };
    fs::create_dir(&output)?;
    let mut cases = Vec::new();
    for case in selection {
        cases.push(probe(&output, case, ground_reactions)?);
    }
    fs::write(
        output.join("results.json"),
        format!("{:#}", serde_json::Value::Array(cases)),
    )?;
    Ok(())
}

#[cfg(test)]
#[path = "soft_touchdown_probe/tests.rs"]
mod tests;
