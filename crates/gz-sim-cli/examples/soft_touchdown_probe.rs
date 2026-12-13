// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measure how changing a single airborne step redistributes native ground impulses.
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
#[allow(dead_code)]
#[path = "terrain_walk/course.rs"]
mod course;
#[path = "terrain_walk/physics.rs"]
mod physics;
#[path = "terrain_landing_probe/recording.rs"]
mod recording;
#[path = "walking_robot/sensors.rs"]
mod sensors;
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
#[command(about = "Compare normal and softer landings from identical airborne states")]
struct Args {
    /// Fresh directory for two paired native recordings and their 1 ms ground reactions.
    output: PathBuf,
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

fn simulate(path: &Path, course: Course, step: usize, reference: Option<&Trial>) -> Result<Trial> {
    let xml = course.world();
    let sdf = sdformat::load_str(&xml, "soft_touchdown_probe.sdf", &sdformat::NoResources)?;
    let mut sim = physics::load(&xml)?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let start = (step - 1) * CYCLE;
    let side = 1 - (step - 1) % 2;
    fs::create_dir(path)?;
    fs::write(path.join("world.sdf"), xml)?;
    let mut rows = Vec::with_capacity(CYCLE);
    let mut native = Vec::with_capacity(CYCLE);
    let mut frames = Vec::new();
    for tick in 0..start + CYCLE {
        if tick > 0 {
            sim.step_exact(1)?;
        }
        let period = if tick < start { 50 } else { 5 };
        if tick % period == 0 {
            frames.push(gz_sim_cli::primitive_frame(
                &sim,
                &sdf,
                "default",
                frames.len() as u64 + 1,
            )?);
        }
        if tick < start {
            continue;
        }
        let sample = robot.sample(&sim, tick)?;
        rows.push(Observation::read(&sim, &robot, &sample)?);
        if let Some(reference) = reference
            && tick <= reference.liftoff
        {
            // The native digest covers all 31 link poses and twists, all 30 joint
            // states and commands. Also match measured reactions and both feet.
            reference.state(tick).verify_repeat(&sample)?;
            if tick == reference.liftoff {
                if sample.loaded[side] || !sample.loaded[1 - side] {
                    return Err("invalid airborne intervention".into());
                }
                sim.world_mut()
                    .resource_mut::<JointPostures>()
                    .get_mut(robot.id)
                    .ok_or("missing dynamic gait")?
                    .set_soft_touchdown_for_step(u16::try_from(step - 1)?, true)?;
            }
        }
        native.push(sample);
    }
    let (liftoff, landing) = contact::flight(&rows, side)?;
    recording::save(path, &rows, frames)?;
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
    seed: u64,
    step: usize,
    first_load_ms: usize,
    impulse_1ms_ns: f64,
    impulse_20ms_ns: f64,
}
const CASES: [Case; 2] = [
    Case {
        seed: 73,
        step: 4,
        first_load_ms: 11081,
        impulse_1ms_ns: 1.534492533514195,
        impulse_20ms_ns: 5.043125000241745,
    },
    Case {
        seed: 1601,
        step: 6,
        first_load_ms: 17051,
        impulse_1ms_ns: 2.946250491743225,
        impulse_20ms_ns: 10.379355240681406,
    },
];
impl Case {
    fn verify_tracked(&self, landing: usize, first: f64, twenty: f64) -> Result<()> {
        let matches_expected = |x: f64, expected: f64| (x - expected).abs() <= 1e-11;
        if landing != self.first_load_ms
            || !matches_expected(first, self.impulse_1ms_ns)
            || !matches_expected(twenty, self.impulse_20ms_ns)
        {
            return Err(
                "tracked run did not reproduce the historical landing clock and impulses".into(),
            );
        }
        Ok(())
    }
}

fn compare_approaches(tracked: &Trial, soft: &Trial) -> Result<(usize, usize)> {
    if tracked.liftoff != soft.liftoff {
        return Err("matched liftoff not reproduced".into());
    }
    let first_change = tracked
        .native
        .iter()
        .zip(&soft.native)
        .position(|(a, b)| a != b)
        .ok_or("softened command had no native effect")?
        + tracked.first();
    if first_change <= tracked.liftoff {
        return Err("native trajectory changed before intervention".into());
    }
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

fn probe(output: &Path, case: &Case) -> Result<serde_json::Value> {
    let (seed, step) = (case.seed, case.step);
    let dir = output.join(format!("seed-{seed}-step-{step}"));
    fs::create_dir(&dir)?;
    let course = Course::Tracked { seed };
    let tracked = simulate(&dir.join("tracked"), course, step, None)?;
    let i = tracked.landing - tracked.first();
    let side = 1 - (step - 1) % 2;
    let observed = &tracked.rows[i];
    let historical_window = Window::measure(&tracked.rows, i, 20, side)?;
    case.verify_tracked(
        tracked.landing,
        observed.vertical_ground_impulses_ns[side],
        historical_window.impulses_ns[side],
    )?;
    let soft = simulate(&dir.join("softened"), course, step, Some(&tracked))?;
    let report = comparison(seed, step, side, &tracked, &soft)?;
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
    let output = Args::parse().output;
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    fs::create_dir(&output)?;
    let mut cases = Vec::new();
    for case in &CASES {
        cases.push(probe(&output, case)?);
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
