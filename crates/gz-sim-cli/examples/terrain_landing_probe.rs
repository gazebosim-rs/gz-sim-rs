// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Change one swing command at a time after reproducing a measured native liftoff.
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
use serde::{Deserialize, Serialize};
use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    time::Duration,
};

#[allow(dead_code)]
#[path = "terrain_walk/course.rs"]
mod course;
#[path = "terrain_landing_probe/observe.rs"]
mod observe;
#[allow(dead_code)]
#[path = "terrain_walk/physics.rs"]
mod physics;
#[path = "terrain_landing_probe/recording.rs"]
mod recording;
#[path = "terrain_landing_probe/report.rs"]
mod report;
#[path = "walking_robot/sensors.rs"]
mod sensors;
use course::*;
use observe::{Branch, Capture};
use sensors::{Robot, Sample};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const BASE: &str = include_str!("../../../examples/humanoid_stand.sdf");
const HISTORY: &str =
    include_str!("../../../docs/measurements/local-manipulation/sensed-footholds.json");
const STEPS: usize = 6;
const CYCLE: usize = 3000;
const LENGTH: f64 = 0.095;
const LOADED_NS: f64 = 0.001;

#[derive(Parser)]
#[command(
    about = "Repeat three observed landings and vary the current swing from identical liftoff states"
)]
struct Args {
    /// New directory for the report, native recordings, and 1 ms measurements.
    output: PathBuf,
}

#[derive(Deserialize)]
struct Archived {
    seed: u64,
    fixed: Gait,
    sensed: Gait,
}
#[derive(Deserialize)]
struct Gait {
    landings: Vec<Landing>,
}
#[derive(Deserialize)]
struct Landing {
    tick: usize,
    touchdown_x_m: f64,
    sole_rise_m: f64,
}

fn main() -> Result<()> {
    execute(&Args::parse().output, HISTORY)
}

fn execute(output: &Path, history: &str) -> Result<()> {
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    fs::create_dir(output)?;
    let archives: Vec<Archived> = serde_json::from_str(history)?;
    let mut cases = Vec::new();
    for (seed, step) in [(127, 1), (127, 5), (701, 3)] {
        let archive = archives
            .iter()
            .find(|case| case.seed == seed)
            .ok_or("missing historical case")?;
        let result = probe(output, archive, step)?;
        cases.push(result);
    }
    fs::write(
        output.join("results.json"),
        format!("{:#}", serde_json::Value::Array(cases)),
    )?;
    Ok(())
}

fn probe(root: &Path, archive: &Archived, step: usize) -> Result<serde_json::Value> {
    let dir = root.join(format!("seed-{}-step-{step}", archive.seed));
    fs::create_dir(&dir)?;
    let target = step.checked_sub(1).ok_or("step is one-based")?;
    let prior_fixed = archive
        .fixed
        .landings
        .get(target)
        .ok_or("incomplete fixed history")?;
    let prior_sensed = archive
        .sensed
        .landings
        .get(target)
        .ok_or("incomplete sensed history")?;
    let run = |branch, matched| observe::simulate(&dir, archive.seed, step, branch, matched);
    let fixed = run(Branch::Fixed, None)?;
    let sensed = run(Branch::Sensed, None)?;
    fixed.check_archive(prior_fixed)?;
    sensed.check_archive(prior_sensed)?;
    let liftoff = &sensed.liftoff;
    let mut trials = vec![];
    for branch in [
        Branch::Neither,
        Branch::Shift,
        Branch::Height,
        Branch::Tracked,
    ] {
        let trial = run(branch, Some(liftoff))?;
        // Includes the flight's measured start tick and the native state digest.
        liftoff.verify_repeat(&trial.liftoff)?;
        trials.push(trial);
    }
    let result = report::case(archive.seed, step, &fixed, &sensed, &trials)?;
    fs::write(dir.join("comparison.json"), format!("{result:#}"))?;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_existing_destination_or_incomplete_reference_never_claims_success() {
        let tmp = tempfile::tempdir().unwrap();
        assert!(execute(tmp.path(), HISTORY).is_err());
        for (name, bad) in [
            ("syntax", "{"),
            ("missing_seed", "[]"),
            (
                "missing_fixed",
                r#"[{"seed":127,"fixed":{"landings":[]},"sensed":{"landings":[]}}]"#,
            ),
            (
                "missing_sensed",
                r#"[{"seed":127,"fixed":{"landings":[{"tick":1,"touchdown_x_m":0.0,"sole_rise_m":0.0}]},"sensed":{"landings":[]}}]"#,
            ),
        ] {
            let dest = tmp.path().join(name);
            assert!(execute(&dest, bad).is_err());
            assert!(!dest.join("results.json").exists());
        }
        let reference: Vec<Archived> = serde_json::from_str(HISTORY).unwrap();
        let error = probe(tmp.path(), &reference[0], 0).unwrap_err();
        assert_eq!(error.to_string(), "step is one-based");
        let duplicate = probe(tmp.path(), &reference[0], 0).unwrap_err();
        assert_eq!(
            duplicate.downcast_ref::<std::io::Error>().unwrap().kind(),
            std::io::ErrorKind::AlreadyExists
        );
    }
}
