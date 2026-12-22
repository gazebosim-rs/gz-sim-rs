// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Time loading and stepping a grid of commanded DiffDrive robots on each
//! dynamic engine: `diff_drive_fleet COUNT [STEPS]`.
use gz_sim_scene::{
    PhysicsEngine, initial_diff_drive_configurations_with_identity, load_world_with_sdf_step,
    set_diff_drive_command,
};
use std::{error::Error, time::Instant};

const XML: &str = include_str!("../../../examples/m8_diff_drive.sdf");
/// Grid spacing [m], wide enough that robots never touch.
const SPACING: f64 = 3.0;
const WARM_UP: u64 = 100;

fn fleet_xml(count: usize) -> String {
    let begin = XML.find("<model name=\"robot\"").expect("robot model");
    let end = begin + XML[begin..].find("</model>").expect("model end") + "</model>".len();
    let robot = &XML[begin..end];
    let side = count.isqrt().max(1);
    let models: String = (0..count)
        .map(|index| {
            let x = (index % side) as f64 * SPACING;
            let y = (index / side) as f64 * SPACING;
            robot
                .replace("name=\"robot\"", &format!("name=\"fleet_{index}\""))
                .replace(
                    "<pose>0 0 0.2 0 0 0</pose>",
                    &format!("<pose>{x} {y} 0.2 0 0 0</pose>"),
                )
                .replace("/model/robot/cmd_vel", &format!("/fleet/{index}/cmd_vel"))
                .replace("/model/robot/odometry", &format!("/fleet/{index}/odom"))
                .replace("robot/odom", &format!("fleet_{index}_odom"))
                .replace("robot/base_link", &format!("fleet_{index}_base"))
        })
        .collect();
    XML.replacen(robot, &models, 1)
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let count: usize = args
        .next()
        .ok_or("usage: diff_drive_fleet COUNT [STEPS]")?
        .parse()?;
    let steps: u64 = args.next().map_or(Ok(1000), |s| s.parse())?;
    let xml = fleet_xml(count);
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let start = Instant::now();
        let mut sim = load_world_with_sdf_step(
            &xml,
            "diff_drive_fleet.sdf",
            "default",
            &sdformat::NoResources,
            engine,
        )?;
        let load = start.elapsed();
        let ids: Vec<_> = initial_diff_drive_configurations_with_identity(&sim)?
            .map(|row| row.id)
            .collect();
        for id in ids {
            set_diff_drive_command(&mut sim, id, 0.4, 0.1)?;
        }
        sim.step_exact(WARM_UP)?;
        let start = Instant::now();
        sim.step_exact(steps)?;
        let step = start.elapsed() / u32::try_from(steps)?;
        println!(
            "engine={engine:?} robots={count} load_ms={:.1} step_us={:.1} step_us_per_robot={:.2}",
            load.as_secs_f64() * 1e3,
            step.as_secs_f64() * 1e6,
            step.as_secs_f64() * 1e6 / count.max(1) as f64,
        );
    }
    Ok(())
}
