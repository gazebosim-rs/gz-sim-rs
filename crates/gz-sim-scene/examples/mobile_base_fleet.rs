// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Time stepping a grid of commanded bases without wheels, beside
//! `diff_drive_fleet`: `mobile_base_fleet COUNT [STEPS]`.
use gz_sim_core::EntityId;
use gz_sim_scene::{
    BaseCommand, EntityKind, Name, PhysicsEngine, command_base, load_world_with_sdf_step,
};
use std::{error::Error, fmt::Write, time::Instant};

/// Grid spacing [m], wide enough that bases never touch.
const SPACING: f64 = 3.0;
const WARM_UP: u64 = 100;

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let count: usize = args
        .next()
        .ok_or("usage: mobile_base_fleet COUNT [STEPS]")?
        .parse()?;
    let steps: u64 = args.next().map_or(Ok(1000), |s| s.parse())?;
    let side = count.isqrt().max(1);
    let mut models = String::new();
    for index in 0..count {
        let x = (index % side) as f64 * SPACING;
        let y = (index / side) as f64 * SPACING;
        write!(
            models,
            "<model name='base_{index}'><pose>{x} {y} 0.1 0 0 0</pose><link name='body'>\
             <inertial><mass>20</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia>\
             </inertial><collision name='c'><geometry><box><size>0.8 0.6 0.2</size></box></geometry>\
             <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>\
             </link></model>"
        )?;
    }
    let xml = format!(
        "<sdf version='1.12'><world name='w'><model name='floor'><static>true</static>\
         <link name='l'><collision name='c'><geometry><plane><normal>0 0 1</normal>\
         <size>100 100</size></plane></geometry></collision></link></model>{models}</world></sdf>"
    );
    let mut sim = load_world_with_sdf_step(
        &xml,
        "mobile_base_fleet.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )?;
    let bases: Vec<_> = sim
        .world()
        .iter_entities()
        .filter(|entity| {
            entity.get::<EntityKind>() == Some(&EntityKind::Model)
                && entity
                    .get::<Name>()
                    .is_some_and(|name| name.0.starts_with("w::base_"))
        })
        .filter_map(|entity| entity.get::<EntityId>().map(EntityId::get))
        .collect();
    assert_eq!(bases.len(), count);
    for base in bases {
        let command = BaseCommand {
            velocity: [0.4, 0.0],
            yaw_rate: 0.1,
            linear_acceleration: 1.0,
            angular_acceleration: 1.0,
        };
        command_base(&mut sim, base, command)?;
    }
    sim.step_exact(WARM_UP)?;
    let start = Instant::now();
    sim.step_exact(steps)?;
    let step = start.elapsed().as_secs_f64() * 1e6 / steps as f64;
    println!(
        "bases={count} step_us={step:.1} step_us_per_base={:.2}",
        step / count.max(1) as f64
    );
    Ok(())
}
