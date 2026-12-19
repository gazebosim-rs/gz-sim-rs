// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Embeds gz-sim-rs from outside its workspace: load an SDF world, add an
//! application resource and systems, step, reset, then serve over Zenoh.
use bevy_ecs::prelude::*;
use gz_sim_core::Phase;
use gz_sim_scene::{
    Name, WorldLoadOptions, WorldPose, load_world_configured, reset_loaded_world, sdformat,
};
use gz_sim_server::{Server, ServerOptions};
use std::{error::Error, num::NonZeroUsize};

const BALL: &str = "default::ball::body";

#[derive(Resource, Default, Debug, PartialEq)]
struct Observed {
    steps: u64,
    ball_height: Option<f64>,
}

fn observe(mut observed: ResMut<Observed>, bodies: Query<(&Name, &WorldPose)>) {
    observed.steps += 1;
    observed.ball_height = bodies
        .iter()
        .find(|(name, _)| name.0 == BALL)
        .map(|(_, pose)| pose.translation[2]);
}

// Scene reset restores SDF state only; application state needs its own handler.
fn clear(mut observed: ResMut<Observed>) {
    *observed = Observed::default();
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut simulation = load_world_configured(
        include_str!("../world.sdf"),
        "world.sdf",
        "default",
        &sdformat::NoResources,
        WorldLoadOptions::default(),
    )?;
    simulation.world_mut().init_resource::<Observed>();
    simulation.add_systems(Phase::PostStep, observe);
    simulation.add_systems(Phase::Reset, clear);

    simulation.step_exact(100)?;
    let observed = simulation.world().resource::<Observed>();
    assert_eq!(observed.steps, 100);
    // 0.1 s of free fall from rest drops 0.049 m.
    let height = observed.ball_height.expect("system sees scene components");
    assert!((4.94..4.96).contains(&height), "ball height {height}");

    // The scene restores the ball; only the application's handler clears its state.
    reset_loaded_world(&mut simulation, |_| ())?;
    assert_eq!(simulation.world().resource::<Observed>().steps, 0);
    let mut bodies = simulation.world_mut().query::<(&Name, &WorldPose)>();
    let ball = bodies
        .iter(simulation.world())
        .find(|(name, _)| name.0 == BALL)
        .expect("ball is restored");
    assert_eq!(ball.1.translation[2], 5.0);

    let partition = std::env::var("GZ_PARTITION").unwrap_or_else(|_| "embedder".into());
    let options = ServerOptions {
        partition,
        ..Default::default()
    };
    let budget = NonZeroUsize::new(8).expect("nonzero command budget");
    // A loaded world starts paused; paused ticks run the schedule without stepping.
    simulation.set_paused(false);
    let mut server = Server::new(simulation, "default", options, budget)?;
    for iteration in 1..=3 {
        server.prepare_io()?;
        let info = server.tick()?;
        assert_eq!((info.paused, info.iteration), (false, iteration));
    }
    let simulation = server.into_simulation();
    assert_eq!(simulation.world().resource::<Observed>().steps, 3);
    println!("EMBEDDER_PASS");
    Ok(())
}
