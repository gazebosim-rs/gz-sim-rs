// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Serves two robots to ROS 2 in real time, `robot_1` on domain 1 and
//! `robot_2` on domain 2, with the same topic and frame names on both.
//! Arguments: seconds to run, and the `rmw_zenoh` router (default
//! `tcp/localhost:7447`).
use gz_ros_bridge::{Bridge, Relay, Route, ros_session_config};
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::{Server, ServerOptions};
use std::{
    error::Error,
    num::NonZeroUsize,
    thread,
    time::{Duration, Instant},
};
use zenoh::Wait;

fn main() -> Result<(), Box<dyn Error + Send + Sync>> {
    let mut arguments = std::env::args().skip(1);
    let run = Duration::from_secs(arguments.next().ok_or("usage: SECONDS [ROUTER]")?.parse()?);
    let router = arguments.next();
    let router = router.as_deref().unwrap_or("tcp/localhost:7447");

    let mut simulation = load_world_with_sdf_step(
        include_str!("two_robots.sdf"),
        "two_robots.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )?;
    simulation.set_paused(false);
    let step = simulation.step_duration();
    let options = ServerOptions::from_env()?;
    let mut server = Server::new(simulation, "default", options, NonZeroUsize::MIN)?;

    let mut routes = Vec::new();
    for robot in 1..=2 {
        let own = |topic| format!("/model/robot_{robot}/{topic}");
        for (relay, gz, ros) in [
            (Relay::Clock, "/world/default/clock".into(), "/clock"),
            (Relay::LaserScan, own("scan"), "/scan"),
            (Relay::Odometry, own("odometry"), "/odom"),
            (Relay::OdometryTf, own("odometry"), "/tf"),
            (Relay::Imu, own("imu"), "/imu"),
            (Relay::CmdVel, own("cmd_vel"), "/cmd_vel"),
            (Relay::CmdVelStamped, own("cmd_vel"), "/cmd_vel_stamped"),
        ] {
            routes.push(Route {
                relay,
                gz_key: server.options().topic_key(&gz)?,
                ros_topic: ros.into(),
                ros_domain: robot,
                depth: NonZeroUsize::new(10).unwrap(),
            });
        }
    }
    let ros = zenoh::open(ros_session_config(router)?).wait()?;
    let mut bridge = Bridge::new(&server.zenoh_session(), &ros, "gz_ros_bridge", &routes)?;

    let start = Instant::now();
    let mut due = start;
    while start.elapsed() < run {
        bridge.update()?;
        server.prepare_io()?;
        server.tick()?;
        due += step;
        thread::sleep(due.saturating_duration_since(Instant::now()));
    }
    println!("rejected {}", bridge.rejected());
    Ok(())
}
