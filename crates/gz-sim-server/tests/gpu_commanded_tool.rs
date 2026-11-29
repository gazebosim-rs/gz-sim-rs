// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "gpu-batch")]

use gz_sim_scene::{
    PhysicsEngine, WorldLoadOptions, gpu_scene::planar_tool::observe,
    initial_joint_controller_configurations, load_world_on_adapter, set_joint_controller_command,
};
use gz_sim_server::{Server, ServerOptions};
use std::{error::Error, num::NonZeroUsize};

#[test]
#[ignore = "requires a selected f64 Vulkan adapter and a loopback Zenoh session"]
fn server_preserves_both_tool_joint_bindings_and_their_held_commands() -> Result<(), Box<dyn Error>>
{
    let adapter = std::env::var("GZ_GPU_ADAPTER")?;
    let load = || -> Result<_, Box<dyn Error>> {
        let mut sim = load_world_on_adapter(
            include_str!("../../../examples/gpu_commanded_tool_world.sdf"),
            "commanded-tool.sdf",
            "default",
            &sdformat::NoResources,
            WorldLoadOptions {
                engine: PhysicsEngine::GpuBatch,
                step: None,
                noise_seed: [0; 32],
                distributed_worker: None,
            },
            Some(&adapter),
        )?;
        let ids: Vec<_> = initial_joint_controller_configurations(&sim)?
            .map(|(id, _)| id)
            .collect();
        assert_eq!(ids.len(), 2);
        for (joint, radians) in ids.into_iter().zip([-0.9, 0.47]) {
            set_joint_controller_command(&mut sim, joint, radians)?;
        }
        sim.set_paused(false);
        Ok(sim)
    };
    let mut reference = load()?;
    let config = zenoh::Config::from_json5(
        r#"{
        mode: "peer",
        listen: {endpoints: ["tcp/127.0.0.1:0"]},
        scouting: {multicast: {enabled: false}, gossip: {enabled: false}}
    }"#,
    )
    .map_err(|e| e.to_string())?;
    let mut server = Server::with_zenoh_config(
        load()?,
        "default",
        ServerOptions {
            partition: "gpu_tool_joint_binding".into(),
            ..Default::default()
        },
        config,
        NonZeroUsize::new(8).unwrap(),
    )?;
    let initial = observe(&reference, 7)?.arm.angle;
    for _ in 0..24 {
        reference.step_exact(1)?;
        server.tick()?;
        let direct = observe(&reference, 7)?;
        let hosted = observe(server.simulation(), 7)?;
        assert_eq!(hosted.arm.angle, direct.arm.angle);
        assert_eq!(hosted.arm.effort, direct.arm.effort);
        assert_eq!(hosted.velocity_target, direct.velocity_target);
    }
    let final_angles = observe(server.simulation(), 7).unwrap().arm.angle;
    for (from, to) in initial.into_iter().zip(final_angles) {
        assert!((to[0] - from[0]).hypot(to[1] - from[1]) > 1e-6);
    }
    Ok(())
}
