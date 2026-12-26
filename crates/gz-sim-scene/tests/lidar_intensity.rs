// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Each beam reports the `<laser_retro>` of the collision it meets.
use gz_sim_core::Simulation;
use gz_sim_scene::{
    LidarSample, PhysicsEngine, WorldPose, load_world_with_sdf_step, prepare_model_template,
    reset_loaded_world, spawn_model_template,
};
use sdformat::NoResources;

/// Nine beams a quarter turn apart in total, from -45 to 45 degrees.
fn world(target: &str, noise: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>
        <model name='scanner'><static>true</static><link name='body'>
          <collision name='self'><laser_retro>7</laser_retro>
            <geometry><box><size>1 1 1</size></box></geometry></collision>
          <sensor name='laser' type='lidar'><update_rate>100</update_rate><topic>/scan</topic>
            <lidar><scan><horizontal><samples>9</samples><resolution>1</resolution>
              <min_angle>-0.7853981633974483</min_angle><max_angle>0.7853981633974483</max_angle>
            </horizontal></scan><range><min>0.1</min><max>10</max><resolution>0.01</resolution></range>
            {noise}</lidar></sensor></link></model>
        <model name='target'><static>true</static><pose>4.5 0 0 0 0 0</pose><link name='body'>
          <inertial><mass>1</mass></inertial>{target}</link></model></world></sdf>"
    )
}

fn part(name: &str, y: f64, retro: &str) -> String {
    format!(
        "<collision name='{name}'><pose>0 {y} 0 0 0 0</pose>{retro}
        <geometry><box><size>1 2 1</size></box></geometry></collision>"
    )
}

fn load(xml: &str, engine: PhysicsEngine) -> Simulation {
    load_world_with_sdf_step(xml, "intensity.sdf", "default", &NoResources, engine).unwrap()
}

fn scan(sim: &mut Simulation) -> (Vec<f64>, Vec<f64>) {
    sim.step_exact(10).unwrap();
    let mut samples = sim.world().iter_entities().filter_map(|entity| {
        let sample = entity.get::<LidarSample>()?;
        Some((sample.ranges.clone(), sample.intensities.clone()))
    });
    samples.next().expect("one scan")
}

#[test]
fn each_part_of_a_link_returns_its_own_intensity_through_noise_and_reset() {
    let parts = [
        part("dull", -2.0, "<laser_retro>45</laser_retro>"),
        part("plain", 0.0, ""),
        part("bright", 2.0, "<laser_retro>205</laser_retro>"),
    ]
    .concat();
    let noise = "<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>";
    // The outer beams pass the ends of the 6 m target.
    let expected = [0.0, 45.0, 45.0, 0.0, 0.0, 0.0, 205.0, 205.0, 0.0];
    let mut ideal = Vec::new();
    for noise in ["", noise] {
        let mut sim = load(&world(&parts, noise), PhysicsEngine::MultiFidelity);
        let (ranges, intensities) = scan(&mut sim);
        assert_eq!(intensities, expected);
        assert_eq!(ranges[0], f64::INFINITY);
        assert!((ranges[4] - 4.0).abs() < 0.1, "{ranges:?}");
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        assert_eq!(scan(&mut sim), (ranges.clone(), intensities));
        ideal.push(ranges);
    }
    assert_ne!(ideal[0], ideal[1]);
}

#[test]
fn spawned_copies_keep_their_intensity_and_undeclared_worlds_read_zero() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let model = |retro: &str| {
            let visual =
                "<visual name='v'><geometry><box><size>1 2 1</size></box></geometry></visual>";
            world(&(part("wall", 0.0, retro) + visual), "")
        };
        let mut plain = load(&model(""), engine);
        let (ranges, intensities) = scan(&mut plain);
        assert_eq!(intensities, [0.0; 9]);

        let xml = model("<laser_retro>45</laser_retro>");
        let mut sim = load(&xml, engine);
        let (same, intensities) = scan(&mut sim);
        // Naming the collision must not move the range.
        assert_eq!(same, ranges);
        assert_eq!(intensities, [0., 0., 0., 45., 45., 45., 0., 0., 0.]);

        let sdf = sdformat::load_str(&xml, "intensity.sdf", &NoResources).unwrap();
        let target = &sdf.worlds[0].models[1];
        let template = prepare_model_template(&sim, &sdf, target).unwrap();
        let pose = WorldPose {
            translation: [4.5, 2.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
        };
        spawn_model_template(&mut sim, &template, pose).unwrap();
        let (_, intensities) = scan(&mut sim);
        assert_eq!(intensities, [0., 0., 0., 45., 45., 45., 45., 45., 0.]);
    }
}
