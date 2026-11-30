// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Integrate the same per-foot observations that are written to trace.jsonl.
/// The normal impulse over level double support must account for the entire
/// robot's weight and its measured change in vertical momentum.
#[test]
fn public_foot_impulses_balance_whole_robot_vertical_momentum() -> Result<()> {
    for subdivisions in [1, 2, 4] {
        let args = Args::parse_from(["humanoid_terrain", "trial"]);
        let mut sim = load_world_with_sdf_step(
            &course(&args)?,
            "balance.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )?;
        let robot = Robot::bind(&sim, true)?;
        reference::configure(&mut sim, subdivisions)?;
        let mass = sim
            .world()
            .resource::<JointPostures>()
            .get(robot.id)
            .unwrap()
            .mass();
        sim.step_exact(400)?;
        let start = robot.observe(&sim, 400, subdivisions > 1)?;
        let mut impulse = 0.;
        let mut end_vz = start.velocity_m_s[2];
        for tick in 401..=600 {
            sim.step_exact(1)?;
            let s = robot.observe(&sim, tick, subdivisions > 1)?;
            assert_eq!(s.other_support_impulse_ns, 0.);
            impulse += s
                .floor_impulse_ns
                .iter()
                .chain(&s.sill_impulse_ns)
                .sum::<f64>();
            end_vz = s.velocity_m_s[2];
        }
        let weight_impulse = mass * 9.81 * 0.2;
        let expected = weight_impulse + mass * (end_vz - start.velocity_m_s[2]);
        assert!(
            (impulse - expected).abs() < 0.005 * weight_impulse,
            "{subdivisions} native steps per tick gave {impulse} N·s, expected {expected} N·s"
        );
    }
    Ok(())
}

#[test]
fn foothold_detection_measures_force_at_each_native_resolution() -> Result<()> {
    for subdivisions in [1, 2, 4] {
        let args = Args::parse_from(["humanoid_terrain", "trial"]);
        let mut sim = load_world_with_sdf_step(
            &course(&args)?,
            "foothold.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )?;
        reference::configure(&mut sim, subdivisions)?;
        sim.step_exact(500)?;
        let foot = sim
            .world()
            .iter_entities()
            .find_map(|e| {
                (e.get::<Name>()?.0 == "default::humanoid::left_foot")
                    .then(|| e.get::<BodyHandle>().unwrap().id())
            })
            .unwrap();
        let be = sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        let peak_force = be
            .rigid_contact_patches()
            .into_iter()
            .filter_map(|p| {
                let z = if p.a == foot {
                    p.normal_on_a[2]
                } else if p.b == foot {
                    -p.normal_on_a[2]
                } else {
                    return None;
                };
                Some(
                    p.points
                        .into_iter()
                        .map(|pt| pt.normal_impulse * z)
                        .fold(0., f64::max),
                )
            })
            .fold(0., f64::max)
            * 1000.
            * f64::from(subdivisions);
        assert!(peak_force > 1.);
        assert!(be.has_upward_fixed_contact(foot, peak_force * 0.999)?);
        assert!(!be.has_upward_fixed_contact(foot, peak_force * 1.001)?);

        gz_sim_scene::reset_loaded_world(&mut sim, |_| ())?;
        let reset = Robot::bind(&sim, true)?.observe(&sim, 0, subdivisions > 1)?;
        assert_eq!(reset.floor_impulse_ns, [0.; 2]);
        assert_eq!(reset.sill_impulse_ns, [0.; 2]);
        sim.step_exact(500)?;
        let mut backend = sim.world_mut().resource_mut::<PhysicsBackend>();
        let native = backend.downcast_mut::<MultiFidelityBackend>().unwrap();
        assert!(native.has_upward_fixed_contact(foot, 1.)?);
        gz_physics::DynamicBackend::reset(native)?;
        assert!(!native.has_upward_fixed_contact(foot, 1.)?);
    }
    Ok(())
}
