// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0

use glam::{DQuat, DVec3};
use gz_physics::{BodyId, PhysicsBackend};
use gz_physics_multifidelity::{ArticulationTier, MultiFidelityBackend};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    BodyHandle, LoadError, Name, PhysicsEngine,
    joint_posture::{JointPostures, footsteps::TouchdownSurface},
    load_world_with_sdf_step, model_state, reset_loaded_world, set_model_fidelity, set_model_state,
};
type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const ROBOT: &str = include_str!("../../../examples/humanoid_stand.sdf");

fn box_model(name: &str, center: [f64; 3], size: [f64; 3]) -> String {
    let [x, y, z] = center;
    let [l, w, h] = size;
    format!(
        r#"<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="ground"><collision name="top"><geometry><box><size>{l} {w} {h}</size></box></geometry></collision><visual name="surface"><geometry><box><size>{l} {w} {h}</size></box></geometry></visual></link></model>"#
    )
}

// The narrow initial floor ends at 170 mm; the wide version continues under
// the tread so lateral edits can expose the floor without leaving a hole.
fn fixture(refresh: &str, period: u64, wide_floor: bool) -> String {
    let (head, tail) = ROBOT.split_once(r#"<model name="floor">"#).unwrap();
    let (_, tail) = tail.split_once("</model>").unwrap();
    let end = if wide_floor { 1.5 } else { 0.17 };
    let floor = box_model("floor", [(end - 1.) / 2., 0., -0.02], [end + 1., 2., 0.04]);
    let tread = box_model("tread", [0.67, 0., -0.016], [1., 2., 0.04]);
    let catcher = box_model("catcher", [0.2, -0.22, -1.], [0.8, 0.40, 0.02]);
    let gait = format!(
        r#"<footsteps motion="walk" sense_terrain="true" {refresh} lateral_m="0.100" length_m="0.095" count="2" step_ms="{period}" support_link="default::floor::ground" placement_feedback="true" support_relative="true" recovery_landing="true" heading_gain="0.15" lateral_correction_limit_m="0.014"/>"#
    );
    format!("{head}{floor}{tread}{catcher}{tail}")
        .replacen("<balance ", &format!("{gait}<balance "), 1)
        .replace(
            r#"ankle_roll" reference="0" stiffness="800" damping="16""#,
            r#"ankle_roll" reference="0" stiffness="800" damping="6""#,
        )
}
fn load(xml: &str) -> std::result::Result<Simulation, LoadError> {
    load_world_with_sdf_step(
        xml,
        "refresh.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::MultiFidelity,
    )
}
fn id(sim: &Simulation, name: &str) -> u64 {
    sim.world()
        .iter_entities()
        .find_map(|e| {
            let n = e.get::<Name>()?;
            (n.0 == name).then(|| e.get::<EntityId>().unwrap().get())
        })
        .unwrap()
}
fn foot(sim: &Simulation) -> BodyId {
    sim.world()
        .iter_entities()
        .find_map(|e| {
            (e.get::<Name>()?.0 == "default::humanoid::right_foot")
                .then(|| e.get::<BodyHandle>().unwrap().id())
        })
        .unwrap()
}
fn start(sim: &mut Simulation) -> Result<u64> {
    let model = id(sim, "default::humanoid");
    set_model_fidelity(sim, model, ArticulationTier::Dynamic)?;
    let mut be = sim.world_mut().resource_mut::<PhysicsBackend>();
    let native = be.downcast_mut::<MultiFidelityBackend>().unwrap();
    native.set_static_contact_frequency_hz(240.)?;
    native.set_contact_linear_slop(0.0001)?;
    Ok(model)
}
fn reading(sim: &Simulation, model: u64) -> Option<TouchdownSurface> {
    sim.world()
        .resource::<JointPostures>()
        .get(model)
        .unwrap()
        .touchdown_surface()
        .copied()
}
fn shift(sim: &mut Simulation, name: &str, dx: f64, dz: f64) -> Result<()> {
    let id = id(sim, name);
    let mut pose = model_state(sim, id)?;
    pose.translation[0] += dx;
    pose.translation[2] += dz;
    set_model_state(sim, id, pose)?;
    Ok(())
}
const REFRESH: &str = r#"refresh_touchdown_height="true""#;
#[test]
fn reads_the_effectively_commanded_footprint_on_the_clock_edge_and_holds_until_reset() -> Result<()>
{
    let period = 3001_u64;
    let apex = (3400 * period).div_ceil(7000);
    for horizontal in [true, false] {
        let mut sim = load(&fixture(REFRESH, period, true))?;
        let model = start(&mut sim)?;
        sim.set_paused(true);
        sim.step_exact(1100)?;
        let mut controls = sim.world_mut().resource_mut::<JointPostures>();
        let ctl = controls.get_mut(model).unwrap();
        let chosen = *ctl.foothold_decision().unwrap();
        assert!((chosen.chosen_x_m - 0.144).abs() < 1e-12);
        assert!((chosen.nominal_x_m - 0.120).abs() < 1e-12);
        ctl.set_foothold_probe_components(0, horizontal, true)?;
        // Only the selected footprint still reaches the newly raised tread.
        shift(&mut sim, "default::tread", 0.085, 0.006)?;
        sim.step_exact(apex - 1100)?;
        sim.tick()?;
        assert!(reading(&sim, model).is_none());
        sim.step_exact(1)?;
        let r = reading(&sim, model).ok_or("missing airborne range reading")?;
        assert_eq!((r.step_index, r.actuator_tick), (0, apex));
        assert_eq!(
            r.queried_x_m,
            if horizontal {
                chosen.chosen_x_m
            } else {
                chosen.nominal_x_m
            }
        );
        assert!((r.planned_z_m - 0.004).abs() < 1e-12);
        assert!((r.measured_z_m - if horizontal { 0.010 } else { 0. }).abs() < 1e-12);
        assert_eq!(
            sim.world()
                .resource::<JointPostures>()
                .get(model)
                .unwrap()
                .foothold_decision(),
            Some(&chosen)
        );
        shift(&mut sim, "default::tread", 0., 0.001)?;
        sim.tick()?;
        sim.step_exact(60)?;
        assert_eq!(reading(&sim, model), Some(r));
        reset_loaded_world(&mut sim, |_| ())?;
        assert!(reading(&sim, model).is_none());
        start(&mut sim)?;
        sim.step_exact(apex + 1)?;
        let steady = reading(&sim, model).ok_or("missing range reading after reset")?;
        assert!((steady.planned_z_m - steady.measured_z_m).abs() < 1e-12);
        assert_eq!(steady.queried_x_m, chosen.chosen_x_m);
    }
    Ok(())
}

#[test]
fn a_missing_or_partial_swept_footprint_cannot_publish_a_height() -> Result<()> {
    for remove_floor in [false, true] {
        let mut sim = load(&fixture(REFRESH, 3000, false))?;
        let model = start(&mut sim)?;
        sim.step_exact(1458)?;
        shift(&mut sim, "default::tread", 0., -1.)?;
        if remove_floor {
            shift(&mut sim, "default::floor", 0., -1.)?;
        }
        assert!(sim.step_exact(1).is_err());
        assert!(reading(&sim, model).is_none());
    }
    Ok(())
}

#[test]
fn a_loaded_swing_foot_skips_the_airborne_query() -> Result<()> {
    let mut sim = load(&fixture(REFRESH, 3000, true))?;
    let model = start(&mut sim)?;
    let right = foot(&sim);
    sim.step_exact(1457)?;
    let pose = sim
        .world()
        .resource::<PhysicsBackend>()
        .state(right)
        .unwrap();
    let q = DQuat::from_array(pose.orientation);
    let lowest = pose.position[2]
        - 0.1275 * (q * DVec3::X).z.abs()
        - 0.058 * (q * DVec3::Y).z.abs()
        - 0.05 * (q * DVec3::Z).z.abs();
    // Bring a small fixed catcher just into the sole on the preceding solve.
    shift(&mut sim, "default::catcher", 0., lowest + 0.002 - (-0.99))?;
    sim.step_exact(1)?;
    let be = sim.world().resource::<PhysicsBackend>();
    assert!(
        be.downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .has_upward_fixed_contact(right, 1.)?
    );
    sim.step_exact(3)?;
    assert!(reading(&sim, model).is_none());
    Ok(())
}

#[test]
fn unchanged_surface_preserves_native_motion_and_invalid_switches_fail_at_load() -> Result<()> {
    let xml = fixture(REFRESH, 3000, true);
    for bad in [
        xml.replace(REFRESH, r#"refresh_touchdown_height="sometimes""#),
        xml.replace(r#"sense_terrain="true""#, ""),
    ] {
        assert!(matches!(load(&bad), Err(LoadError::JointPosture { .. })));
    }
    let mut snapshots = Vec::new();
    for sensing in [false, true] {
        let mut sim = load(&fixture(if sensing { REFRESH } else { "" }, 3000, true))?;
        let model = start(&mut sim)?;
        let right = foot(&sim);
        sim.step_exact(2050)?;
        let r = reading(&sim, model);
        assert_eq!(r.is_some(), sensing);
        if let Some(r) = r {
            assert!((r.planned_z_m - r.measured_z_m).abs() < 1e-12);
        }
        snapshots.push(
            sim.world()
                .resource::<PhysicsBackend>()
                .state(right)
                .unwrap(),
        );
    }
    assert_eq!(snapshots[0], snapshots[1]);
    Ok(())
}

#[test]
fn a_changed_command_does_not_apply_the_old_patch_height() -> Result<()> {
    // At this cadence the range query occurs exactly at phase 3400. The height
    // blend is still zero and the two arms have identical incoming states.
    for (horizontal, vertical) in [(false, true), (true, false)] {
        let mut endpoints = Vec::new();
        for refresh in [false, true] {
            let mut sim = load(&fixture(if refresh { REFRESH } else { "" }, 3500, true))?;
            let model = start(&mut sim)?;
            let right = foot(&sim);
            sim.step_exact(1300)?;
            shift(&mut sim, "default::tread", 0., 0.006)?;
            sim.step_exact(401)?;
            let r = reading(&sim, model);
            if refresh {
                let r = r.ok_or("no apex reading on an exact phase boundary")?;
                assert_eq!(r.actuator_tick, 1700);
                assert!((r.measured_z_m - r.planned_z_m - 0.006).abs() < 1e-12);
            }
            sim.world_mut()
                .resource_mut::<JointPostures>()
                .get_mut(model)
                .unwrap()
                .set_foothold_probe_components(0, horizontal, vertical)?;
            sim.step_exact(200)?;
            let ctl = sim.world().resource::<JointPostures>().get(model).unwrap();
            endpoints.push((
                sim.world()
                    .resource::<PhysicsBackend>()
                    .state(right)
                    .unwrap(),
                ctl.last_commands().to_vec(),
            ));
        }
        assert_eq!(endpoints[0], endpoints[1]);
    }
    Ok(())
}

#[test]
fn retiring_the_swing_body_before_the_sample_does_not_publish_a_reading() -> Result<()> {
    let mut sim = load(&fixture(REFRESH, 3000, false))?;
    let model = start(&mut sim)?;
    let right = foot(&sim);
    sim.step_exact(1458)?;
    assert!(
        sim.world_mut()
            .resource_mut::<PhysicsBackend>()
            .remove(right)
    );
    assert!(sim.step_exact(1).is_err());
    assert!(reading(&sim, model).is_none());
    Ok(())
}
