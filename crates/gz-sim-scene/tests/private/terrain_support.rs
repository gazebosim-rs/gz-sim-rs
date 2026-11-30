// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{BodyHandle, Name, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_core::Simulation;

fn workcell(
    engine: PhysicsEngine,
    gravity: &str,
    support: &str,
    foot: &str,
    reversed: bool,
    fixed: bool,
) -> (Simulation, BodyId, BodyId) {
    let body = |name, pose, mass, stationary| {
        format!(
            r#"<model name="{name}"><static>{stationary}</static><link name="body">
        <pose>{pose} 0 0 0</pose><inertial><mass>{mass}</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
        <collision name="box"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link></model>"#
        )
    };
    let platform = body("sill", support, 2., fixed);
    let foot = body("foot", foot, 1., false);
    let models = if reversed {
        foot + &platform
    } else {
        platform + &foot
    };
    let xml = format!(
        r#"<sdf version="1.12"><world name="default"><gravity>{gravity}</gravity><physics name="clock" type="ode"><max_step_size>0.001</max_step_size></physics>
        <model name="floor"><static>true</static><link name="ground"><collision name="plane"><geometry><plane><normal>0 0 1</normal><size>2 2</size></plane></geometry></collision></link></model>{models}</world></sdf>"#
    );
    let sim = load_world_with_sdf_step(
        &xml,
        "terrain.sdf",
        "default",
        &sdformat::NoResources,
        engine,
    )
    .unwrap();
    let id = |name: &str| {
        sim.world()
            .iter_entities()
            .find_map(|e| (e.get::<Name>()?.0 == name).then(|| e.get::<BodyHandle>().unwrap().id()))
            .unwrap()
    };
    let ids = (id("default::foot::body"), id("default::floor::ground"));
    (sim, ids.0, ids.1)
}

#[test]
fn landing_on_a_separate_fixed_box_is_detected_in_either_body_order() {
    for reversed in [true, false] {
        let (mut sim, foot, floor) = workcell(
            PhysicsEngine::MultiFidelity,
            "0 0 -9.81",
            "0 0 0.5",
            "0 0 0.65",
            reversed,
            true,
        );
        let loaded = |s: &Simulation| {
            foot_loaded(s.world().resource::<PhysicsBackend>(), foot, floor).unwrap()
        };
        assert!(!loaded(&sim));
        sim.step_exact(500).unwrap();
        assert!(loaded(&sim));
        let be = sim.world().resource::<PhysicsBackend>();
        let pose = be.state(foot).unwrap();
        assert!((pose.position[2] - 0.6).abs() < 0.002);
        assert!(foot_loaded(be, BodyId::from_raw(u64::MAX), floor).is_err());
        if let Some(native) = be.downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>() {
            for limit in [-1., f64::NAN, f64::INFINITY] {
                assert!(native.has_upward_fixed_contact(foot, limit).is_err());
            }
            assert!(!native.has_upward_fixed_contact(foot, 10.).unwrap());
        }
    }
}

#[test]
fn a_wall_a_ceiling_and_a_loose_box_do_not_supply_fixed_upward_support() {
    for (gravity, sill, foot_pose, fixed) in [
        ("9.81 0 0", "0.2 0 1", "0.09 0 1", true),
        ("0 0 9.81", "0 0 1", "0 0 0.89", true),
        ("0 0 -9.81", "0 0 0.05", "0 0 0.16", false),
    ] {
        let (mut sim, foot, floor) = workcell(
            PhysicsEngine::MultiFidelity,
            gravity,
            sill,
            foot_pose,
            false,
            fixed,
        );
        sim.step_exact(500).unwrap();
        let be = sim.world().resource::<PhysicsBackend>();
        let patches = be
            .downcast_ref::<gz_physics_multifidelity::MultiFidelityBackend>()
            .unwrap()
            .rigid_contact_patches();
        assert!(
            patches.iter().any(|p| (p.a == foot || p.b == foot)
                && p.points.iter().any(|c| c.normal_impulse > 0.001))
        );
        assert!(!foot_loaded(be, foot, floor).unwrap());
    }
}
