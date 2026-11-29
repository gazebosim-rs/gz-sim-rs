// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the production native worlds behind separate gripper and payload roles.
use super::*;
use crate::floating_tree::{
    GraspFleetPlacement, GraspFleetSpec,
    cluster::{ClusterWorld, Version},
    placement::fleet::FleetCut,
};
type Test<T = ()> = std::result::Result<T, Box<dyn std::error::Error>>;

fn fleet() -> Test<GraspFleetSpec> {
    let xml = include_str!("../../../../examples/distributed_grasp_fleet.sdf");
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        xml,
        "fleet.sdf",
        "default",
    )?;
    Ok(GraspFleetSpec {
        assemblies: serde_json::from_value(serde_json::to_value(rows)?)?,
    })
}
fn motor() -> MotorSetting {
    gz_physics::JointVelocityMotor {
        target_velocity: 1.2,
        max_force: 0.7,
    }
    .into()
}
fn rejected<T>(r: Result<T>, message: &str) {
    match r {
        Ok(_) => panic!("expected {message}"),
        Err(e) => assert!(e.to_string().contains(message), "{e}; expected {message}"),
    }
}

#[test]
fn the_detached_part_accepts_only_its_own_load_and_live_lease() -> Test {
    let mut spec = fleet()?.assemblies.remove(0);
    spec.payload.payload.position[0] += 2.;
    let mut native = TreeWorld::new(&spec)?;
    native.advance()?;
    let coupled = native.capture()?;
    let tree = Box::new(
        native
            .detach_grasp(&spec, &coupled)?
            .expect("clear fingertip"),
    );
    let part = coupled.image.payload().unwrap().body;
    let mut nonseparable = spec.clone();
    nonseparable.payload.payload_can_sleep = true;
    rejected(
        World::stage(&nonseparable, 1, Seed::Install(Piece::Part(part))),
        "separate owners",
    );
    rejected(
        World::stage(&nonseparable, 1, Seed::Combine(tree.clone(), part)),
        "recombination",
    );
    rejected(
        World::stage(&spec, 0, Seed::Install(Piece::Part(part))),
        "payload clock",
    );
    rejected(
        World::stage(&spec, 2, Seed::Install(Piece::Tree(tree.clone()))),
        "stage clock",
    );
    rejected(
        World::stage(&spec, 2, Seed::Combine(tree.clone(), part)),
        "rejoin tick",
    );
    let mut role = RoleWorker::default();
    let mut steps = 0;
    let mut call = |tick, generation, op| {
        role.handle(&spec, tick, Request { generation, op }, &mut steps, false)
    };
    let seed = || Op::Stage(Seed::Install(Piece::Part(part)));
    let digest = Piece::Part(part).digest();
    assert!(matches!(call(1,3,seed())?,Reply::State(Piece::Part(p)) if p==part));
    rejected(call(1, 3, seed()), "duplicate grasp role preparation");
    rejected(call(0, 3, Op::Activate(digest)), "role activation");
    assert!(matches!(call(1, 3, Op::Activate(digest))?, Reply::Ack));
    rejected(call(1, 2, Op::Fence(digest)), "stale active grasp role");
    rejected(call(1, 3, Op::Fence([0; 32])), "fenced grasp role digest");
    rejected(call(1, 3, Op::Detach), "coupled role");
    rejected(call(1, 3, Op::WarmMember), "coupled member");
    let id = spec.payload.tree.joints[0].joint_id;
    rejected(call(1, 3, Op::Queue(id, 0.03)), "no joint controller");
    rejected(
        call(1, 3, Op::Motor(id, Some(motor()))),
        "no joint controller",
    );
    let step = |efforts, force| Op::Step {
        efforts,
        force,
        bounds: true,
    };
    rejected(
        call(1, 3, step(vec![(id, 0.03)], [0.; 3])),
        "free part received tree torque",
    );
    rejected(
        call(1, 3, step(vec![], [f64::NAN; 3])),
        "invalid payload force",
    );
    let force = [0.7, 0., 0.];
    let Reply::Advanced(2, Piece::Part(advanced), _) = call(1, 3, step(vec![], force))? else {
        panic!("payload did not advance")
    };
    let expected = part.velocity[0] + force[0] * 0.001 / spec.payload.payload.mass;
    assert!((advanced.velocity[0] - expected).abs() < 1e-12);
    assert!(matches!(
        call(2, 3, Op::Fence(Piece::Part(advanced).digest()))?,
        Reply::Ack
    ));
    rejected(call(2, 3, seed()), "obsolete");
    assert_eq!(steps, 1);

    let (mut gripper, original) = World::stage(&spec, 1, Seed::Install(Piece::Tree(tree)))?;
    rejected(
        gripper.advance(&spec, &[], force, true),
        "external payload force",
    );
    assert!(gripper.capture()? == original);
    Ok(())
}

#[test]
fn merging_before_the_first_step_preserves_both_pending_actuator_commands() -> Test {
    let spec = fleet()?;
    let mut ref_world = ClusterWorld::new(&spec, Version::ObservedShear)?;
    let mut groups = vec![];
    for (i, s) in spec.assemblies.iter().enumerate() {
        let mut world = TreeWorld::new(s)?;
        let id = s.payload.tree.joints[0].joint_id;
        let e = 0.02 * (i + 1) as f64;
        world.effort(id, e)?;
        world.set_motor(id, Some(motor()))?;
        ref_world.queue(id, e)?;
        ref_world.motor(id, Some(motor()))?;
        groups.push(Box::new(world.capture()?));
    }
    let cut = FleetCut {
        epoch: 0,
        tick: 0,
        generation: 0,
        width: 2,
        placement: GraspFleetPlacement::RoundRobin,
        owners: vec![0, 1],
        leases: vec![0, 0],
        groups,
    };
    // Native solvers have no prior integration image at time zero.
    let mut merged = ClusterWorld::restore_members(&spec, &cut, [&[], &[]], false)?;
    let initial = merged.capture()?;
    assert!(initial == ref_world.capture()?);
    let mut reopened = ClusterWorld::restore(&spec, &initial, Version::ObservedShear)?;
    let mut altered = cut.clone();
    altered.groups[0].state.links[0].velocity[0] += 0.001;
    rejected(
        ClusterWorld::restore_members(&spec, &altered, [&[], &[]], false),
        "does not reproduce",
    );
    let id = spec.assemblies[1].payload.payload.id;
    let load = [(id, [0.1, -0.03, 0.])];
    merged.advance(&[], &load)?;
    reopened.advance(&[], &load)?;
    ref_world.advance(&[], &load)?;
    let expected = ref_world.capture()?;
    assert!(expected == merged.capture()? && expected == reopened.capture()?);
    assert!(
        expected
            .members
            .iter()
            .all(|m| m.tree.joints.iter().all(|j| j.pending_effort.is_none()))
    );
    assert!(
        expected
            .members
            .iter()
            .all(|m| m.tree.joints[0].qdot != 0.0)
    );
    let mut wrong_pose = expected;
    wrong_pose.members[0].tree.links[0].position[0] += 0.001;
    rejected(
        ClusterWorld::restore(&spec, &wrong_pose, Version::ObservedShear),
        "changed after restoration",
    );
    Ok(())
}
