// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bincode::Options;
use cluster::{ClusterWorld, Version};
use native::TreeWorld;

type Test = std::result::Result<(), Box<dyn std::error::Error>>;

fn recipe() -> std::result::Result<GraspFleetSpec, Box<dyn std::error::Error>> {
    let archive = lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grasp-promotion-500.gzadaptivegraspfleet.lz4"
    ))?;
    Ok(bincode::DefaultOptions::new().deserialize_from(&archive[40..])?)
}

#[test]
fn grounded_tree_with_root_last_and_signed_axis_restores_its_load() -> Test {
    let mut member = recipe()?.assemblies.remove(0).payload;
    // Reassign the root's public ID. Preserve the topology and the ordinary
    // declaration order of the joints while inserting that body last.
    let root = member.tree.root()?;
    let from = member.tree.links[root].id;
    let to = 100_000;
    member.tree.links[root].id = to;
    member.tree.links.sort_by_key(|l| l.id);
    for joint in &mut member.tree.joints {
        if joint.parent_id == from {
            joint.parent_id = to;
        }
        if joint.child_id == from {
            joint.child_id = to;
        }
    }
    assert_eq!(member.tree.root()? + 1, member.tree.links.len());
    let joint = member.tree.joints[0].joint_id;
    member.tree.joints[0].axis = [0., -1., 0.];
    // One freely rotating joint and one stop are both active in this graph.
    let stopped = member.tree.joints[1].joint_id;
    let bottom = member
        .tree
        .links
        .iter()
        .map(|l| l.position[2] - l.radius)
        .fold(f64::INFINITY, f64::min);
    let spec = GroundedTreeSpec {
        tree: member.tree,
        limits: vec![FloatingTreeJointLimit {
            joint_id: stopped,
            lower: -0.1,
            upper: 0.1,
        }],
        ground: crate::articulation::ArticulationGroundSpec {
            link_id: to + 1,
            height: bottom,
            size: [8., 8.],
            gravity_z: -9.81,
        },
    };
    for index in [0, 1] {
        let mut malformed = spec.clone();
        malformed.tree.joints[index].axis = [0.; 3];
        assert!(TreeWorld::new(&malformed).is_err());
    }
    // Reversing a free hinge axis and its drive preserves the world motion.
    let mut reversed = spec.clone();
    reversed.tree.joints[0].axis = [0., 1., 0.];
    let mut reference = TreeWorld::new(&reversed)?;
    reference.effort(joint, -0.125)?;
    let mut direct = TreeWorld::new(&spec)?;
    direct.effort(joint, 0.125)?;
    for _ in 0..8 {
        direct.advance()?;
        reference.advance()?;
    }
    let forward = direct.capture()?.state;
    let reverse = reference.capture()?.state;
    let active = forward
        .joints
        .iter()
        .position(|j| j.joint_id == joint)
        .unwrap();
    assert!(forward.joints[active].qdot.abs() > 1e-6);
    assert!((forward.joints[active].qdot + reverse.joints[active].qdot).abs() < 1e-8);
    for (a, b) in forward.links.iter().zip(&reverse.links) {
        for (left, right) in a
            .position
            .iter()
            .chain(&a.velocity)
            .zip(b.position.iter().chain(&b.velocity))
        {
            assert!((left - right).abs() < 1e-9);
        }
    }
    direct.effort(joint, -0.25)?;
    let committed = direct.capture()?;
    let Image::GroundWarm { reactions, .. } = &committed.image else {
        panic!("expected a warm floor")
    };
    assert!(reactions.0.iter().any(|r| r.normal_impulse > 0.));
    let mut inconsistent = committed.clone();
    inconsistent.state.joints[0].q += 0.001;
    assert!(TreeWorld::restore(&spec, &inconsistent).is_err());
    let mut restored = TreeWorld::restore(&spec, &committed)?;
    assert!(restored.set_motor(joint, None).is_err());
    assert!(restored.apply_efforts(&[(u64::MAX, 1.)]).is_err());
    assert!(restored.effort(u64::MAX, 1.).is_err());
    assert!(restored.capture()? == committed);
    for _ in 0..4 {
        direct.advance()?;
        restored.advance()?;
        assert!(restored.capture()? == direct.capture()?);
    }
    Ok(())
}

#[test]
fn coupled_parts_keep_distinct_sleep_policies_and_restore_their_signed_joint_input() -> Test {
    let mut spec = recipe()?;
    for (i, assembly) in spec.assemblies.iter_mut().enumerate() {
        let p = &mut assembly.payload;
        p.payload_can_sleep = i == 0;
        p.tree.joints[0].axis = [0., -1., 0.];
        p.limits.retain(|l| l.joint_id != p.tree.joints[0].joint_id);
    }
    let joint = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let first = spec.assemblies[0].payload.payload;
    let second = &mut spec.assemblies[1].payload.payload;
    second.position = first.position;
    second.position[2] += first.radius + second.radius - 0.0005;
    second.velocity[2] = -0.2;
    let part = second.id;
    let version = Version::ObservedShear;
    // A malformed axis on either member cannot leave one robot installed.
    for i in 0..2 {
        let mut invalid = spec.clone();
        invalid.assemblies[i].payload.tree.joints[0].axis = [0.; 3];
        assert!(ClusterWorld::new(&invalid, version).is_err());
    }
    let mut live = ClusterWorld::new(&spec, version)?;
    live.queue(joint, 0.125)?;
    let cold = live.capture()?;
    let mut restored = ClusterWorld::restore(&spec, &cold, version)?;
    for w in [&mut live, &mut restored] {
        w.advance(&[], &[(part, [0., 0., -0.1])])?;
    }
    let warm = live.capture()?;
    assert!(warm.pairs.iter().any(|p| p.reaction.normal_impulse > 0.));
    assert!(restored.capture()? == warm);
    let mut mismatched = warm.clone();
    mismatched.members[0].tree.joints[0].qdot += 0.001;
    assert!(ClusterWorld::restore(&spec, &mismatched, version).is_err());
    let mut damaged = warm.clone();
    let image = damaged.image.as_mut().unwrap();
    *image.last_mut().unwrap() ^= 1;
    assert!(ClusterWorld::restore(&spec, &damaged, version).is_err());
    let mut restored = ClusterWorld::restore(&spec, &warm, version)?;
    for (efforts, forces) in [
        (vec![(joint, 0.05)], vec![(part, [0.; 3]), (part, [1.; 3])]),
        (vec![(joint, 0.05)], vec![(u64::MAX, [0.; 3])]),
        (vec![(joint, 0.05), (joint, 0.04)], vec![]),
    ] {
        assert!(restored.advance(&efforts, &forces).is_err());
        assert!(restored.capture()? == warm);
    }
    for _ in 0..4 {
        live.advance(&[(joint, -0.05)], &[])?;
        restored.advance(&[(joint, -0.05)], &[])?;
        assert!(restored.capture()? == live.capture()?);
    }
    Ok(())
}
