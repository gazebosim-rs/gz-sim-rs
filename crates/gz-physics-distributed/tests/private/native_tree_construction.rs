// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::{error::Error, hint::black_box, time::Instant};

fn chain(count: usize) -> FloatingTreeSpec {
    let links = (0..count)
        .map(|i| ArticulationLinkSpec {
            id: 10 + i as u64,
            radius: 0.08,
            mass: 1.25,
            position: [0.25 * i as f64, 0., 1.],
            orientation: [0., 0., 0., 1.],
            velocity: [0.; 3],
            angular_velocity: [0.; 3],
            inertia_center: [0.; 3],
            inertia_orientation: [0., 0., 0., 1.],
            inertia_tensor: [0.01, 0.012, 0.014, 0., 0., 0.],
        })
        .collect::<Vec<_>>();
    // Make the root the last link and joint IDs descend so solver and public ordering differ.
    let joints = (1..count)
        .rev()
        .map(|i| FloatingTreeJointSpec {
            joint_id: 1000 + i as u64,
            parent_id: links[i].id,
            child_id: links[i - 1].id,
            anchor: [0.25 * (i as f64 - 0.5), 0., 1.],
            axis: [0., 1., 0.],
        })
        .collect();
    FloatingTreeSpec {
        model_id: 5,
        links,
        joints,
    }
}

fn compare<S: TreeConstruction>(name: &str, recipe: &S) -> std::result::Result<(), Box<dyn Error>> {
    let mut reference = TreeWorld::new(recipe)?;
    let cold = reference.capture()?;
    let joint = cold.state.joints[0].joint_id;
    reference.effort(joint, 0.1)?;
    reference.advance()?;
    let warm = reference.capture()?;
    assert!(warm != cold);
    let mut resumed = TreeWorld::restore(recipe, &warm)?;
    for _ in 0..4 {
        reference.advance()?;
        resumed.advance()?;
        assert!(resumed.capture()? == reference.capture()?);
    }
    let Some(samples) = std::env::var_os("GZ_TREE_CONSTRUCTION_SAMPLES") else {
        return Ok(());
    };
    let samples = samples.to_str().unwrap().parse::<usize>()?;
    assert!(samples > 0);
    for (kind, saved) in [("cold", None), ("warm", Some(&warm))] {
        let mut timings = Vec::with_capacity(samples);
        for _ in 0..samples {
            let start = Instant::now();
            let world = match saved {
                Some(snapshot) => TreeWorld::restore(black_box(recipe), black_box(snapshot))?,
                None => TreeWorld::new(black_box(recipe))?,
            };
            timings.push(start.elapsed().as_nanos());
            drop(black_box(world));
        }
        timings.sort_unstable();
        let hash = Sha256::digest(bincode::serialize(saved.unwrap_or(&cold))?);
        println!(
            "{name} {kind} median_ns={} p95_ns={} state={hash:x}",
            timings[samples / 2],
            timings[(samples * 95).div_ceil(100) - 1]
        );
    }
    Ok(())
}

#[test]
fn small_and_large_native_trees_rebuild_the_same_warm_motion()
-> std::result::Result<(), Box<dyn Error>> {
    compare("free-3", &chain(3))?;
    compare("free-64", &chain(64))?;
    for count in [3, 8] {
        let mut payload = chain(count).links[0];
        payload.id = 200;
        payload.position = [0., 2., 0.8];
        compare(
            &format!("grasp-{count}"),
            &GraspTreeSpec {
                payload: PayloadTreeSpec {
                    tree: chain(count),
                    limits: vec![],
                    payload,
                    payload_can_sleep: false,
                    exact_revolute_locks: false,
                },
            },
        )?;
    }
    Ok(())
}

#[test]
fn invalid_profile_geometry_preserves_earlier_topology_and_stop_errors() {
    fn refused(recipe: &impl TreeConstruction, message: &str) {
        let Err(NativeError::Invalid(error)) = TreeWorld::new(recipe) else {
            panic!("expected {message}");
        };
        assert_eq!(error, message);
    }
    let mut robot = GroundedTreeSpec {
        tree: chain(3),
        limits: vec![],
        ground: crate::articulation::ArticulationGroundSpec {
            link_id: 10,
            height: 0.,
            size: [10.; 2],
            gravity_z: -9.8,
        },
    };
    refused(
        &robot,
        "invalid grounded tree support identity, geometry or gravity",
    );
    // Topology rejects the unknown parent before looking at the conflicting support.
    robot.tree.joints[0].parent_id = 100_000;
    refused(&robot, "unknown floating tree link");
    robot.limits.push(FloatingTreeJointLimit {
        joint_id: 1002,
        lower: 1.,
        upper: -1.,
    });
    refused(&robot, "invalid floating tree stop range or target order");
    let mut payload = chain(4).links[0];
    payload.id = 10;
    let mut grasp = GraspTreeSpec {
        payload: PayloadTreeSpec {
            tree: chain(4),
            limits: vec![],
            payload,
            payload_can_sleep: true,
            exact_revolute_locks: false,
        },
    };
    refused(
        &grasp,
        "invalid payload identity, size or construction order",
    );
    grasp.payload.tree.joints.swap(0, 1);
    refused(&grasp, "disconnected, cyclic or unordered floating tree");
    grasp.payload.tree.joints[1].joint_id = grasp.payload.tree.joints[0].joint_id;
    refused(&grasp, "duplicate floating tree joint or parent");
}
