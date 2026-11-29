// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::Peer;
use std::{error::Error, path::PathBuf};

fn call(peer: &mut Peer, tick: u64, generation: u64, action: Action) -> Result<Answer> {
    peer.call_typed(tick, Request { generation, action })
}
fn denied(r: Result<Answer>, expected: &str) {
    match r {
        Err(e) => assert!(e.to_string().contains(expected), "{e}"),
        Ok(_) => panic!("expected worker rejection: {expected}"),
    }
}

#[test]
#[ignore = "requires the matching physics_worker binary"]
fn scalar_and_vector_owners_restore_the_same_loaded_tree_after_an_invalid_interval()
-> std::result::Result<(), Box<dyn Error>> {
    let xml = include_str!("../../../../examples/distributed_grasp_fleet.sdf");
    let rows = gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
        xml,
        "fleet.sdf",
        "default",
    )?;
    let spec: FloatingTreeSpec =
        serde_json::from_value(serde_json::to_value(&rows[0].payload.tree)?)?;
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let tmp = tempfile::tempdir()?;
    let mut native = TreeWorld::new(&spec)?;
    let preload = spec.joints[0].joint_id;
    let drive = spec.joints[1].joint_id;
    native.effort(drive, 0.04)?;
    native.advance()?;
    native.effort(preload, -0.03)?;
    let saved = native.capture()?;
    native.effort(drive, 0.02)?;
    native.advance()?;
    let expected = native.capture()?;
    assert!(
        expected
            .state
            .joints
            .iter()
            .all(|j| j.pending_effort.is_none())
    );
    assert!(expected.state.joints.iter().any(|j| j.qdot != 0.));
    for profile in [
        FloatingTreeWorkerProfile::ScalarV1,
        FloatingTreeWorkerProfile::VectorV2,
    ] {
        let mut worker = Peer::new_profile(
            &exe,
            0,
            &tmp.path().join(profile.flag()),
            &spec,
            profile.flag(),
            profile.magic(),
        )?;
        let generation = 7;
        denied(
            call(
                &mut worker,
                0,
                generation,
                Action::Stage(Box::new(saved.clone())),
            ),
            "staging lease or clock",
        );
        assert!(matches!(
            call(
                &mut worker,
                1,
                generation,
                Action::Stage(Box::new(saved.clone()))
            )?,
            Answer::Acknowledged
        ));
        assert!(matches!(
            call(&mut worker, 1, generation, Action::Activate(saved.digest))?,
            Answer::Acknowledged
        ));
        let unsupported = match profile {
            FloatingTreeWorkerProfile::ScalarV1 => Action::AdvanceMany(vec![(drive, 0.02)]),
            _ => Action::AdvanceLoaded {
                efforts: vec![],
                force: [0.1, 0., 0.],
            },
        };
        denied(
            call(&mut worker, 1, generation, unsupported),
            "does not support vector inputs",
        );
        // A failed advance fences the resident world; restore the accepted control image
        // under a fresh lease before admitting another actuator tick.
        denied(
            call(&mut worker, 1, generation, Action::Advance { effort: None }),
            "slot is empty",
        );
        denied(
            call(
                &mut worker,
                1,
                generation,
                Action::Stage(Box::new(saved.clone())),
            ),
            "staging lease or clock",
        );
        let new_generation = generation + 1;
        assert!(matches!(
            call(
                &mut worker,
                1,
                new_generation,
                Action::Stage(Box::new(saved.clone()))
            )?,
            Answer::Acknowledged
        ));
        assert!(matches!(
            call(
                &mut worker,
                1,
                new_generation,
                Action::Activate(saved.digest)
            )?,
            Answer::Acknowledged
        ));
        let control = match profile {
            FloatingTreeWorkerProfile::ScalarV1 => Action::Advance {
                effort: Some((drive, 0.02)),
            },
            _ => Action::AdvanceMany(vec![(drive, 0.02)]),
        };
        let Answer::State(resumed) = call(&mut worker, 1, new_generation, control)? else {
            panic!("worker did not report resumed tree")
        };
        assert!(*resumed == expected);
        assert_eq!(worker.steps, 1);
        denied(
            call(
                &mut worker,
                1,
                new_generation,
                Action::Fence(resumed.digest),
            ),
            "lease or clock mismatch",
        );
        denied(
            call(
                &mut worker,
                2,
                new_generation,
                Action::Queue {
                    joint: preload,
                    effort: -0.03,
                },
            ),
            "slot is empty",
        );
    }
    Ok(())
}
