// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
#[ignore = "requires GZ_MOVING_TEST_WORKER pointing to the native physics worker"]
fn both_hinge_lanes_reject_out_of_order_work_and_preserve_the_ground_reaction()
-> Result<(), Box<dyn std::error::Error>> {
    let exe = std::env::var_os("GZ_MOVING_TEST_WORKER").expect("qualified native worker");
    let exe = Path::new(&exe);
    let dir = tempfile::tempdir()?;
    let lease_path = dir.path().join("hinge.slot");
    assert!(lease(Path::new("relative.slot")).is_err());
    assert!(HingePeer::spawn(exe, 345, 8, &spec(), &lease_path).is_err());
    assert!(HingePeer::spawn(exe, 345, 2, &spec(), Path::new("relative")).is_err());
    for ground in [
        None,
        Some(crate::articulation::ArticulationGroundSpec {
            link_id: 1,
            size: [4., 6.],
            height: -0.1,
            gravity_z: -9.81,
        }),
    ] {
        let spec = ArticulationSpec { ground, ..spec() };
        let mut reference = NativeArticulation::new(&spec)?;
        let mut peer = HingePeer::spawn(exe, 345, 2, &spec, &lease_path)?;
        let cold = reference.capture()?;
        let stage = request(
            1,
            0,
            0,
            HingeCommand::Stage {
                image: cold.clone(),
            },
        );
        for unrelated in [
            HingeRequest {
                worker: 1,
                ..stage.clone()
            },
            HingeRequest {
                run: 346,
                ..stage.clone()
            },
            request(1, 0, u64::MAX, HingeCommand::Advance),
            request(1, 0, 0, HingeCommand::Observe),
        ] {
            assert!(peer.call(&unrelated).is_err());
        }
        let staged = peer.call(&stage)?;
        assert_eq!(staged.image, cold);
        let activated = peer.call(&request(
            2,
            0,
            0,
            HingeCommand::Activate {
                digest: Sha256::digest(&cold).into(),
            },
        ))?;
        assert_eq!(activated.state, Some(reference.observe()));
        assert!(
            peer.call(&request(
                3,
                0,
                0,
                HingeCommand::QueueEffort {
                    joint_id: spec.links[0].id,
                    effort: -0.5
                }
            ))
            .is_err()
        );
        let torque = request(
            3,
            0,
            0,
            HingeCommand::QueueEffort {
                joint_id: spec.joint_id,
                effort: -0.5,
            },
        );
        reference.effort(spec.joint_id, -0.5)?;
        let held = peer.call(&torque)?;
        assert_eq!(held.image, reference.capture()?);
        assert_eq!(held.image, peer.call(&torque)?.image);
        reference.advance()?;
        let step = request(4, 0, 0, HingeCommand::Advance);
        let landed = peer.call(&step)?;
        assert_eq!(landed.state, Some(reference.observe()));
        assert_eq!(landed.image, reference.capture()?);
        if ground.is_some() {
            assert!(
                landed
                    .state
                    .unwrap()
                    .ground_reactions
                    .unwrap()
                    .iter()
                    .any(|r| r.normal_impulse > 0.)
            );
        }
        let stale = request(
            5,
            0,
            1,
            HingeCommand::Fence {
                digest: Sha256::digest(&cold).into(),
            },
        );
        assert!(peer.call(&stale).is_err());
        let observed = peer.call(&request(5, 0, 1, HingeCommand::Observe))?;
        assert_eq!(observed.image, landed.image);
        let fenced = peer.call(&request(
            6,
            0,
            1,
            HingeCommand::Fence {
                digest: Sha256::digest(&landed.image).into(),
            },
        ))?;
        assert!(fenced.image.is_empty() && fenced.state.is_none());
        drop(peer);

        let mut successor = HingePeer::spawn(exe, 345, 2, &spec, &lease_path)?;
        let staged = successor.call(&request(
            1,
            1,
            1,
            HingeCommand::Stage {
                image: landed.image.clone(),
            },
        ))?;
        assert_eq!(staged.state, landed.state);
        successor.call(&request(
            2,
            1,
            1,
            HingeCommand::Activate {
                digest: Sha256::digest(&landed.image).into(),
            },
        ))?;
        reference.advance()?;
        let next = successor.call(&request(3, 1, 1, HingeCommand::Advance))?;
        assert_eq!(next.image, reference.capture()?);
        assert_eq!(next.state, Some(reference.observe()));
    }
    Ok(())
}
