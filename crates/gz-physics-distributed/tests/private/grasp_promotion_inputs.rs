// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::floating_tree::{cluster::ClusterWorld, native::TreeWorld};

// Captured by released_grasps_merge_before_oblique_impact_and_continue_through_physical_release
// after its two real ownership changes and the tick-500 joint command.
pub(super) fn archived_prior() -> std::result::Result<Vec<u8>, lz4_flex::block::DecompressError> {
    lz4_flex::decompress_size_prepended(include_bytes!(
        "../fixtures/grasp-promotion-500.gzadaptivegraspfleet.lz4"
    ))
}

pub(super) fn check_continuation(
    spec: &GraspFleetSpec,
    prior: &FleetCut,
    packets: [&[u8]; 2],
    managed_first: Option<&cluster::ClusterSnapshot>,
) -> Test {
    assert_eq!((prior.epoch, prior.tick), (0, 500));
    let joint = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let loads = spec
        .assemblies
        .iter()
        .map(|group| {
            let body = &group.payload.payload;
            let sign = -body.position[1].signum();
            (body.id, [0., 4. * sign, 0.03 * sign])
        })
        .collect::<Vec<_>>();
    let mut continuous = ClusterWorld::new(spec, cluster::Version::ObservedShear)?;
    for _ in 0..prior.tick {
        continuous.queue(joint, 0.0002)?;
        continuous.advance(&[], &loads)?;
    }
    continuous.queue(joint, 0.0002)?;
    let mut restored = ClusterWorld::restore_members(spec, prior, packets, false)?;
    let reference = continuous.capture()?;
    let imported = restored.capture_without_image()?;
    assert!(imported.members == reference.members);
    assert_eq!(
        imported.members[0].tree.joints[0].pending_effort,
        Some(0.0002)
    );
    assert!(imported.pairs.iter().all(|r| !r.reaction.active));

    // A second first interval with no additional torque establishes that the
    // measured joint velocity resolves the actuator input at this boundary.
    let mut unchanged_torque =
        ClusterWorld::restore(spec, &reference, cluster::Version::ObservedShear)?;
    unchanged_torque.advance(&[], &loads)?;
    let unchanged_qdot = unchanged_torque.capture_without_image()?.members[0]
        .tree
        .joints[0]
        .qdot;
    let mut first_contact = None;
    for tick in prior.tick..prior.tick + 100 {
        if tick > prior.tick {
            restored.queue(joint, 0.0002)?;
            continuous.queue(joint, 0.0002)?;
        }
        let efforts: &[(u64, f64)] = if tick == prior.tick {
            &[(joint, -0.0001)]
        } else {
            &[]
        };
        restored.advance(efforts, &loads)?;
        continuous.advance(efforts, &loads)?;
        let got = restored.capture_without_image()?;
        let expected = continuous.capture_without_image()?;
        assert_eq!(got.tick, tick + 1);
        assert!(
            got.members == expected.members,
            "posture, motor or member contact at tick {}",
            got.tick
        );
        assert_eq!(
            got.pairs, expected.pairs,
            "inter-assembly contact at tick {}",
            got.tick
        );
        if tick == prior.tick {
            let driven = &got.members[0].tree.joints[0];
            assert_eq!(driven.pending_effort, None);
            assert_ne!(driven.qdot, unchanged_qdot);
            eprintln!(
                "first resumed joint speed {} rad/s, with original torque alone {} rad/s",
                driven.qdot, unchanged_qdot
            );
            if let Some(managed) = managed_first {
                assert_eq!(managed.tick, expected.tick);
                assert!(managed.members == expected.members);
                assert_eq!(managed.pairs, expected.pairs);
            }
        }
        if first_contact.is_none()
            && let Some(pair) = got.pairs.iter().find(|p| p.reaction.normal_impulse > 0.)
        {
            first_contact = Some((got.tick, pair.reaction.normal_impulse));
        }
        if let Some(pair) = got
            .pairs
            .iter()
            .find(|p| p.reaction.normal_impulse > 0. && p.reaction.warmstart_normal_impulse > 0.)
        {
            let (tick, impulse) = first_contact.unwrap();
            eprintln!(
                "first cross-contact at tick {tick}, normal impulse {impulse} N s; first warm contact at tick {}, normal impulse {} N s",
                got.tick, pair.reaction.normal_impulse
            );
            return Ok(());
        }
    }
    Err("no warm cross-contact following the captured promotion".into())
}

#[test]
fn captured_gripper_exports_preserve_the_next_torque_and_first_contact() -> Test {
    let dir = tempfile::tempdir()?;
    fs::write(dir.path().join(FILE), archived_prior()?)?;
    let ledger = AdaptiveGraspFleetPool::ledger(dir.path(), false)?;
    let (spec, Saved::Separate(prior), None, false) = AdaptiveGraspFleetPool::read(&ledger)? else {
        panic!("expected two separate grippers");
    };
    let export = |i: usize| -> std::result::Result<Vec<u8>, Box<dyn Error>> {
        let member = &spec.assemblies[i];
        TreeWorld::restore(member, &prior.groups[i])?
            .member_packet(member, false)?
            .ok_or_else(|| "captured member is still in contact".into())
    };
    let packets = [export(0)?, export(1)?];
    // Original byte digests from the two managed source workers, in model order.
    assert_eq!(
        packets
            .each_ref()
            .map(|p| format!("{:x}", Sha256::digest(p))),
        [
            "7fd1ad74af99c35c5027f66ebfcf73daba084529c6f012732f60ba9e4a15e90e",
            "2858a51512b6385100452238ead940549abd3d31e9e72eeac30080088c873012",
        ]
    );
    check_continuation(&spec, &prior, packets.each_ref().map(Vec::as_slice), None)
}
