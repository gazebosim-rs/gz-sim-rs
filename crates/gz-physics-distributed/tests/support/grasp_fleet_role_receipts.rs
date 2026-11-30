// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::moving::worker::Peer;
use std::{error::Error, path::PathBuf};

type Test = std::result::Result<(), Box<dyn Error>>;

fn fleet() -> std::result::Result<GraspFleetSpec, Box<dyn Error>> {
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

fn rejects(peer: &mut Peer, tick: u64, job: Job, reason: &str) {
    let outcome: Result<Answer> = peer.call_typed(tick, job);
    match outcome {
        Err(error) => assert!(error.to_string().contains(reason), "{error}"),
        Ok(_) => panic!("worker admitted request despite {reason}"),
    }
}

fn request(index: u8, generation: u64, op: Op) -> Job {
    Job::Batch(vec![(index, Request { generation, op })])
}

fn apply(peer: &mut Peer, tick: u64, op: Op) -> Result<Reply> {
    let answer: Answer = peer.call_typed(tick, request(0, 4, op))?;
    let Answer::Inline(mut replies) = answer else {
        panic!("single gripper unexpectedly paged")
    };
    assert_eq!(replies.len(), 1);
    let (index, value) = replies.pop().unwrap();
    assert_eq!(index, 0);
    Ok(value)
}

#[test]
#[ignore = "requires the matching physics_worker binary"]
fn every_member_lane_preserves_the_loaded_gripper_after_rejected_requests() -> Test {
    let spec = fleet()?;
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let temp = tempfile::tempdir()?;
    for lane in [
        MemberLane::Standard,
        MemberLane::Warm,
        MemberLane::RetainedPrior,
    ] {
        let gripper = &spec.assemblies[0];
        let mut reference = TreeWorld::new(gripper)?;
        reference.advance()?;
        let start = reference.capture()?.state.tick;
        let end = start + 1;
        let joint = gripper.payload.tree.joints[0].joint_id;
        let mut peer = Peer::new_profile(
            &exe,
            0,
            &temp.path().join(lane.flag()),
            &spec,
            lane.flag(),
            lane.wire(),
        )?;
        let initial = Piece::Coupled(Box::new(reference.capture()?));
        let initial_hash = initial.digest();
        assert!(
            matches!(apply(&mut peer, start, Op::Stage(Seed::Install(initial.clone())))?, Reply::State(p) if p == initial)
        );
        assert!(matches!(
            apply(&mut peer, start, Op::Activate(initial_hash))?,
            Reply::Ack
        ));
        reference.effort(joint, 0.025)?;
        let prior = reference.capture()?;
        let prior_hash = prior.digest;
        assert!(
            matches!(apply(&mut peer, start, Op::Queue(joint, 0.025))?, Reply::State(Piece::Coupled(p)) if *p == prior)
        );

        rejects(&mut peer, start, Job::Fetch(0), "stale grasp fleet receipt");
        rejects(
            &mut peer,
            start,
            Job::Batch(vec![]),
            "incorrect or uncollected",
        );
        rejects(
            &mut peer,
            start,
            Job::Batch(vec![
                (
                    0,
                    Request {
                        generation: 4,
                        op: Op::Queue(joint, 1.),
                    },
                ),
                (
                    0,
                    Request {
                        generation: 4,
                        op: Op::Queue(joint, 1.),
                    },
                ),
            ]),
            "incorrect or uncollected",
        );
        rejects(
            &mut peer,
            start,
            request(2, 4, Op::Queue(joint, 2.)),
            "unknown grasp fleet assembly",
        );
        rejects(
            &mut peer,
            start,
            request(0, 3, Op::Queue(joint, 2.)),
            "stale active grasp role",
        );
        rejects(
            &mut peer,
            start,
            request(0, 4, Op::Detach),
            "requires a coupled assembly",
        );
        rejects(
            &mut peer,
            start,
            request(
                0,
                4,
                Op::Step {
                    efforts: vec![],
                    force: [0.; 3],
                    bounds: false,
                },
            ),
            "conservative bounds",
        );
        if lane == MemberLane::Standard {
            rejects(
                &mut peer,
                start,
                request(0, 4, Op::WarmMember),
                "requires the v2",
            );
        }
        // A bad row at the end must not add the first member's valid
        // torque to the next accepted solve.
        rejects(
            &mut peer,
            start,
            Job::Batch(vec![
                (
                    0,
                    Request {
                        generation: 4,
                        op: Op::Queue(joint, 1.),
                    },
                ),
                (
                    1,
                    Request {
                        generation: 4,
                        op: Op::Detach,
                    },
                ),
            ]),
            "requires a coupled assembly",
        );
        assert_eq!(peer.steps, 0);

        let force = [0.015, -0.008, -0.12];
        reference.load_payload(force)?;
        reference.advance()?;
        let expected = reference.capture()?;
        assert_ne!(expected.state.joints[0].qdot, 0.);
        assert!(expected.state.joints[0].pending_effort.is_none());
        let Reply::Advanced(2, Piece::Coupled(advanced), bounds) = apply(
            &mut peer,
            start,
            Op::Step {
                efforts: vec![],
                force,
                bounds: true,
            },
        )?
        else {
            panic!("missing gripper step receipt")
        };
        assert!(*advanced == expected);
        assert_eq!(bounds.tree.len(), gripper.payload.tree.links.len());
        assert!(bounds.part.is_some_and(Box3::valid));
        let trial_hash = advanced.digest;
        let proof = || Op::PriorWarm {
            prior_tick: start,
            prior_digest: prior_hash,
            trial_digest: trial_hash,
        };
        if lane == MemberLane::RetainedPrior {
            // A first-member refusal retains the last accepted before/after pair.
            for (op, reason) in [
                (Op::Queue(u64::MAX, 1.), "unknown floating tree joint"),
                (
                    Op::Motor(u64::MAX, None),
                    "unknown floating tree motor joint",
                ),
            ] {
                rejects(&mut peer, end, request(0, 4, op), reason);
                assert!(
                    matches!(apply(&mut peer, end, proof())?, Reply::PriorWarm { prior_digest, trial_digest, .. }
                    if prior_digest == prior_hash && trial_digest == trial_hash)
                );
            }
            // Exhausted accounting must be detected before native integration.
            let mut role = RoleWorker::default();
            let mut steps = u64::MAX;
            let piece = Piece::Coupled(Box::new(prior.clone()));
            for op in [
                Op::Stage(Seed::Install(piece.clone())),
                Op::Activate(piece.digest()),
            ] {
                role.handle(
                    gripper,
                    start,
                    Request { generation: 4, op },
                    &mut steps,
                    true,
                )?;
            }
            let step = || Request {
                generation: 4,
                op: Op::Step {
                    efforts: vec![],
                    force,
                    bounds: true,
                },
            };
            assert!(
                role.handle(gripper, start, step(), &mut steps, true)
                    .is_err()
            );
            assert_eq!(steps, u64::MAX);
            steps = 0;
            assert!(
                matches!(role.handle(gripper, start, step(), &mut steps, true)?,
                Reply::Advanced(_, Piece::Coupled(s), _) if *s == expected)
            );
            assert_eq!(steps, 1);
            let prior_world = TreeWorld::restore(gripper, &prior)?;
            let expected_packet = prior_world.member_packet(gripper, true)?;
            assert!(
                matches!(apply(&mut peer, end, proof())?, Reply::PriorWarm { prior_digest, trial_digest, packet }
                if prior_digest == prior_hash && trial_digest == trial_hash && packet == expected_packet)
            );
        } else {
            rejects(&mut peer, end, request(0, 4, proof()), "requires v3");
        }
        if lane != MemberLane::Standard {
            let expected_packet = reference.member_packet(gripper, true)?;
            assert!(
                matches!(apply(&mut peer, end, Op::WarmMember)?, Reply::ClearMember(packet) if packet == expected_packet)
            );
        }
        let digest = Piece::Coupled(advanced).digest();
        assert!(matches!(
            apply(&mut peer, end, Op::Fence(digest))?,
            Reply::Ack
        ));
        rejects(
            &mut peer,
            end,
            request(0, 4, Op::Queue(joint, 2.)),
            "stale active grasp role",
        );
        assert_eq!(peer.steps, 1);
        // A later runtime refusal can follow an actual native change in a
        // different member. Only reopening at the accepted cut may continue.
        drop(peer);
        let lease = temp.path().join(lane.flag());
        let reopen = || Peer::new_profile(&exe, 0, &lease, &spec, lane.flag(), lane.wire());
        let mut peer = reopen()?;
        let accepted = Piece::Coupled(Box::new(expected.clone()));
        let install = |p: &mut Peer| -> Result<()> {
            assert!(
                matches!(apply(p, end, Op::Stage(Seed::Install(accepted.clone())))?, Reply::State(v) if v == accepted)
            );
            assert!(matches!(
                apply(p, end, Op::Activate(accepted.digest()))?,
                Reply::Ack
            ));
            Ok(())
        };
        install(&mut peer)?;
        rejects(
            &mut peer,
            end,
            Job::Batch(vec![
                (
                    0,
                    Request {
                        generation: 4,
                        op: Op::Queue(joint, 0.35),
                    },
                ),
                (
                    1,
                    Request {
                        generation: 4,
                        op: Op::Queue(spec.assemblies[1].payload.tree.joints[0].joint_id, 0.03),
                    },
                ),
            ]),
            "stale active grasp role",
        );
        rejects(
            &mut peer,
            end,
            request(0, 4, Op::ClearMember),
            "reopen the incomplete",
        );
        drop(peer);
        let mut peer = reopen()?;
        install(&mut peer)?;
        reference.advance()?;
        let next = reference.capture()?;
        let advanced = apply(
            &mut peer,
            end,
            Op::Step {
                efforts: vec![],
                force: [0.; 3],
                bounds: true,
            },
        )?;
        assert!(matches!(advanced,Reply::Advanced(3,Piece::Coupled(s),_) if *s==next));
    }
    Ok(())
}

#[test]
#[ignore = "requires the matching physics_worker binary"]
fn legacy_contact_archive_keeps_its_live_normal_impulse_after_transfer_and_reopen() -> Test {
    use crate::{
        articulation::ledger::{COUPLED_GRASP_FILE, Ledger},
        floating_tree::cluster::{
            ClusterWorld, CoupledGraspFleetPool, Cut, GraspFleetPairReaction, Version,
        },
    };
    use bincode::Options;

    let mut spec = fleet()?;
    // Two free 16 cm spheres touch while the grippers remain clear of them.
    for (i, member) in spec.assemblies.iter_mut().enumerate() {
        member.payload.payload.position = [2., if i == 0 { -0.159 } else { 0.159 }, 0.58];
    }
    let parts = [
        spec.assemblies[0].payload.payload.id,
        spec.assemblies[1].payload.payload.id,
    ];
    let loads = [(parts[0], [0.03, 1.5, 0.]), (parts[1], [-0.03, -1.5, 0.])];
    let mut reference = ClusterWorld::new(&spec, Version::Legacy)?;
    for _ in 0..16 {
        reference.advance(&[], &loads)?;
    }
    let joint = spec.assemblies[0].payload.tree.joints[0].joint_id;
    reference.queue(joint, 0.025)?;
    let warm = reference.capture()?;
    assert!(warm.image.as_ref().unwrap().starts_with(b"GZFCPL01"));
    let touching = |p: &GraspFleetPairReaction| {
        p.first_body == parts[0]
            && p.second_body == parts[1]
            && p.reaction.active
            && p.reaction.normal_impulse > 0.
            && p.reaction.warmstart_normal_impulse > 0.
    };
    assert!(warm.pairs.iter().any(touching));
    let cut = Cut {
        width: 2,
        owners: [0; 2],
        epoch: 2,
        generation: 4,
        snapshot: warm,
    };
    let exe = PathBuf::from(std::env::var("GZ_FLOATING_TREE_TEST_WORKER")?);
    let temp = tempfile::tempdir()?;
    {
        // Serialize the legacy tuple directly, independently of the current pool writer.
        let ledger = Ledger::lock(temp.path(), true)?;
        let bytes = bincode::DefaultOptions::new()
            .with_fixint_encoding()
            .serialize(&(&spec, &cut))?;
        ledger.publish_bytes(
            &ledger.archive_path(COUPLED_GRASP_FILE),
            b"GZCCCU01",
            &bytes,
            |_| {},
        )?;
    }
    let mut pool = CoupledGraspFleetPool::resume(&exe, temp.path())?;
    assert_eq!(pool.pending_joint_effort(joint), Some(0.025));
    assert!(pool.committed_cut().snapshot == cut.snapshot);
    pool.transfer(1)?;
    drop(pool);
    let mut pool = CoupledGraspFleetPool::open_scene(&exe, temp.path(), Some(2), spec)?;
    assert_eq!(
        (pool.epoch(), pool.tick(), pool.owner(), pool.generation()),
        (2, 16, 1, 5)
    );
    for _ in 0..8 {
        reference.advance(&[], &loads)?;
        pool.advance_with_inputs_at(2, pool.tick(), &[], &loads)?;
        let expected = reference.capture()?;
        assert!(expected.pairs.iter().any(touching));
        assert!(pool.committed_cut().snapshot == expected);
        assert!(pool.pending_joint_effort(joint).is_none());
    }
    assert!(std::fs::read(temp.path().join(COUPLED_GRASP_FILE))?.starts_with(b"GZCCCU01"));
    Ok(())
}
