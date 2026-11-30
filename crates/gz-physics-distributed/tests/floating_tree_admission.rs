// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Reopen authored robot scenes around a committed but unconsumed motor input.
use gz_physics::JointVelocityMotor;
use gz_physics_distributed::floating_tree::{
    AdaptiveGraspFleetPool, CoupledGraspFleetPool, GraspFleetMerge, GraspFleetPlacement,
    GraspFleetPool, GraspFleetSpec, GraspPlacement, GraspReplayBudget, GraspTreePool,
    SplitGraspPool,
};
use std::{error::Error, fs, path::Path};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn worker() -> &'static Path {
    Path::new(env!("CARGO_BIN_EXE_physics_worker"))
}
fn fleet() -> Result<GraspFleetSpec> {
    const XML: &str = include_str!("../../../examples/distributed_grasp_fleet.sdf");
    Ok(GraspFleetSpec {
        assemblies: gz_sim_scene::distributed_hinge::distributed_grasp_fleet_specs(
            XML,
            "fleet.sdf",
            "default",
        )?,
    })
}
fn motor() -> Option<JointVelocityMotor> {
    Some(JointVelocityMotor {
        target_velocity: 0.4,
        max_force: 2.,
    })
}
fn rejected<T, E: std::fmt::Display>(result: std::result::Result<T, E>, reason: &str) {
    match result {
        Ok(_) => panic!("accepted input expected to fail: {reason}"),
        Err(err) => assert!(err.to_string().contains(reason), "{err}; expected {reason}"),
    }
}

#[test]
fn selective_grasp_replaces_worker_without_losing_pending_input_or_published_cut() -> Result<()> {
    let spec = fleet()?.assemblies.remove(0);
    let id = spec.payload.tree.joints[0].joint_id;
    let a = tempfile::tempdir()?;
    let twin = tempfile::tempdir()?;
    let dir = a.path();
    let file = "barrier.gzsplitgrasp";
    let policy = GraspPlacement::KeepTogether;
    let mut pool = SplitGraspPool::open_scene(worker(), dir, None, spec.clone(), policy)?;
    assert_eq!(pool.width(), 2);
    assert_eq!(pool.topology().model_id, spec.payload.tree.model_id);
    assert_eq!(pool.joint_limits().len(), spec.payload.limits.len());
    assert_eq!(pool.spec().payload.payload.id, spec.payload.payload.id);
    pool.set_velocity_motor(id, motor())?;
    pool.advance_with_effort(id, 0.005)?;
    pool.advance_with_effort_at(0, 1, id, -0.001)?;
    pool.queue_effort(id, 0.013)?;
    let cut = fs::read(dir.join(file))?;
    fs::write(twin.path().join(file), &cut)?;
    rejected(pool.set_velocity_motor(u64::MAX, motor()), "motor target");
    rejected(
        pool.advance_with_payload_force(&[], [f64::NAN, 0., 0.]),
        "nonfinite",
    );
    rejected(pool.transfer(pool.owners()[0]), "distinct free slot");
    rejected(pool.replace_worker(2), "unknown selective grasp worker");
    let pid = pool.worker_pid(0).unwrap();
    pool.replace_worker(0)?;
    assert_ne!(pool.worker_pid(0), Some(pid));
    pool.replace_worker(1)?;
    assert_eq!(pool.pending_joint_effort(id), Some(0.013));
    assert_eq!(pool.velocity_motor(id), motor());
    assert_eq!(fs::read(dir.join(file))?, cut);
    drop(pool);
    rejected(
        SplitGraspPool::create(worker(), dir, 2, spec.clone(), policy),
        "session exists",
    );
    rejected(
        SplitGraspPool::open_scene(worker(), dir, Some(3), spec.clone(), policy),
        "differs",
    );
    rejected(
        SplitGraspPool::open_scene(
            worker(),
            dir,
            None,
            spec.clone(),
            GraspPlacement::Adaptive { release_dwell: 2 },
        ),
        "differs",
    );
    let mut edited = spec.clone();
    edited.payload.payload.mass *= 2.;
    rejected(
        SplitGraspPool::open_scene(worker(), dir, None, edited, policy),
        "differs",
    );
    assert_eq!(fs::read(dir.join(file))?, cut);
    let mut reopened = SplitGraspPool::open_scene(worker(), dir, Some(2), spec, policy)?;
    let mut reference = SplitGraspPool::resume(worker(), twin.path())?;
    assert_eq!(reopened.placement(), policy);
    assert_eq!(reopened.stats().splits, 0);
    reopened.advance()?;
    reference.advance_with_efforts_at(0, 2, &[])?;
    assert_eq!(reopened.observation(), reference.observation());
    assert_eq!(reopened.payload_reactions(), reference.payload_reactions());
    assert_eq!(reopened.image().unwrap(), reference.image().unwrap());
    assert_eq!(reopened.pending_joint_effort(id), None);
    Ok(())
}

#[test]
fn striped_members_recover_per_owner_and_reject_partial_commands() -> Result<()> {
    let spec = fleet()?;
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("barrier.gzgraspfleet");
    let placement = GraspFleetPlacement::RoundRobin;
    let id = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let part = spec.assemblies[1].payload.payload.id;
    let model = spec.assemblies[0].payload.tree.model_id;
    let mut p = GraspFleetPool::open_scene(worker(), dir.path(), None, spec.clone(), placement)?;
    p.set_velocity_motor(id, motor())?;
    p.advance()?;
    p.queue_effort(id, 0.013)?;
    let cut = fs::read(&path)?;
    rejected(
        p.advance_with_inputs(&[(id, 0.), (id, 0.)], &[]),
        "duplicate",
    );
    rejected(
        p.advance_with_inputs(&[(id, f64::INFINITY)], &[]),
        "overflowing",
    );
    rejected(
        p.advance_with_inputs(&[], &[(part, [0.; 3]), (part, [0.; 3])]),
        "duplicate",
    );
    rejected(
        p.advance_with_inputs(&[], &[(part, [f64::NAN; 3])]),
        "nonfinite",
    );
    rejected(
        p.advance_with_inputs(&[], &[(part, [0.; 3]); 3]),
        "too many",
    );
    rejected(p.queue_effort(id, f64::NAN), "accumulated");
    rejected(
        p.set_velocity_motor(
            id,
            Some(JointVelocityMotor {
                target_velocity: 0.,
                max_force: -1.,
            }),
        ),
        "motor setting",
    );
    rejected(p.transfer(model, 0), "migration destination");
    rejected(p.replace_worker(2), "unknown grasp fleet slot");
    let state = p.observation(model).unwrap().clone();
    for slot in 0..2 {
        let pid = p.worker_pid(slot);
        p.replace_worker(slot)?;
        assert_ne!(p.worker_pid(slot), pid);
    }
    assert_eq!(p.observation(model), Some(&state));
    assert_eq!(p.pending_joint_effort(id), Some(0.013));
    assert_eq!(fs::read(&path)?, cut);
    drop(p);
    rejected(
        GraspFleetPool::create(worker(), dir.path(), 2, spec.clone(), placement),
        "already exists",
    );
    rejected(
        GraspFleetPool::open_scene(worker(), dir.path(), Some(3), spec.clone(), placement),
        "differ",
    );
    rejected(
        GraspFleetPool::open_scene(
            worker(),
            dir.path(),
            None,
            spec.clone(),
            GraspFleetPlacement::Packed,
        ),
        "differ",
    );
    let mut edited = spec.clone();
    edited.assemblies[0].payload.payload.mass *= 2.;
    rejected(
        GraspFleetPool::open_scene(worker(), dir.path(), None, edited, placement),
        "differ",
    );
    for bad in [&cut[..7], &cut[..cut.len() - 1]] {
        fs::write(&path, bad)?;
        rejected(
            GraspFleetPool::resume(worker(), dir.path()),
            "format or checksum",
        );
        assert_eq!(fs::read(&path)?, bad);
    }
    fs::write(&path, cut)?;
    let mut reopened = GraspFleetPool::open_scene(worker(), dir.path(), None, spec, placement)?;
    assert_eq!(reopened.generation(), 0);
    assert_eq!(reopened.placement(), placement);
    assert_eq!(reopened.observation(model), Some(&state));
    reopened.advance_with_inputs_at(0, 1, &[], &[(part, [0.2, 0., 0.])])?;
    assert_eq!(reopened.pending_joint_effort(id), None);
    assert_eq!(reopened.velocity_motor(id), motor());
    Ok(())
}

#[test]
fn coupled_owner_rejects_invalid_batch_without_consuming_other_members_input() -> Result<()> {
    let dir = tempfile::tempdir()?;
    let twin = tempfile::tempdir()?;
    let file = "barrier.gzgraspcluster";
    let spec = fleet()?;
    let id = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let part = spec.assemblies[1].payload.payload.id;
    let mut p = CoupledGraspFleetPool::open_scene(worker(), dir.path(), None, spec.clone())?;
    p.advance()?;
    p.queue_effort(id, 0.025)?;
    p.set_velocity_motor(id, motor())?;
    let cut = fs::read(dir.path().join(file))?;
    fs::write(twin.path().join(file), &cut)?;
    rejected(p.queue_effort(id, f64::NAN), "invalid coupled fleet torque");
    rejected(
        p.set_velocity_motor(
            id,
            Some(JointVelocityMotor {
                target_velocity: f64::NAN,
                max_force: 1.,
            }),
        ),
        "invalid coupled fleet motor",
    );
    rejected(p.advance_with_inputs(&[(id, 0.); 15], &[]), "too many");
    rejected(
        p.advance_with_inputs(&[(id, 0.02), (id, 0.01)], &[]),
        "duplicate",
    );
    rejected(p.advance_with_inputs(&[(u64::MAX, 0.02)], &[]), "invalid");
    rejected(
        p.advance_with_inputs(&[], &[(part, [0.; 3]), (part, [1.; 3])]),
        "duplicate",
    );
    rejected(
        p.advance_with_inputs(&[], &[(part, [f64::NAN; 3])]),
        "invalid",
    );
    rejected(p.transfer(p.owner()), "destination");
    rejected(p.replace_worker(2), "unknown coupled fleet slot");
    let digest = p.image().unwrap().to_vec();
    assert_eq!(p.owners(), [0, 0]);
    for slot in 0..2 {
        let pid = p.worker_pid(slot);
        p.replace_worker(slot)?;
        assert_ne!(p.worker_pid(slot), pid);
    }
    assert_eq!(p.generation(), 0);
    assert_eq!(p.image(), Some(digest.as_slice()));
    assert_eq!(fs::read(dir.path().join(file))?, cut);
    drop(p);
    rejected(
        CoupledGraspFleetPool::create(worker(), dir.path(), 2, spec.clone()),
        "already exists",
    );
    rejected(
        CoupledGraspFleetPool::open_scene(worker(), dir.path(), Some(3), spec.clone()),
        "differs",
    );
    let mut changed = spec.clone();
    changed.assemblies[1].payload.payload.mass *= 1.1;
    rejected(
        CoupledGraspFleetPool::open_scene(worker(), dir.path(), None, changed),
        "differs",
    );
    let mut recovered = CoupledGraspFleetPool::open_scene(worker(), dir.path(), None, spec)?;
    let mut reference = CoupledGraspFleetPool::resume(worker(), twin.path())?;
    recovered.advance_with_inputs_at(0, 1, &[], &[(part, [0.2, 0., 0.])])?;
    reference.advance_with_inputs(&[], &[(part, [0.2, 0., 0.])])?;
    assert_eq!(recovered.image().unwrap(), reference.image().unwrap());
    assert_eq!(recovered.cross_reactions(), reference.cross_reactions());
    assert_eq!(recovered.pending_joint_effort(id), None);
    Ok(())
}

#[test]
fn adaptive_reopen_preserves_each_recording_policy_and_rejects_changed_construction() -> Result<()>
{
    let spec = fleet()?;
    let budget = GraspReplayBudget {
        max_intervals: 16,
        max_events: 16,
    };
    let id = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let model = spec.assemblies[0].payload.tree.model_id;
    for policy in [
        GraspFleetMerge::ClearMembers,
        GraspFleetMerge::WarmMembers,
        GraspFleetMerge::VerifiedReplay(budget),
    ] {
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("barrier.gzadaptivegraspfleet");
        let open = |scene: GraspFleetSpec, width: Option<u8>| match policy {
            GraspFleetMerge::ClearMembers => {
                AdaptiveGraspFleetPool::open_scene(worker(), dir.path(), width, scene)
            }
            GraspFleetMerge::VerifiedReplay(b) => AdaptiveGraspFleetPool::open_scene_with_replay(
                worker(),
                dir.path(),
                width,
                scene,
                b,
            ),
            GraspFleetMerge::WarmMembers => AdaptiveGraspFleetPool::open_scene_with_policy(
                worker(),
                dir.path(),
                width,
                scene,
                policy,
            ),
        };
        let mut p = open(spec.clone(), None)?;
        p.set_velocity_motor(id, motor())?;
        p.advance()?;
        p.queue_effort(id, 0.008)?;
        let cut = fs::read(&path)?;
        let image = p.image(model).unwrap().to_vec();
        rejected(p.transfer(u64::MAX, 1), "unknown adaptive fleet model");
        for slot in 0..p.width() {
            let pid = p.worker_pid(slot);
            p.replace_worker(slot)?;
            assert_ne!(p.worker_pid(slot), pid);
        }
        assert_eq!(p.image(model), Some(image.as_slice()));
        assert_eq!(p.pending_joint_effort(id), Some(0.008));
        assert!(p.member_timing().is_none() && p.replay_timing().is_none());
        assert_eq!(fs::read(&path)?, cut);
        drop(p);
        rejected(
            AdaptiveGraspFleetPool::create_with_policy(
                worker(),
                dir.path(),
                2,
                spec.clone(),
                policy,
            ),
            "already exists",
        );
        rejected(open(spec.clone(), Some(3)), "differ");
        let mut changed = spec.clone();
        changed.assemblies[0].payload.payload.mass += 1.;
        rejected(open(changed, None), "differ");
        let other = if policy == GraspFleetMerge::WarmMembers {
            GraspFleetMerge::ClearMembers
        } else {
            GraspFleetMerge::WarmMembers
        };
        rejected(
            AdaptiveGraspFleetPool::open_scene_with_policy(
                worker(),
                dir.path(),
                None,
                spec.clone(),
                other,
            ),
            "differ",
        );
        rejected(
            CoupledGraspFleetPool::open_scene(worker(), dir.path(), None, spec.clone()),
            "different grasp profile",
        );
        assert_eq!(fs::read(&path)?, cut);
        let mut corrupt = cut.clone();
        corrupt[0] = 0xff;
        fs::write(&path, &corrupt)?;
        rejected(
            AdaptiveGraspFleetPool::resume(worker(), dir.path()),
            "unsupported",
        );
        corrupt.truncate(37);
        fs::write(&path, &corrupt)?;
        rejected(
            AdaptiveGraspFleetPool::resume(worker(), dir.path()),
            "size or digest",
        );
        fs::write(path, cut)?;
        let mut p = open(spec.clone(), Some(2))?;
        assert_eq!(p.merge_policy(), policy);
        assert_eq!(p.image(model), Some(image.as_slice()));
        assert_eq!(p.velocity_motor(id), motor());
        p.advance()?;
        assert_eq!(p.tick(), 2);
        assert_eq!(p.pending_joint_effort(id), None);
    }
    Ok(())
}

#[test]
fn native_grasp_replacement_and_transfer_preserve_unconsumed_torque_and_motor() -> Result<()> {
    let spec = fleet()?.assemblies.remove(0);
    let id = spec.payload.tree.joints[0].joint_id;
    let dir = tempfile::tempdir()?;
    let twin = tempfile::tempdir()?;
    let file = "barrier.gzgrasptree";
    let mut p = GraspTreePool::open_scene(worker(), dir.path(), None, spec.clone())?;
    p.set_velocity_motor(id, motor())?;
    p.queue_effort(id, 0.031)?;
    p.drop_next_acknowledgement(p.owner())?;
    p.advance_with_effort(id, 0.003)?;
    p.queue_effort(id, 0.006)?;
    let cut = fs::read(dir.path().join(file))?;
    fs::write(twin.path().join(file), &cut)?;
    rejected(p.transfer(p.owner()), "destination");
    rejected(p.replace_worker(2), "unknown floating tree worker");
    rejected(
        p.set_velocity_motor(u64::MAX, motor()),
        "invalid floating tree motor",
    );
    let pid = p.worker_pid(0);
    p.replace_worker(0)?;
    p.replace_worker(1)?;
    assert_ne!(pid, p.worker_pid(0));
    assert_eq!(
        p.observed_payload().unwrap(),
        (p.payload_state(), p.payload_reactions())
    );
    assert_eq!(p.observed_velocity_motors().unwrap().next(), Some(motor()));
    assert_eq!(fs::read(dir.path().join(file))?, cut);
    drop(p);
    rejected(
        GraspTreePool::create(worker(), dir.path(), 2, spec.clone()),
        "already exists",
    );
    rejected(
        GraspTreePool::open_scene(worker(), dir.path(), Some(3), spec.clone()),
        "differs",
    );
    let mut changed = spec.clone();
    changed.payload.payload.mass *= 2.;
    rejected(
        GraspTreePool::open_scene(worker(), dir.path(), None, changed),
        "differs",
    );
    let mut p = GraspTreePool::open_scene(worker(), dir.path(), Some(2), spec)?;
    let mut reference = GraspTreePool::resume(worker(), twin.path())?;
    p.transfer(1)?;
    assert_eq!(
        (p.generation(), p.owner(), p.pending_joint_effort(id)),
        (1, 1, Some(0.006))
    );
    p.advance()?;
    reference.advance()?;
    assert_eq!(p.image().unwrap(), reference.image().unwrap());
    assert_eq!(p.observed_payload(), reference.observed_payload());
    Ok(())
}

#[test]
fn touching_payloads_open_coupled_and_continue_the_same_reactions_after_worker_replacement()
-> Result<()> {
    let mut spec = fleet()?;
    let first = spec.assemblies[0].payload.payload;
    let second = &mut spec.assemblies[1].payload.payload;
    second.position = first.position;
    second.position[2] += first.radius + second.radius - 0.0005;
    second.velocity[2] = -0.2;
    let directory = tempfile::tempdir()?;
    let reference_dir = tempfile::tempdir()?;
    let mut p =
        AdaptiveGraspFleetPool::open_scene(worker(), directory.path(), Some(2), spec.clone())?;
    let mut reference =
        CoupledGraspFleetPool::open_scene(worker(), reference_dir.path(), Some(2), spec.clone())?;
    assert!(p.is_coupled());
    assert_eq!(p.joined_at(), None);
    for tick in 0..4 {
        if tick == 1 {
            assert!(
                p.cross_reactions()
                    .iter()
                    .any(|pair| pair.reaction.normal_impulse > 0.)
            );
            let original = p.worker_pid(0);
            p.replace_worker(0)?;
            p.replace_worker(1)?;
            assert_ne!(original, p.worker_pid(0));
            drop(p);
            p = AdaptiveGraspFleetPool::open_scene(worker(), directory.path(), None, spec.clone())?;
            assert_eq!(p.cross_reactions(), reference.cross_reactions());
        }
        reference.advance()?;
        p.advance()?;
        assert_eq!(p.cross_reactions(), reference.cross_reactions());
        for a in &spec.assemblies {
            let model = a.payload.tree.model_id;
            assert_eq!(p.observation(model), reference.observation(model));
            assert_eq!(p.payload_state(model), reference.payload_state(model));
        }
    }
    Ok(())
}

#[test]
fn exact_lock_refuses_a_motor_while_its_free_sibling_keeps_turning() -> Result<()> {
    let mut spec = fleet()?;
    let first = &mut spec.assemblies[0].payload;
    first.exact_revolute_locks = true;
    first.limits[0].lower = 0.;
    first.limits[0].upper = 0.;
    let locked = first.limits[0].joint_id;
    let loose = first.limits[1].joint_id;
    let model = first.tree.model_id;
    let a = tempfile::tempdir()?;
    let b = tempfile::tempdir()?;
    let c = tempfile::tempdir()?;
    let d = tempfile::tempdir()?;
    let mut native =
        GraspTreePool::open_scene(worker(), a.path(), None, spec.assemblies[0].clone())?;
    let mut split = SplitGraspPool::open_scene(
        worker(),
        b.path(),
        None,
        spec.assemblies[0].clone(),
        GraspPlacement::KeepTogether,
    )?;
    let mut fleet = GraspFleetPool::open_scene(
        worker(),
        c.path(),
        None,
        spec.clone(),
        GraspFleetPlacement::Packed,
    )?;
    let mut coupled = CoupledGraspFleetPool::open_scene(worker(), d.path(), None, spec)?;
    rejected(
        native.set_velocity_motor(locked, motor()),
        "exact revolute lock",
    );
    rejected(split.set_velocity_motor(locked, motor()), "motor target");
    rejected(fleet.set_velocity_motor(locked, motor()), "exact lock");
    rejected(coupled.set_velocity_motor(locked, motor()), "exact lock");
    native.set_velocity_motor(loose, motor())?;
    split.set_velocity_motor(loose, motor())?;
    fleet.set_velocity_motor(loose, motor())?;
    coupled.set_velocity_motor(loose, motor())?;
    for _ in 0..8 {
        native.advance()?;
        split.advance()?;
        fleet.advance()?;
        coupled.advance()?;
    }
    for state in [
        native.observation(),
        split.observation(),
        fleet.observation(model).unwrap(),
        coupled.observation(model).unwrap(),
    ] {
        let joint = |id| state.joints.iter().find(|j| j.joint_id == id).unwrap();
        assert_eq!((joint(locked).q, joint(locked).qdot), (0., 0.));
        assert!(joint(loose).q.abs() > 1e-8);
        assert_eq!(joint(loose), &native.observation().joints[1]);
    }
    Ok(())
}

#[test]
fn invalid_authored_fleet_never_publishes_a_checkpoint_over_another_profile() -> Result<()> {
    let spec = fleet()?;
    spec.validate()?;
    let dir = tempfile::tempdir()?;
    let path = dir.path().join("barrier.gzgraspfleet");
    let placement = GraspFleetPlacement::Packed;
    rejected(
        GraspFleetPool::open_scene(worker(), dir.path(), Some(1), spec.clone(), placement),
        "two to eight",
    );
    let mut changed = spec.clone();
    changed.assemblies.reverse();
    rejected(changed.validate(), "ascending");
    changed = spec.clone();
    changed.assemblies[1].payload.payload.id = changed.assemblies[0].payload.payload.id;
    rejected(changed.validate(), "duplicate public ID");
    assert!(!path.exists());
    let p = GraspFleetPool::open_scene(worker(), dir.path(), Some(2), spec.clone(), placement)?;
    drop(p);
    let before = fs::read(&path)?;
    rejected(
        AdaptiveGraspFleetPool::open_scene(worker(), dir.path(), None, spec.clone()),
        "another distributed physics profile",
    );
    rejected(
        SplitGraspPool::open_scene(
            worker(),
            dir.path(),
            None,
            spec.assemblies[0].clone(),
            GraspPlacement::KeepTogether,
        ),
        "another physics profile",
    );
    assert_eq!(fs::read(path)?, before);
    Ok(())
}

#[test]
fn split_payload_migration_without_a_durable_commit_preserves_both_owners_and_the_next_load()
-> Result<()> {
    use gz_physics_distributed::articulation::ArticulationError;
    let mut s = fleet()?.assemblies.remove(0);
    s.payload.payload.position[0] += 2.;
    let id = s.payload.tree.joints[0].joint_id;
    let dir = tempfile::tempdir()?;
    let twin = tempfile::tempdir()?;
    let file = "barrier.gzsplitgrasp";
    let policy = GraspPlacement::Adaptive { release_dwell: 2 };
    let mut p = SplitGraspPool::open_scene(worker(), dir.path(), Some(3), s.clone(), policy)?;
    for _ in 0..4 {
        p.advance()?;
    }
    assert_eq!(p.stats().splits, 1);
    assert_eq!(p.owners(), [0, 1]);
    p.queue_effort(id, 0.004)?;
    let cut = fs::read(dir.path().join(file))?;
    fs::write(twin.path().join(file), &cut)?;
    let mut reference = SplitGraspPool::resume(worker(), twin.path())?;
    let pending = dir.path().join("barrier.pending.gzhinge");
    fs::create_dir(&pending)?;
    assert!(matches!(
        p.transfer_payload(2),
        Err(ArticulationError::Publication(_))
    ));
    assert_eq!(fs::read(dir.path().join(file))?, cut);
    assert_eq!(p.owners(), reference.owners());
    assert_eq!(p.worker_pid(0), None);
    assert!(p.advance().is_err());
    fs::remove_dir(pending)?;
    drop(p);
    let mut p = SplitGraspPool::open_scene(worker(), dir.path(), Some(3), s, policy)?;
    assert_eq!(p.generation(), reference.generation());
    assert_eq!(p.pending_joint_effort(id), Some(0.004));
    p.transfer_payload(2)?;
    p.transfer(1)?;
    assert_eq!(p.owners(), [1, 2]);
    for slot in 0..3 {
        let pid = p.worker_pid(slot).unwrap();
        p.replace_worker(slot)?;
        assert_ne!(p.worker_pid(slot), Some(pid));
    }
    let force = [0.3, -0.1, 0.05];
    p.advance_with_payload_force(&[], force)?;
    reference.advance_with_payload_force(&[], force)?;
    assert_eq!(p.observation(), reference.observation());
    assert_eq!(p.image().unwrap(), reference.image().unwrap());
    assert_eq!(p.payload_state(), reference.payload_state());
    assert_eq!(p.payload_reactions(), reference.payload_reactions());
    assert_eq!(p.stats(), reference.stats());
    Ok(())
}

#[path = "support/tree_archive_lifecycle.rs"]
mod tree_archive_lifecycle;

#[test]
fn single_and_selectively_placed_grippers_recover_their_last_motor_load() -> Result<()> {
    let spec = fleet()?.assemblies.remove(0);
    let joint = spec.payload.tree.joints[0].joint_id;
    use gz_physics_distributed::floating_tree::FloatingTreePool;
    tree_archive_lifecycle::check(
        "barrier.gzfloatingtree",
        |exe, dir| FloatingTreePool::create(exe, dir, 2, spec.payload.tree.clone()),
        FloatingTreePool::resume,
        |p| {
            p.advance_with_effort(joint, 0.04)?;
            p.transfer(1)?;
            p.queue_effort(joint, 0.0625)?;
            assert!(p.advance_with_effort_at(p.epoch(), 0, joint, 2.).is_err());
            Ok(())
        },
        |p| p.advance_with_effort(joint, -0.003),
        |a, b| {
            assert_eq!(a.owner(), b.owner());
            assert_eq!(a.pending_joint_effort(joint), b.pending_joint_effort(joint));
            assert_eq!(a.observation(), b.observation());
            assert_eq!(a.image(), b.image());
        },
    )?;
    tree_archive_lifecycle::check(
        "barrier.gzgrasptree",
        |exe, dir| GraspTreePool::create(exe, dir, 2, spec.clone()),
        GraspTreePool::resume,
        |p| {
            p.set_velocity_motor(joint, motor())?;
            p.advance()?;
            p.transfer(1)?;
            p.queue_effort(joint, 0.0625)?;
            assert!(p.advance_with_effort_at(p.epoch(), 0, joint, 2.).is_err());
            Ok(())
        },
        |p| p.advance_with_effort(joint, -0.003),
        |a, b| {
            assert_eq!(a.owner(), b.owner());
            assert_eq!(a.generation(), b.generation());
            assert_eq!(a.pending_joint_effort(joint), b.pending_joint_effort(joint));
            assert_eq!(a.observation(), b.observation());
            assert_eq!(a.observed_payload(), b.observed_payload());
        },
    )?;
    tree_archive_lifecycle::check(
        "barrier.gzsplitgrasp",
        |exe, dir| SplitGraspPool::create(exe, dir, 2, spec.clone(), GraspPlacement::KeepTogether),
        SplitGraspPool::resume,
        |p| {
            p.advance_with_effort(joint, 0.04)?;
            p.transfer(1)?;
            p.queue_effort(joint, 0.0625)?;
            assert!(p.advance_with_effort_at(p.epoch(), 0, joint, 2.).is_err());
            Ok(())
        },
        |p| p.advance_with_effort(joint, -0.003),
        |a, b| {
            assert_eq!(a.owners(), b.owners());
            assert_eq!(a.generation(), b.generation());
            assert_eq!(a.pending_joint_effort(joint), b.pending_joint_effort(joint));
            assert_eq!(a.observation(), b.observation());
            assert_eq!(a.payload_reactions(), b.payload_reactions());
        },
    )
}

#[test]
fn separate_and_coupled_fleets_publish_only_complete_loaded_intervals() -> Result<()> {
    let mut spec = fleet()?;
    let joint = spec.assemblies[0].payload.tree.joints[0].joint_id;
    let model = spec.assemblies[0].payload.tree.model_id;
    let part = spec.assemblies[1].payload.payload.id;
    tree_archive_lifecycle::check(
        "barrier.gzgraspfleet",
        |exe, dir| {
            GraspFleetPool::create(exe, dir, 2, spec.clone(), GraspFleetPlacement::RoundRobin)
        },
        GraspFleetPool::resume,
        |p| {
            p.advance_with_inputs(&[(joint, 0.05)], &[])?;
            p.queue_effort(joint, -0.025)?;
            assert!(p.advance_with_inputs_at(p.epoch(), 0, &[], &[]).is_err());
            Ok(())
        },
        |p| p.advance_with_inputs(&[], &[(part, [0., 0., 0.06])]),
        |a, b| {
            assert_eq!(a.owners(), b.owners());
            assert_eq!(a.pending_joint_effort(joint), b.pending_joint_effort(joint));
            assert_eq!(a.observation(model), b.observation(model));
            assert_eq!(a.payload_state(model), b.payload_state(model));
        },
    )?;
    let first = spec.assemblies[0].payload.payload;
    let second = &mut spec.assemblies[1].payload.payload;
    second.position = first.position;
    second.position[2] += first.radius + second.radius - 0.0005;
    second.velocity[2] = -0.2;
    // Both topologies keep the original native manifold through a refused save.
    macro_rules! coupled {
        ($pool:ty, $file:literal) => {
            tree_archive_lifecycle::check(
                $file,
                |exe, dir| <$pool>::create(exe, dir, 2, spec.clone()),
                <$pool>::resume,
                |p| {
                    p.advance()?;
                    assert!(
                        p.cross_reactions()
                            .iter()
                            .any(|hit| hit.reaction.normal_impulse > 0.)
                    );
                    p.queue_effort(joint, 0.0625)?;
                    assert!(p.advance_with_inputs_at(p.epoch(), 0, &[], &[]).is_err());
                    Ok(())
                },
                |p| p.advance_with_inputs(&[], &[(part, [0.001, 0., 0.])]),
                |a, b| {
                    assert_eq!(a.owners(), b.owners());
                    assert_eq!(a.generation(), b.generation());
                    assert_eq!(a.pending_joint_effort(joint), b.pending_joint_effort(joint));
                    assert_eq!(a.cross_reactions(), b.cross_reactions());
                    for robot in &spec.assemblies {
                        let id = robot.payload.tree.model_id;
                        assert_eq!(a.observation(id), b.observation(id));
                        assert_eq!(a.payload_state(id), b.payload_state(id));
                    }
                },
            )?;
        };
    }
    coupled!(CoupledGraspFleetPool, "barrier.gzgraspcluster");
    coupled!(AdaptiveGraspFleetPool, "barrier.gzadaptivegraspfleet");
    Ok(())
}
