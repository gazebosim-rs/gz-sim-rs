// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_distributed::coordinator::{RecoveryError, RecoveryPlan};
use std::{fs, path::Path};

pub(super) fn fresh(run: u64, id: u8, bodies: &[Body]) -> io::Result<LocalPeer> {
    let seed = Snapshot {
        bodies: bodies.to_vec(),
        ..Snapshot::default()
    };
    Ok(LocalPeer {
        id,
        worker: Worker::new(run, id, seed.clone()).map_err(io::Error::other)?,
        seed,
        link: Rc::new(Link::default()),
    })
}

pub(super) fn resume(file: &Path) -> Coordinator<LocalPeer> {
    let plan = RecoveryPlan::open(file).unwrap();
    assert_eq!(plan.run_id(), RUN);
    plan.resume(fresh).unwrap()
}

#[test]
fn a_new_coordinator_rebuilds_contact_history_inputs_generations_and_receipts_from_disk() {
    let (peers, links) = peers(initial());
    let mut c = Coordinator::new_recorded(RUN, peers, 256).unwrap();
    let dir = tempfile::tempdir().unwrap();
    // Promotion at tick zero reaches the boundary ahead of first contact.
    c.transfer(1, true).unwrap();
    while c.frame().workers[1].snapshot.contacts == 0 {
        assert!(c.frame().tick < 140);
        c.advance().unwrap();
    }
    c.queue_impulse(1, [1.2, -0., 0.]).unwrap();
    let before = dir.path().join("before.gzr");
    c.save_recovery(&before).unwrap();
    let sequence = links[0].requests.borrow().last().unwrap().sequence + 2;
    links[0].next_fault.set(Some((sequence, Fault::LoseReply)));
    assert!(matches!(c.transfer_island(1), Err(Error::Transport(_))));
    let interrupted = dir.path().join("interrupted.gzr");
    c.save_recovery(&interrupted).unwrap();
    assert_eq!(fs::read(&before).unwrap(), fs::read(&interrupted).unwrap());
    let mut rebuilt = resume(&interrupted);
    assert_eq!(rebuilt.frame(), c.frame());
    assert_eq!(
        rebuilt.transfer_island(1).unwrap(),
        c.transfer_island(1).unwrap()
    );
    let published = dir.path().join("published.gzr");
    rebuilt.save_recovery(&published).unwrap();
    let mut after = resume(&published);
    for _ in 0..30 {
        assert_eq!(after.advance().unwrap(), c.advance().unwrap());
    }
    for w in [0, 1] {
        after.recover(w).unwrap();
    }
    assert_eq!(after.advance().unwrap(), c.advance().unwrap());
}

#[test]
fn a_saved_prefix_is_immutable_and_divergent_replacements_are_refused() {
    let (peers, _) = peers(initial());
    let mut c = Coordinator::new_recorded(RUN, peers, 20).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("seed.gzr");
    c.save_recovery(&path).unwrap();
    let bytes = fs::read(&path).unwrap();
    c.advance().unwrap();
    assert!(
        matches!(c.save_recovery(&path), Err(RecoveryError::Io(e)) if e.kind() == io::ErrorKind::AlreadyExists)
    );
    assert_eq!(fs::read(&path).unwrap(), bytes);
    assert_eq!(resume(&path).frame().tick, 0);
    let error = RecoveryPlan::open(&path)
        .unwrap()
        .resume(|run, id, bodies| {
            if id == 0 {
                let mut altered = bodies.to_vec();
                altered[0].angular[2] = -0.;
                fresh(run, id, &altered)
            } else {
                fresh(run, id, bodies)
            }
        });
    assert!(matches!(error, Err(RecoveryError::Divergence)));
    assert!(matches!(
        RecoveryPlan::open(&path).unwrap().resume(|run, id, seed| {
            if id == 1 {
                Err(io::Error::other("worker failed to start"))
            } else {
                fresh(run, id, seed)
            }
        }),
        Err(RecoveryError::Io(_))
    ));
    let (regular, _) = group(8);
    assert!(matches!(
        regular.save_recovery(dir.path().join("disabled")),
        Err(RecoveryError::Format(_))
    ));
}

#[test]
fn damaged_files_and_inconsistent_action_counts_fail_before_running_physics() {
    use sha2::{Digest, Sha256};
    let (peers, _) = peers(initial());
    let mut c = Coordinator::new_recorded(RUN, peers, 8).unwrap();
    c.advance().unwrap();
    let dir = tempfile::tempdir().unwrap();
    let original = dir.path().join("good");
    let path = dir.path().join("bad");
    c.save_recovery(&original).unwrap();
    let bytes = fs::read(original).unwrap();
    for cut in [0, 8, 39, 70, bytes.len() - 1] {
        fs::write(&path, &bytes[..cut]).unwrap();
        assert!(RecoveryPlan::open(&path).is_err());
    }
    for index in [0, 8, bytes.len() - 3] {
        let mut bad = bytes.clone();
        bad[index] ^= 1;
        fs::write(&path, bad).unwrap();
        assert!(RecoveryPlan::open(&path).is_err());
    }
    let good = std::str::from_utf8(&bytes[40..]).unwrap();
    let write_payload = |payload: &str| {
        let mut file = bytes[..8].to_vec();
        file.extend_from_slice(&Sha256::digest(payload.as_bytes()));
        file.extend_from_slice(payload.as_bytes());
        fs::write(&path, file).unwrap();
    };
    for bad in [
        good.trim_end().to_owned(),
        good.replace("\"action_count\":1", "\"action_count\":2"),
        good.replace("\"advance\"", "\"bogus\""),
        good.replace("\"limit\":8", "\"limit\":0"),
    ] {
        write_payload(&bad);
        assert!(RecoveryPlan::open(&path).is_err());
    }
}

#[test]
fn actions_from_another_robot_cannot_resume_against_the_wrong_body_ledger() {
    use gz_physics_distributed::physics::BodyWrench;
    use sha2::{Digest, Sha256};

    let dir = tempfile::tempdir().unwrap();
    let mut seeds = initial();
    let mut original = seeds[1][0].clone();
    original.id = 102;
    seeds[1][0] = original.clone();
    let (donor_peers, _) = peers(seeds);
    let mut donor = Coordinator::new_recorded(RUN, donor_peers, 256).unwrap();
    let wrench = BodyWrench {
        id: original.id,
        force: [0.15, 0., 0.],
        torque: [0., 0., 0.02],
    };
    donor
        .set_velocity(original.id, [0.01, 0., 0.], [0.; 3])
        .unwrap();
    donor
        .impulse_now(original.id, [0.01, 0., 0.], [0.; 3])
        .unwrap();
    donor.queue_impulse(original.id, [0.01, 0., 0.]).unwrap();
    donor
        .advance_routed_with_wrenches(std::slice::from_ref(&wrench))
        .unwrap();
    donor
        .advance_in_field([0., 0., -9.81], std::slice::from_ref(&wrench))
        .unwrap();
    donor
        .replace_state(
            original.id,
            gz_physics::BodyState {
                position: original.position,
                orientation: original.orientation,
                velocity: original.linear,
                angular_velocity: original.angular,
            },
        )
        .unwrap();
    donor.retire(original.id).unwrap();
    let donor_file = dir.path().join("donor");
    donor.save_recovery(&donor_file).unwrap();
    assert_eq!(resume(&donor_file).frame(), donor.frame());

    let (recipient_peers, _) = peers(initial());
    let mut recipient = Coordinator::new_recorded(RUN, recipient_peers, 256).unwrap();
    recipient.advance().unwrap();
    let accepted = dir.path().join("recipient");
    recipient.save_recovery(&accepted).unwrap();
    let bytes = fs::read(&accepted).unwrap();
    let header = std::str::from_utf8(&bytes[40..])
        .unwrap()
        .lines()
        .next()
        .unwrap();
    let donor_bytes = fs::read(&donor_file).unwrap();
    let foreign = std::str::from_utf8(&donor_bytes[40..]).unwrap();
    let mixed = dir.path().join("mixed");
    let mut actions = 0;
    for action in foreign.lines().skip(1) {
        let payload = format!("{header}\n{action}\n");
        let mut envelope = bytes[..8].to_vec();
        envelope.extend_from_slice(&Sha256::digest(payload.as_bytes()));
        envelope.extend_from_slice(payload.as_bytes());
        fs::write(&mixed, envelope).unwrap();
        assert!(
            matches!(
                RecoveryPlan::open(&mixed).unwrap().resume(fresh),
                Err(RecoveryError::Coordinator(_))
            ),
            "foreign action accepted or reached journal verification: {action}"
        );
        actions += 1;
    }
    assert_eq!(actions, 7);
    assert_eq!(resume(&accepted).frame(), recipient.frame());
}

#[test]
fn saved_state_edits_and_contact_handoffs_cannot_be_relabelled_on_replay() {
    use serde_json::{Value, json};
    use sha2::{Digest, Sha256};

    let (workers, _) = peers(initial());
    let mut live = Coordinator::new_recorded(RUN, workers, 512).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let original = dir.path().join("original");
    let wrong = dir.path().join("mismatched");
    let body = live.frame().body(2).unwrap().1.clone();
    live.replace_state(
        2,
        gz_physics::BodyState {
            position: body.position,
            orientation: body.orientation,
            velocity: body.linear,
            angular_velocity: [0., 0., 0.01],
        },
    )
    .unwrap();
    live.transfer(1, true).unwrap();
    while live.frame().workers[1].snapshot.contacts == 0 {
        assert!(live.frame().tick < 140);
        live.advance().unwrap();
    }
    live.transfer_island(1).unwrap();
    live.transfer_component(2).unwrap();
    live.save_recovery(&original).unwrap();
    let bytes = fs::read(&original).unwrap();
    let records: Vec<_> = std::str::from_utf8(&bytes[40..]).unwrap().lines().collect();
    for (kind, field, value) in [
        ("replace", "mass", json!(5.25)),
        ("replace", "size", json!([0.8, 0.7, 0.6])),
        ("replace", "friction", json!(0.4)),
        ("replace", "tier", json!("Fixed")),
        ("replace", "primitive", json!("sphere")),
        ("group", "member", json!(2)),
        ("solver", "member", json!(2)),
    ] {
        let mut lines = records.clone();
        let index = lines
            .iter()
            .position(|line| line.starts_with(&format!("{{\"{kind}\":")))
            .unwrap();
        let mut entry: Value = serde_json::from_str(lines[index]).unwrap();
        assert_ne!(entry[kind][field], value);
        entry[kind][field] = value;
        let encoded = entry.to_string();
        lines[index] = &encoded;
        let payload = lines.join("\n") + "\n";
        let mut envelope = bytes[..8].to_vec();
        envelope.extend_from_slice(&Sha256::digest(payload.as_bytes()));
        envelope.extend_from_slice(payload.as_bytes());
        fs::write(&wrong, envelope).unwrap();
        assert!(
            matches!(
                RecoveryPlan::open(&wrong).unwrap().resume(fresh),
                Err(RecoveryError::Divergence)
            ),
            "{kind}.{field}"
        );
    }
    let mut restored = resume(&original);
    assert_eq!(restored.frame(), live.frame());
    for _ in 0..8 {
        assert_eq!(restored.advance().unwrap(), live.advance().unwrap());
    }
}

#[test]
fn lost_replies_during_journal_replay_never_expose_a_partly_restored_robot() {
    use gz_physics_distributed::{physics::BodyWrench, protocol::Command};
    use std::mem::{Discriminant, discriminant};

    let (workers, _) = peers(initial());
    let mut live = Coordinator::new_recorded(RUN, workers, 512).unwrap();
    let mut staged = live.frame().body(2).unwrap().1.clone();
    staged.id = 3;
    staged.position = [0., 8., 0.];
    live.insert_body(staged).unwrap();
    live.set_velocity(3, [0.1, 0.02, 0.], [0., 0., 0.1])
        .unwrap();
    live.impulse_now(3, [0., 0.01, 0.], [0., 0., 0.002])
        .unwrap();
    let wrench = BodyWrench {
        id: 3,
        force: [0., 0.06, 0.],
        torque: [0., 0., 0.001],
    };
    live.advance_routed_with_wrenches(std::slice::from_ref(&wrench))
        .unwrap();
    live.advance_in_field([0., 0., -0.01], &[wrench]).unwrap();
    live.retire(3).unwrap();
    live.transfer(1, true).unwrap();
    while live.frame().workers[1].snapshot.contacts == 0 {
        assert!(live.frame().tick < 140);
        live.advance().unwrap();
    }
    live.queue_impulse(1, [0.003, 0., 0.]).unwrap();
    live.transfer_island(1).unwrap();
    live.advance().unwrap();
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("loaded");
    live.save_recovery(&file).unwrap();
    let original = fs::read(&file).unwrap();

    let observer = [Rc::new(Link::default()), Rc::new(Link::default())];
    let restored = RecoveryPlan::open(&file)
        .unwrap()
        .resume(|run, id, bodies| {
            let mut p = fresh(run, id, bodies)?;
            p.link = Rc::clone(&observer[usize::from(id)]);
            Ok(p)
        })
        .unwrap();
    assert_eq!(restored.frame(), live.frame());
    drop(restored);
    let mut injected = 0;
    for (slot, link) in observer.iter().enumerate() {
        let mut stages: Vec<(Discriminant<Command>, u64, u64)> = Vec::new();
        for request in link.requests.borrow().iter() {
            let kind = discriminant(&request.command);
            if let Some(row) = stages.iter_mut().find(|row| row.0 == kind) {
                row.2 = request.sequence;
            } else {
                stages.push((kind, request.sequence, request.sequence));
            }
        }
        for (_, first, last) in stages {
            for sequence in std::iter::once(first).chain((last != first).then_some(last)) {
                let interrupted = Rc::new(Link::default());
                interrupted
                    .next_fault
                    .set(Some((sequence, Fault::LoseReply)));
                let replay = RecoveryPlan::open(&file)
                    .unwrap()
                    .resume(|run, id, bodies| {
                        let mut p = fresh(run, id, bodies)?;
                        if usize::from(id) == slot {
                            p.link = Rc::clone(&interrupted);
                        }
                        Ok(p)
                    });
                assert!(interrupted.next_fault.get().is_none());
                assert!(
                    matches!(replay, Err(RecoveryError::Coordinator(Error::Transport(_)))),
                    "worker {slot}, sequence {sequence}"
                );
                injected += 1;
            }
        }
    }
    assert!(injected >= 20, "{injected} replay boundaries");
    eprintln!("Reopened an intact contact journal after {injected} interrupted reply boundaries");
    assert_eq!(fs::read(&file).unwrap(), original);
    let mut recovered = resume(&file);
    for _ in 0..8 {
        assert_eq!(recovered.advance().unwrap(), live.advance().unwrap());
    }
}

#[test]
fn recovery_binds_the_declared_seed_before_replaying_a_loaded_robot() {
    use gz_physics_distributed::protocol::Command;
    use sha2::{Digest, Sha256};

    let original_seeds = initial();
    let (workers, _) = peers(original_seeds.clone());
    let mut live = Coordinator::new_recorded(RUN, workers, 512).unwrap();
    live.transfer(1, true).unwrap();
    while live.frame().workers[1].snapshot.contacts == 0 {
        assert!(live.frame().tick < 140);
        live.advance().unwrap();
    }
    live.queue_impulse(1, [0.003, 0., 0.]).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let good = dir.path().join("loaded");
    live.save_recovery(&good).unwrap();
    let bytes = fs::read(&good).unwrap();
    let (header, actions) = std::str::from_utf8(&bytes[40..])
        .unwrap()
        .split_once('\n')
        .unwrap();
    let mut header: serde_json::Value = serde_json::from_str(header).unwrap();
    let wrong = dir.path().join("wrong-assembly");
    // The saved run used the original assembly. A supervisor that returns its
    // cached original worker must not validate an archive declaring a heavier body.
    header["seeds"][1][0]["mass"] = 5.25.into();
    let payload = format!("{header}\n{actions}");
    let mut envelope = bytes[..8].to_vec();
    envelope.extend_from_slice(&Sha256::digest(payload.as_bytes()));
    envelope.extend_from_slice(payload.as_bytes());
    fs::write(&wrong, envelope).unwrap();
    let observed = Rc::new(Link::default());
    let plan = RecoveryPlan::open(&wrong).unwrap();
    assert_eq!(plan.step(), live.frame().step());
    assert_eq!(plan.ground(), live.frame().ground());
    let result = plan.resume(|run, id, _| {
        let mut cached = fresh(run, id, &original_seeds[usize::from(id)])?;
        cached.link = observed.clone();
        Ok(cached)
    });
    assert!(matches!(result, Err(RecoveryError::Divergence)));
    assert!(
        observed
            .requests
            .borrow()
            .iter()
            .all(|r| matches!(r.command, Command::Observe))
    );
    let mut restored = resume(&good);
    for _ in 0..8 {
        assert_eq!(restored.advance().unwrap(), live.advance().unwrap());
    }
}

#[cfg(unix)]
#[test]
fn a_save_to_an_unreadable_directory_can_retry_the_same_immutable_name() {
    use std::os::unix::fs::PermissionsExt;

    let (workers, _) = peers(initial());
    let mut live = Coordinator::new_recorded(RUN, workers, 512).unwrap();
    live.transfer(1, true).unwrap();
    while live.frame().workers[1].snapshot.contacts == 0 {
        assert!(live.frame().tick < 140);
        live.advance().unwrap();
    }
    live.queue_impulse(1, [0., 0.003, 0.]).unwrap();
    let root = tempfile::tempdir().unwrap();
    let target = root.path().join("checkpoints");
    fs::create_dir(&target).unwrap();
    fs::set_permissions(&target, fs::Permissions::from_mode(0o300)).unwrap();
    // Superusers can open the directory despite its permission bits.
    if fs::File::open(&target).is_ok() {
        fs::set_permissions(&target, fs::Permissions::from_mode(0o700)).unwrap();
        return;
    }
    let path = target.join("loaded");
    let failed = live.save_recovery(&path);
    fs::set_permissions(&target, fs::Permissions::from_mode(0o700)).unwrap();
    assert!(
        matches!(failed, Err(RecoveryError::Io(e)) if e.kind() == io::ErrorKind::PermissionDenied)
    );
    assert_eq!(fs::read_dir(&target).unwrap().count(), 0);
    live.save_recovery(&path).unwrap();
    let mut restored = resume(&path);
    assert_eq!(restored.frame(), live.frame());
    for _ in 0..8 {
        assert_eq!(restored.advance().unwrap(), live.advance().unwrap());
    }
}

#[test]
fn a_lost_refined_impact_reply_leaves_the_saved_landing_replayable() {
    let dir = tempfile::tempdir().unwrap();
    for scope in ["uniform", "separation", "islands"] {
        let seeds = [1, 2].map(|id| {
            vec![Body {
                id,
                position: [(id - 1) as f64 * 0.6, 0., 0.],
                linear: [0.; 3],
                size: [0.5; 3],
                mass: 1.,
                ..fixture()[0].promoted()
            }]
        });
        let (workers, trace) = peers(seeds);
        let mut live = Coordinator::new_recorded(RUN, workers, 128).unwrap();
        live.queue_impulse_routed(1, [20., 0., 0.]).unwrap();
        match scope {
            "uniform" => live.advance_adaptive_in_field([0.; 3], &[]),
            "separation" => live.advance_adaptive_with_separation([0.; 3], &[]),
            _ => live.advance_islands_in_field([0.; 3], &[]),
        }
        .unwrap();
        assert_eq!(live.last_substeps(), Some(10));
        let (owner, _) = live.frame().body(1).unwrap();
        assert_eq!(owner, live.frame().body(2).unwrap().0);
        assert!(
            live.frame().workers[usize::from(owner)]
                .snapshot
                .impulses
                .iter()
                .any(|contact| contact.normal_impulse > 0.)
        );
        let sequence = trace[usize::from(owner)]
            .requests
            .borrow()
            .last()
            .unwrap()
            .sequence;
        let path = dir.path().join(scope);
        live.save_recovery(&path).unwrap();
        let link = Rc::new(Link::default());
        link.next_fault.set(Some((sequence, Fault::LoseReply)));
        let result = RecoveryPlan::open(&path)
            .unwrap()
            .resume(|run, worker, seed| {
                let mut peer = fresh(run, worker, seed)?;
                if worker == owner {
                    peer.link = Rc::clone(&link);
                }
                Ok(peer)
            });
        assert!(link.next_fault.get().is_none());
        assert!(matches!(
            result,
            Err(RecoveryError::Coordinator(Error::Transport(_)))
        ));
        let mut recovered = resume(&path);
        assert_eq!(recovered.frame(), live.frame());
        assert_eq!(
            recovered.last_island_refined_bodies(),
            live.last_island_refined_bodies()
        );
        for _ in 0..4 {
            assert_eq!(recovered.advance().unwrap(), live.advance().unwrap());
        }
    }
}
