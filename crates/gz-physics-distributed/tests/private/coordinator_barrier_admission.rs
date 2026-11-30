// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_distributed::coordinator::{Error, RecoveryError};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

fn envelope(path: &Path, magic: &[u8], payload: &[u8]) {
    let mut bytes = magic.to_vec();
    bytes.extend_from_slice(&Sha256::digest(payload));
    bytes.extend_from_slice(payload);
    fs::write(path, bytes).unwrap();
}

fn loaded_pair() -> Coordinator<WorkerProcess> {
    let [mut floor, mut foot]: [Body; 2] = fixture().try_into().unwrap();
    floor.tier = gz_physics_distributed::physics::Tier::Fixed;
    floor.mass = 0.;
    floor.position = [0.; 3];
    floor.size = [2., 2., 0.2];
    floor.linear = [0.; 3];
    foot.position = [0., 0., 1.1];
    foot.linear = [0.; 3];
    let mut c = group(RUN, &[vec![floor], vec![foot]], 512);
    for _ in 0..90 {
        c.advance_in_field([0., 0., -9.81], &[]).unwrap();
    }
    assert!(
        c.frame()
            .workers
            .iter()
            .flat_map(|o| &o.snapshot.impulses)
            .any(|p| p.normal_impulse > 0.)
    );
    c.queue_impulse(2, [0.01, 0., 0.]).unwrap();
    c
}

fn compare_contact(
    mut restored: Coordinator<WorkerProcess>,
    live: &mut Coordinator<WorkerProcess>,
) {
    assert_eq!(restored.frame(), live.frame());
    for _ in 0..4 {
        let expected = live.advance_in_field([0., 0., -9.81], &[]).unwrap();
        assert!(
            expected
                .workers
                .iter()
                .flat_map(|o| &o.snapshot.impulses)
                .any(|p| p.normal_impulse > 0.)
        );
        assert_eq!(
            restored.advance_in_field([0., 0., -9.81], &[]).unwrap(),
            expected
        );
    }
}

fn duplicate_last_record(good: &Path, bad: &Path) {
    let bytes = fs::read(good).unwrap();
    let text = std::str::from_utf8(&bytes[40..]).unwrap();
    let (first, actions) = text.split_once('\n').unwrap();
    let final_action = actions.lines().last().unwrap();
    let mut header: Value = serde_json::from_str(first).unwrap();
    header["action_count"] = json!(header["action_count"].as_u64().unwrap() + 1);
    let payload = format!("{header}\n{actions}{final_action}\n");
    envelope(bad, &bytes[..8], payload.as_bytes());
}

#[test]
fn compact_replay_requires_an_acknowledged_journal_window() {
    let mut live = loaded_pair();
    assert_ne!(live.compact().unwrap().released_entries, [0, 0]);
    let dir = tempfile::tempdir().unwrap();
    let good = dir.path().join("loaded.gzrec");
    let bad = dir.path().join("two-compactions.gzrec");
    live.save_recovery(&good).unwrap();
    duplicate_last_record(&good, &bad);
    let spawn = |r, w, b: &[Body]| WorkerProcess::spawn(worker(), r, w, b);
    assert!(matches!(
        RecoveryPlan::open(bad).unwrap().resume(spawn),
        Err(RecoveryError::Divergence)
    ));
    let restored = RecoveryPlan::open(good).unwrap().resume(spawn).unwrap();
    compare_contact(restored, &mut live);
}

#[test]
fn loaded_native_barrier_binds_both_worker_images_allocator_and_outstanding_impulses() {
    let mut live = loaded_pair();
    let dir = tempfile::tempdir().unwrap();
    let good = dir.path().join("loaded.gznative");
    let bad = dir.path().join("inconsistent.gznative");
    live.save_native_recovery(&good).unwrap();
    let bytes = fs::read(&good).unwrap();
    let original: Value = serde_json::from_slice(&bytes[40..]).unwrap();
    let mut successor = NativeRecoveryPlan::open(&good)
        .unwrap()
        .resume(worker())
        .unwrap();
    successor.advance_in_field([0., 0., -9.81], &[]).unwrap();
    successor.save_native_recovery(&bad).unwrap();
    let later: Value = serde_json::from_slice(&fs::read(&bad).unwrap()[40..]).unwrap();
    let reject = |edited: Value, expected: &str| {
        envelope(&bad, &bytes[..8], &serde_json::to_vec(&edited).unwrap());
        let error = NativeRecoveryPlan::open(&bad).err().expect(expected);
        let reason = match error {
            RecoveryError::Format(reason) | RecoveryError::Coordinator(Error::Invalid(reason)) => {
                reason
            }
            RecoveryError::Coordinator(Error::Transport(_)) => "invalid worker image",
            other => panic!("{other}"),
        };
        assert_eq!(reason, expected);
    };
    let mut swapped = original.clone();
    swapped["images"].as_array_mut().unwrap().swap(0, 1);
    reject(swapped, "worker identities or journal capacity");
    for slot in [0, 1] {
        let mut edited = original.clone();
        let byte = &mut edited["images"][slot]["digest"][0];
        *byte = json!(byte.as_u64().unwrap() ^ 1);
        reject(edited, "invalid worker image");
    }
    for (field, replacement, reason) in [
        (
            "/images/1",
            later["images"][1].clone(),
            "observation tick or generation count",
        ),
        (
            "/issued",
            json!({"Through":1}),
            "body ID allocator behind worker state",
        ),
        ("/queued/0/id", json!(900), "unknown input owner"),
        (
            "/queued",
            json!([]),
            "checkpoint ownership fences or accepted inputs",
        ),
    ] {
        let mut edited = original.clone();
        *edited.pointer_mut(field).unwrap() = replacement;
        reject(edited, reason);
    }
    for issued in [json!("Empty"), original["issued"].clone()] {
        let mut edited = original.clone();
        edited["issued"] = issued;
        edited["last_refined"] = json!(true);
        edited["last_island_ids"] = json!([3]);
        reject(edited, "unissued body in island interval");
    }
    envelope(&bad, &bytes[..8], br#"{"limit":64}"#);
    assert!(matches!(
        NativeRecoveryPlan::open(&bad),
        Err(RecoveryError::Codec(_))
    ));
    let absent_worker = dir.path().join("absent-worker");
    assert!(
        NativeRecoveryPlan::open(&good)
            .unwrap()
            .resume(absent_worker)
            .is_err()
    );
    let restored = NativeRecoveryPlan::open(&good)
        .unwrap()
        .resume(worker())
        .unwrap();
    compare_contact(restored, &mut live);
}

#[cfg(unix)]
#[test]
fn losing_either_worker_during_native_capture_keeps_the_prior_contact_barrier_recoverable() {
    use rustix::process::{Pid, Signal, kill_process};

    let dir = tempfile::tempdir().unwrap();
    for lost in [0, 1] {
        let mut live = loaded_pair();
        let previous = dir.path().join(format!("previous-{lost}.gznative"));
        let next = dir.path().join(format!("next-{lost}.gznative"));
        live.save_native_recovery(&previous).unwrap();
        let mut restarted = NativeRecoveryPlan::open(&previous)
            .unwrap()
            .resume(worker())
            .unwrap();
        let pid = Pid::from_raw(restarted.worker_pids()[usize::from(lost)] as i32).unwrap();
        kill_process(pid, Signal::KILL).unwrap();
        assert!(matches!(
            restarted.save_native_recovery(&next),
            Err(RecoveryError::Coordinator(Error::Transport(_)))
        ));
        assert!(
            matches!(NativeRecoveryPlan::open(&next), Err(RecoveryError::Io(e)) if e.kind() == std::io::ErrorKind::NotFound)
        );
        restarted.recover(lost).unwrap();
        restarted.save_native_recovery(&next).unwrap();
        assert_eq!(fs::read(&previous).unwrap(), fs::read(&next).unwrap());
        compare_contact(
            NativeRecoveryPlan::open(next)
                .unwrap()
                .resume(worker())
                .unwrap(),
            &mut live,
        );
    }
}

#[test]
fn historical_seed_replay_survives_missing_or_wrong_replacement_workers() {
    let archive = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/early-native-barriers/tick-150.gzrec");
    let dir = tempfile::tempdir().unwrap();
    let missing = dir.path().join("missing-worker");
    for unavailable in [0, 1] {
        let result = RecoveryPlan::open(&archive)
            .unwrap()
            .resume(|run, slot, bodies| {
                let path = if slot == unavailable {
                    missing.as_path()
                } else {
                    worker()
                };
                WorkerProcess::spawn(path, run, slot, bodies)
            });
        assert!(
            matches!(result, Err(RecoveryError::Io(e)) if e.kind() == std::io::ErrorKind::NotFound)
        );
    }
    let wrong = RecoveryPlan::open(&archive)
        .unwrap()
        .resume(|run, slot, bodies| WorkerProcess::spawn(worker(), run, 1 - slot, bodies));
    assert!(matches!(wrong, Err(RecoveryError::Coordinator(_))));
    let mut replay = RecoveryPlan::open(&archive)
        .unwrap()
        .resume(|run, slot, bodies| WorkerProcess::spawn(worker(), run, slot, bodies))
        .unwrap();
    let mut native = NativeRecoveryPlan::open(archive.with_extension("gznative"))
        .unwrap()
        .resume(worker())
        .unwrap();
    assert_eq!(native.frame(), replay.frame());
    // This native format predates the issuance ledger and cannot prove that
    // inserting a new body would preserve retired IDs.
    let new_body = Body {
        id: 900,
        position: [4., 9., 1.],
        ..fixture()[0].clone()
    };
    assert!(matches!(
        native.insert_body(new_body),
        Err(Error::Invalid("native baseline predates the ID allocator"))
    ));
    for _ in 0..4 {
        assert_eq!(native.advance().unwrap(), replay.advance().unwrap());
    }
}

#[test]
fn repeated_separation_records_each_require_a_new_physical_split() {
    let mut live = loaded_pair();
    let owner = usize::from(live.frame().body(2).unwrap().0);
    assert!(
        live.frame().workers[owner]
            .components
            .iter()
            .any(|g| g.ids == [1, 2])
    );
    live.queue_impulse(2, [0., 0., 24.]).unwrap();
    for _ in 0..30 {
        live.advance_in_field([0., 0., -9.81], &[]).unwrap();
        if live.split_component(2).unwrap().workers[owner]
            .components
            .len()
            == 2
        {
            break;
        }
    }
    let saved = live.frame().clone();
    assert_eq!(saved.workers[owner].components.len(), 2);
    let dir = tempfile::tempdir().unwrap();
    let good = dir.path().join("after-liftoff.gzrec");
    let unchanged = dir.path().join("after-second-request.gzrec");
    let duplicate = dir.path().join("duplicate.gzrec");
    live.save_recovery(&good).unwrap();
    assert_eq!(live.split_component(2).unwrap(), &saved);
    live.save_recovery(&unchanged).unwrap();
    assert_eq!(fs::read(&good).unwrap(), fs::read(&unchanged).unwrap());
    duplicate_last_record(&good, &duplicate);
    let spawn = |r, w, b: &[Body]| WorkerProcess::spawn(worker(), r, w, b);
    assert!(
        matches!(
            RecoveryPlan::open(duplicate).unwrap().resume(spawn),
            Err(RecoveryError::Divergence)
        ),
        "an already-separated foot cannot acknowledge a second split"
    );
    let mut restored = RecoveryPlan::open(good).unwrap().resume(spawn).unwrap();
    for _ in 0..4 {
        assert_eq!(
            restored.advance_in_field([0., 0., -9.81], &[]).unwrap(),
            live.advance_in_field([0., 0., -9.81], &[]).unwrap()
        );
    }
}
