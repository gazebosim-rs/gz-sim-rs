// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn failed_session_creation_reports_the_input_or_worker_and_leaves_no_committed_cut() -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let broken = tmp.path().join("invalid-encoding");
    fs::write(&broken, [255])?;
    let missing = tmp.path().join("missing.sdf");
    let unavailable = tmp.path().join("unavailable-worker");
    let mut cases = vec![
        ("missing", missing.clone(), vec![]),
        ("invalid-encoding", broken, vec![]),
        (
            "wrong-world",
            fixtures.join("distributed_branched_tree.sdf"),
            vec!["--world", "unknown"],
        ),
        (
            "placement",
            fixtures.join("distributed_branched_tree.sdf"),
            vec!["--motorized", "--placement", "together"],
        ),
        (
            "bad-fleet",
            fixtures.join("distributed_grounded_leg.sdf"),
            vec!["--fleet", "packed"],
        ),
    ];
    for (name, xml, flags) in [
        ("unlimited", "distributed_branched_tree.sdf", vec![]),
        ("grounded", "distributed_grounded_leg.sdf", vec![]),
        ("stopped", "distributed_stopped_tree.sdf", vec![]),
        (
            "motorized",
            "distributed_stopped_tree.sdf",
            vec!["--motorized"],
        ),
        ("payload", "distributed_gripper_payload.sdf", vec![]),
        (
            "grasp",
            "distributed_gripper_payload.sdf",
            vec!["--motorized"],
        ),
        (
            "split",
            "distributed_gripper_payload.sdf",
            vec!["--motorized", "--placement", "adaptive=4"],
        ),
        (
            "fleet",
            "distributed_grasp_fleet.sdf",
            vec!["--fleet", "packed"],
        ),
    ] {
        cases.push((name, fixtures.join(xml), flags));
    }
    for (name, sdf, flags) in cases {
        let session = tmp.path().join(format!("session-{name}"));
        let out = Command::new(CLI)
            .arg(&session)
            .arg("--worker")
            .arg(&unavailable)
            .arg("create")
            .arg(sdf)
            .args(flags)
            .output()?;
        assert!(!out.status.success(), "{name}");
        assert!(out.stdout.is_empty() && !out.stderr.is_empty(), "{name}");
        if session.is_dir() {
            for entry in fs::read_dir(&session)? {
                assert!(
                    !entry?.file_name().to_string_lossy().starts_with("barrier."),
                    "{name} left a committed session"
                );
            }
        }
    }
    Ok(())
}

pub(super) fn ambiguous_cut(worker: &Path, session: &Path, expected: &Value) -> Result<()> {
    let temp = tempfile::tempdir()?;
    let other = temp.path().join("stopped");
    let xml =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/distributed_stopped_tree.sdf");
    let init = Command::new(CLI)
        .arg(&other)
        .arg("--worker")
        .arg(worker)
        .arg("create")
        .arg(xml)
        .output()?;
    assert!(init.status.success(), "{init:?}");
    let plain = fs::read(session.join(ARCHIVE))?;
    let stopped = fs::read(other.join("barrier.gzstoppedtree"))?;
    fs::write(session.join("barrier.gzstoppedtree"), &stopped)?;
    let run = |action| {
        Command::new(CLI)
            .arg(session)
            .arg("--worker")
            .arg(worker)
            .arg(action)
            .output()
    };
    let reset = run("reset")?;
    assert!(
        !reset.status.success(),
        "a mixed directory selected a robot and reset it"
    );
    assert!(String::from_utf8_lossy(&reset.stderr).contains("another hinge profile"));
    assert_eq!(fs::read(session.join(ARCHIVE))?, plain);
    assert_eq!(fs::read(session.join("barrier.gzstoppedtree"))?, stopped);
    fs::remove_file(session.join("barrier.gzstoppedtree"))?;
    let repaired = run("inspect")?;
    assert!(repaired.status.success());
    assert_eq!(
        &serde_json::from_slice::<Value>(&repaired.stdout)?,
        expected
    );
    Ok(())
}
