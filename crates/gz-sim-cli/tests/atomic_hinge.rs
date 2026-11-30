// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "distributed-physics")]
use serde_json::Value;
use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    process::{Command, Output},
};

const OPERATOR: &str = env!("CARGO_BIN_EXE_gz-sim-hinge");

fn scene(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name)
}

#[test]
fn conflicting_and_nonfinite_atomic_commands_fail_before_session_creation() {
    let temp = tempfile::tempdir().unwrap();
    let session = temp.path().join("invalid");
    let create = scene("distributed_sphere_pair_island.sdf");
    for invalid in [
        vec!["--expect-epoch=0", "--expect-tick=0"],
        vec!["--step-with-effort=.01", "--expect-tick=0"],
        vec!["--step-with-effort=.01", "--expect-epoch=0"],
        vec![
            "--step-with-effort=.01",
            "--expect-epoch=1",
            "--expect-tick=0",
        ],
        vec!["--step-with-effort=NaN"],
        vec!["--step-with-effort=-inf"],
        vec!["--effort=0.05", "--effort=NaN"],
        vec!["--effort=inf", "--effort=-0.05"],
        vec!["--effort=-inf"],
        vec!["--effort=not-a-number"],
        vec!["--step-with-effort=.01", "--effort=-.02"],
        vec!["--step-with-effort=.01", "--steps=0"],
        vec!["--step-with-effort=.01", "--transfer-to=0"],
        vec!["--step-with-effort=.01", "--transfer-pair-to=2"],
    ] {
        let result = Command::new(OPERATOR)
            .arg(&session)
            .arg("--create")
            .arg(&create)
            .args(invalid)
            .output()
            .unwrap();
        assert!(!result.status.success());
        assert!(!session.exists());
    }
}

#[test]
#[ignore = "requires GZ_MULTI_TEST_WORKER pointing to the stock physics_worker"]
fn operator_atomic_step_accumulates_pending_torque_and_matches_split_archive()
-> Result<(), Box<dyn Error>> {
    for (source, archive) in [
        ("multifidelity_articulation.sdf", "barrier.gzhinge"),
        ("distributed_grounded_hinge.sdf", "barrier.gzhinge"),
        ("distributed_hinge_impact.sdf", "barrier.gzmoving"),
        (
            "distributed_sphere_pair_island.sdf",
            "barrier.gzmultisphere",
        ),
    ] {
        compare_operator(source, archive)?;
    }
    Ok(())
}

fn compare_operator(source: &str, archive: &str) -> Result<(), Box<dyn Error>> {
    let worker = std::env::var_os("GZ_MULTI_TEST_WORKER").ok_or("set GZ_MULTI_TEST_WORKER")?;
    let root = tempfile::tempdir_in("/dev/shm").or_else(|_| tempfile::tempdir())?;
    let atomic = root.path().join("atomic");
    let split = root.path().join("split");
    let create = scene(source);
    let invoke = |dir: &Path, args: &[&str]| -> Result<Value, Box<dyn Error>> {
        let Output {
            status,
            stdout,
            stderr,
        } = Command::new(OPERATOR)
            .arg(dir)
            .arg("--worker")
            .arg(&worker)
            .args(args)
            .output()?;
        assert!(status.success(), "{}", String::from_utf8_lossy(&stderr));
        Ok(serde_json::from_slice(&stdout)?)
    };
    let sdf = create.to_str().unwrap();
    let mut a = invoke(
        &atomic,
        &[
            "--create",
            sdf,
            "--step-with-effort=.01",
            "--expect-epoch=0",
            "--expect-tick=0",
        ],
    )?;
    let mut b = invoke(&split, &["--create", sdf, "--effort=.01", "--steps=1"])?;
    assert_eq!(a, b);
    assert_eq!(a["state"].get("hinge").unwrap_or(&a["state"])["tick"], 1);
    assert_eq!(
        fs::read(atomic.join(archive))?,
        fs::read(split.join(archive))?
    );
    for dir in [&atomic, &split] {
        let staged = invoke(dir, &["--effort=.02"])?;
        assert_eq!(staged["pending_effort_nm"], 0.02);
    }
    let before = fs::read(atomic.join(archive))?;
    let mut invalid_destinations = vec!["--transfer-to=255", "--transfer-to=0"];
    if archive == "barrier.gzmoving" {
        // Slot one exists, but the split sphere and hinge still have separate owners.
        invalid_destinations.push("--transfer-to=1");
    }
    for dest in invalid_destinations {
        let refused = Command::new(OPERATOR)
            .arg(&atomic)
            .arg("--worker")
            .arg(&worker)
            .args(["--effort=.05", dest])
            .output()?;
        assert!(!refused.status.success());
        assert!(
            fs::read(atomic.join(archive))? == before,
            "{source} staged an effort despite refusing {dest}"
        );
        assert_eq!(invoke(&atomic, &[])?["pending_effort_nm"], 0.02);
        let fresh = root.path().join("invalid-creation");
        let refused = Command::new(OPERATOR)
            .arg(&fresh)
            .arg("--worker")
            .arg(&worker)
            .args(["--create", sdf, "--effort=.05", dest])
            .output()?;
        assert!(!refused.status.success());
        assert!(
            !fresh.join(archive).exists(),
            "refused creation left a restart package"
        );
    }
    let malformed = Command::new(OPERATOR)
        .arg(&atomic)
        .arg("--worker")
        .arg(&worker)
        .args(["--effort=0.05", "--effort=NaN", "--steps=1"])
        .output()?;
    assert!(!malformed.status.success());
    assert!(String::from_utf8_lossy(&malformed.stderr).contains("torque must be finite"));
    assert_eq!(fs::read(atomic.join(archive))?, before);
    assert_eq!(invoke(&atomic, &[])?["pending_effort_nm"], 0.02);
    let refused = Command::new(OPERATOR)
        .arg(&atomic)
        .arg("--worker")
        .arg(&worker)
        .args(["--step-with-effort=1", "--effort=-1"])
        .output()?;
    assert!(!refused.status.success());
    assert_eq!(before, fs::read(atomic.join(archive))?);
    for stamp in [("0", "0"), ("0", "2"), ("1", "1")] {
        let refused = Command::new(OPERATOR)
            .arg(&atomic)
            .arg("--worker")
            .arg(&worker)
            .args([
                "--step-with-effort=-.03",
                "--expect-epoch",
                stamp.0,
                "--expect-tick",
                stamp.1,
            ])
            .output()?;
        assert!(!refused.status.success());
        assert!(String::from_utf8_lossy(&refused.stderr).contains("StaleInterval"));
        assert_eq!(fs::read(atomic.join(archive))?, before);
        assert_eq!(invoke(&atomic, &[])?["pending_effort_nm"], 0.02);
    }
    a = invoke(
        &atomic,
        &[
            "--step-with-effort=-.03",
            "--expect-epoch=0",
            "--expect-tick=1",
        ],
    )?;
    b = invoke(&split, &["--effort=-.03", "--steps=1"])?;
    assert_eq!(a, b);
    assert_eq!(a["state"].get("hinge").unwrap_or(&a["state"])["tick"], 2);
    assert!(a["pending_effort_nm"].is_null());
    assert_eq!(
        fs::read(atomic.join(archive))?,
        fs::read(split.join(archive))?
    );
    assert_eq!(
        invoke(&atomic, &["--steps=1"])?,
        invoke(&split, &["--steps=1"])?
    );
    #[cfg(target_os = "linux")]
    {
        let out = Command::new(OPERATOR)
            .arg(&atomic)
            .arg("--worker")
            .arg(&worker)
            .args([
                "--step-with-effort=.03",
                "--expect-epoch=0",
                "--expect-tick=3",
            ])
            .stdout(fs::OpenOptions::new().write(true).open("/dev/full")?)
            .stderr(std::process::Stdio::piped())
            .spawn()?
            .wait_with_output()?;
        assert!(!out.status.success());
        assert!(
            String::from_utf8_lossy(&out.stderr).contains("inspect the saved session"),
            "{out:?}"
        );
        assert_eq!(
            invoke(&atomic, &[])?,
            invoke(&split, &["--step-with-effort=.03"])?
        );
        assert_eq!(
            fs::read(atomic.join(archive))?,
            fs::read(split.join(archive))?
        );
    }
    Ok(())
}

#[test]
#[ignore = "requires the stock hinge and two-sphere worker via GZ_MULTI_TEST_WORKER"]
fn simulator_and_hinge_operator_preserve_the_paired_contact_across_reopen_and_transfer()
-> Result<(), Box<dyn Error>> {
    let stock = std::env::var_os("GZ_MULTI_TEST_WORKER").ok_or("missing GZ_MULTI_TEST_WORKER")?;
    let root = tempfile::tempdir_in("/dev/shm").or_else(|_| tempfile::tempdir())?;
    let moved = root.path().join("moved");
    let reference = root.path().join("reference");
    let world = scene("distributed_sphere_pair_island.sdf");
    let installation = tempfile::tempdir()?;
    let simulator = installation.path().join("gz-sim-rs");
    for (source, destination) in [
        (
            Path::new(env!("CARGO_BIN_EXE_gz-sim-rs")),
            simulator.clone(),
        ),
        (
            Path::new(&stock),
            installation.path().join("physics_worker"),
        ),
    ] {
        if fs::hard_link(source, &destination).is_err() {
            fs::copy(source, destination)?;
        }
    }
    let inspect = |dir: &Path, args: &[&str]| -> Result<Value, Box<dyn Error>> {
        let output = Command::new(OPERATOR)
            .arg(dir)
            .arg("--worker")
            .arg(&stock)
            .args(args)
            .output()?;
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        Ok(serde_json::from_slice(&output.stdout)?)
    };

    // Compare reopening the simulator before impact with uninterrupted operator steps.
    for (ticks, explicit_worker) in [(1, true), (149, false)] {
        let mut command = Command::new(&simulator);
        if explicit_worker {
            command.arg("--physics-worker").arg(&stock);
        }
        let output = command
            .arg(&world)
            .args(["--physics-engine", "distributed", "--hinge-session"])
            .arg(&moved)
            .arg("--iterations")
            .arg(ticks.to_string())
            .output()?;
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
    }
    let uninterrupted = inspect(
        &reference,
        &["--create", world.to_str().unwrap(), "--steps=150"],
    )?;
    let before = inspect(&moved, &[])?;
    assert_eq!(before, uninterrupted);
    assert_eq!(before["state"]["hinge"]["tick"], 150);
    assert_eq!(before["sphere_pair_owner"], 1);
    let impact = &before["state"]["sphere_reaction"];
    assert!(impact["normal_impulse"].as_f64().unwrap() > 0.4);
    assert!(impact["warmstart_normal_impulse"].as_f64().unwrap() > 0.);

    let barrier = moved.join("barrier.gzmultisphere");
    let cut = fs::read(&barrier)?;
    for slot in ["1", "3"] {
        let refused = Command::new(OPERATOR)
            .arg(&moved)
            .arg("--worker")
            .arg(&stock)
            .args(["--effort=.1", "--transfer-pair-to", slot])
            .output()?;
        assert!(!refused.status.success());
        assert!(String::from_utf8_lossy(&refused.stderr).contains("different valid destination"));
        assert_eq!(fs::read(&barrier)?, cut);
    }
    let transfer = inspect(&moved, &["--transfer-pair-to=0"])?;
    assert_eq!(transfer["state"], before["state"]);
    assert_eq!(transfer["sphere_pair_owner"], 0);
    let hinge = inspect(&moved, &["--transfer-to=2"])?;
    assert_eq!(hinge["state"], before["state"]);
    assert_eq!(hinge["owners"], serde_json::json!([2, 0, 0]));

    let advanced = inspect(&moved, &["--step-with-effort=-.025"])?;
    let expected = inspect(&reference, &["--effort=-.025", "--steps=1"])?;
    assert_eq!(advanced["state"], expected["state"]);
    assert_eq!(advanced["state"]["hinge"]["tick"], 151);
    assert!(advanced["pending_effort_nm"].is_null());
    Ok(())
}

#[test]
fn reopening_a_truncated_robot_checkpoint_preserves_the_file_and_reports_the_format()
-> Result<(), Box<dyn Error>> {
    let temporary = tempfile::tempdir()?;
    let check =
        |program: &str, args: &[&str], formats: &[(&str, &str)]| -> Result<(), Box<dyn Error>> {
            for &(file, expected) in formats {
                let dir = temporary.path().join(file);
                fs::create_dir(&dir)?;
                let checkpoint = dir.join(file);
                let truncated = b"GZ";
                fs::write(&checkpoint, truncated)?;
                // The saved filename selects the reader before worker processes start.
                let output = Command::new(program)
                    .arg(&dir)
                    .arg("--worker")
                    .arg(temporary.path().join("missing-worker"))
                    .args(args)
                    .output()?;
                let diagnostic = String::from_utf8(output.stderr)?;
                assert!(
                    !output.status.success() && output.stdout.is_empty(),
                    "{file}"
                );
                assert!(diagnostic.contains(expected), "{file}: {diagnostic}");
                assert_eq!(fs::read(checkpoint)?, truncated, "{file}");
            }
            Ok(())
        };
    check(
        OPERATOR,
        &[],
        &[
            ("barrier.gzhinge", "hinge checksum"),
            ("barrier.gzmoving", "moving barrier checksum"),
            ("barrier.gzmultisphere", "multi-sphere archive checksum"),
        ],
    )?;
    check(
        env!("CARGO_BIN_EXE_gz-sim-tree"),
        &["inspect"],
        &[
            ("barrier.gzfloatingtree", "floating tree barrier"),
            ("barrier.gzstoppedtree", "floating tree barrier"),
            ("barrier.gzmotorizedtree", "floating tree barrier"),
            ("barrier.gzgroundedtree", "floating tree barrier"),
            ("barrier.gzpayloadtree", "floating tree barrier"),
            ("barrier.gzgrasptree", "floating tree barrier"),
            ("barrier.gzsplitgrasp", "selective grasp barrier"),
            ("barrier.gzgraspfleet", "grasp fleet archive"),
            ("barrier.gzgraspcluster", "coupled grasp fleet archive"),
            (
                "barrier.gzadaptivegraspfleet",
                "adaptive grasp fleet archive",
            ),
        ],
    )
}

#[test]
fn session_tools_refuse_truncated_world_inputs_before_creating_any_state() {
    const LIMIT: usize = 1024 * 1024;
    let tmp = tempfile::tempdir().unwrap();
    let sdf = tmp.path().join("large.sdf");
    let session = tmp.path().join("session");
    let capture = tmp.path().join("capture.gzcap");
    for (tool, fixture) in [
        (OPERATOR, "distributed_grounded_hinge.sdf"),
        (
            env!("CARGO_BIN_EXE_gz-sim-tree"),
            "distributed_branched_tree.sdf",
        ),
        (
            env!("CARGO_BIN_EXE_gz-sim-convoy-checkpoint"),
            "distributed_sphere_pair_island.sdf",
        ),
    ] {
        let mut xml = fs::read(scene(fixture)).unwrap();
        xml.resize(LIMIT + 1, b' ');
        xml.extend_from_slice(b"non-XML trailing input");
        fs::write(&sdf, &xml).unwrap();
        let mut command = Command::new(tool);
        if tool == OPERATOR {
            command.arg(&session).arg("--create").arg(&sdf);
        } else if tool == env!("CARGO_BIN_EXE_gz-sim-tree") {
            command.arg(&session).arg("create").arg(&sdf);
        } else {
            command
                .arg("create")
                .arg("--session")
                .arg(&session)
                .arg("--sdf")
                .arg(&sdf)
                .args(["--torque-nm", "0", "--output"])
                .arg(&capture);
        }
        let out = command.output().unwrap();
        assert!(!out.status.success());
        assert!(
            std::str::from_utf8(&out.stderr).unwrap().contains(
                if tool == env!("CARGO_BIN_EXE_gz-sim-convoy-checkpoint") {
                    "invalid restart SDF or world name size"
                } else {
                    "SDF exceeds 1 MiB"
                }
            ),
            "{tool}: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        assert!(!session.exists());
        assert!(!capture.exists());
    }
}
