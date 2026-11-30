// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_cli::live::{ConvoyDeployment, run_recoverable_convoy, run_selected_convoy};
use gz_sim_scene::distributed_hinge::HingeWorkerOptions;
use serde_json::Value;
use std::net::TcpListener;

pub(super) fn check_package(
    worker: &Path,
    root: &Path,
    session: &Path,
    sdf: &Path,
    initial: &Path,
    source: &ConvoyCapsule,
) -> Result<()> {
    let exe = env!("CARGO_BIN_EXE_gz-sim-convoy-checkpoint");
    for digest in [None, Some(source.sha256())] {
        let mut inspect = Command::new(exe);
        inspect.arg("inspect").arg(initial);
        if let Some(sha) = digest {
            inspect.args(["--package-sha256", sha]);
        }
        let result = inspect.output()?;
        assert!(result.status.success(), "{result:?}");
        let report: Value = serde_json::from_slice(&result.stdout)?;
        assert_eq!(report["package_sha256"], source.sha256());
        assert_eq!(report["archive_sha256"], source.cut().sha256);
        assert_eq!(report["tick"], source.cut().cut.observation.hinge.tick);
        assert_eq!(
            report["normal_impulse_ns"],
            source.cut().cut.observation.sphere_reaction.normal_impulse
        );
    }
    let inspect = |path: &Path, sha: Option<&str>| -> std::io::Result<std::process::Output> {
        let mut cmd = Command::new(exe);
        cmd.arg("inspect").arg(path);
        if let Some(sha) = sha {
            cmd.args(["--package-sha256", sha]);
        }
        cmd.output()
    };
    assert!(!inspect(initial, Some("invalid-digest"))?.status.success());
    let wrong = root.join("missing");
    assert!(!inspect(wrong.as_path(), None)?.status.success());
    let invalid_sdf = root.join("bad.sdf");
    fs::write(&invalid_sdf, [255])?;
    let huge_drive = root.join("huge-drive");
    fs::File::create(&huge_drive)?.set_len(1024 * 1024 + 1)?;
    let invalid_drive = root.join("drive");
    fs::write(&invalid_drive, b"invalid")?;
    for (xml, drive) in [
        (invalid_sdf.as_path(), None),
        (wrong.as_path(), None),
        (sdf, Some(wrong.as_path())),
        (sdf, Some(invalid_drive.as_path())),
        (sdf, Some(huge_drive.as_path())),
        (sdf, Some(root)),
    ] {
        let output = root.join("incomplete.gzcap");
        let mut cmd = Command::new(exe);
        cmd.arg("create")
            .arg("--session")
            .arg(session)
            .arg("--sdf")
            .arg(xml)
            .arg("--output")
            .arg(&output);
        if let Some(drive) = drive {
            cmd.arg("--drive-program").arg(drive);
        } else {
            cmd.args(["--torque-nm", "0"]);
        }
        let denied = cmd.output()?;
        assert!(!denied.status.success());
        assert!(denied.stdout.is_empty());
        assert!(!output.exists());
    }
    #[cfg(target_os = "linux")]
    {
        let written = root.join("saved-before-output-failure.gzcap");
        let command = |mut cmd: Command, action: &str| -> Result<()> {
            let result = cmd
                .stdout(fs::File::options().write(true).open("/dev/full")?)
                .stderr(std::process::Stdio::piped())
                .spawn()?
                .wait_with_output()?;
            assert_eq!(result.status.code(), Some(1), "{result:?}");
            let error = String::from_utf8(result.stderr)?;
            assert!(
                error.contains(action)
                    && error.contains(source.sha256())
                    && error.contains("inspect"),
                "{error}"
            );
            Ok(())
        };
        let mut create = Command::new(exe);
        create
            .arg("capture-latest")
            .arg("--from")
            .arg(initial)
            .args(["--package-sha256", source.sha256(), "--session"])
            .arg(session)
            .arg("--output")
            .arg(&written);
        command(create, "published")?;
        let saved = ConvoyCapsule::open(&written, source.sha256())?;
        assert_eq!(saved.archive(), source.archive());
        let mut read = Command::new(exe);
        read.arg("inspect").arg(&written);
        command(read, "verified")?;
        assert_eq!(fs::read(&written)?, fs::read(initial)?);
    }
    let options = HingeWorkerOptions::default();
    let listener = TcpListener::bind("127.0.0.1:0")?;
    let port = listener.local_addr()?.port();
    let select = |path: &Path, sha: &str, from: &Path, options| {
        run_selected_convoy(path, sha, worker, from, options, port, |_, _| {
            panic!("refusal installed a scene")
        })
    };
    assert!(
        select(initial, "invalid", session, options)
            .unwrap_err()
            .to_string()
            .contains("SHA-256")
    );
    assert!(
        select(
            initial,
            source.sha256(),
            session,
            HingeWorkerOptions {
                width: Some(2),
                ..options
            }
        )
        .unwrap_err()
        .to_string()
        .contains("worker count")
    );
    assert!(
        select(
            initial,
            source.sha256(),
            session,
            HingeWorkerOptions {
                reopen_attempts: u8::MAX,
                ..options
            }
        )
        .unwrap_err()
        .to_string()
        .contains("reopen budget")
    );
    // A moved session must only offer inspection. An occupied GUI port prevents
    // serving either an inspection or an eligible preview and must not start a worker.
    for from in [session, wrong.as_path()] {
        let error = select(initial, source.sha256(), from, options).unwrap_err();
        assert_eq!(
            error.downcast_ref::<std::io::Error>().map(|e| e.kind()),
            Some(std::io::ErrorKind::AddrInUse)
        );
    }
    let dep = ConvoyDeployment {
        xml: XML,
        source: "source.sdf",
        world: "default",
        worker,
        session: &root.join("startup"),
        options,
    };
    let reject = |d| {
        run_recoverable_convoy(d, port, |_| Err("deliberately refused installation".into()))
            .unwrap_err()
    };
    assert!(
        reject(ConvoyDeployment {
            world: "foreign",
            ..dep
        })
        .to_string()
        .contains("default world")
    );
    assert!(
        !reject(ConvoyDeployment {
            xml: "broken",
            ..dep
        })
        .to_string()
        .is_empty()
    );
    let hinge = include_str!("../../../../examples/distributed_grounded_hinge.sdf");
    assert!(
        reject(ConvoyDeployment { xml: hinge, ..dep })
            .to_string()
            .contains("two-sphere convoy")
    );
    assert!(
        !reject(ConvoyDeployment {
            worker: &wrong,
            ..dep
        })
        .to_string()
        .is_empty()
    );
    let startup = root.join("real-startup");
    assert_eq!(
        reject(ConvoyDeployment {
            session: &startup,
            ..dep
        })
        .to_string(),
        "deliberately refused installation"
    );
    assert_eq!(
        fs::read(session.join("barrier.gzmultisphere"))?,
        source.archive()
    );
    Ok(())
}
