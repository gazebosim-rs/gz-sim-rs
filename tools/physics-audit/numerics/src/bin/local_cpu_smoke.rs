// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the installed CPU robot and verify its motion against the shipped gripper replay.
use serde_json::{Value, json};
use std::{
    error::Error,
    fs,
    path::{Path, PathBuf},
    process::Command,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn installed(prefix: &Path, cwd: &Path, program: &str, args: &[&str]) -> Result<()> {
    let status = Command::new(prefix.join("bin").join(program))
        .args(args)
        .current_dir(cwd)
        .status()?;
    if !status.success() {
        return Err(format!("{program} exited with {status}").into());
    }
    Ok(())
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let [expected_revision, output] = args.as_slice() else {
        return Err("usage: local_cpu_smoke FULL_SOURCE_COMMIT NEW_OUTPUT_DIRECTORY".into());
    };
    let expected_revision = expected_revision.to_str().ok_or("invalid revision")?;
    if expected_revision.len() != 40 || !expected_revision.bytes().all(|c| c.is_ascii_hexdigit()) {
        return Err("expected a full Git commit ID".into());
    }
    let exe = std::env::current_exe()?;
    let prefix = exe
        .parent()
        .and_then(Path::parent)
        .ok_or("missing install prefix")?;
    let build = fs::read_to_string(prefix.join("BUILD-INFO"))?;
    if build.lines().next() != Some(expected_revision) {
        return Err("package source differs from requested commit".into());
    }
    let out = PathBuf::from(output);
    fs::create_dir(&out)?;
    let out = out.canonicalize()?;
    let data = prefix.join("share/gz-sim");
    let motor = data.join("upstream_joint_force.sdf");
    let journal = data.join("upstream_joint_force.json");
    let motor = motor.to_str().ok_or("invalid motor path")?;
    let journal = journal.to_str().ok_or("invalid journal path")?;
    installed(
        prefix,
        &out,
        "gz-sim-rs",
        &[
            motor,
            "--physics-engine",
            "multifidelity",
            "--iterations",
            "250",
        ],
    )?;
    for (workers, action) in [("1", "--trace"), ("8", "--verify")] {
        installed(
            prefix,
            &out,
            "gz-sim-local-replay",
            &[motor, journal, "--threads", workers, action, "motor.jsonl"],
        )?;
    }
    let records = fs::read_to_string(out.join("motor.jsonl"))?.lines().count();
    if records != 610 {
        return Err(format!("expected 610 motor records, got {records}").into());
    }

    installed(
        prefix,
        &out,
        "moving_grip_catch",
        &["delayed", "catch", "--refine-landing", "--threads", "8"],
    )?;
    let catch = out.join("catch");
    let report: Value = serde_json::from_slice(&fs::read(catch.join("summary.json"))?)?;
    if report["comparison"]["pass"] != true {
        return Err("gripper failed its reference comparison".into());
    }
    for (mode, reference) in [("adaptive", "replay"), ("fine", "fine/replay")] {
        if report[mode]["final_phase"] != "Placed" {
            return Err(format!("{mode} gripper did not place parcel").into());
        }
        for name in ["manifest.json", "frames.jsonl"] {
            let actual = catch.join(mode).join("replay").join(name);
            let expected = data
                .join("moving-grip-catch/delayed")
                .join(reference)
                .join(name);
            if fs::read(&actual)? != fs::read(&expected)? {
                return Err(format!("{mode} {name} differs from installed reference").into());
            }
        }
    }
    let receipt = json!({
        "source_commit": expected_revision, "motor_records_verified": records,
        "gripper_outcome": "Placed", "adaptive_and_fine_replays_match": true,
        "final_position_error_m": report["comparison"]["final_position_error_m"]
    });
    fs::write(
        out.join("receipt.json"),
        format!("{}\n", serde_json::to_string_pretty(&receipt)?),
    )?;
    println!("{receipt}");
    Ok(())
}
