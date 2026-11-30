// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Exercise the installed CPU robot and verify its motion against the shipped gripper replay.
use serde::Deserialize;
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

#[derive(Deserialize)]
struct NativeSample {
    tick: u64,
    dart_rad: f64,
    dart_rad_s: f64,
}

const DART_SAMPLES: &str =
    include_str!("../../../../../docs/measurements/local-manipulation/mvp-upstream-dart.json");

fn compare_native_motor(trace: &str) -> Result<Value> {
    let reference: Vec<NativeSample> = serde_json::from_str(DART_SAMPLES)?;
    let mut matched = 0;
    let mut max_angle = 0.0_f64;
    let mut max_speed = 0.0_f64;
    for row in trace.lines().skip(1) {
        let state: Value = serde_json::from_str(row)?;
        let Some(sample) = reference.get(matched) else {
            break;
        };
        if state["epoch"] != 0 || state["step"] != sample.tick {
            continue;
        }
        if state["time_ns"] != sample.tick * 1_000_000 {
            return Err(format!("motor clock differs at tick {}", sample.tick).into());
        }
        let joints = state["scalar_joints"]
            .as_array()
            .ok_or("missing motor joints")?;
        let [joint] = joints.as_slice() else {
            return Err("expected one motor joint".into());
        };
        let angle = joint["position"].as_f64().ok_or("missing motor angle")?;
        let speed = joint["velocity"].as_f64().ok_or("missing motor speed")?;
        max_angle = max_angle.max((angle - sample.dart_rad).abs());
        max_speed = max_speed.max((speed - sample.dart_rad_s).abs());
        // Rounded up from the independently measured eight-sample envelope.
        if max_angle > 0.00376 || max_speed > 0.0000025 {
            return Err(format!("motor outside Gazebo/DART reference at tick {}: {max_angle} rad, {max_speed} rad/s", sample.tick).into());
        }
        matched += 1;
    }
    if matched != 8 {
        return Err(format!("expected eight native motor samples, matched {matched}").into());
    }
    Ok(
        json!({"samples": matched, "max_angle_error_rad": max_angle, "max_speed_error_rad_s": max_speed}),
    )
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
    let trace = fs::read_to_string(out.join("motor.jsonl"))?;
    let records = trace.lines().count();
    if records != 610 {
        return Err(format!("expected 610 motor records, got {records}").into());
    }

    let native_motor = compare_native_motor(&trace)?;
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
        "native_motor": native_motor, "gripper_outcome": "Placed", "adaptive_and_fine_replays_match": true,
        "final_position_error_m": report["comparison"]["final_position_error_m"]
    });
    fs::write(
        out.join("receipt.json"),
        format!("{}\n", serde_json::to_string_pretty(&receipt)?),
    )?;
    println!("{receipt}");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_motor_check_rejects_bad_angles_speeds_clocks_and_missing_samples() {
        let samples: Vec<NativeSample> = serde_json::from_str(DART_SAMPLES).unwrap();
        let rows: Vec<_> = samples
            .iter()
            .map(|s| {
                json!({
                    "epoch": 0, "step": s.tick, "time_ns": s.tick * 1_000_000,
                    "scalar_joints": [{"position": s.dart_rad, "velocity": s.dart_rad_s}]
                })
            })
            .collect();
        let trace = |rows: &[Value]| {
            std::iter::once("{}".to_owned())
                .chain(rows.iter().map(Value::to_string))
                .collect::<Vec<_>>()
                .join("\n")
        };
        assert_eq!(compare_native_motor(&trace(&rows)).unwrap()["samples"], 8);
        for (path, value) in [
            ("/scalar_joints/0/position", json!(0.1)),
            ("/scalar_joints/0/velocity", json!(-1.)),
            ("/time_ns", json!(1)),
            ("/epoch", json!(1)),
        ] {
            let mut changed = rows.clone();
            *changed[3].pointer_mut(path).unwrap() = value;
            assert!(compare_native_motor(&trace(&changed)).is_err(), "{path}");
        }
        assert!(compare_native_motor(&trace(&rows[..7])).is_err());
    }
}
