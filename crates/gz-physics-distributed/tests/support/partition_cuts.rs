// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Inputs, Result, production_example, sha256};
use serde_json::{Value, json};
use std::{fs, path::Path, process::Command};

fn report(command: &mut Command, directory: &Path, label: &str) -> Result<Value> {
    let output = command.output()?;
    fs::write(directory.join(format!("{label}.stdout")), &output.stdout)?;
    fs::write(directory.join(format!("{label}.stderr")), &output.stderr)?;
    if !output.status.success() {
        return Err(format!("{label} failed, see its captured output").into());
    }
    Ok(serde_json::from_slice(&output.stdout)?)
}

fn packed_cuts(inputs: &Inputs, program: &Path, scratch: &Path) -> Result<Value> {
    let path = scratch.join("packed.sdf");
    let authored = Command::new(program)
        .arg("bundle-world")
        .arg(&path)
        .args(["1025,1025,1025,1025", "79", "1", "2", "pipe"])
        .output()?;
    if !authored.status.success() {
        return Err(String::from_utf8_lossy(&authored.stderr).to_string().into());
    }
    let sdf = fs::read_to_string(&path)?;
    let marker = r#"filename="gz-sim-deformables-system""#;
    if sdf.matches(marker).count() != 1 {
        return Err("expected one material system in generated bundle".into());
    }
    let packed = format!(r#"{marker} worker_packed_replies="true""#);
    fs::write(&path, sdf.replacen(marker, &packed, 1))?;
    let rows = report(
        Command::new(program)
            .arg("partition-disagreement")
            .arg(&path)
            .arg(&inputs.worker)
            .arg(scratch),
        &inputs.directory,
        "worker-packed-partition",
    )?;
    let events = rows["packed_receipt_events"]
        .as_array()
        .ok_or("missing packed receipt events")?;
    for group in 0..2 {
        for case in ["digest", "length", "loss"] {
            if !events
                .iter()
                .any(|row| row["group"] == group && row["case"] == case)
            {
                return Err(format!("missing packed {case} exercise for group {group}").into());
            }
        }
    }
    if rows["independent_recovered_cuts"] != 74 {
        return Err("incomplete packed recovery comparisons".into());
    }
    Ok(json!({"world_sha256": sha256(&path)?, "comparison": rows}))
}

pub(super) fn run(inputs: Inputs) -> Result<()> {
    let (artifact, program) = production_example::build(
        &inputs,
        "gz-sim-cli",
        "curved_material_worker",
        "worker-partition",
    )?;
    let scenario = tempfile::tempdir_in(&inputs.directory)?;
    let sdf = scenario.path().join("field.sdf");
    let scratch = scenario.path().join("scratch");
    fs::create_dir(&scratch)?;
    let field = Command::new(&program)
        .arg("field-world")
        .arg(&sdf)
        .args(["64,80,96", "3", "2", "42"])
        .output()?;
    if !field.status.success() {
        return Err(format!(
            "curved material field: {}",
            String::from_utf8_lossy(&field.stderr)
        )
        .into());
    }
    let comparison = report(
        Command::new(&program)
            .arg("partition-cuts")
            .arg(&sdf)
            .arg(&inputs.worker)
            .arg(&scratch)
            .arg("48"),
        &inputs.directory,
        "worker-partition",
    )?;
    if comparison["groups"] != 2
        || comparison["complete_comparisons"] != 107
        || comparison["group_migrations"] != 12
        || comparison["controller_sigkills"] != 6
        || comparison["loaded_resets"] != 1
        || comparison["all_groups_loaded_ticks"] != 54
    {
        return Err("curved material partition comparison omitted a qualified recovery".into());
    }
    let bundle = report(
        Command::new(&program)
            .arg("bundle-faults")
            .arg(&inputs.worker)
            .arg(&scratch)
            .args(["64,80,96", "110", "42", "2", "2", "loopback_zenoh"]),
        &inputs.directory,
        "worker-bundle",
    )?;
    let loaded_ticks: [u64; 3] = serde_json::from_value(bundle["loaded_ticks"].clone())?;
    if bundle["exact_cuts"] != 110
        || bundle["transport"] != "loopback_zenoh"
        || bundle["distinct_processes_per_tick"] != 2
        || bundle["deaths_by_group"] != json!([3, 3])
        || bundle["migrations"] != 4
        || bundle["durable_reopens"] != 3
        || loaded_ticks.contains(&0)
    {
        return Err(
            "loopback material bundle omitted a loaded recovery or a reference comparison".into(),
        );
    }
    let packed = packed_cuts(&inputs, &program, &scratch)?;
    let receipt = json!({"example_sha256": sha256(&program)?, "artifact": artifact,
                         "world_sha256": sha256(&sdf)?, "worker_sha256": sha256(&inputs.worker)?,
                         "comparison": comparison, "loopback_bundle": bundle, "packed_recovery": packed});
    fs::write(
        inputs.directory.join("worker-partition.json"),
        serde_json::to_vec_pretty(&receipt)?,
    )?;
    Ok(())
}
