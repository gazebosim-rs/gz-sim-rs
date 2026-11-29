// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Inputs, Result, production_example, sha256};
use serde_json::{Value, json};
use std::{fs, process::Command};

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
    let result = Command::new(&program)
        .arg("partition-cuts")
        .arg(&sdf)
        .arg(&inputs.worker)
        .arg(&scratch)
        .arg("48")
        .output()?;
    fs::write(
        inputs.directory.join("worker-partition.stdout"),
        &result.stdout,
    )?;
    fs::write(
        inputs.directory.join("worker-partition.stderr"),
        &result.stderr,
    )?;
    if !result.status.success() {
        return Err("curved material partition comparison failed".into());
    }
    let comparison: Value = serde_json::from_slice(&result.stdout)?;
    if comparison["groups"] != 2
        || comparison["complete_comparisons"] != 107
        || comparison["group_migrations"] != 12
        || comparison["controller_sigkills"] != 6
        || comparison["loaded_resets"] != 1
        || comparison["all_groups_loaded_ticks"] != 54
    {
        return Err("curved material partition comparison omitted a qualified recovery".into());
    }
    let receipt = json!({"example_sha256": sha256(&program)?, "artifact": artifact,
                         "world_sha256": sha256(&sdf)?, "worker_sha256": sha256(&inputs.worker)?,
                         "comparison": comparison});
    fs::write(
        inputs.directory.join("worker-partition.json"),
        serde_json::to_vec_pretty(&receipt)?,
    )?;
    Ok(())
}
