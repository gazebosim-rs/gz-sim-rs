// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::{Result, Trace, evaluate};
use serde_json::{Value, json};
use std::{fs::File, path::Path};

fn summary(root: &Path, case: &str) -> Result<Value> {
    let r: Value = serde_json::from_reader(File::open(root.join(case).join("result.json"))?)?;
    Ok(json!({
        "recovered": r["recovered"], "first_fall_ms": r["first_fall"], "crossed": r["crossed"],
        "landings": r["placements"], "terminal_double_support_ms": r["terminal_double_support_ticks"],
        "peak_tilt_rad": r["peak_tilt_rad"], "max_joint_limit_excursion_rad": r["max_joint_limit_excursion_rad"],
        "peak_foot_vertical_impulse_ns": r["peak_foot_vertical_impulse_ns"], "loaded_slip_path_m": r["loaded_slip_path_m"]
    }))
}

fn quarter_case(height: u16, force: i32) -> bool {
    height == 5 && matches!(force, 0 | -30 | -60 | -120 | -500)
}

pub(super) fn collect(root: &Path) -> Result<Value> {
    let mut rows = Vec::new();
    for (surface, height) in [("level", 0), ("uneven", 5)] {
        for push in [-500i32, -350, -260, -120, -60, -30, 0, 60, 120] {
            let sign = if push > 0 { 'p' } else { 'n' };
            let name = format!("{surface}-{sign}{}", push.unsigned_abs());
            let trial = format!("{name}-candidate");
            let mut references = Vec::new();
            for (lane, cuts) in [("continuous", 1), ("fine", 2), ("quarter", 4)] {
                if cuts == 4 && !quarter_case(height, push) {
                    continue;
                }
                let case = format!("{name}-{lane}");
                let metrics = evaluate(
                    Trace::open(&root.join(format!("{surface}-n0-candidate")))?,
                    Trace::open(&root.join(&trial))?,
                    Trace::open(&root.join(&case))?,
                    Trace::open(&root.join(format!("{surface}-n0-{lane}")))?,
                )
                .map_err(|e| format!("{case}: {e}"))?;
                references.push(json!({"native_step_us":1000/cuts, "result":summary(root,&case)?, "paired":metrics}));
            }
            rows.push(json!({"terrain":surface, "height_mm":height, "push_n":push,
                    "ordinary":summary(root,&trial)?, "references":references}));
        }
    }
    Ok(json!({
        "schema":"gz-sim.humanoid-push-envelope.v1",
        "ordinary_native_step_us":1000, "public_step_us":1000, "public_steps":30000,
        "push_start_ms":3380, "push_duration_ms":80, "push_direction":"world Y at chest center of mass",
        "joint_count":30, "mass_kg":75, "gravity_m_s2":9.81, "foot_order":["left","right"],
        "rows":rows
    }))
}
