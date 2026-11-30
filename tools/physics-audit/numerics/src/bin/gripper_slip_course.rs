// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independently check onset, holding/drop controls and every recorded jaw and payload center.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{error::Error, fs, path::Path};
type Result<T> = std::result::Result<T, Box<dyn Error>>;
#[derive(Deserialize)]
struct Physical {
    pad_z_m: f64,
    jaw_x_m: [f64; 2],
    ball_m: [f64; 2],
    normal_ns: [f64; 3],
    upward_pad_ns: f64,
}
impl Physical {
    fn loaded(&self) -> bool {
        self.normal_ns[0].min(self.normal_ns[1]) > 0.00001
    }
    fn height(&self) -> f64 {
        self.ball_m[1] - self.pad_z_m
    }
}
#[derive(Deserialize)]
struct Row {
    tick: u64,
    action_m: [f64; 3],
    gpu: Physical,
    cpu: Physical,
}
const CASES: [&str; 12] = [
    "hold",
    "release",
    "open",
    "frictionless",
    "low-friction",
    "high-friction",
    "light",
    "heavy",
    "above-threshold",
    "below-threshold",
    "fast-release",
    "catch",
];
fn require(ok: bool, why: &str) -> Result<()> {
    if !ok {
        return Err(why.into());
    }
    Ok(())
}
fn lane(row: &Row, cpu: bool) -> &Physical {
    if cpu { &row.cpu } else { &row.gpu }
}
fn file(p: &Path) -> Result<Value> {
    Ok(serde_json::from_slice(&fs::read(p)?)?)
}
fn stream(dir: &Path) -> Result<Vec<Row>> {
    let v = fs::read_to_string(dir.join("trace.jsonl"))?
        .lines()
        .map(serde_json::from_str)
        .collect::<std::result::Result<Vec<Row>, _>>()?;
    require(
        v.len() == 1400
            && v.iter()
                .enumerate()
                .all(|(i, r)| r.tick == i as u64 + 1 && r.action_m[1] == -r.action_m[2]),
        "incomplete clock or action",
    )?;
    Ok(v)
}
fn replay(dir: &Path, rows: &[Row], cpu: bool) -> Result<usize> {
    let mut count = 0;
    let expected = [
        "carriage::rail",
        "left::pad",
        "left::stem",
        "right::pad",
        "right::stem",
        "ball::sphere",
    ];
    for line in fs::read_to_string(dir.join("frames.jsonl"))?.lines() {
        let event: Value = serde_json::from_str(line)?;
        if event["kind"] != "frame" {
            continue;
        }
        let scene: Value = serde_json::from_str(event["scene"].as_str().ok_or("missing scene")?)?;
        let t = scene["seconds"].as_u64().ok_or("missing seconds")? * 1000
            + scene["nanoseconds"].as_u64().ok_or("missing nanoseconds")? / 1_000_000;
        require(t == count as u64 * 10, "wrong frame clock")?;
        let (q, b) = if t == 0 {
            ([0.028, -0.05, 0.05], [0., 0.022])
        } else {
            let s = lane(&rows[t as usize - 1], cpu);
            ([s.pad_z_m, s.jaw_x_m[0], s.jaw_x_m[1]], s.ball_m)
        };
        let poses = [
            [0., q[0] + 0.08],
            [q[1], q[0]],
            [q[1], q[0] + 0.044],
            [q[2], q[0]],
            [q[2], q[0] + 0.044],
            b,
        ];
        let visuals = scene["visuals"].as_array().ok_or("missing visuals")?;
        require(visuals.len() == 8, "wrong scene topology")?;
        for (id, pose) in expected.iter().zip(poses) {
            let v = visuals
                .iter()
                .find(|v| v["name"].as_str().is_some_and(|s| s.ends_with(id)))
                .ok_or("missing measured link")?;
            for (axis, truth) in [0, 2].into_iter().zip(pose) {
                require(
                    (v["translation"][axis].as_f64().ok_or("missing position")? - truth).abs()
                        < 1e-10,
                    "replay pose differs from trace",
                )?;
            }
        }
        count += 1;
    }
    require(count == 141, "incomplete replay")?;
    Ok(count)
}
fn main() -> Result<()> {
    let root = std::env::args()
        .nth(1)
        .ok_or("usage: gripper_slip_course COURSE_DIRECTORY")?;
    let root = Path::new(&root);
    let mut comparisons = Vec::new();
    for case in CASES {
        let dir = root.join(case);
        let rows = stream(&dir)?;
        let result = file(&dir.join("result.json"))?;
        let held = matches!(case, "hold" | "above-threshold" | "catch");
        let acquired = !matches!(case, "open" | "frictionless" | "low-friction");
        let slips = acquired && !matches!(case, "hold" | "above-threshold");
        let mut onset = [None; 2];
        let mut peaks = [0.; 2];
        let mut supports = [0.; 2];
        let mut frame_count = 0;
        for (k, key) in ["gpu", "cpu"].into_iter().enumerate() {
            let cpu = k == 1;
            let base = lane(&rows[699], cpu);
            let airborne =
                base.loaded() && base.ball_m[1] - 0.022 > 0.08 && base.normal_ns[2] < 1e-8;
            require(airborne == acquired, "wrong starting support")?;
            let mut span = 0;
            for row in &rows[700..] {
                let s = lane(row, cpu);
                let travel = base.height() - s.height();
                peaks[k] = f64::max(peaks[k], travel);
                supports[k] += s.upward_pad_ns;
                span = if airborne && travel >= 0.0001 && s.loaded() && s.normal_ns[2] < 1e-8 {
                    span + 1
                } else {
                    0
                };
                if span == 3 {
                    onset[k].get_or_insert(row.tick - 2);
                }
            }
            require(
                (lane(rows.last().unwrap(), cpu).ball_m[1] - 0.022 > 0.08) == held,
                "wrong terminal hold/drop",
            )?;
            require(
                onset[k].is_some() == slips && onset[k] == result[key]["onset_ms"].as_u64(),
                "wrong slip onset",
            )?;
            require(
                (peaks[k]
                    - result[key]["peak_downward_relative_travel_m"]
                        .as_f64()
                        .ok_or("missing travel")?)
                .abs()
                    < 1e-12,
                "wrong relative travel",
            )?;
            require(
                (supports[k]
                    - result[key]["upward_pad_ns"]
                        .as_f64()
                        .ok_or("missing reaction")?)
                .abs()
                    < 1e-11,
                "wrong impulse",
            )?;
            frame_count += replay(
                &dir.join(if cpu { "cpu-replay" } else { "replay" }),
                &rows,
                cpu,
            )?;
        }
        let onset_error = onset[0].zip(onset[1]).map(|(a, b)| a.abs_diff(b));
        let travel_error = (peaks[0] - peaks[1]).abs();
        let support_error = acquired.then(|| (supports[0] - supports[1]).abs() / supports[1].abs());
        require(
            onset_error.is_none_or(|e| e <= 3)
                && travel_error <= 0.002
                && support_error.is_none_or(|e| e <= 0.05),
            "slip acceptance exceeded",
        )?;
        comparisons.push(json!({"case":case,"compared_frames":frame_count,"onset_error_ms":onset_error,"relative_travel_error_m":travel_error,"relative_upward_pad_impulse_error":support_error}));
    }
    println!("{}", serde_json::to_string_pretty(&comparisons)?);
    Ok(())
}
