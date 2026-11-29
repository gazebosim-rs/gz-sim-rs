// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independently check loaded sliding distance, braking path and axle pose in a traction recording.
use serde::Deserialize;
use serde_json::{Value, json};
use std::{
    error::Error,
    fs::{self, File},
    io::{BufRead, BufReader},
    path::Path,
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Deserialize)]
struct Wheel {
    normal_ns: f64,
    exit_load_ns: f64,
    slip_m_s: f64,
}
#[derive(Deserialize)]
struct Tick {
    ms: u64,
    axle_m: [f64; 2],
    wheels: [Wheel; 2],
    encoder_ms: u64,
}
#[derive(Deserialize)]
struct Outcome {
    braking_path_m: f64,
    loaded_slip_path_m: [f64; 2],
    wheel_normal_impulse_ns: [f64; 2],
}
#[derive(Deserialize)]
struct Scene {
    seconds: u64,
    nanoseconds: u32,
    visuals: Vec<Visual>,
}
#[derive(Deserialize)]
struct Visual {
    name: String,
    translation: [f64; 3],
}
fn check(root: &Path) -> Result<Value> {
    let outcome: Outcome = serde_json::from_slice(&fs::read(root.join("result.json"))?)?;
    let mut axle = Vec::new();
    let mut slide = [0.; 2];
    let mut impulse = [0.; 2];
    let mut brake = 0.;
    for (i, line) in BufReader::new(File::open(root.join("trace.jsonl"))?)
        .lines()
        .enumerate()
    {
        let row: Tick = serde_json::from_str(&line?)?;
        if row.ms != i as u64 || row.encoder_ms > row.ms || row.ms - row.encoder_ms >= 20 {
            return Err(format!("invalid physics or encoder clock at {i}").into());
        }
        if i > 3500 {
            let [x, y]: [f64; 2] = axle[i - 1];
            brake += (row.axle_m[0] - x).hypot(row.axle_m[1] - y);
        }
        axle.push(row.axle_m);
        for (i, w) in row.wheels.into_iter().enumerate() {
            if w.normal_ns < 0.
                || w.slip_m_s < 0.
                || w.exit_load_ns < 0.
                || w.exit_load_ns > w.normal_ns + 1e-12
                || w.normal_ns == 0. && w.slip_m_s != 0.
            {
                return Err("invalid wheel load or airborne slip".into());
            }
            if row.ms > 0 {
                slide[i] += w.slip_m_s * 0.001;
                impulse[i] += w.normal_ns;
            }
        }
    }
    if axle.len() != 6501
        || (brake - outcome.braking_path_m).abs() > 1e-10
        || (0..2).any(|i| {
            (slide[i] - outcome.loaded_slip_path_m[i]).abs() > 1e-10
                || (impulse[i] - outcome.wheel_normal_impulse_ns[i]).abs() > 1e-8
        })
    {
        return Err("incomplete course or integrated outcome mismatch".into());
    }
    let mut frames = 0;
    let mut max_error = 0_f64;
    for line in BufReader::new(File::open(root.join("replay/frames.jsonl"))?).lines() {
        let record: Value = serde_json::from_str(&line?)?;
        if record["kind"] != "frame" {
            continue;
        }
        let scene: Scene =
            serde_json::from_str(record["scene"].as_str().ok_or("missing recorded scene")?)?;
        let ns = u128::from(scene.seconds) * 1_000_000_000 + u128::from(scene.nanoseconds);
        if ns != frames as u128 * 50_000_000 || record["ordinal"] != frames + 1 || frames > 130 {
            return Err("invalid frame clock or ordinal".into());
        }
        let center = |side: &str| -> Result<[f64; 3]> {
            let name = format!("default::vehicle::{side}_wheel::visual");
            let mut wheel = scene.visuals.iter().filter(|v| v.name == name);
            let xyz = wheel.next().ok_or("missing displayed wheel")?.translation;
            if wheel.next().is_some() {
                return Err("duplicate displayed wheel".into());
            }
            Ok(xyz)
        };
        let left = center("left")?;
        let right = center("right")?;
        let [x, y] = axle[frames * 50];
        max_error =
            max_error.max((0.5 * (left[0] + right[0]) - x).hypot(0.5 * (left[1] + right[1]) - y));
        frames += 1;
    }
    if frames != 131 || max_error > 1e-6 {
        return Err(format!("{frames} recorded frames, axle error {max_error} m").into());
    }
    Ok(
        json!({"public_observations":axle.len(),"frames":frames,"max_recorded_axle_error_m":max_error}),
    )
}
fn main() -> Result<()> {
    let dirs = std::env::args_os().skip(1).collect::<Vec<_>>();
    if dirs.is_empty() {
        return Err("usage: traction_trace TRIAL [TRIAL ...]".into());
    }
    let mut receipts = Vec::new();
    for dir in dirs {
        let path = Path::new(&dir);
        receipts.push(json!({"trial":path.file_name().unwrap_or_default().to_string_lossy(),"check":check(path)?}));
    }
    println!("{}", serde_json::to_string_pretty(&receipts)?);
    Ok(())
}
