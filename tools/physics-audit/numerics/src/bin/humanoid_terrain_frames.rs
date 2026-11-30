// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Match archived humanoid geometry to measured support reactions at the same millisecond.
use glam::{DQuat, DVec3};
use serde_json::{Value, json};
use std::{
    error::Error,
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn visual<'a>(scene: &'a Value, name: &str) -> Result<&'a Value> {
    let mut named = scene["visuals"]
        .as_array()
        .ok_or("missing visuals")?
        .iter()
        .filter(|v| v["name"] == name);
    let v = named.next().ok_or_else(|| format!("missing {name}"))?;
    if named.next().is_some() {
        return Err(format!("duplicate {name}").into());
    }
    Ok(v)
}

fn matched_row(scene: &Value, physics: &Value, tick: u64) -> Result<Value> {
    if physics["tick"] != tick {
        return Err("no physics state at the displayed clock".into());
    }
    let pos = |name| -> Result<DVec3> {
        let xyz: [f64; 3] = serde_json::from_value(visual(scene, name)?["translation"].clone())?;
        Ok(xyz.into())
    };
    let feet: [[f64; 3]; 2] = serde_json::from_value(physics["foot_centers_m"].clone())?;
    for (name, expected) in [
        "default::humanoid::left_foot::shell",
        "default::humanoid::right_foot::shell",
    ]
    .into_iter()
    .zip(feet)
    {
        if pos(name)?.distance(expected.into()) > 1e-10 {
            return Err(format!("{name} differs from physics at {tick} ms").into());
        }
    }
    let pelvis = pos("default::humanoid::pelvis::shell")?.z;
    let orientation: [f64; 4] = serde_json::from_value(
        visual(scene, "default::humanoid::chest::shell")?["rotation"].clone(),
    )?;
    let q = DQuat::from_array(orientation);
    let tilt = (q * DVec3::Z).z.clamp(-1., 1.).acos();
    if !q.is_normalized()
        || (tilt - physics["tilt_rad"].as_f64().ok_or("missing torso tilt")?).abs() > 1e-8
        || (pelvis
            - physics["pelvis_height_m"]
                .as_f64()
                .ok_or("missing pelvis height")?)
        .abs()
            > 1e-10
    {
        return Err(format!("torso or pelvis differs from physics at {tick} ms").into());
    }
    let floor: [f64; 2] = serde_json::from_value(physics["floor_impulse_ns"].clone())?;
    let sill: [f64; 2] = serde_json::from_value(physics["sill_impulse_ns"].clone())?;
    let slip: [f64; 2] = serde_json::from_value(physics["slip_speed_m_s"].clone())?;
    // The course advances one public millisecond. Impulse divided by that
    // duration gives the mean force on each foot during that interval.
    Ok(
        json!({"tick_ms":tick,"pelvis_m":pelvis,"tilt_deg":tilt.to_degrees(),"foot_centers_m":feet,
              "floor_reaction_n":floor.map(|j|j*1000.),"sill_reaction_n":sill.map(|j|j*1000.),"slip_m_s":slip}),
    )
}

fn compare(archive: impl BufRead, trace: impl BufRead, manifest: &Value) -> Result<Vec<Value>> {
    let mut trace = trace.lines().enumerate();
    let mut rows = Vec::new();
    for record in archive.lines() {
        let record: Value = serde_json::from_str(&record?)?;
        if record["kind"] != "frame" {
            continue;
        }
        let scene: Value = serde_json::from_str(record["scene"].as_str().ok_or("missing scene")?)?;
        let sec = scene["seconds"].as_u64().ok_or("missing seconds")?;
        let ns = scene["nanoseconds"].as_u64().ok_or("missing nanoseconds")?;
        if ns >= 1_000_000_000 || !ns.is_multiple_of(1_000_000) {
            return Err("frame off millisecond clock".into());
        }
        let tick = sec
            .checked_mul(1000)
            .and_then(|s| s.checked_add(ns / 1_000_000))
            .ok_or("clock overflow")?;
        if record["ordinal"] != rows.len() + 1 || (rows.is_empty() && tick != 0) {
            return Err("missing initial frame or broken ordinal sequence".into());
        }
        let (i, line) = trace
            .find(|(i, _)| *i as u64 >= tick)
            .ok_or("trace ends before frame")?;
        if i as u64 != tick {
            return Err("displayed clock moved backwards or repeated".into());
        }
        rows.push(matched_row(&scene, &serde_json::from_str(&line?)?, tick)?);
    }
    if manifest["complete"] != true
        || manifest["frames"] != rows.len()
        || rows.is_empty()
        || trace.next().is_some()
    {
        return Err("incomplete archive or final state".into());
    }
    Ok(rows)
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let [archive, trace] = args.as_slice() else {
        return Err("usage: humanoid_terrain_frames ARCHIVE TRACE_JSONL".into());
    };
    let archive = Path::new(archive);
    let manifest = serde_json::from_reader(File::open(archive.join("manifest.json"))?)?;
    let rows = compare(
        BufReader::new(File::open(archive.join("frames.jsonl"))?),
        BufReader::new(File::open(trace)?),
        &manifest,
    )?;
    serde_json::to_writer(std::io::stdout().lock(), &rows)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scene(tick: u64) -> Value {
        let visual = |link: &str, xyz: [f64; 3]| {
            json!({
            "name":format!("default::humanoid::{link}::shell"),
            "translation":xyz,"rotation":[0.,0.,0.,1.]})
        };
        json!({"seconds": tick/1000, "nanoseconds":(tick%1000)*1_000_000,
            "visuals":[visual("pelvis",[0.,0.,0.9]),visual("chest",[0.,0.,1.3]),
            visual("left_foot",[0.,0.1,0.05]),visual("right_foot",[0.,-0.1,0.07])]})
    }

    fn physical(tick: u64) -> Value {
        json!({"tick":tick,"tilt_rad":0.,"pelvis_height_m":0.9,
        "foot_centers_m":[[0.,0.1,0.05],[0.,-0.1,0.07]],
        "floor_impulse_ns":[0.3,0.],"sill_impulse_ns":[0.,0.1],"slip_speed_m_s":[0.,0.002]})
    }

    fn frame(ordinal: u64, v: &Value) -> String {
        json!({"kind":"frame","ordinal":ordinal,"scene":v.to_string()}).to_string()
    }

    #[test]
    fn every_replayed_pose_is_checked_at_its_exact_physics_tick() {
        let first = frame(1, &scene(0));
        let last = frame(2, &scene(2));
        let trace = (0..=2)
            .map(|t| physical(t).to_string())
            .collect::<Vec<_>>()
            .join("\n");
        let manifest = json!({"frames":2,"complete":true});
        let frames = format!("{{\"kind\":\"header\"}}\n{first}\n{last}");
        let result = compare(frames.as_bytes(), trace.as_bytes(), &manifest).unwrap();
        assert_eq!(result.len(), 2);
        assert_eq!(result[1]["tick_ms"], 2);
        assert_eq!(result[1]["sill_reaction_n"], json!([0., 100.]));
        assert_eq!(result[1]["floor_reaction_n"], json!([300., 0.]));
        let check = |v: &str| compare(v.as_bytes(), trace.as_bytes(), &manifest);
        assert!(check(&format!("{first}\n{}", frame(2, &scene(0)))).is_err());
        assert!(check(&frame(1, &scene(2))).is_err());
        assert!(check(&format!("{first}\n{}", frame(2, &scene(3)))).is_err());
        assert!(check(&format!("{first}\n{}", frame(4, &scene(2)))).is_err());
        assert!(check(&first).is_err());
        let mut bad = scene(0);
        bad["seconds"] = json!(u64::MAX);
        assert!(check(&frame(1, &bad)).is_err());
        for clock in [1, 1_000_000_000] {
            let mut bad = scene(0);
            bad["nanoseconds"] = json!(clock);
            assert!(check(&frame(1, &bad)).is_err());
        }
        assert!(
            compare(
                frames.as_bytes(),
                trace.as_bytes(),
                &json!({"frames":2,"complete":false})
            )
            .is_err()
        );
        let extra = format!("{trace}\n{}", physical(3));
        assert!(compare(frames.as_bytes(), extra.as_bytes(), &manifest).is_err());
    }

    #[test]
    fn stale_links_and_mismatched_physics_fail_at_the_displayed_frame() {
        let p = physical(0);
        let obj = scene(0);
        let mut moved = obj.clone();
        moved["visuals"][2]["translation"][0] = json!(0.01);
        assert!(matched_row(&moved, &p, 0).is_err());
        moved = obj.clone();
        moved["visuals"][0]["translation"][2] = json!(0.8);
        assert!(matched_row(&moved, &p, 0).is_err());
        moved = obj.clone();
        moved["visuals"][1]["rotation"] = json!([0., 0., 0., 0.]);
        assert!(matched_row(&moved, &p, 0).is_err());
        moved = obj.clone();
        moved["visuals"][1]["rotation"] = json!(DQuat::from_rotation_x(0.2).to_array());
        assert!(matched_row(&moved, &p, 0).is_err());
        assert!(matched_row(&obj, &p, 1).is_err());
        let mut missing = obj.clone();
        missing["visuals"].as_array_mut().unwrap().remove(2);
        assert!(matched_row(&missing, &p, 0).is_err());
        let mut duplicate = obj.clone();
        duplicate["visuals"]
            .as_array_mut()
            .unwrap()
            .push(obj["visuals"][2].clone());
        assert!(matched_row(&duplicate, &p, 0).is_err());
        for field in [
            "floor_impulse_ns",
            "sill_impulse_ns",
            "slip_speed_m_s",
            "tilt_rad",
            "pelvis_height_m",
            "foot_centers_m",
        ] {
            let mut bad = p.clone();
            bad[field] = Value::Null;
            assert!(matched_row(&obj, &bad, 0).is_err());
        }
    }
}
