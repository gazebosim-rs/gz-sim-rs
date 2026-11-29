// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Match the receiving shelf shown in the viewer to its independent physical readings.
use super::{Result, close, vector};
use serde_json::{Value, json};
use std::io::BufRead;

/// One measured row per archived frame. The original trace records impulses on
/// the five rigid boundaries over each public millisecond. Negating them gives
/// upward loads on the cable in newtons.
pub(super) fn readings(frames: &[Value], samples: impl BufRead) -> Result<Vec<Value>> {
    let mut samples = samples.lines();
    let mut output = Vec::with_capacity(frames.len());
    let mut previous = None;
    for frame in frames {
        let line = samples.next().ok_or("missing shelf measurement")??;
        let row: Value = serde_json::from_str(&line)?;
        let tick = row["tick"].as_u64().ok_or("missing shelf clock")?;
        let ns = tick.checked_mul(1_000_000).ok_or("shelf clock overflow")?;
        if frame["ns"] != ns || previous.is_some_and(|last| tick <= last) {
            return Err("shelf trace and archive clocks disagree".into());
        }
        previous = Some(tick);
        let visuals = frame["scene"]["visuals"]
            .as_array()
            .ok_or("missing scene visuals")?;
        let mut shelves = visuals
            .iter()
            .filter(|v| v["name"] == "default::receiver::shelf::top");
        let shelf = shelves.next().ok_or("missing receiving shelf")?;
        if shelves.next().is_some() || shelf["shape"]["kind"] != "box" {
            return Err("receiving shelf must identify one box".into());
        }
        let z = row["shelf_z_m"].as_f64().ok_or("missing shelf elevation")?;
        if !close(vector::<3>(&shelf["translation"])?[2], z) {
            return Err(format!("displayed shelf differs from its rigid body at {tick} ms").into());
        }
        let impulses: [[f64; 3]; 5] = serde_json::from_value(row["boundary_impulses_ns"].clone())?;
        let [left, right, source, shelf, bar] = impulses.map(|j| -1000. * j[2]);
        output.push(json!({
            "tick_ms": tick,
            "shelf_z_m": z,
            "jaw_load_n": left + right,
            "source_load_n": source,
            "shelf_load_n": shelf,
            "bar_load_n": bar,
        }));
    }
    if output.is_empty() || samples.next().is_some() {
        return Err("shelf measurement count differs from archive".into());
    }
    Ok(output)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn frame(t: u64, z: f64) -> Value {
        json!({"ns":t*1_000_000,"scene":{"visuals":[{"name":"default::receiver::shelf::top",
            "shape":{"kind":"box"},"translation":[0.,0.46,z]}]}})
    }

    fn sample(t: u64, z: f64) -> Value {
        json!({"tick":t,"shelf_z_m":z,"boundary_impulses_ns":[[0.,0.,-0.0001],
            [0.,0.,-0.0002],[0.,0.,0.],[0.,0.,-0.0003],[0.,0.,0.]]})
    }

    #[test]
    fn moving_receiver_matches_position_and_signed_forces_at_each_clock() {
        let frames = [frame(0, 0.57), frame(70, 0.59)];
        let rows = [sample(0, 0.57), sample(70, 0.59)]
            .map(|s| s.to_string())
            .join("\n");
        let result = readings(&frames, Cursor::new(&rows)).unwrap();
        assert_eq!(result.len(), 2);
        assert_eq!(result[1]["tick_ms"], 70);
        assert_eq!(result[1]["shelf_z_m"], 0.59);
        assert!(close(result[1]["shelf_load_n"].as_f64().unwrap(), 0.3));
        assert!(close(result[1]["jaw_load_n"].as_f64().unwrap(), 0.3));
        assert!(readings(&[frame(0, 0.57), frame(70, 0.57)], Cursor::new(&rows)).is_err());
        assert!(readings(&frames[..1], Cursor::new(&rows)).is_err());
        assert!(readings(&frames, Cursor::new(sample(0, 0.57).to_string())).is_err());
        assert!(readings(&[], Cursor::new("")).is_err());
    }

    #[test]
    fn invalid_scene_clocks_and_measurements_cannot_certify_a_replay() {
        let mut scene = frame(0, 1.);
        let row = sample(0, 1.);
        let check = |scene: &Value, row: &Value| {
            assert!(readings(std::slice::from_ref(scene), Cursor::new(row.to_string())).is_err());
        };
        check(&scene, &sample(1, 1.));
        check(&scene, &sample(u64::MAX, 1.));
        for field in ["tick", "shelf_z_m", "boundary_impulses_ns"] {
            let mut invalid = row.clone();
            invalid[field] = Value::Null;
            check(&scene, &invalid);
        }
        let duplicate = [row.to_string(), row.to_string()].join("\n");
        assert!(readings(&[scene.clone(), scene.clone()], Cursor::new(duplicate)).is_err());
        let mut invalid = scene.clone();
        invalid["scene"]["visuals"][0]["translation"] = json!([]);
        check(&invalid, &row);
        invalid = scene.clone();
        invalid["scene"]["visuals"][0]["shape"]["kind"] = json!("sphere");
        check(&invalid, &row);
        let copy = scene["scene"]["visuals"][0].clone();
        scene["scene"]["visuals"].as_array_mut().unwrap().push(copy);
        check(&scene, &row);
        for visuals in [json!([]), Value::Null] {
            scene["scene"]["visuals"] = visuals;
            check(&scene, &row);
        }
        assert!(readings(&[frame(0, 1.)], Cursor::new([0xff])).is_err());
        assert!(readings(&[frame(0, 1.)], Cursor::new("bad json")).is_err());
    }
}
