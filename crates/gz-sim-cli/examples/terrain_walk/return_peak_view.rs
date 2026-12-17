// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare the native poses and signed upward normal reaction at the same millisecond.
use super::*;
use std::io::{BufRead, BufReader};

#[derive(Deserialize)]
struct Reading {
    tick_ms: u64,
    vertical_ground_impulses_ns: [f64; 2],
    foot_positions_m: [[f64; 3]; 2],
}

impl Reading {
    fn impulse(&self) -> f64 {
        self.vertical_ground_impulses_ns.iter().sum()
    }
}

#[derive(Deserialize, PartialEq)]
struct Trial {
    case: String,
    step: usize,
    mass_kg: f64,
    swing_foot: usize,
    // Compare the complete probe fingerprint, including the split clock, point
    // count, and any additional evidence recorded by later probes.
    incoming: Value,
}

struct Gauge {
    rows: Vec<Reading>,
    trial: Trial,
    // Keep the gauge beside the foot's starting position throughout the clip.
    origin_x: Option<f64>,
    peak: f64,
    support: Option<Support>,
}

struct Support {
    start_ms: Option<u64>,
    label: String,
}

impl Support {
    fn measure(rows: &[Reading], trial: &Trial) -> Result<Self> {
        let landing = trial.incoming["landing_ms"]
            .as_u64()
            .ok_or("missing landing clock")?;
        let first = rows
            .binary_search_by_key(&landing, |row| row.tick_ms)
            .map_err(|_| "no force sample at touchdown")?;
        let window = rows
            .get(first..first + 400)
            .ok_or("missing 400 ms landing history")?;
        let threshold = 0.1 * trial.mass_kg * 9.81 * 0.001;
        let start_ms = window
            .windows(30)
            .find(|ticks| {
                ticks
                    .iter()
                    .all(|row| row.vertical_ground_impulses_ns[trial.swing_foot] >= threshold)
            })
            .map(|ticks| ticks[0].tick_ms);
        let label = match start_ms {
            Some(tick) => format!(
                "landing foot 10% weight threshold, sustained at +{} ms",
                tick - landing
            ),
            None => "landing foot 10% weight threshold, no sustained support within 400 ms".into(),
        };
        Ok(Self { start_ms, label })
    }
}

impl Gauge {
    fn open(path: &Path) -> Result<Self> {
        let trial: Trial = serde_json::from_reader(File::open(path.join("result.json"))?)?;
        if !trial.mass_kg.is_finite() || trial.mass_kg <= 0. || trial.swing_foot > 1 {
            return Err(
                "return probe requires a positive mass and a left or right swing foot".into(),
            );
        }
        for key in ["world_sha256", "state_sha256", "contact_history_sha256"] {
            let valid = trial.incoming[key]
                .as_str()
                .is_some_and(|s| s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit()));
            if !valid {
                return Err(format!("return probe has no valid incoming {key}").into());
            }
        }
        let rows = BufReader::new(File::open(path.join("trace.jsonl"))?)
            .lines()
            .map(|line| Ok(serde_json::from_str::<Reading>(&line?)?))
            .collect::<Result<Vec<_>>>()?;
        if rows.is_empty()
            || rows
                .windows(2)
                .any(|p| p[0].tick_ms.checked_add(1) != Some(p[1].tick_ms))
        {
            return Err("force trace requires consecutive millisecond samples".into());
        }
        Ok(Self {
            trial,
            rows,
            origin_x: None,
            peak: f64::NEG_INFINITY,
            support: None,
        })
    }

    fn draw(
        &mut self,
        frame: &mut soft_replay::Frame,
        tick: u64,
        candidate: bool,
        lane: &str,
    ) -> Result<()> {
        let end = self
            .rows
            .binary_search_by_key(&tick, |r| r.tick_ms)
            .map_err(|_| "pose has no force sample at this millisecond")?;
        let start = end
            .checked_sub(19)
            .ok_or("missing twenty milliseconds of force history")?;
        let row = &self.rows[end];
        let weight_impulse = self.trial.mass_kg * 9.81 * 0.001;
        let live = row.impulse() / weight_impulse;
        let mean = self.rows[start..=end]
            .iter()
            .map(Reading::impulse)
            .sum::<f64>()
            / (20. * weight_impulse);
        self.peak = self.peak.max(live);
        let x = *self
            .origin_x
            .get_or_insert(row.foot_positions_m[self.trial.swing_foot][0]);
        let (y, tint) = if candidate {
            (-0.71, [0.10, 0.90, 0.84, 1.])
        } else {
            (0.71, [1., 0.49, 0.10, 1.])
        };
        for (name, height, shape, color) in [
            (
                "standing weight",
                1.,
                json!({"kind":"box","size":[0.095,0.014,0.006]}),
                [1.; 4],
            ),
            (
                "current 1 ms upward normal force",
                live,
                json!({"kind":"sphere","radius":0.021}),
                tint,
            ),
            (
                "highest 1 ms upward normal force in clip",
                self.peak,
                json!({"kind":"box","size":[0.072,0.014,0.009]}),
                tint,
            ),
            (
                "trailing 20 ms upward normal force",
                mean,
                json!({"kind":"box","size":[0.06,0.02,0.009]}),
                [0.42, 0.82, 1., 1.],
            ),
        ] {
            frame.add(
                &format!("{lane} {name}"),
                DVec3::new(x, y, 0.03 + 0.12 * height),
                DQuat::IDENTITY,
                shape,
                color,
            );
        }
        if let Some(support) = &self.support {
            let sustained = support
                .start_ms
                .is_some_and(|start| (start..start + 30).contains(&tick));
            let foot_load = row.vertical_ground_impulses_ns[self.trial.swing_foot] / weight_impulse;
            // Place the single-foot gauge alongside the combined-load gauge with the same scale.
            let x = x + 0.13;
            frame.add(
                &format!("{lane} {}", support.label),
                DVec3::new(x, y, 0.03 + 0.12 * 0.1),
                DQuat::IDENTITY,
                json!({"kind":"box","size":[0.075,0.022,0.012]}),
                [0.70, 0.70, 0.70, 1.],
            );
            frame.add(
                &format!("{lane} landing foot current normal force"),
                DVec3::new(x, y, 0.03 + 0.12 * foot_load),
                DQuat::IDENTITY,
                json!({"kind":"sphere","radius":0.015}),
                tint,
            );
            frame.add(
                &format!("{lane} first 30 ms of sustained support"),
                DVec3::new(x + 0.06, y, if sustained { 0.19 } else { 0.02 }),
                DQuat::IDENTITY,
                json!({"kind":"box","size":[0.042,0.024,0.026]}),
                [0.15, 1., 0.20, 1.],
            );
        }
        Ok(())
    }
}

fn clock(scene: &NativeScene) -> Result<Duration> {
    if !scene.nanoseconds.is_multiple_of(1_000_000) {
        return Err("return probe has a pose off the millisecond clock".into());
    }
    Ok(Duration::new(scene.seconds, scene.nanoseconds))
}

pub(crate) fn write(
    output: &Path,
    shipping: &Path,
    candidate: &Path,
    show_support: bool,
) -> Result<()> {
    let mut left = Gauge::open(shipping)?;
    let mut right = Gauge::open(candidate)?;
    let original = gz_sim_cli::archive_scenes(&shipping.join("replay"))?;
    let revised = gz_sim_cli::archive_scenes(&candidate.join("replay"))?;
    if original.len() != revised.len() || left.trial != right.trial {
        return Err(
            "peak recordings differ in length, course, step, mass, swing foot, or incoming state"
                .into(),
        );
    }
    if show_support {
        for gauge in [&mut left, &mut right] {
            gauge.support = Some(Support::measure(&gauge.rows, &gauge.trial)?);
        }
    }
    let mut frames = Vec::with_capacity(original.len());
    let mut origin = None;
    for (ordinal, (a, b)) in original.zip(revised).enumerate() {
        let a: NativeScene = serde_json::from_str(&a?)?;
        let b: NativeScene = serde_json::from_str(&b?)?;
        let time = clock(&a)?;
        let first = *origin.get_or_insert(time);
        if time != clock(&b)?
            || first.checked_add(Duration::from_millis(ordinal as u64)) != Some(time)
        {
            return Err("peak comparison requires both native poses on each millisecond".into());
        }
        let tick = u64::try_from(time.as_millis())?;
        let mut frame = soft_replay::Frame::default();
        a.draw(&mut frame, false, "Previous");
        b.draw(&mut frame, true, "Revised");
        left.draw(&mut frame, tick, false, "Previous")?;
        right.draw(&mut frame, tick, true, "Revised")?;
        frames.push(frame.finish(time, ordinal + 1));
    }
    gz_sim_cli::export_archive_at(
        output,
        Default::default(),
        0,
        origin.ok_or("empty comparison")?,
        frames,
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn recording(path: &Path, gap: u64, change: f64) -> Result<()> {
        fs::create_dir(path)?;
        fs::write(
            path.join("result.json"),
            serde_json::to_vec(
                &json!({"case":"seed-1559","step":8,"mass_kg":100,"swing_foot":0,
                "incoming":{"world_sha256":"a".repeat(64),"state_sha256":"b".repeat(64),
                    "contact_history_sha256":"c".repeat(64),"loss_ms":20,"landing_ms":19,
                    "native_samples":21,"stored_contact_points":4}}),
            )?,
        )?;
        let mut out = BufWriter::new(File::create(path.join("trace.jsonl"))?);
        for t in 0..=22 {
            writeln!(
                out,
                "{}",
                json!({
                    "tick_ms": t, "foot_positions_m": [[0.6,0.,0.05],[0.4,0.,0.05]],
                    "vertical_ground_impulses_ns":[if t == 21 { change } else { 0.1 },0.3]
                })
            )?;
        }
        let mut frames = Vec::new();
        for (i, t) in [20, 20 + gap].into_iter().enumerate() {
            let mut frame = soft_replay::Frame::default();
            frame.add(
                "humanoid::foot",
                DVec3::new(t as f64 / 100., 0., 0.05),
                DQuat::IDENTITY,
                json!({"kind":"box","size":[0.1,0.1,0.1]}),
                [1.; 4],
            );
            frames.push(frame.finish(Duration::from_millis(t), i + 1));
        }
        gz_sim_cli::export_archive_at(
            &path.join("replay"),
            Default::default(),
            0,
            Duration::from_millis(20),
            frames,
        )?;
        Ok(())
    }

    #[test]
    fn peak_replay_requires_identical_incoming_hashes() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let [a, b, out] = ["shipping", "candidate", "comparison"].map(|name| dir.path().join(name));
        recording(&a, 1, 0.7)?;
        recording(&b, 1, 0.2)?;
        let file = b.join("result.json");
        let source: Value = serde_json::from_slice(&fs::read(&file)?)?;
        for key in ["world_sha256", "state_sha256", "contact_history_sha256"] {
            for value in [json!("d".repeat(64)), Value::Null, json!("bad hash")] {
                let mut altered = source.clone();
                altered["incoming"][key] = value;
                fs::write(&file, serde_json::to_vec(&altered)?)?;
                assert!(write(&out, &a, &b, false).is_err());
                assert!(!out.exists());
            }
        }
        Ok(())
    }

    #[test]
    fn peak_replay_preserves_poses_and_measures_both_complete_windows() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let paths = ["shipping", "candidate", "comparison"].map(|name| dir.path().join(name));
        let [a, b, out] = &paths;
        recording(a, 1, 0.7)?;
        recording(b, 1, 0.2)?;
        execute(Args::try_parse_from([
            "terrain_walk",
            out.to_str().unwrap(),
            "--compare-return-peak",
            a.to_str().unwrap(),
            b.to_str().unwrap(),
        ])?)?;
        let mut raw = gz_sim_cli::archive_scenes(out)?;
        assert_eq!(raw.len(), 2);
        let first: NativeScene = serde_json::from_str(&raw.next().unwrap()?)?;
        let second: NativeScene = serde_json::from_str(&raw.next().unwrap()?)?;
        assert_eq!(clock(&first)?, Duration::from_millis(20));
        assert_eq!(clock(&second)?, Duration::from_millis(21));
        for (lane, y, peak) in [("Previous", 0.35, 1.), ("Revised", -0.35, 0.5)] {
            let pose = second
                .visuals
                .iter()
                .find(|v| v.name.contains(&format!("{lane} foot")))
                .unwrap();
            assert_eq!(pose.translation, [0.21, y, 0.05]);
            for (sample, live, mean) in [
                (&first, 0.4, 0.4),
                (&second, peak, (19. * 0.4 + peak) / 20.),
            ] {
                for (label, load) in [
                    ("standing weight", 0.981),
                    ("current 1 ms upward normal force", live),
                    ("highest 1 ms upward normal force in clip", live),
                    ("trailing 20 ms upward normal force", mean),
                ] {
                    let v = sample
                        .visuals
                        .iter()
                        .find(|v| v.name == format!("default::{lane} {label}::visual"))
                        .unwrap();
                    assert!((v.translation[2] - (0.03 + 0.12 * load / 0.981)).abs() < 1e-12);
                }
            }
        }
        Ok(())
    }

    #[test]
    fn sustained_marker_requires_a_full_hold_on_the_landing_foot() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let path = dir.path().join("reference");
        recording(&path, 1, 0.7)?;
        let mut gauge = Gauge::open(&path)?;
        assert!(Support::measure(&gauge.rows, &gauge.trial).is_err());
        let threshold = 0.1 * gauge.trial.mass_kg * 9.81 * 0.001;
        gauge.rows = (0..420)
            .map(|tick_ms| Reading {
                tick_ms,
                vertical_ground_impulses_ns: [
                    if (20..49).contains(&tick_ms) || (365..395).contains(&tick_ms) {
                        threshold
                    } else {
                        0.
                    },
                    1.,
                ],
                foot_positions_m: [[0.; 3]; 2],
            })
            .collect();
        gauge.support = Some(Support::measure(&gauge.rows, &gauge.trial)?);
        assert_eq!(gauge.support.as_ref().unwrap().start_ms, Some(365));
        let mut frames = Vec::new();
        for (tick, height) in [(364, 0.02), (365, 0.19), (394, 0.19), (395, 0.02)] {
            let mut frame = soft_replay::Frame::default();
            gauge.draw(&mut frame, tick, false, "Previous")?;
            let marker = &frame.visuals[4];
            assert!(
                marker["name"]
                    .as_str()
                    .unwrap()
                    .contains("sustained at +346 ms")
            );
            assert_eq!(frame.visuals[6]["translation"][2], json!(height));
            let measured = gauge.rows[tick as usize].vertical_ground_impulses_ns[0]
                / (gauge.trial.mass_kg * 9.81 * 0.001);
            assert_eq!(
                frame.visuals[5]["translation"][2],
                json!(0.03 + 0.12 * measured)
            );
            frames.push(frame.finish(Duration::from_millis(tick), frames.len() + 1));
        }
        gz_sim_cli::export_archive_at(
            &dir.path().join("support-indicator"),
            Default::default(),
            0,
            Duration::from_millis(364),
            frames,
        )?;
        gauge.rows[365].vertical_ground_impulses_ns[0] = 0.;
        assert!(
            Support::measure(&gauge.rows, &gauge.trial)?
                .start_ms
                .is_none()
        );
        assert!(Args::try_parse_from(["terrain_walk", "output", "--show-support"]).is_err());
        Ok(())
    }

    #[test]
    fn peak_replay_rejects_misaligned_clocks_and_incomplete_force_history() -> Result<()> {
        let dir = tempfile::tempdir()?;
        let [a, b, out] = ["shipping", "candidate", "comparison"].map(|name| dir.path().join(name));
        recording(&a, 1, 0.7)?;
        recording(&b, 2, 0.2)?;
        assert!(write(&out, &a, &b, false).is_err());
        assert!(!out.exists());
        let mut gauge = Gauge::open(&a)?;
        let mut frame = soft_replay::Frame::default();
        assert!(gauge.draw(&mut frame, 18, false, "Previous").is_err());
        assert!(gauge.draw(&mut frame, 300, false, "Previous").is_err());
        assert!(
            Args::try_parse_from([
                "terrain_walk",
                "out",
                "--compare-return-peak",
                "a",
                "b",
                "--benchmark"
            ])
            .is_err()
        );
        Ok(())
    }
}
