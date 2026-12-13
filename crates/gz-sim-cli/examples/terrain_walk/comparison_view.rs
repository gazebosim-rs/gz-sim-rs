// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A synchronized view of both native walks with markers at measured world X.
use super::*;
use glam::DQuat;
use serde::Deserialize;
use serde_json::{Value, json};

#[derive(Deserialize)]
struct NativeScene {
    seconds: u64,
    nanoseconds: u32,
    visuals: Vec<Visual>,
}

#[derive(Deserialize)]
struct Visual {
    name: String,
    translation: [f64; 3],
    rotation: [f64; 4],
    shape: Value,
    color: [f64; 4],
}

pub(super) struct View {
    scene: NativeScene,
    target: Option<(u16, f64, f64)>,
    arrival: Option<f64>,
    landed_load: Option<(f64, f64)>,
    surface_z: Option<f64>,
}

pub(super) fn capture(
    report: &Report,
    trace: &[Frame],
    frames: &[(String, String)],
) -> Result<Vec<View>> {
    let samples = trace.iter().step_by(FRAME_PERIOD);
    if samples.len() != frames.len() {
        return Err("recording does not cover all walking samples".into());
    }
    samples
        .zip(frames)
        .map(|(sample, (scene, _))| {
            let scene: NativeScene = serde_json::from_str(scene)?;
            if Duration::new(scene.seconds, scene.nanoseconds).as_nanos()
                != u128::from(sample.robot.time_ns)
            {
                return Err("native scene and robot clocks differ".into());
            }
            let decision = sample.foothold.as_ref();
            let target = decision.map(|d| (d.step_index, d.chosen_x_m, d.support_z_m));
            let arrival = decision
                .and_then(|d| report.touchdown(usize::from(d.step_index)))
                .filter(|(ms, _)| *ms <= sample.robot.tick)
                .map(|(_, x)| x);
            Ok(View {
                scene,
                target,
                arrival,
                landed_load: decision
                    .and_then(|d| report.landed_load(usize::from(d.step_index), sample.robot.tick)),
                surface_z: sample.surface.map(|reading| reading.measured_z_m),
            })
        })
        .collect()
}

impl View {
    fn draw(&self, frame: &mut soft_replay::Frame, tracked: bool, lane: &str) {
        let (y, tint) = if tracked {
            (-0.35, [0.10, 0.74, 0.76, 1.])
        } else {
            (0.35, [0.89, 0.49, 0.18, 1.])
        };
        for v in &self.scene.visuals {
            let (label, shift, color) = match v.name.strip_prefix("default::humanoid::") {
                Some(part) => (
                    format!("{lane} {part}"),
                    y,
                    if part == "chest::shell" {
                        tint
                    } else {
                        v.color
                    },
                ),
                None if !tracked => (v.name.clone(), 0., v.color),
                None => continue,
            };
            frame.add(
                &label,
                DVec3::from(v.translation) + shift * DVec3::Y,
                DQuat::from_array(v.rotation),
                v.shape.clone(),
                color,
            );
        }
    }

    fn load_gauge(&self, frame: &mut soft_replay::Frame, secondary: bool, name: &str) {
        if let (Some((step, _, planned_z)), Some((x, impulse))) = (self.target, self.landed_load) {
            let height = 0.02 * impulse;
            if height == 0. {
                return;
            }
            let y = if secondary { -0.71 } else { 0.71 };
            let tint = if secondary {
                [0.10, 0.74, 0.76, 1.]
            } else {
                [0.89, 0.49, 0.18, 1.]
            };
            frame.add_with_id(
                (1 << 20) + 4 * u64::from(step) + 2 * u64::from(secondary),
                &format!("{name} step {} 20 ms upward impulse", step + 1),
                DVec3::new(
                    x,
                    y,
                    self.surface_z.unwrap_or(planned_z) + 0.006 + height / 2.,
                ),
                DQuat::IDENTITY,
                json!({"kind":"box","size":[0.018,0.018,height.abs()]}),
                tint,
            );
        }
    }

    fn markers(&self, frame: &mut soft_replay::Frame, tracked: bool, lane: &str) {
        let y = if tracked { -0.57 } else { 0.57 };
        if let Some((step, x, z)) = self.target {
            // Native IDs cannot be recycled after a marker retires. Reserve two
            // model/visual pairs per lane per step, above the 66 scene shapes.
            let id = 1000 + 8 * u64::from(step) + 4 * u64::from(tracked);
            let z = z + 0.012;
            frame.add_with_id(
                id,
                &format!("{lane} step {} target", step + 1),
                DVec3::new(x, y, z),
                DQuat::IDENTITY,
                json!({"kind":"box","size":[0.006,0.09,0.006]}),
                [1., 0.77, 0.04, 1.],
            );
            if let Some(x) = self.arrival {
                frame.add_with_id(
                    id + 2,
                    &format!("{lane} step {} touchdown", step + 1),
                    DVec3::new(x, y, z + 0.008),
                    DQuat::IDENTITY,
                    json!({"kind":"sphere","radius":0.008}),
                    [1.; 4],
                );
            }
        }
    }
}

pub(super) fn write(
    path: &Path,
    original: &[View],
    tracked: &[View],
    comparison: Pair,
) -> Result<()> {
    let names = if comparison == Pair::Soft {
        ["Tracked", "Softened"]
    } else {
        ["Original", "Tracked"]
    };
    if original.len() != tracked.len() {
        return Err("comparison recordings have different lengths".into());
    }
    let mut frames = Vec::with_capacity(tracked.len());
    for (index, (a, b)) in original.iter().zip(tracked).enumerate() {
        if (a.scene.seconds, a.scene.nanoseconds) != (b.scene.seconds, b.scene.nanoseconds) {
            return Err("comparison recordings have different times".into());
        }
        let mut frame = soft_replay::Frame::default();
        a.draw(&mut frame, false, names[0]);
        b.draw(&mut frame, true, names[1]);
        // A fixed 100 mm scale beside the start of the two lanes.
        frame.edge(
            "100 mm scale",
            DVec3::new(0., -0.72, 0.006),
            DVec3::new(0.1, -0.72, 0.006),
            0.1,
            0.004,
            [0.8, 0.8, 0.8, 1.],
        );
        a.markers(&mut frame, false, names[0]);
        b.markers(&mut frame, true, names[1]);
        if comparison == Pair::Soft {
            a.load_gauge(&mut frame, false, names[0]);
            b.load_gauge(&mut frame, true, names[1]);
        }
        frames.push(frame.finish(
            Duration::new(a.scene.seconds, a.scene.nanoseconds),
            index + 1,
        ));
    }
    gz_sim_cli::export_archive(path, Default::default(), frames)?;
    Ok(())
}

#[cfg(test)]
mod gauge_tests {
    use super::*;
    #[test]
    fn gauge_displays_signed_impulse_and_uses_the_current_surface() {
        let mut view = View {
            scene: NativeScene {
                seconds: 2,
                nanoseconds: 0,
                visuals: vec![],
            },
            target: Some((0, 0.14, 0.004)),
            arrival: Some(0.141),
            landed_load: None,
            surface_z: Some(0.010),
        };
        let mut f = soft_replay::Frame::default();
        view.load_gauge(&mut f, true, "Softened");
        view.landed_load = Some((0.141, 0.));
        view.load_gauge(&mut f, true, "Softened");
        assert!(f.visuals.is_empty());
        for (i, j) in [1.5, -1.5].into_iter().enumerate() {
            view.landed_load = Some((0.141, j));
            view.load_gauge(&mut f, true, "Softened");
            assert_eq!(f.visuals[i]["shape"]["size"][2], 0.03);
            assert_eq!(f.visuals[i]["translation"][0], 0.141);
            let z = f.visuals[i]["translation"][2].as_f64().unwrap();
            assert!((z - (0.016 + 0.01 * j)).abs() < 1e-14);
        }
    }
}
