// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A synchronized view of both native walks with markers at measured world X.
use super::*;
use glam::DQuat;
use serde::Deserialize;
use serde_json::{Value, json};

#[path = "return_peak_view.rs"]
pub(super) mod return_peak;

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
    landing_share: f64,
    impact: Option<Impact>,
    surface_z: Option<f64>,
}

/// Fraction of both feet's upward reaction carried by the newly landed foot.
/// Use only samples already observed at this replay clock.
fn landing_share(trace: &[Frame], tick: usize, foot: usize) -> f64 {
    let mut loads = [0.; 2];
    for sample in &trace[tick.saturating_sub(19)..=tick] {
        for (load, impulse) in loads.iter_mut().zip(sample.robot.floor_impulse_ns) {
            *load += impulse.max(0.);
        }
    }
    let total = loads[0] + loads[1];
    if total > 0. { loads[foot] / total } else { 0. }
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
                impact: None,
                landed_load: decision
                    .and_then(|d| report.landed_load(usize::from(d.step_index), sample.robot.tick)),
                landing_share: decision.map_or(0., |d| {
                    landing_share(trace, sample.robot.tick, d.swing_foot)
                }),
                surface_z: sample.surface.map(|reading| reading.measured_z_m),
            })
        })
        .collect()
}

#[derive(Clone, Copy)]
struct Impact {
    step: usize,
    position: [f64; 2],
    live: f64,
    peak: f64,
}

fn combined_force_windows(trace: &[Frame], mass_kg: f64) -> impl Iterator<Item = (f64, f64)> {
    let standing = mass_kg * 9.81 * 0.020;
    let mut peak = 0.0_f64;
    trace.windows(20).map(move |window| {
        let live = window
            .iter()
            .map(|f| f.robot.floor_impulse_ns.iter().sum::<f64>())
            .sum::<f64>()
            / standing;
        peak = peak.max(live);
        (live, peak)
    })
}

/// Each completed 20 ms window contributes to the peak, including those
/// between 50 ms replay frames. Impulses are normalized by standing weight.
pub(super) fn add_impact_history(
    views: &mut [View],
    report: &Report,
    trace: &[Frame],
    steps: usize,
) {
    for step in 0..steps {
        if let Some((touchdown, x)) = report.touchdown(step) {
            let first = &trace[touchdown];
            let z = first.robot.foot_centers_m[1 - step % 2][2];
            let end = (touchdown + 1000).min(trace.len());
            let mut last = None;
            for (offset, (live, peak)) in
                combined_force_windows(&trace[touchdown..end], first.robot.mass_kg).enumerate()
            {
                let tick = touchdown + offset + 19;
                let impact = Impact {
                    step,
                    position: [x, z],
                    live,
                    peak,
                };
                if tick.is_multiple_of(FRAME_PERIOD) {
                    views[tick / FRAME_PERIOD].impact = Some(impact);
                }
                last = Some(impact);
            }
            // Hold the completed measurement for one display frame so a
            // peak in the final fraction of the second is also visible.
            if let Some(view) = views.get_mut(end.div_ceil(FRAME_PERIOD)) {
                view.impact = last;
            }
        }
    }
}

impl Impact {
    fn draw(self, frame: &mut soft_replay::Frame, secondary: bool, lane: &str) {
        let y = if secondary { -0.71 } else { 0.71 };
        let [x, z] = self.position;
        let origin = DVec3::new(x, y, z);
        let id = (1 << 21) + 8 * (2 * self.step as u64 + u64::from(secondary));
        let name = format!("{lane} step {}", self.step + 1);
        let unit = 0.16;
        let tint = if secondary {
            [0.10, 0.90, 0.84, 1.]
        } else {
            [1., 0.49, 0.10, 1.]
        };
        for (offset, label, height, shape, color) in [
            (
                0,
                "standing weight",
                1.,
                json!({"kind":"box","size":[0.095,0.014,0.006]}),
                [1.; 4],
            ),
            (
                2,
                "current combined force",
                self.live,
                json!({"kind":"sphere","radius":0.021}),
                tint,
            ),
            (
                4,
                "peak combined force",
                self.peak,
                json!({"kind":"box","size":[0.072,0.014,0.009]}),
                tint,
            ),
        ] {
            frame.add_with_id(
                id + offset,
                &format!("{name} {label}"),
                origin + DVec3::Z * (unit * height),
                DQuat::IDENTITY,
                shape,
                color,
            );
        }
    }
}

impl NativeScene {
    fn draw(&self, frame: &mut soft_replay::Frame, tracked: bool, lane: &str) {
        let (y, tint) = if tracked {
            (-0.35, [0.10, 0.74, 0.76, 1.])
        } else {
            (0.35, [0.89, 0.49, 0.18, 1.])
        };
        for v in &self.visuals {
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
}

impl View {
    fn transfer_gauge(&self, frame: &mut soft_replay::Frame, secondary: bool, lane: &str) {
        let (Some((step, _, terrain_z)), Some(x)) = (self.target, self.arrival) else {
            return;
        };
        let y = if secondary { -0.71 } else { 0.71 };
        let base = DVec3::new(x, y, self.surface_z.unwrap_or(terrain_z) + 0.025);
        let midpoint = base + 0.15 * DVec3::Z;
        let id = (1 << 20) + 12 * u64::from(step) + 6 * u64::from(secondary);
        let name = format!("{lane} step {}", step + 1);
        frame.add_with_id(
            id,
            &format!("{name} load scale"),
            midpoint,
            DQuat::IDENTITY,
            json!({"kind":"box","size":[0.012,0.012,0.3]}),
            [0.56, 0.59, 0.64, 1.],
        );
        frame.add_with_id(
            id + 2,
            &format!("{name} equal loads"),
            midpoint,
            DQuat::IDENTITY,
            json!({"kind":"box","size":[0.080,0.015,0.006]}),
            [1.; 4],
        );
        let color = if secondary {
            [0.10, 0.90, 0.84, 1.]
        } else {
            [1., 0.49, 0.10, 1.]
        };
        frame.add_with_id(
            id + 4,
            &format!("{name} landing foot load share"),
            base + 0.3 * self.landing_share * DVec3::Z,
            DQuat::IDENTITY,
            json!({"kind":"sphere","radius":0.023}),
            color,
        );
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
    let names = match comparison {
        Pair::Cushioned => ["Planted", "Cushioned"],
        Pair::Planted => ["Softened", "Planted"],
        Pair::Soft => ["Tracked", "Softened"],
        _ => ["Original", "Tracked"],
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
        a.scene.draw(&mut frame, false, names[0]);
        b.scene.draw(&mut frame, true, names[1]);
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
        } else if comparison == Pair::Cushioned {
            for (view, secondary, name) in [(a, false, names[0]), (b, true, names[1])] {
                if let Some(impact) = view.impact {
                    impact.draw(&mut frame, secondary, name);
                }
            }
        } else if comparison == Pair::Planted {
            a.transfer_gauge(&mut frame, false, names[0]);
            b.transfer_gauge(&mut frame, true, names[1]);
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
    fn return_impact_display_retains_a_peak_between_visible_frames() -> Result<()> {
        let course = Course::Cushioned { seed: 73 };
        let mut sim = load(&course.world())?;
        let (robot, _) = bind(&mut sim, course)?;
        let mut trace = vec![Frame::observe(&sim, &robot, 0)?; 120];
        for f in &mut trace {
            f.robot.floor_impulse_ns = [0.2, 0.4];
        }
        trace[61].robot.floor_impulse_ns = [0.6, 1.8];
        let mass = trace[0].robot.mass_kg;
        let force: Vec<_> = combined_force_windows(&trace, mass).collect();
        assert_eq!(force.len(), 101);
        let standing = mass * 9.81 * 0.020;
        for tick in [50, 100] {
            let (current, peak) = force[tick - 19];
            assert!((current * standing - 12.).abs() < 1e-12);
            let expected = if tick == 50 { 12. } else { 13.8 };
            assert!((peak * standing - expected).abs() < 1e-12);
        }
        Ok(())
    }

    #[test]
    fn the_bead_uses_a_trailing_window_and_rises_with_the_landing_load() -> Result<()> {
        let course = Course::Planted { seed: 73 };
        let mut sim = load(&course.world())?;
        let (robot, _) = bind(&mut sim, course)?;
        let mut trace = vec![Frame::observe(&sim, &robot, 0)?; 22];
        assert_eq!(landing_share(&trace, 0, 1), 0.);
        trace[0].robot.floor_impulse_ns = [10., 0.];
        trace[20].robot.floor_impulse_ns = [0.3, 0.1];
        trace[21].robot.floor_impulse_ns = [0., 10.];
        let mut view = View {
            scene: NativeScene {
                seconds: 2,
                nanoseconds: 0,
                visuals: vec![],
            },
            target: Some((0, 0.144, 0.004)),
            arrival: None,
            landed_load: None,
            impact: None,
            landing_share: landing_share(&trace, 20, 1),
            surface_z: Some(0.010),
        };
        let mut frame = soft_replay::Frame::default();
        view.transfer_gauge(&mut frame, true, "Planted");
        assert!(frame.visuals.is_empty());
        view.arrival = Some(0.143);
        view.transfer_gauge(&mut frame, true, "Planted");
        let bead = &frame.visuals[2];
        assert_eq!(view.landing_share, 0.25);
        assert_eq!(bead["translation"][0], 0.143);
        assert!((bead["translation"][2].as_f64().unwrap() - 0.110).abs() < 1e-14);
        view.landing_share = landing_share(&trace, 21, 1);
        let mut later = soft_replay::Frame::default();
        view.transfer_gauge(&mut later, true, "Planted");
        assert_eq!(bead["id"], later.visuals[2]["id"]);
        assert!(later.visuals[2]["translation"][2].as_f64().unwrap() > 0.30);
        Ok(())
    }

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
            impact: None,
            landing_share: 0.25,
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
