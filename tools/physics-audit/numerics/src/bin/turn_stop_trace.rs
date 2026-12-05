// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Recompute turning-robot release measurements from the two public millisecond journals.
use serde::{Deserialize, Serialize};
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
    ms: usize,
    axle_m: [f64; 2],
    yaw_rad: f64,
    speed_m_s: f64,
    wheels: [Wheel; 2],
    command: [f64; 2],
}

#[derive(Serialize)]
struct Motion {
    turn_ms: usize,
    brake_ms: usize,
    stop_ms: usize,
    first_exit_ms: [Option<usize>; 2],
    braking_distance_m: f64,
    loaded_slip_m: [f64; 2],
    turn_rad: f64,
    final_heading_rad: f64,
}

fn read_trace(path: &Path) -> Result<Vec<Tick>> {
    BufReader::new(File::open(path)?)
        .lines()
        .map(|row| Ok(serde_json::from_str(&row?)?))
        .collect()
}

fn angle(rad: f64) -> f64 {
    rad.sin().atan2(rad.cos())
}

fn measure(trace: &[Tick]) -> Result<Motion> {
    let turn_ms = trace
        .iter()
        .position(|s| s.command[1] != 0.)
        .ok_or("missing commanded turn")?;
    let brake_ms = trace
        .iter()
        .enumerate()
        .skip(turn_ms + 1)
        .find(|(_, s)| s.command == [0.; 2])
        .map(|(ms, _)| ms)
        .ok_or("missing brake command")?;
    if trace[turn_ms].command[0] == 0. || trace[brake_ms..].iter().any(|s| s.command != [0.; 2]) {
        return Err("turn must drive forward and brake must stay applied".into());
    }
    let stop_ms = (brake_ms..trace.len())
        .rev()
        .find(|&i| {
            trace[i].speed_m_s >= 0.005
                || angle(trace[i].yaw_rad - trace[i - 1].yaw_rad).abs() >= 0.00001
        })
        .map_or(brake_ms, |last_moving| last_moving + 1);
    if trace.len() - stop_ms < 200 {
        return Err(
            "robot did not remain translationally and rotationally stopped for 200 ms".into(),
        );
    }
    let mut motion = Motion {
        turn_ms,
        brake_ms,
        stop_ms,
        first_exit_ms: [None; 2],
        braking_distance_m: 0.,
        loaded_slip_m: [0.; 2],
        turn_rad: 0.,
        final_heading_rad: trace[stop_ms].yaw_rad,
    };
    for (ms, s) in trace.iter().enumerate() {
        if s.ms != ms || s.speed_m_s < 0. {
            return Err(format!("invalid sample clock or speed at {ms}").into());
        }
        for (i, w) in s.wheels.iter().enumerate() {
            if w.normal_ns < 0.
                || w.slip_m_s < 0.
                || w.exit_load_ns < 0.
                || w.exit_load_ns > w.normal_ns + 1e-12
                || (w.normal_ns == 0. && w.slip_m_s != 0.)
            {
                return Err(format!("inconsistent wheel load or slide at {ms}").into());
            }
            if ms > 0 && ms <= stop_ms {
                motion.loaded_slip_m[i] += w.slip_m_s * 0.001;
            }
            if ms <= stop_ms && w.exit_load_ns > 0.0001 {
                motion.first_exit_ms[i].get_or_insert(ms);
            }
        }
        if ms > turn_ms && ms <= stop_ms {
            motion.turn_rad += angle(s.yaw_rad - trace[ms - 1].yaw_rad);
        }
        if ms > brake_ms && ms <= stop_ms {
            let [x, y] = trace[ms - 1].axle_m;
            motion.braking_distance_m += (s.axle_m[0] - x).hypot(s.axle_m[1] - y);
        }
    }
    Ok(motion)
}

fn matched_commands(nominal: &[Tick], fine: &[Tick]) -> Result<()> {
    if nominal.len() != fine.len()
        || nominal
            .iter()
            .zip(fine)
            .any(|(a, b)| a.command != b.command)
    {
        return Err("command journals differ in duration or values".into());
    }
    Ok(())
}

#[derive(Deserialize)]
struct Report {
    brake_ms: usize,
    turn_ms: usize,
    seam_x_m: f64,
    surface: String,
    trigger: String,
    primary: ReportedRun,
    fine: ReportedRun,
    difference: Difference,
}

#[derive(Deserialize)]
struct Difference {
    braking_path_m: f64,
    heading_rad: f64,
    loaded_slip_m: [f64; 2],
}

#[derive(Deserialize)]
struct ReportedRun {
    stop_ms: usize,
    braking_path_m: f64,
    heading_rad: f64,
    loaded_slip_m: [f64; 2],
    first_exit_load_ms: [Option<usize>; 2],
    p95_step_ns: u64,
}

#[derive(Deserialize)]
struct Timings {
    primary_ns: Vec<u64>,
    fine_ns: Vec<u64>,
}

fn verify_run(
    motion: &Motion,
    reported: &ReportedRun,
    timings: &[u64],
    end: usize,
    n: usize,
) -> Result<()> {
    if timings.len() + 1 != n || timings.contains(&0) {
        return Err("timings must contain a positive sample per simulated millisecond".into());
    }
    let mut costs = timings[motion.brake_ms..end].to_vec();
    costs.sort_unstable();
    let p95 = costs
        .get((19 * costs.len()).div_ceil(20).saturating_sub(1))
        .ok_or("empty braking cost window")?;
    if reported.stop_ms != motion.stop_ms
        || reported.first_exit_load_ms != motion.first_exit_ms
        || (reported.braking_path_m - motion.braking_distance_m).abs() > 1e-10
        || angle(reported.heading_rad - motion.final_heading_rad).abs() > 1e-10
        || reported
            .loaded_slip_m
            .iter()
            .zip(motion.loaded_slip_m)
            .any(|(a, b)| (a - b).abs() > 1e-10)
        || *p95 != reported.p95_step_ns
    {
        return Err(format!(
            "reconstructed motion or p95 ({p95} ns) disagrees with reported result at stop {} ms",
            motion.stop_ms
        )
        .into());
    }
    Ok(())
}

fn audit(dir: &Path) -> Result<serde_json::Value> {
    let report: Report = serde_json::from_slice(&fs::read(dir.join("result.json"))?)?;
    let time: Timings = serde_json::from_slice(&fs::read(dir.join("timings.json"))?)?;
    let nominal = read_trace(&dir.join("trace.jsonl"))?;
    let fine = read_trace(&dir.join("fine-trace.jsonl"))?;
    matched_commands(&nominal, &fine)?;
    let coarse_motion = measure(&nominal)?;
    let fine_motion = measure(&fine)?;
    let end = coarse_motion.stop_ms.max(fine_motion.stop_ms);
    verify_run(
        &coarse_motion,
        &report.primary,
        &time.primary_ns,
        end,
        nominal.len(),
    )?;
    verify_run(&fine_motion, &report.fine, &time.fine_ns, end, fine.len())?;
    if coarse_motion.brake_ms != report.brake_ms || coarse_motion.turn_ms != report.turn_ms {
        return Err("reported brake does not match the command journal".into());
    }
    let gap = &report.difference;
    let heading_error = angle(coarse_motion.final_heading_rad - fine_motion.final_heading_rad);
    if (gap.heading_rad - heading_error).abs() > 1e-10
        || (gap.braking_path_m
            - (coarse_motion.braking_distance_m - fine_motion.braking_distance_m))
            .abs()
            > 1e-10
        || (0..2).any(|i| {
            (gap.loaded_slip_m[i] - (coarse_motion.loaded_slip_m[i] - fine_motion.loaded_slip_m[i]))
                .abs()
                > 1e-10
        })
    {
        return Err("signed primary-to-fine errors disagree with the two traces".into());
    }
    // Reconstruct the first sustained slide from the outgoing command's own sample.
    let slip_brake = nominal[report.turn_ms..]
        .windows(20)
        .find(|window| {
            window.iter().all(|sample| {
                sample
                    .wheels
                    .iter()
                    .any(|w| w.slip_m_s > 0.22 && w.normal_ns > 0.0001)
            })
        })
        .map(|window| window[19].ms)
        .filter(|ms| *ms <= 3500);
    let (expected_ms, expected_reason) =
        slip_brake.map_or((3500, "timed-stop"), |ms| (ms, "loaded-slip"));
    if (report.brake_ms, report.trigger.as_str()) != (expected_ms, expected_reason) {
        return Err("braking disagrees with the measured slip history".into());
    }
    for sample in &nominal {
        let expected = match sample.ms {
            0..500 => [0., 0.],
            500..1700 => [0.5, 0.],
            ms if ms < expected_ms => [0.35, 0.80],
            _ => [0., 0.],
        };
        if sample.command != expected {
            return Err(format!("unexpected command at {} ms", sample.ms).into());
        }
    }
    match report.surface.as_str() {
        "dry" if slip_brake.is_some() => {
            return Err("uniform dry falsely triggered slip braking".into());
        }
        "dry" => {}
        "dry-to-ice" => {
            let exits = coarse_motion.first_exit_ms;
            let entered = exits
                .into_iter()
                .flatten()
                .min()
                .ok_or("neither wheel reached ice")?;
            if slip_brake.is_some_and(|brake| brake < entered) {
                return Err(
                    "mixed-surface brake triggered before any wheel carried load on ice".into(),
                );
            }
            if [1.07, 1.15, 1.28].contains(&report.seam_x_m)
                && (entered <= coarse_motion.turn_ms || slip_brake.is_none())
            {
                return Err("release route must cross during the turn and brake on slip".into());
            }
            if report.seam_x_m == 1.07
                && exits.iter().any(|ms| ms.is_none_or(|ms| ms >= expected_ms))
            {
                return Err(
                    "both wheels must reach ice before braking on the default route".into(),
                );
            }
        }
        _ => return Err("unrecognized surface".into()),
    }
    Ok(serde_json::json!({
        "trial": dir.file_name().unwrap_or_default().to_string_lossy(),
        "observations_per_run":nominal.len(),
        "trigger":report.trigger,
        "nominal":coarse_motion,
        "fine":fine_motion,
        "absolute_final_heading_difference_rad":angle(coarse_motion.final_heading_rad - fine_motion.final_heading_rad).abs()
    }))
}

fn main() -> Result<()> {
    let trials = std::env::args_os()
        .skip(1)
        .map(|dir| audit(Path::new(&dir)))
        .collect::<Result<Vec<_>>>()?;
    if trials.is_empty() {
        return Err("usage: turn_stop_trace TRIAL [TRIAL ...]".into());
    }
    println!("{}", serde_json::to_string_pretty(&trials)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn course() -> Vec<Tick> {
        (0..216)
            .map(|ms| {
                let wheels = std::array::from_fn(|wheel| Wheel {
                    normal_ns: if ms == 0 { 0. } else { 0.02 },
                    slip_m_s: if (2..=12).contains(&ms) { 0.2 } else { 0. },
                    exit_load_ns: if ms >= 3 + wheel { 0.015 } else { 0. },
                });
                Tick {
                    ms,
                    axle_m: [0.0003 * ms.min(10) as f64, 0.0004 * ms.min(10) as f64],
                    yaw_rad: angle(PI - 0.00015 + 0.0001 * ms.min(12) as f64),
                    speed_m_s: if ms <= 10 { 0.5 } else { 0. },
                    wheels,
                    command: if (1..4).contains(&ms) {
                        [0.5, 0.1]
                    } else {
                        [0.; 2]
                    },
                }
            })
            .collect()
    }

    #[test]
    fn turning_through_pi_and_pivoting_after_translation_stops() -> Result<()> {
        let trace = course();
        let m = measure(&trace)?;
        assert_eq!((m.turn_ms, m.brake_ms, m.stop_ms), (1, 4, 13));
        assert_eq!(m.first_exit_ms, [Some(3), Some(4)]);
        assert!((m.turn_rad - 0.0011).abs() < 1e-12);
        assert!((m.braking_distance_m - 0.003).abs() < 1e-14);
        assert!(m.loaded_slip_m.iter().all(|d| (d - 0.0022).abs() < 1e-14));
        Ok(())
    }

    #[test]
    fn rejects_interrupted_brake_missing_dwell_and_unsupported_slip() {
        let mut trace = course();
        trace[5].command = [0.1, 0.];
        assert!(measure(&trace).is_err());
        assert!(matched_commands(&course(), &trace).is_err());
        let mut trace = course();
        trace[215].speed_m_s = 0.5;
        assert!(measure(&trace).is_err());
        assert!(measure(&course()[..212]).is_err());
        for (normal, slip, exit) in [
            (-1., 0., 0.),
            (0.1, -1., 0.),
            (0., 1., 0.),
            (0.1, 0., 0.2),
            (0.1, 0., -1.),
        ] {
            let mut trace = course();
            trace[10].wheels[1] = Wheel {
                normal_ns: normal,
                slip_m_s: slip,
                exit_load_ns: exit,
            };
            assert!(measure(&trace).is_err());
        }
    }

    #[test]
    fn p95_uses_common_braking_window_and_accepts_one_cost_per_ms() -> Result<()> {
        let trace = course();
        let m = measure(&trace)?;
        let mut times: Vec<u64> = (1..trace.len() as u64).collect();
        let mut r = ReportedRun {
            stop_ms: m.stop_ms,
            braking_path_m: m.braking_distance_m,
            heading_rad: m.final_heading_rad,
            loaded_slip_m: m.loaded_slip_m,
            first_exit_load_ms: m.first_exit_ms,
            p95_step_ns: 23,
        };
        // Raw timing values 5..=24 -> nearest rank 19 -> 23.
        verify_run(&m, &r, &times, 24, trace.len())?;
        times.reverse();
        assert!(verify_run(&m, &r, &times, 24, trace.len()).is_err());
        times.reverse();
        r.braking_path_m += 0.01;
        assert!(verify_run(&m, &r, &times, 24, trace.len()).is_err());
        assert!(verify_run(&m, &r, &times[1..], 24, trace.len()).is_err());
        Ok(())
    }
}
