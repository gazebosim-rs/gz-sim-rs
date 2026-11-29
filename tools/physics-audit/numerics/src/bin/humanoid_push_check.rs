// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare a pushed humanoid with its zero-push control and continuous reference.
#[path = "humanoid_push_check/suite.rs"]
mod suite;
use glam::DVec3;
use serde_json::{Value, json};
use std::{
    error::Error,
    fs::File,
    io::{BufRead, BufReader, Lines},
    path::Path,
};
type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn ticks(report: &Value, key: &str) -> Result<u64> {
    report[key]
        .as_u64()
        .ok_or_else(|| format!("missing {key}").into())
}
fn number(frame: &Value, key: &str) -> Result<f64> {
    frame[key]
        .as_f64()
        .ok_or_else(|| format!("missing {key}").into())
}
fn vector<const N: usize>(value: &Value) -> Result<[f64; N]> {
    let components = value.as_array().ok_or("expected vector")?;
    if components.len() != N {
        return Err("unexpected vector length".into());
    }
    let mut out = [0.; N];
    for (v, c) in out.iter_mut().zip(components) {
        *v = c.as_f64().ok_or("missing vector component")?;
    }
    Ok(out)
}
struct Trace<R: BufRead> {
    report: Value,
    lines: Lines<R>,
}
impl Trace<BufReader<File>> {
    fn open(folder: &Path) -> Result<Self> {
        Ok(Self {
            report: serde_json::from_reader(File::open(folder.join("result.json"))?)?,
            lines: BufReader::new(File::open(folder.join("trace.jsonl"))?).lines(),
        })
    }
}
impl<R: BufRead> Trace<R> {
    fn next(&mut self, expected: u64) -> Result<(String, Value)> {
        let line = self.lines.next().ok_or("truncated physical trace")??;
        let value: Value = serde_json::from_str(&line)?;
        if ticks(&value, "tick")? != expected {
            return Err("trace clocks disagree".into());
        }
        Ok((line, value))
    }
}

#[derive(Default)]
struct Landing {
    unloaded_at_push: bool,
    right_landing: Option<(u64, f64)>,
    right_landing_10ms_impulse: f64,
    right_landing_window_ticks: u8,
    bilateral_ticks: u64,
    bilateral_start: Option<u64>,
}
impl Landing {
    fn observe(&mut self, tick: u64, begin: u64, end: u64, loads: [f64; 2]) {
        // Each number is the vertical impulse of a 1 ms public step. 1 mN·s = 1 N.
        if tick == begin {
            self.unloaded_at_push = loads[1] <= 0.001;
        }
        if tick > begin && self.unloaded_at_push && loads[1] > 0.001 && self.right_landing.is_none()
        {
            self.right_landing = Some((tick, loads[1]));
        }
        if let Some((landed, _)) = self.right_landing
            && tick.saturating_sub(landed) < 10
        {
            self.right_landing_10ms_impulse += loads[1];
            self.right_landing_window_ticks += 1;
        }
        if tick > end {
            if loads.iter().all(|j| *j > 0.001) {
                self.bilateral_ticks += 1;
                if self.bilateral_ticks == 50 {
                    self.bilateral_start.get_or_insert(tick - 49);
                }
            } else {
                self.bilateral_ticks = 0;
            }
        }
    }
    fn json(&self) -> Value {
        json!({"right_unloaded_at_push":self.unloaded_at_push,"first_right_landing_tick_and_impulse_ns":self.right_landing,
            "first_right_landing_10ms_impulse_ns":(self.right_landing_window_ticks == 10).then_some(self.right_landing_10ms_impulse),
            "first_50ms_bilateral_start_tick_after_force":self.bilateral_start})
    }
}

fn loads(frame: &Value) -> Result<[f64; 2]> {
    let a = vector::<2>(&frame["floor_impulse_ns"])?;
    let b = vector::<2>(&frame["sill_impulse_ns"])?;
    Ok([a[0] + b[0], a[1] + b[1]])
}

fn evaluate<R: BufRead>(
    mut zero: Trace<R>,
    mut trial: Trace<R>,
    mut control: Trace<R>,
    mut quiet_control: Trace<R>,
) -> Result<Value> {
    let sample = &trial.report;
    let begin = ticks(sample, "push_at")?;
    let duration = ticks(sample, "push_ticks")?;
    let end = begin.checked_add(duration).ok_or("force clock overflow")?;
    let last = ticks(sample, "dynamic_solves")?;
    let push = number(sample, "push_n")?;
    if last < 500
        || last <= end
        || duration == 0
        || ticks(sample, "reference_substeps")? != 1
        || ticks(&zero.report, "reference_substeps")? != 1
        || !matches!(ticks(&control.report, "reference_substeps")?, 1 | 2 | 4)
        || sample["continuous"] != false
        || control.report["continuous"] != true
        || quiet_control.report["continuous"] != true
        || number(&quiet_control.report, "push_n")? != 0.
        || ticks(&quiet_control.report, "reference_substeps")?
            != ticks(&control.report, "reference_substeps")?
        || zero.report["continuous"] != false
        || number(&zero.report, "push_n")? != 0.
        || number(&control.report, "push_n")? != push
    {
        return Err("incompatible candidate, continuous or zero-push lane".into());
    }
    for other in [&zero.report, &control.report, &quiet_control.report] {
        for key in [
            "height_mm",
            "push_at",
            "push_ticks",
            "steps",
            "dynamic_solves",
        ] {
            if ticks(sample, key)? != ticks(other, key)? {
                return Err(format!("scenario differs at {key}").into());
            }
        }
    }
    let exact = ticks(&control.report, "reference_substeps")? == 1;
    let mut max_com = 0_f64;
    let mut incoming_com = 0.;
    let mut incoming_velocity = 0.;
    let mut early_max_com = 0_f64;
    let mut terminal_load = [0.; 2];
    let mut force_end_com = 0.;
    let mut force_end_velocity = 0.;
    let mut max_joint_error = 0_f64;
    let mut rms = [0_f64; 2];
    let mut peak = [0_f64; 2];
    let mut slip = [[0_f64; 2]; 2];
    let mut first_changed = None;
    let mut landing: [Landing; 2] = Default::default();
    for t in 0..=last {
        let (z, zv) = zero.next(t)?;
        let (a, av) = trial.next(t)?;
        let (b, bv) = control.next(t)?;
        let (quiet, _) = quiet_control.next(t)?;
        if ((t <= begin || push == 0.) && quiet != b)
            || (t == begin + 1 && push != 0. && quiet == b)
        {
            return Err(format!("continuous force onset differs at {t}").into());
        }
        if exact && a != b {
            return Err(format!("ordinary/continuous trace differs at {t}").into());
        }
        if a != z && first_changed.is_none() {
            first_changed = Some(t);
        }
        if (t <= begin || push == 0.) && a != z {
            return Err(format!("unmatched incoming state at {t}").into());
        }
        let ca = DVec3::from_array(vector(&av["com_m"])?);
        let cb = DVec3::from_array(vector(&bv["com_m"])?);
        let distance = ca.distance(cb);
        max_com = max_com.max(distance);
        if t == begin {
            incoming_com = distance;
            incoming_velocity = DVec3::from_array(vector(&av["velocity_m_s"])?)
                .distance(DVec3::from_array(vector(&bv["velocity_m_s"])?));
        }
        if t > begin && t <= begin.saturating_add(500) {
            early_max_com = early_max_com.max(distance);
        }

        if t == end {
            force_end_com = ca.distance(DVec3::from_array(vector(&zv["com_m"])?));
            force_end_velocity = DVec3::from_array(vector(&av["velocity_m_s"])?)
                .distance(DVec3::from_array(vector(&zv["velocity_m_s"])?));
        }
        let loads_a = loads(&av)?;
        let loads_b = loads(&bv)?;
        if t > last - 500 {
            for (i, (loads, f)) in [(loads_a, &av), (loads_b, &bv)].iter().enumerate() {
                terminal_load[i] +=
                    loads.iter().sum::<f64>() + number(f, "other_support_impulse_ns")?;
            }
        }
        landing[0].observe(t, begin, end, loads_a);
        landing[1].observe(t, begin, end, loads_b);
        if t > begin {
            max_joint_error = max_joint_error.max(
                (number(&av, "max_joint_limit_excursion_rad")?
                    - number(&bv, "max_joint_limit_excursion_rad")?)
                .abs(),
            );
            for (i, d) in [loads_a[0] - loads_b[0], loads_a[1] - loads_b[1]]
                .into_iter()
                .enumerate()
            {
                rms[i] += d * d;
                peak[i] = peak[i].max(d.abs());
            }
            for (lane, frame) in [&av, &bv].iter().enumerate() {
                let speed = vector::<2>(&frame["slip_speed_m_s"])?;
                for (total, v) in slip[lane].iter_mut().zip(speed) {
                    *total += v * 0.001;
                }
            }
        }
    }
    if [&mut zero, &mut trial, &mut control, &mut quiet_control]
        .into_iter()
        .any(|t| t.lines.next().is_some())
    {
        return Err("physical trace longer than simulation".into());
    }
    if push != 0. && (first_changed != Some(begin + 1) || force_end_velocity == 0.) {
        return Err("force failed to change motion at the first loaded solve".into());
    }
    Ok(json!({
        "height_mm": trial.report["height_mm"],
        "push_n": push,
        "impulse_ns": push * duration as f64 * 0.001,
        "steps": last,
        "push_start_ms": begin,
        "first_changed_ms": first_changed,
        "reference_substeps": control.report["reference_substeps"],
        "bit_identical_continuous_required": exact,
        "force_end_com_change_from_zero_m": force_end_com,
        "force_end_com_velocity_change_from_zero_m_s": force_end_velocity,
        "incoming_com_distance_m": incoming_com,
        "incoming_com_velocity_distance_m_s": incoming_velocity,
        "first_500ms_max_com_distance_m": early_max_com,
        "terminal_mean_upward_all_link_force_n": terminal_load.map(|x| x / 0.5),
        "max_com_distance_m": max_com,
        "post_push_max_abs_joint_excursion_difference_rad": max_joint_error,
        "post_push_rms_vertical_impulse_error_ns": rms.map(|s| (s / (last - begin) as f64).sqrt()),
        "post_push_max_abs_vertical_impulse_error_ns": peak,
        "post_push_loaded_slip_paths_m": slip,
        "ordinary": landing[0].json(),
        "continuous": landing[1].json(),
        "ordinary_recovered": trial.report["recovered"],
        "continuous_recovered": control.report["recovered"],
        "ordinary_first_fall": trial.report["first_fall"],
        "continuous_first_fall": control.report["first_fall"]
    }))
}
fn main() -> Result<()> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    let result = match args.as_slice() {
        [flag, root] if flag == "--suite" => suite::collect(Path::new(root))?,
        [zero, ordinary, continuous, quiet_continuous] => evaluate(
            Trace::open(Path::new(zero))?, Trace::open(Path::new(ordinary))?,
            Trace::open(Path::new(continuous))?, Trace::open(Path::new(quiet_continuous))?,
        )?,
        _ => return Err("usage: humanoid_push_check ZERO_PUSH_DIR TRIAL_DIR CONTINUOUS_DIR ZERO_CONTINUOUS_DIR | --suite SWEEP_DIR".into()),
    };
    println!("{}", serde_json::to_string_pretty(&result)?);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn fixture(push: f64, substeps: u64, continuous: bool) -> Trace<Cursor<Vec<u8>>> {
        let report = json!({"push_at": 2, "push_ticks": 1, "steps": 4, "height_mm": 5,
            "dynamic_solves": 500, "push_n": push, "reference_substeps": substeps,
            "continuous": continuous, "recovered": true, "first_fall": null});
        let mut stream = Vec::new();
        for tick in 0..=500 {
            let velocity = if tick > 2 { push * 0.001 } else { 0. };
            let x = velocity * (tick as f64 - 2.) * 0.001;
            let frame = json!({"tick":tick, "com_m":[x,0.,0.], "velocity_m_s":[velocity,0.,0.],
                "floor_impulse_ns":[0.2,0.3], "sill_impulse_ns":[0.1,0.1],
                "slip_speed_m_s":[0.01,0.02],"other_support_impulse_ns":0.,
                "max_joint_limit_excursion_rad":0.});
            serde_json::to_writer(&mut stream, &frame).unwrap();
            stream.push(b'\n');
        }
        Trace {
            report,
            lines: Cursor::new(stream).lines(),
        }
    }

    #[test]
    fn full_pulse_audit_checks_both_controls_and_integrates_observables() {
        for cuts in [1, 2] {
            let report = evaluate(
                fixture(0., 1, false),
                fixture(-20., 1, false),
                fixture(-20., cuts, true),
                fixture(0., cuts, true),
            )
            .unwrap();
            assert_eq!(report["first_changed_ms"], 3);
            assert_eq!(report["force_end_com_velocity_change_from_zero_m_s"], 0.02);
            assert_eq!(
                report["post_push_rms_vertical_impulse_error_ns"],
                json!([0., 0.])
            );
            let weight = vector::<2>(&report["terminal_mean_upward_all_link_force_n"]).unwrap();
            assert!((weight[0] - 700.).abs() < 1e-8 && weight[0] == weight[1]);
            assert_eq!(report["bit_identical_continuous_required"], cuts == 1);
        }
    }
    #[test]
    fn invalid_inputs_and_unmatched_scenarios_fail_the_audit() {
        assert!(vector::<2>(&json!(null)).is_err());
        assert!(vector::<2>(&json!([0])).is_err());
        assert!(vector::<2>(&json!([0, false])).is_err());
        assert!(number(&json!({}), "x").is_err());
        let mut incomplete = Trace {
            report: Value::Null,
            lines: Cursor::new(b"{\"tick\":4}\n").lines(),
        };
        assert!(incomplete.next(2).is_err());
        assert!(incomplete.next(4).is_err());
        for (key, bad) in [
            ("height_mm", json!(6)),
            ("push_n", json!(2.)),
            ("continuous", json!(false)),
        ] {
            let mut control = fixture(-20., 2, true);
            control.report[key] = bad;
            assert!(
                evaluate(
                    fixture(0., 1, false),
                    fixture(-20., 1, false),
                    control,
                    fixture(0., 2, true)
                )
                .is_err()
            );
        }
        let mut false_quiet = fixture(-20., 2, true);
        false_quiet.report["push_n"] = json!(0.);
        assert!(
            evaluate(
                fixture(0., 1, false),
                fixture(-20., 1, false),
                fixture(-20., 2, true),
                false_quiet
            )
            .is_err()
        );
        let mut wrong_physics = fixture(-50., 1, true);
        wrong_physics.report["push_n"] = json!(-20.);
        assert!(
            evaluate(
                fixture(0., 1, false),
                fixture(-20., 1, false),
                wrong_physics,
                fixture(0., 1, true)
            )
            .is_err()
        );
    }
    #[test]
    fn misaligned_and_ineffective_candidate_pulses_are_rejected() {
        fn comparison(zero: Trace<Cursor<Vec<u8>>>, trial: Trace<Cursor<Vec<u8>>>) -> String {
            evaluate(zero, trial, fixture(-20., 2, true), fixture(0., 2, true))
                .unwrap_err()
                .to_string()
        }
        let mut ineffective = fixture(0., 1, false);
        ineffective.report["push_n"] = json!(-20.);
        assert!(comparison(fixture(0., 1, false), ineffective).contains("failed to change motion"));
        let mut zero = fixture(0., 1, false);
        let mut rows = zero.lines.collect::<std::io::Result<Vec<_>>>().unwrap();
        let mut first: Value = serde_json::from_str(&rows[0]).unwrap();
        first["com_m"][0] = json!(1.);
        rows[0] = first.to_string();
        zero.lines = Cursor::new(rows.join("\n").into_bytes()).lines();
        assert!(comparison(zero, fixture(-20., 1, false)).contains("unmatched incoming"));
        let mut long = fixture(0., 1, false);
        let mut rows = long.lines.collect::<std::io::Result<Vec<_>>>().unwrap();
        rows.push("{}".into());
        long.lines = Cursor::new(rows.join("\n").into_bytes()).lines();
        assert!(comparison(long, fixture(-20., 1, false)).contains("longer than simulation"));
    }

    #[test]
    fn landing_and_bilateral_dwell_must_follow_a_real_release() {
        let mut air = Landing::default();
        air.observe(20, 20, 22, [0.6, 0.]);
        air.observe(21, 20, 22, [0.6, 0.001]);
        air.observe(22, 20, 22, [0.6, 0.05]);
        for t in 23..60 {
            air.observe(t, 20, 22, [0.2, 0.2]);
        }
        air.observe(60, 20, 22, [0.0, 0.2]);
        for t in 61..111 {
            air.observe(t, 20, 22, [0.2, 0.2]);
        }
        assert_eq!(air.right_landing, Some((22, 0.05)));
        assert_eq!(air.bilateral_start, Some(61));
        assert!((air.right_landing_10ms_impulse - 1.85).abs() < 1e-12);
        let mut grounded = Landing::default();
        grounded.observe(20, 20, 22, [0.3, 0.4]);
        grounded.observe(21, 20, 22, [0.3, 0.4]);
        assert_eq!(grounded.right_landing, None);
    }
}
