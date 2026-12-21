// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Compare measured touchdown positions and impulses on complete terrain cohorts.
use clap::{Parser, ValueEnum};
use serde::Serialize;
use serde_json::{Value, json};
use std::{error::Error, path::PathBuf, process::ExitCode};

#[path = "verify_footholds/observations.rs"]
mod observations;
use observations::{Lane, Run, STEPS};
#[path = "verify_footholds/soft.rs"]
mod soft;
type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy, ValueEnum, Serialize)]
#[serde(rename_all = "lowercase")]
enum Cohort {
    Holdout,
    Previous,
    Development,
}
impl Cohort {
    fn seeds(self) -> &'static [u64] {
        match self {
            Self::Holdout => &[529, 1601, 4093],
            Self::Previous => &[127, 701, 2027],
            Self::Development => &[73],
        }
    }
}
#[derive(Parser)]
#[command(about = "Compare paired walks for touchdown tracking, load transfer and recontact")]
struct Args {
    /// Output directory from the corresponding paired terrain_walk experiment.
    root: PathBuf,
    #[arg(long, value_enum, default_value = "holdout")]
    cohort: Cohort,
    /// Compare touchdown-tracked and soft-touchdown walks using full-rate native loads.
    #[arg(long)]
    soft_touchdown: bool,
    /// Compare soft touchdowns with and without load-driven weight transfer.
    #[arg(long, conflicts_with = "soft_touchdown")]
    planted_transfer: bool,
    /// Compare planted and cushioned walks after first contact and reloading.
    #[arg(long, conflicts_with_all = ["planted_transfer", "soft_touchdown"])]
    cushion_recontact: bool,
    /// Verify nine steps by default, or add up to four placements for a twelve-step course.
    #[arg(long, value_name = "EXTRA_STEPS", num_args = 0..=1, require_equals = true, default_missing_value = "1",
        value_parser = clap::value_parser!(u8).range(1..=4), requires_all = ["unseen_seed", "cushion_recontact"])]
    follow_through: Option<u8>,
    /// Compare against the cushioned recordings from a previous build on the same courses.
    #[arg(long, value_name = "ROOT", requires = "cushion_recontact")]
    previous_cushion: Option<PathBuf>,
    /// Score the specified landing on each selected course against the previous cushion.
    /// Require a lower 20 ms peak, no harder 1 ms impact, no extra landing-foot slide,
    /// and sustained support. The report also retains the original cohort score.
    #[arg(long, requires_all = ["previous_cushion", "unseen_seed"], value_parser = clap::value_parser!(u8).range(1..=12))]
    return_load_step: Option<u8>,
    /// Require earlier sustained weight on this step, measured from touchdown. On every
    /// step require sustained support by the previous onset, no higher 1 or 20 ms
    /// peak and no added landing-foot slide.
    #[arg(long, conflicts_with = "return_load_step", requires_all = ["previous_cushion", "unseen_seed"], value_parser = clap::value_parser!(u8).range(1..=12))]
    earlier_support_step: Option<u8>,
    /// Require identical pre-impact state and clock on this landing, including in preservation-only comparisons.
    #[arg(long, requires_all = ["follow_through", "both_feet"], value_parser = clap::value_parser!(u8).range(1..=12))]
    match_incoming_step: Option<u8>,
    /// On all landings preserve the independent 1 and 20 ms impulse peaks and loaded
    /// slide of each foot, the simultaneous bilateral peaks, and the landing foot's support onset.
    /// Across the full walk, also preserve each foot's total loaded slide and the
    /// individual and combined 1 and 20 ms peak impulses. With
    /// --earlier-support-step, require that one landing to take weight sooner.
    #[arg(long, requires_all = ["previous_cushion", "unseen_seed"], conflicts_with = "return_load_step")]
    both_feet: bool,
    /// Score a historical candidate using the motor channels and law its recorder supports.
    #[arg(long, requires = "both_feet")]
    archived_candidate: bool,
    /// Select an explicit set of generated recontact courses, once per seed.
    #[arg(
        long,
        value_name = "U64",
        requires = "cushion_recontact",
        conflicts_with = "cohort"
    )]
    unseen_seed: Vec<u64>,
    /// Require measured step timings for every run.
    #[arg(long)]
    require_timing: bool,
}

#[derive(Serialize)]
struct ErrorStats {
    mean_absolute_m: f64,
    rms_m: f64,
    p95_absolute_m: f64,
    worst_absolute_m: f64,
}
fn errors(values: &[f64]) -> ErrorStats {
    let mut absolute: Vec<_> = values.iter().map(|x| x.abs()).collect();
    absolute.sort_by(f64::total_cmp);
    let n = values.len();
    ErrorStats {
        mean_absolute_m: absolute.iter().map(|x| x / n as f64).sum(),
        rms_m: absolute
            .iter()
            .fold(0.0_f64, |acc, x| acc.hypot(x / (n as f64).sqrt())),
        p95_absolute_m: absolute[(95 * n).div_ceil(100) - 1],
        worst_absolute_m: absolute[n - 1],
    }
}
fn accuracy(a: &[f64], b: &[f64]) -> Value {
    let sensed = errors(a);
    let tracked = errors(b);
    json!({
        "placements": a.len(),
        "lower_absolute_error_count": a.iter().zip(b).filter(|(x,y)| y.abs() < x.abs()).count(),
        "mean_absolute_change_m": tracked.mean_absolute_m - sensed.mean_absolute_m,
        "worst_absolute_change_m": tracked.worst_absolute_m - sensed.worst_absolute_m,
        "mean_absolute_improved": tracked.mean_absolute_m < sensed.mean_absolute_m,
        "sensed": sensed, "tracked": tracked
    })
}
fn run(args: Args) -> (bool, Value) {
    if args.soft_touchdown || args.planted_transfer || args.cushion_recontact {
        return soft::verify(args);
    }
    let mut courses = Vec::new();
    let mut all_sensed = Vec::new();
    let mut all_tracked = Vec::new();
    let mut cost_changes = Vec::new();
    let mut improved_courses = 0;
    for &seed in args.cohort.seeds() {
        let root = args.root.join(format!("seed-{seed}"));
        let sensed = Run::read(&root.join("sensed"), seed, Lane::Sensed);
        let tracked = Run::read(&root.join("tracked"), seed, Lane::Tracked);
        let mut course = json!({
            "seed":seed, "qualified":false, "expected_placements":STEPS,
            "sensed": Run::status(&sensed), "tracked": Run::status(&tracked)
        });
        if let (Ok(a), Ok(b)) = (sensed, tracked) {
            match a.pair(&b, args.require_timing) {
                Err(err) => course["failure"] = json!(err.to_string()),
                Ok(()) => {
                    let a_errors = a.tracking_errors();
                    let b_errors = b.tracking_errors();
                    let rows: Vec<_> = a.report.steps.iter().zip(&b.report.steps).enumerate().map(|(i,(x,y))| {
                        json!({
                            "step":i+1, "foot":x.swing_foot,
                            "sensed_target_m":x.landing.decision.chosen_x_m,
                            "tracked_target_m":y.landing.decision.chosen_x_m,
                            "tracked_feedback_ticks":y.tracking_ticks, "tracked_peak_correction_m":y.peak_tracking_correction_m,
                            "sensed_incoming_foot_com_velocity_m_s":x.incoming_foot_com_velocity_m_s,
                            "tracked_incoming_foot_com_velocity_m_s":y.incoming_foot_com_velocity_m_s,
                            "sensed_impact_impulse_ns":x.impact_impulse_ns, "tracked_impact_impulse_ns":y.impact_impulse_ns,
                            "sensed_impulse_20ms_ns":x.impulse_20ms_ns, "tracked_impulse_20ms_ns":y.impulse_20ms_ns,
                            "sensed_touchdown_m":x.landing.touchdown_x_m,
                            "tracked_touchdown_m":y.landing.touchdown_x_m,
                            "sensed_error_m":a_errors[i], "tracked_error_m":b_errors[i],
                            "sensed_liftoff_ms":x.liftoff_ms, "tracked_liftoff_ms":y.liftoff_ms,
                            "sensed_impact_ms":x.first_impact_ms, "tracked_impact_ms":y.first_impact_ms
                        })
                    }).collect();
                    let delta = a
                        .timing
                        .as_ref()
                        .zip(b.timing.as_ref())
                        .map(|(x, y)| i128::from(y.p95_ns) - i128::from(x.p95_ns));
                    cost_changes.extend(delta);
                    course["p95_tick_change_ns"] = json!(delta);
                    let comparison = accuracy(&a_errors, &b_errors);
                    improved_courses += usize::from(comparison["mean_absolute_improved"] == true);
                    course["accuracy"] = comparison;
                    course["placements"] = json!(rows);
                    course["qualified"] = json!(true);
                    all_sensed.extend(a_errors);
                    all_tracked.extend(b_errors);
                }
            }
        }
        courses.push(course);
    }
    let expected = args.cohort.seeds().len() * STEPS;
    let qualified = all_sensed.len() == expected;
    let report = json!({
        "cohort":args.cohort, "qualified":qualified,
        "expected_paired_placements":expected, "qualified_paired_placements":all_sensed.len(),
        "courses":courses, "improved_course_count":qualified.then_some(improved_courses),
        "accuracy":qualified.then(|| accuracy(&all_sensed, &all_tracked)),
        "mean_of_paired_p95_tick_changes_ns":(qualified && cost_changes.len()==courses.len())
            .then(|| cost_changes.iter().map(|&ns| ns as f64).sum::<f64>() / courses.len() as f64)
    });
    (qualified, report)
}
fn main() -> Result<ExitCode> {
    let (qualified, report) = run(Args::parse());
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(if qualified {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    })
}

#[cfg(test)]
#[path = "verify_footholds/tests.rs"]
mod tests;
