// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Qualify complete paired cohorts independently of the terrain recorder.
use super::{Args, Cohort, Lane, Result, Run, STEPS, Value, errors, json};
use std::path::Path;
#[path = "soft/continuity.rs"]
mod continuity;
#[path = "soft/footprint.rs"]
mod footprint;
#[path = "soft/loads.rs"]
mod loads;
#[path = "soft/planted.rs"]
mod planted;
#[path = "soft/recontact.rs"]
mod recontact;
#[path = "soft/slide_history.rs"]
mod slide_history;
#[path = "soft/transfer.rs"]
mod transfer;
#[path = "soft/walking.rs"]
mod walking;
use loads::Landing;

struct WholeWalk {
    slide: slide_history::SlideHistory,
    peaks: recontact::WalkPeaks,
}

struct Trial {
    run: Run,
    landings: Vec<Landing>,
    whole_walk: Option<WholeWalk>,
}
impl Trial {
    fn read(
        dir: &Path,
        seed: u64,
        lane: Lane,
        new_lane: Lane,
        require_rebound: bool,
        capture_walk: bool,
        steps: usize,
    ) -> Result<Self> {
        let run = Run::read_comparison(dir, seed, lane, new_lane == Lane::Cushioned, steps)?;
        let (landings, whole_walk) =
            loads::read(dir, &run, new_lane, require_rebound, capture_walk)?;
        Ok(Self {
            run,
            landings,
            whole_walk,
        })
    }
    fn status(result: &Result<Self>) -> Value {
        match result {
            Ok(trial) => trial.run.status_ok(),
            Err(e) => json!({"valid":false,"failure":e.to_string()}),
        }
    }
}

fn summarize(landings: &[Landing]) -> Value {
    let mean = |metric: &dyn Fn(&Landing) -> f64| {
        landings.iter().map(metric).sum::<f64>() / landings.len() as f64
    };
    let biggest =
        |metric: &dyn Fn(&Landing) -> f64| landings.iter().map(metric).fold(0.0, f64::max);
    let placement_errors = landings
        .iter()
        .map(|l| l.signed_error_m)
        .collect::<Vec<_>>();
    let d = [0, 1, 2];
    json!({
        "placements": landings.len(), "placement_error":errors(&placement_errors),
        "mean_landing_1_20_100ms_ns":d.map(|i| mean(&|l| l.landing_1_20_100ms_ns[i])),
        "worst_landing_1_20_100ms_ns":d.map(|i| biggest(&|l| l.landing_1_20_100ms_ns[i])),
        "mean_other_foot_1_20_100ms_ns":d.map(|i| mean(&|l| l.other_1_20_100ms_ns[i])),
        "mean_both_feet_1_20_100ms_ns":d.map(|i| mean(&|l| l.both_feet_1_20_100ms_ns[i])),
        "mean_peak_1ms_within_100ms_ns":mean(&|l| l.peak_1ms_within_100ms_ns),
        "worst_peak_1ms_within_100ms_ns":biggest(&|l| l.peak_1ms_within_100ms_ns),
        "mean_peak_20ms_within_100ms_ns":mean(&|l| l.peak_20ms_within_100ms_ns),
        "worst_peak_20ms_within_100ms_ns":biggest(&|l| l.peak_20ms_within_100ms_ns),
        "largest_absolute_100ms_vertical_momentum_residual_ns":biggest(&|l| l.vertical_momentum_residual_100ms_ns.abs()),
        "both_unloaded_ms_within_100ms":landings.iter().map(|l| l.both_unloaded_ms_within_100ms).sum::<usize>(),
        "transfer":{
            "unresolved_at_400ms":landings.iter().filter(|l|l.transfer.sustained_start_offset_ms.is_none()).count(),
            "max_resolved_sustained_start_offset_ms":landings.iter().filter_map(|l|l.transfer.sustained_start_offset_ms).max(),
            "minimum_initial_contact_dwell_ms":landings.iter().map(|l|l.transfer.initial_contact_dwell_ms).min(),
            "total_reloads":landings.iter().map(|l|l.transfer.reload_count).sum::<usize>(),
            "max_reloads_one_placement":landings.iter().map(|l|l.transfer.reload_count).max(),
            "longest_unloaded_gap_ms":landings.iter().map(|l|l.transfer.longest_unloaded_gap_ms).max(),
            "worst_reload_1ms_ns":landings.iter().filter_map(|l|l.transfer.worst_reload_1ms_ns).max_by(f64::total_cmp),
            "worst_reload_20ms_ns":landings.iter().filter_map(|l|l.transfer.worst_reload_20ms_ns).max_by(f64::total_cmp),
            "worst_1ms_within_400ms_ns":biggest(&|l|l.transfer.peak_1ms_within_400ms_ns),
            "worst_20ms_within_400ms_ns":biggest(&|l|l.transfer.peak_20ms_within_400ms_ns)
        }
    })
}
fn compare(base: &[Landing], soft: &[Landing]) -> (bool, Value) {
    let n = base.len() as f64;
    let avg = |s: &[Landing], f: &dyn Fn(&Landing) -> f64| s.iter().map(f).sum::<f64>() / n;
    let delta = [0, 1, 2].map(|i| {
        avg(soft, &|l| l.landing_1_20_100ms_ns[i]) - avg(base, &|l| l.landing_1_20_100ms_ns[i])
    });
    let lower = [0, 1, 2].map(|i| {
        base.iter()
            .zip(soft)
            .filter(|(a, b)| b.landing_1_20_100ms_ns[i] < a.landing_1_20_100ms_ns[i])
            .count()
    });
    let base_error = avg(base, &|l| l.signed_error_m.abs());
    let new_error = avg(soft, &|l| l.signed_error_m.abs());
    let accuracy_pass = new_error < 0.001 && new_error <= base_error + 0.0001;
    let pass = delta[0] < 0. && delta[1] < 0. && accuracy_pass;
    (
        pass,
        json!({"tracked":summarize(base),"softened":summarize(soft),
        "mean_landing_impulse_change_1_20_100ms_ns":delta,
        "lower_landing_impulse_count_1_20_100ms":lower,
         "mean_absolute_placement_error_change_m":new_error-base_error,
        "higher_reload_count_placements":base.iter().zip(soft).filter(|(a,b)|b.transfer.reload_count>a.transfer.reload_count).count(),
        "shorter_initial_contact_dwell_count":base.iter().zip(soft).filter(|(a,b)|b.transfer.initial_contact_dwell_ms<a.transfer.initial_contact_dwell_ms).count(),
        "placement_criterion_met":accuracy_pass,"mean_1ms_and_20ms_lower":delta[0]<0. && delta[1]<0.}),
    )
}

pub(super) fn verify(args: Args) -> (bool, Value) {
    let (baseline, base_lane, candidate, new_lane) = if args.cushion_recontact {
        ("planted", Lane::Planted, "cushioned", Lane::Cushioned)
    } else if args.planted_transfer {
        ("softened", Lane::Softened, "planted", Lane::Planted)
    } else {
        ("tracked", Lane::Tracked, "softened", Lane::Softened)
    };
    let seeds: &[u64] = match (new_lane, args.cohort) {
        (_, Cohort::Development) => &[73],
        (Lane::Cushioned, Cohort::Holdout) => &[1559, 3167, 6863],
        (Lane::Cushioned, Cohort::Previous) | (Lane::Planted, Cohort::Holdout) => {
            &[1373, 3259, 8087]
        }
        (Lane::Planted, Cohort::Previous) | (_, Cohort::Holdout) => &[907, 2081, 5927],
        (_, Cohort::Previous) => &[529, 1601, 4093],
    };
    let seeds = if args.unseen_seed.is_empty() {
        seeds
    } else {
        for (index, seed) in args.unseen_seed.iter().enumerate() {
            if args.unseen_seed[..index].contains(seed) {
                return (
                    false,
                    json!({"qualified":false,"failure":"duplicate course seed"}),
                );
            }
        }
        &args.unseen_seed
    };
    let steps = STEPS + usize::from(args.follow_through.unwrap_or(0));
    if args
        .return_load_step
        .or(args.earlier_support_step)
        .into_iter()
        .chain(args.match_incoming_step)
        .any(|s| usize::from(s) > steps)
    {
        return (
            false,
            json!({"qualified":false,"failure":"selected landing exceeds the planned step count"}),
        );
    }
    let compare = match new_lane {
        Lane::Cushioned => recontact::compare,
        Lane::Planted => planted::compare,
        _ => compare,
    };
    let mut courses = Vec::new();
    let mut before = Vec::new();
    let mut after = Vec::new();
    let mut cost = Vec::new();
    let mut previous_landings = Vec::new();
    let mut return_steps_passed = 0;
    for &seed in seeds {
        let dir = args.root.join(format!("seed-{seed}"));
        let a = Trial::read(
            &dir.join(baseline),
            seed,
            base_lane,
            new_lane,
            false,
            false,
            steps,
        );
        let b = Trial::read(
            &dir.join(candidate),
            seed,
            new_lane,
            new_lane,
            args.both_feet && !args.archived_candidate,
            args.both_feet,
            steps,
        );
        let mut course = json!({"seed":seed,"pair_valid":false,(baseline):Trial::status(&a),(candidate):Trial::status(&b)});
        if let (Ok(a), Ok(b)) = (a, b) {
            match a.run.pair(&b.run, args.require_timing) {
                Ok(()) => {
                    if let Some(root) = &args.previous_cushion {
                        let dir = root.join(format!("seed-{seed}")).join(candidate);
                        // The planted run provides a common SDF, initial state,
                        // target sequence and timing contract for both revisions.
                        let old = Trial::read(
                            &dir,
                            seed,
                            new_lane,
                            new_lane,
                            false,
                            args.both_feet,
                            steps,
                        )
                        .and_then(|old| {
                            a.run.pair(&old.run, args.require_timing)?;
                            Ok(old)
                        });
                        course["previous_cushion"] = Trial::status(&old);
                        let Ok(old) = old else {
                            courses.push(course);
                            continue;
                        };
                        course["revision"] = recontact::compare_peaks(&old.landings, &b.landings).1;
                        if let (Some(x), Some(y)) = (&old.run.timing, &b.run.timing) {
                            course["cushion_revision_p95_change_ns"] =
                                json!(i128::from(y.p95_ns) - i128::from(x.p95_ns));
                        }
                        if let Some(step) = args.return_load_step {
                            let i = usize::from(step - 1);
                            let (passed, evidence) = recontact::compare_return_step(
                                &old.landings[i],
                                &b.landings[i],
                                step,
                            );
                            course["return_load_step"] = evidence;
                            return_steps_passed += usize::from(passed);
                        }
                        if args.earlier_support_step.is_some() || args.both_feet {
                            let (mut passed, mut evidence) = recontact::compare_support_steps(
                                &old.landings,
                                &b.landings,
                                args.earlier_support_step,
                                args.both_feet,
                            );
                            if args.follow_through.is_some()
                                && let Some(step) =
                                    args.match_incoming_step.or(args.earlier_support_step)
                            {
                                let index = usize::from(step - 1);
                                let before = old.run.incoming_state(index);
                                let after = b.run.incoming_state(index);
                                let matched = before.is_some() && before == after;
                                passed &= matched;
                                evidence["selected_preimpact_state"] = json!({
                                    "step":step,"matched":matched,
                                    "previous_tick_and_sha256":before,
                                    "current_tick_and_sha256":after,
                                });
                            }
                            if args.both_feet {
                                let current =
                                    b.whole_walk.as_ref().expect("requested current full walk");
                                let previous = old
                                    .whole_walk
                                    .as_ref()
                                    .expect("requested previous full walk");
                                let slip = current.slide.compare(&previous.slide);
                                let impact_preserved = current.peaks.preserved(&previous.peaks);
                                passed &= slip.preserved && impact_preserved;
                                evidence["whole_course_peak_impulses"] = json!({
                                    "previous": previous.peaks,
                                    "current": current.peaks,
                                    "preserved": impact_preserved,
                                });
                                evidence["whole_course_loaded_slip"] = json!(slip);
                            }
                            evidence["passed"] = json!(passed);
                            course["earlier_support"] = evidence;
                            return_steps_passed += usize::from(passed);
                        }
                        previous_landings.extend(old.landings);
                    }
                    let (meets, detail) = compare(&a.landings, &b.landings);
                    course["comparison"] = detail;
                    course["meets_cohort_criteria_on_this_course"] = json!(meets);
                    course["pair_valid"] = json!(true);
                    course["placements"] = json!(a.landings.iter().zip(&b.landings).enumerate().map(|(i,(x,y))|
                        json!({"step":i+1,"swing_foot":a.run.report.steps[i].swing_foot,(baseline):x,(candidate):y,
                                 "first_1ms_impulse_increased":y.landing_1_20_100ms_ns[0]>x.landing_1_20_100ms_ns[0],
                                 "first_20ms_impulse_increased":y.landing_1_20_100ms_ns[1]>x.landing_1_20_100ms_ns[1],
                                 "initial_contact_dwell_shortened":y.transfer.initial_contact_dwell_ms<x.transfer.initial_contact_dwell_ms
                                 })
                    ).collect::<Vec<_>>());
                    if let (Some(x), Some(y)) = (&a.run.timing, &b.run.timing) {
                        let change = i128::from(y.p95_ns) - i128::from(x.p95_ns);
                        course["p95_tick_change_ns"] = json!(change);
                        cost.push(change);
                    }
                    before.extend(a.landings);
                    after.extend(b.landings);
                }
                Err(e) => course["failure"] = json!(e.to_string()),
            }
        }
        courses.push(course);
    }
    let complete = before.len() == seeds.len() * steps;
    let comparison = complete.then(|| compare(&before, &after));
    let revision = (complete && args.previous_cushion.is_some())
        .then(|| recontact::compare_peaks(&previous_landings, &after));
    let cohort_qualified = comparison.as_ref().is_some_and(|(p, _)| *p)
        && revision.as_ref().is_none_or(|(lower, _)| *lower);
    let qualified =
        if args.return_load_step.is_some() || args.earlier_support_step.is_some() || args.both_feet
        {
            complete && return_steps_passed == seeds.len()
        } else {
            cohort_qualified
        };
    let cohort = if args.unseen_seed.is_empty() {
        json!(args.cohort)
    } else {
        json!(seeds)
    };
    let mut report = json!({"cohort":cohort,"evidence_complete":complete,"qualified":qualified,
        "expected_paired_placements":seeds.len()*steps,"verified_paired_placements":before.len(),
        "comparison":comparison.map(|(_,s)|s),"courses":courses,
        "mean_of_paired_p95_tick_changes_ns":(cost.len()==seeds.len()).then(|| cost.iter().sum::<i128>() as f64 / cost.len() as f64)});
    if let Some(step) = args.return_load_step {
        report["selected_return_step"] = json!(step);
        report["cohort_qualified"] = json!(cohort_qualified);
    }
    if let Some(step) = args.earlier_support_step {
        report["selected_earlier_support_step"] = json!(step);
        report["cohort_qualified"] = json!(cohort_qualified);
    }
    if args.both_feet {
        report["both_feet_checked"] = json!(true);
        report["candidate_rebound_readback_required"] = json!(!args.archived_candidate);
        report["cohort_qualified"] = json!(cohort_qualified);
    }
    if args.previous_cushion.is_some() {
        report["revision"] = revision.map(|(_, r)| r).into();
    }
    (qualified, report)
}

#[cfg(test)]
#[path = "soft/metrics_tests.rs"]
mod metrics_tests;
