// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn measured(one: f64, twenty: f64, error: f64) -> Landing {
    Landing {
        landing_1_20_100ms_ns: [one, twenty, 90.],
        signed_error_m: error,
        ..Default::default()
    }
}

#[test]
fn qualification_requires_two_lower_impulses_and_preserves_submillimetre_accuracy() {
    let base = [measured(0.4, 5., -0.0006), measured(0.6, 7., 0.0004)];
    // The complete course is better on average even though one placement gets worse.
    let mut soft = [measured(0.45, 6., 0.0005), measured(0.3, 4., -0.0006)];
    let (qualified, summary) = compare(&base, &soft);
    assert!(qualified);
    assert_eq!(
        summary["lower_landing_impulse_count_1_20_100ms"],
        json!([1, 1, 0])
    );
    // Better first impulses alone do not qualify a heavier 20 ms landing.
    soft[1].landing_1_20_100ms_ns[1] = 7.;
    assert!(!compare(&base, &soft).0);
    soft[1].landing_1_20_100ms_ns[1] = 4.;
    soft[1].landing_1_20_100ms_ns[0] = 0.7;
    assert!(!compare(&base, &soft).0);
    soft[1].landing_1_20_100ms_ns[0] = 0.3;
    soft[1].signed_error_m = 0.0008;
    assert!(!compare(&base, &soft).0); // still <1 mm, but worsened by more than 0.10 mm.
    let pathological = [measured(0.6, 8., 0.002)];
    assert!(!compare(&pathological, &[measured(0.1, 2., 0.001)]).0);
}

#[test]
fn late_reloads_keep_their_whole_impulse_and_unresolved_transfers_stay_explicit() {
    use super::transfer::{HORIZON, Transfer};
    let mut load = [0.; HORIZON + 19];
    load[0] = 0.01;
    load[7] = 1.;
    load[10..39].fill(0.10); // 29 samples cannot establish sustained support.
    load[399..].fill(2.);
    let t = Transfer::measure(&load);
    assert_eq!(t.sustained_start_offset_ms, None);
    assert_eq!(t.initial_contact_dwell_ms, 1);
    assert_eq!(t.reload_count, 3);
    assert_eq!(t.longest_unloaded_gap_ms, 360);
    assert_eq!(t.worst_reload_1ms_ns, Some(2.));
    assert_eq!(t.worst_reload_20ms_ns, Some(40.)); // Includes 19 ticks after observation horizon.
    assert_eq!(t.peak_1ms_within_400ms_ns, 2.);
    assert!(t.peak_20ms_within_400ms_ns < 4.);
    load[200..230].fill(0.10);
    let t = Transfer::measure(&load);
    assert_eq!(t.sustained_start_offset_ms, Some(200));
    assert_eq!(t.worst_reload_1ms_ns, Some(1.)); // The reload at 399 ms no longer precedes transfer.
    assert_eq!(t.longest_unloaded_gap_ms, 161);
    assert!(t.worst_reload_20ms_ns.unwrap() < 4.);
    let t = Transfer::measure(&[0.2; HORIZON + 19]);
    assert_eq!(t.sustained_start_offset_ms, Some(0));
    assert_eq!(t.initial_contact_dwell_ms, 400);
    assert_eq!(t.worst_reload_1ms_ns, None);
}

#[test]
fn late_bounce_and_unclosed_gaps_are_visible_after_sustained_support() {
    use super::{
        continuity::Continuity,
        transfer::{HORIZON, Transfer},
    };
    let mut loads = [0.2; HORIZON + 19];
    loads[320..350].fill(0.001);
    loads[350..370].fill(0.5);
    loads[398..].fill(0.);
    let mut x = [0.; HORIZON];
    x[340] = 0.003;
    x[350..].fill(-0.002);
    let initial = Transfer::measure(&loads);
    assert_eq!(initial.sustained_start_offset_ms, Some(0));
    assert_eq!(initial.reload_count, 0);
    let whole = Continuity::measure(&loads, &x);
    assert_eq!(whole.unloaded_ms, 32);
    assert_eq!(whole.longest_gap_ms, 30);
    assert_eq!((whole.gaps, whole.reloads), (2, 1));
    assert_eq!(whole.worst_reload_20ms_ns, Some(10.));
    assert_eq!(whole.last_minus_first_x_m, -0.002);
    assert_eq!(whole.max_absolute_drift_m, 0.003);
    assert_eq!(whole.max_absolute_loaded_drift_m, 0.002);
    loads[399..].fill(1.);
    let whole = Continuity::measure(&loads, &x);
    assert_eq!((whole.gaps, whole.reloads), (2, 2));
    assert_eq!(whole.worst_reload_20ms_ns, Some(20.));
    assert!(whole.peak_100ms_within_400ms_ns < 21.);
}

#[test]
fn planted_transfer_criteria_require_both_early_and_full_window_improvement() {
    use super::planted::{self, FootPlant};
    let mut a = measured(0.1, 2., 0.0008);
    a.transfer.sustained_start_offset_ms = Some(45);
    a.transfer.reload_count = 1;
    let mut p = FootPlant::default();
    p.continuity.gaps = 1;
    p.continuity.unloaded_ms = 4;
    a.full_400ms = Some(p);
    let mut b = a.clone();
    let check = |x: &Landing| planted::compare(std::slice::from_ref(&a), std::slice::from_ref(x));
    assert!(!check(&b).0);
    b.transfer.reload_count = 0;
    assert!(!check(&b).0);
    b.full_400ms.as_mut().unwrap().continuity.unloaded_ms = 3;
    assert!(check(&b).0);
    b.landing_1_20_100ms_ns[1] = 2.2;
    let (ok, s) = check(&b);
    assert!(ok);
    assert_eq!(
        s["individual_regressions"]["initial_impulse_1_20_100ms"],
        json!([0, 1, 0])
    );
    b.landing_1_20_100ms_ns[1] = 2.21;
    assert!(!check(&b).0);
    b.landing_1_20_100ms_ns[1] = 1.9;
    b.signed_error_m = 0.001;
    assert!(!check(&b).0);
    b.signed_error_m = 0.0006;
    b.transfer.sustained_start_offset_ms = None;
    assert!(!check(&b).0);
}
