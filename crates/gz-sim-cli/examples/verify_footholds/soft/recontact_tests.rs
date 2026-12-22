// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn samples() -> Vec<Load> {
    (0..1040)
        .map(|_| {
            let mut r = Load::default();
            r.loaded_slip_m_s = Some([0.002, 0.003]);
            r.upward_impulse_ns = [0.4, 0.33575];
            r
        })
        .collect()
}
#[test]
fn combined_pulses_cross_the_400ms_boundary_and_reloads_keep_their_tails() {
    let mut rows = samples();
    let start = 4;
    for s in &mut rows[start + 390..start + 410] {
        s.upward_impulse_ns = [0.8, 0.4];
    }
    for (i, r) in rows.iter_mut().enumerate() {
        r.com_vz_m_s = i as f64 * 0.0003;
    }
    rows[start + 998].upward_impulse_ns = [0., 0.];
    rows[start + 998].loaded_slip_m_s = Some([0., 0.]);
    rows[start + 999].upward_impulse_ns = [0.1, 1.3];
    rows[start + 1000..start + 1019]
        .iter_mut()
        .for_each(|r| r.upward_impulse_ns = [1., 2.]);
    let w = FirstSecond::measure(&rows, start, 1);
    assert_eq!(
        (w.peak_20ms.start_offset_ms, w.peak_1ms.start_offset_ms),
        (390, 999)
    );
    assert!((w.peak_20ms.both_ns - 24.).abs() < 1e-12);
    assert!((w.peak_20ms.com_delta_vz_m_s - 0.006).abs() < 1e-12);
    assert!(
        (w.peak_20ms.vertical_momentum_residual_ns - (24. - 0.006 * 75. - 14.715)).abs() < 1e-12
    );
    assert_eq!(w.reloads.len(), 1);
    assert_eq!(w.opposite_reloads, 1);
    assert_eq!(w.left_right_independent_peak_1ms_ns, [0.8, 1.3]);
    assert_eq!(w.left_right_peak_1ms_start_offset_ms, [390, 999]);
    assert_eq!(w.left_right_peak_20ms_start_offset_ms, [390, 390]);
    assert!((w.left_right_independent_peak_20ms_ns[0] - 16.).abs() < 1e-12);
    assert!((w.left_right_independent_peak_20ms_ns[1] - 8.).abs() < 1e-12);
    let r = &w.reloads[0];
    assert_eq!((r.unloaded_offset_ms, r.reload_offset_ms), (998, 999));
    assert!((r.first_20ms.both_ns - 58.4).abs() < 1e-12);
    assert_eq!((w.opposite_unloaded_ms, w.both_unloaded_ms), (1, 1));
    assert!((w.left_right_loaded_slip_m[1] - 0.003 * 0.999).abs() < 1e-12);
    rows[start + 999].upward_impulse_ns = [0.2, 0.001];
    let w = FirstSecond::measure(&rows, start, 1);
    assert!(w.reloads.is_empty());
    assert_eq!(w.open_gap_start_offset_ms, Some(998));
}

#[test]
fn normal_and_momentum_maxima_can_occur_in_different_windows() {
    let mut rows = samples();
    let start = 2;
    for (i, r) in rows.iter_mut().enumerate() {
        let offset = i.saturating_sub(start);
        r.com_vz_m_s = (offset as f64 - 499.).clamp(0., 20.) * 0.002;
        if (100..120).contains(&offset) {
            r.upward_impulse_ns[1] = 0.8;
        }
    }
    let w = FirstSecond::measure(&rows, start, 0);
    assert_eq!(w.peak_20ms.start_offset_ms, 100);
    assert_eq!(w.peak_com_inferred_20ms.start_offset_ms, 500);
    assert!((w.peak_com_inferred_20ms.com_inferred_vertical_support_ns - 17.715).abs() < 1e-12);
    assert!((w.peak_com_inferred_20ms.vertical_momentum_residual_ns + 3.).abs() < 1e-12);
    assert_eq!(w.largest_20ms_disagreement.start_offset_ms, 100);
}
#[test]
fn scoring_requires_lower_worst_combined_load_and_sustained_accurate_steps() {
    let rows = samples();
    let mut a = Landing {
        first_second: Some(FirstSecond::measure(&rows, 1, 0)),
        ..Default::default()
    };
    a.transfer.sustained_start_offset_ms = Some(370); // exactly 30 samples to confirm
    let mut b = a.clone();
    let check = |b: &Landing| compare(std::slice::from_ref(&a), std::slice::from_ref(b));
    assert!(!check(&b).0);
    b.first_second.as_mut().unwrap().peak_20ms.both_ns -= 0.25;
    let (pass, s) = check(&b);
    assert!(pass);
    assert_eq!(s["higher_peak_20ms_steps"], 0);
    b.signed_error_m = -0.001;
    assert!(!check(&b).0);
    b.signed_error_m = 0.;
    b.transfer.sustained_start_offset_ms = None;
    assert!(!check(&b).0);
}

#[test]
fn loaded_travel_requires_finite_nonnegative_speeds_and_zero_when_unloaded() {
    let mut r = Load::default();
    assert!(check_slip(&r, [false, true]).is_err());
    r.loaded_slip_m_s = Some([0., 1.]);
    assert!(check_slip(&r, [false, true]).is_ok());
    for v in [f64::NAN, -1., 0.02] {
        r.loaded_slip_m_s = Some([v, 1.]);
        assert!(check_slip(&r, [false, true]).is_err());
    }
}

#[test]
fn command_ownership_uses_the_preceding_interval_and_first_loss() {
    let plant: Response = serde_json::from_value(json!({
        "step_index":0,"swing_foot":1,"touchdown_tick":100,"previous_impulse_ns":1.,
        "extension_m":0.0,"horizontal_adjustment_m":0.0,"minimum_share":0.
    }))
    .unwrap();
    let mut prior = Load::default();
    prior.upward_impulse_ns = [1., 1.];
    prior.foot_vz_m_s = [0., -0.115];
    let raw = |tick: usize, impulse_ns: f64, filtered: f64| {
        let age = (tick - 101) as f64;
        let ramp = |t: f64| (1. - (std::f64::consts::PI * t.clamp(0., 1.)).cos()) * 0.5;
        Cushion {
            step_index: 0,
            swing_foot: 1,
            touchdown_tick: 100,
            unloaded_tick: 101,
            previous_impulse_ns: impulse_ns,
            horizontal_adjustment_m: 0.,
            minimum_share_adjustment: 0.,
            descent_braking_m: None,
            withheld_seek_m: None,
            reaction_filter_adjustment_m: None,
            repeated_reaction_filter_adjustment_m: None,
            height_adjustment_m: 0.001
                * (-8. + 10. * filtered + 6. * impulse_ns.min(1.))
                * ramp(age / 22.)
                * (1. - ramp((age - 75.) / 75.)),
        }
    };
    let mut seen = CushionCommands::default();
    assert!(seen.observe(101, &plant, &None, &prior).is_ok());
    assert!(
        seen.observe(101, &plant, &Some(raw(102, 0., 0.)), &prior)
            .is_err()
    );
    prior.upward_impulse_ns[1] = 0.001;
    assert!(seen.observe(102, &plant, &None, &prior).is_err());
    let mut filtered = 0.12 * (1.001 - 0.73575);
    let good = raw(102, 0.001, filtered);
    for wrong in [
        Cushion {
            unloaded_tick: 100,
            ..good
        },
        Cushion {
            touchdown_tick: 99,
            ..good
        },
        Cushion {
            step_index: 1,
            ..good
        },
        Cushion {
            swing_foot: 0,
            ..good
        },
        Cushion {
            previous_impulse_ns: 0.01,
            ..good
        },
        Cushion {
            minimum_share_adjustment: 0.04,
            ..good
        },
        Cushion {
            horizontal_adjustment_m: 0.01,
            ..good
        },
        Cushion {
            height_adjustment_m: f64::NAN,
            ..good
        },
    ] {
        assert!(seen.observe(102, &plant, &Some(wrong), &prior).is_err());
    }
    assert!(seen.observe(102, &plant, &Some(good), &prior).is_ok());
    prior.upward_impulse_ns[1] = 1.75;
    for tick in 103..=250 {
        filtered = (0.88 * filtered + 0.12 * (2.75 - 0.73575)).clamp(-0.5, 1.);
        assert!(seen.observe(tick, &plant, &None, &prior).is_err());
        assert!(
            seen.observe(tick, &plant, &Some(raw(tick, 1.75, filtered)), &prior)
                .is_ok()
        );
    }
    assert_eq!(seen.ticks, 149);
    let mut first = FirstSecond::default();
    first.set_commands(&seen, 100);
    assert_eq!(first.qualifying_gap_offset_ms, Some(1));
    assert_eq!(first.cushion_ticks, 149);
    assert!((first.peak_cushion_up_m - 0.008).abs() < 1e-14);
    assert!(first.peak_cushion_down_m > 0.);
    assert!(
        seen.observe(251, &plant, &Some(raw(251, 1.75, filtered)), &prior)
            .is_err()
    );
    assert!(seen.observe(251, &plant, &None, &prior).is_ok());
    // A gentle first interruption stays ineligible even if a later one closes faster.
    let mut gentle = CushionCommands::default();
    prior.upward_impulse_ns[1] = 0.;
    prior.foot_vz_m_s[1] = -0.100;
    assert!(gentle.observe(102, &plant, &None, &prior).is_ok());
    prior.foot_vz_m_s[1] = -0.2;
    assert!(gentle.observe(103, &plant, &None, &prior).is_ok());
    assert_eq!(gentle.ticks, 0);
}

#[test]
fn two_unloaded_feet_can_command_downward_reach_during_plant_release() {
    let plant: Response = serde_json::from_value(json!({
        "step_index":1,"swing_foot":0,"touchdown_tick":100,"previous_impulse_ns":0.,
        "extension_m":0.0,"horizontal_adjustment_m":0.0,"minimum_share":0.
    }))
    .unwrap();
    let mut prior = Load::default();
    prior.foot_vz_m_s[0] = -0.1075;
    let mut seen = CushionCommands::default();
    let ramp = |u: f64| (1. - (std::f64::consts::PI * u.clamp(0., 1.)).cos()) * 0.5;
    for age in 1..150usize {
        let t = 600 + age;
        // Both prior contacts are unloaded; the geometric series clips at -0.5 N s.
        let c = (-0.73575 * (1. - 0.88_f64.powi(age as i32))).max(-0.5);
        let dz = 0.001
            * (-8. + 10. * c)
            * 0.5
            * ramp(age as f64 / 22.)
            * (1. - ramp((age as f64 - 75.) / 75.))
            * (1. - ramp(age as f64 / 250.));
        let command = Cushion {
            step_index: 1,
            swing_foot: 0,
            touchdown_tick: 100,
            unloaded_tick: 600,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            height_adjustment_m: dz,
            descent_braking_m: None,
            withheld_seek_m: None,
            reaction_filter_adjustment_m: None,
            repeated_reaction_filter_adjustment_m: None,
            minimum_share_adjustment: 0.,
        };
        seen.observe(t, &plant, &Some(command), &prior).unwrap();
        // Once sampled at first loss, the speed scale ignores later motion.
        prior.foot_vz_m_s[0] = 0.5;
    }
    assert_eq!(seen.peak_up_m, 0.);
    assert!(seen.peak_down_m > 0.006 && seen.peak_down_m <= 0.0065);
    assert_eq!(seen.filtered_excess_ns, -0.5);
}

#[test]
fn sharper_impact_on_a_different_step_still_counts_against_the_revision() {
    let mut before = Landing {
        first_second: Some(FirstSecond::measure(&samples(), 1, 0)),
        ..Default::default()
    };
    before.first_second.as_mut().unwrap().peak_1ms.both_ns = 5.5;
    let mut softer = before.clone();
    softer.first_second.as_mut().unwrap().peak_1ms.both_ns = 3.1;
    let old = [before.clone(), softer.clone()];
    assert!(compare_peaks(&old, &[softer.clone(), softer.clone()]).0);
    before.first_second.as_mut().unwrap().peak_1ms.both_ns = 5.6;
    let (ok, report) = compare_peaks(&old, &[softer, before]);
    assert!(!ok);
    assert_eq!(report["current_worst_1ms_ns"], 5.6);
}

#[test]
fn recorded_braking_matches_measured_speeds_and_cannot_disappear_mid_response() {
    let plant: Response = serde_json::from_value(json!({
        "step_index":1,"swing_foot":0,"touchdown_tick":100,"previous_impulse_ns":0.,
        "extension_m":0.,"horizontal_adjustment_m":0.,"minimum_share":0.
    }))
    .unwrap();
    let mut prior = Load::default();
    prior.foot_vz_m_s[0] = -0.230;
    prior.upward_impulse_ns[1] = MASS * GRAVITY * DT;
    let mut seen = CushionCommands::default();
    let command = |age: f64, retreat: f64| {
        let phase = (age / 22.).min(1.);
        let envelope = (1. - (std::f64::consts::PI * phase).cos()) / 2.;
        Cushion {
            step_index: 1,
            swing_foot: 0,
            touchdown_tick: 100,
            unloaded_tick: 101,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            minimum_share_adjustment: 0.,
            height_adjustment_m: (-0.008 + retreat) * envelope,
            descent_braking_m: Some(retreat * envelope),
            withheld_seek_m: None,
            reaction_filter_adjustment_m: None,
            repeated_reaction_filter_adjustment_m: None,
        }
    };
    let first = command(1., 0.008);
    seen.observe(102, &plant, &Some(first), &prior).unwrap();
    prior.foot_vz_m_s[0] = -0.040;
    let second = command(2., 0.0045);
    let wrong = Cushion {
        descent_braking_m: Some(0.),
        ..second
    };
    assert!(seen.observe(103, &plant, &Some(wrong), &prior).is_err());
    seen.observe(103, &plant, &Some(second), &prior).unwrap();
    prior.foot_vz_m_s[0] = 0.03;
    let rising = command(3., 0.);
    let legacy = Cushion {
        descent_braking_m: None,
        withheld_seek_m: None,
        reaction_filter_adjustment_m: None,
        repeated_reaction_filter_adjustment_m: None,
        ..rising
    };
    assert!(seen.observe(104, &plant, &Some(legacy), &prior).is_err());
    seen.observe(104, &plant, &Some(rising), &prior).unwrap();
}

fn landing_with_load(one: f64, twenty: f64, slip: [f64; 2], start: Option<usize>) -> Landing {
    let mut row = Landing::default();
    let mut w = FirstSecond::default();
    w.peak_1ms.both_ns = one;
    w.peak_20ms.both_ns = twenty;
    w.left_right_loaded_slip_m = slip;
    row.transfer.sustained_start_offset_ms = start;
    row.first_second = Some(w);
    row
}

#[test]
fn return_step_scores_the_selected_swing_foot_and_both_peak_horizons() {
    let make = landing_with_load;
    let old = make(5., 22., [0.010, 0.020], Some(40));
    let improved = make(5., 20., [0.012, 0.019], Some(45));
    let (passed, r) = compare_return_step(&old, &improved, 7);
    assert!(passed);
    assert_eq!(r["swing_foot"], "right");
    assert_eq!(r["current"]["loaded_slip_m"], 0.019);
    assert!(!compare_return_step(&old, &improved, 8).0);
    for worse in [
        make(5.1, 20., [0.; 2], Some(40)),
        make(4., 22., [0.; 2], Some(40)),
        make(4., 20., [0.; 2], None),
    ] {
        assert!(!compare_return_step(&old, &worse, 7).0);
    }
}

#[test]
fn early_support_compares_each_landing_with_its_own_released_step() {
    let old = || landing_with_load(5., 22., [0.010, 0.020], Some(107));
    let early = || landing_with_load(5., 22., [0.011, 0.020], Some(70));
    let original = [old(), old()];
    let (pass, report) = compare_support_steps(&original, &[early(), old()], Some(1), false);
    assert!(pass);
    assert_eq!(report["steps"][0]["current"]["loaded_slip_m"], 0.020);
    assert_eq!(report["steps"][1]["current"]["loaded_slip_m"], 0.010);
    assert!(!compare_support_steps(&original, &[early(), old()], Some(2), false).0);
    for following in [
        landing_with_load(5.1, 22., [0.01, 0.02], Some(107)),
        landing_with_load(5., 22.1, [0.01, 0.02], Some(107)),
        landing_with_load(5., 22., [0.011, 0.02], Some(107)),
        landing_with_load(5., 22., [0.01, 0.02], None),
    ] {
        let (pass, report) =
            compare_support_steps(&original, &[early(), following], Some(1), false);
        assert!(!pass);
        assert_eq!(report["selected_step_earlier"], true);
        assert_eq!(
            report["steps"][1]["preserved_support_impact_and_slip"],
            false
        );
    }
    let delayed = landing_with_load(5., 22., [0.01, 0.02], Some(108));
    let (pass, report) = compare_support_steps(&original, &[early(), delayed], Some(1), false);
    assert!(!pass);
    assert_eq!(report["selected_step_earlier"], true);
    assert_eq!(report["steps"][1]["no_later_sustained_weight"], false);
    let missing_time = landing_with_load(5., 22., [0.01, 0.02], None);
    assert!(!compare_support_steps(&[missing_time], &[early()], Some(1), false).0);
    assert!(!compare_support_steps(&[early()], &[old()], Some(1), false).0);
}

#[test]
fn trace_confirms_search_stops_after_extra_descent_and_stays_stopped() {
    let plant: Response = serde_json::from_value(json!({
        "step_index":1, "swing_foot":0, "touchdown_tick":100, "previous_impulse_ns":0.,
        "extension_m":0., "horizontal_adjustment_m":0., "minimum_share":0.
    }))
    .unwrap();
    let mut seen = CushionCommands::default();
    let mut prior = Load::default();
    prior.upward_impulse_ns[1] = MASS * GRAVITY * DT;
    let command = |age: f64, retreat: f64, withheld: f64| {
        let gain = ((age / 22.) * std::f64::consts::FRAC_PI_2).sin().powi(2);
        Cushion {
            step_index: 1,
            swing_foot: 0,
            touchdown_tick: 100,
            unloaded_tick: 101,
            previous_impulse_ns: 0.,
            horizontal_adjustment_m: 0.,
            minimum_share_adjustment: 0.,
            descent_braking_m: Some(retreat * gain),
            withheld_seek_m: Some(withheld * gain),
            reaction_filter_adjustment_m: None,
            repeated_reaction_filter_adjustment_m: None,
            height_adjustment_m: (-0.008 + retreat + withheld) * gain,
        }
    };
    prior.foot_vz_m_s[0] = -0.230;
    seen.observe(102, &plant, &Some(command(1., 0.008, 0.)), &prior)
        .unwrap();
    prior.foot_vz_m_s[0] = -0.250;
    assert!(
        seen.observe(103, &plant, &Some(command(2., 0.008, 0.)), &prior)
            .is_err()
    );
    seen.observe(103, &plant, &Some(command(2., 0.008, 0.008)), &prior)
        .unwrap();
    prior.foot_vz_m_s[0] = 0.;
    assert!(
        seen.observe(104, &plant, &Some(command(3., 0., 0.)), &prior)
            .is_err()
    );
    seen.observe(104, &plant, &Some(command(3., 0., 0.008)), &prior)
        .unwrap();
}

#[test]
fn returned_foot_filters_only_a_lightly_loaded_first_return() {
    let mut separated = ReturnedFoot::default();
    assert_eq!(separated.adjustment(100, 0.25, false, 1.), 0.);
    assert_eq!(separated.first_loaded_tick, None);
    assert_eq!(separated.adjustment(101, 2., true, 1.), 0.);
    assert_eq!(separated.adjustment(102, 0., true, 1.), 0.);
    assert_eq!(separated.adjustment(103, 0.0008, true, 1.), 0.);
    assert!(!separated.weak_contact);
    assert_eq!(separated.adjustment(140, 1., true, 1.), 0.);

    let mut grazing = ReturnedFoot::default();
    assert_eq!(grazing.adjustment(100, 1.5, true, 1.), 0.);
    for tick in 101..111 {
        assert_eq!(grazing.adjustment(tick, 0.001, true, 1.), 0.);
    }
    let expected_filtered = 0.001 + (0.5 - 0.001) / 1024.;
    assert!((grazing.filtered_impulse_ns - expected_filtered).abs() < 1e-16);
    let rise = (std::f64::consts::FRAC_PI_2 / 22.).sin().powi(2);
    let expected = 0.006 * 0.5 * (expected_filtered - 1.) * rise;
    assert!((grazing.adjustment(111, 2., true, 1.) - expected).abs() < 1e-16);
    for tick in 112..132 {
        grazing.adjustment(tick, 0.3, true, 1.);
    }
    let expected = 0.006 * 0.5 * grazing.filtered_impulse_ns;
    assert!((grazing.adjustment(132, 0., true, 1.) - expected).abs() < 1e-16);
}

#[test]
fn only_one_return_pulse_may_reach_weak_compression() {
    // Start above the cap used by the motor. Classify the raw reaction at both extrema.
    let mut before_weak = ReturnedFoot::default();
    for (tick, load) in [(0, 1.3), (1, 1.5), (2, 1.4995), (3, 1.6)] {
        assert_eq!(before_weak.adjustment(tick, load, true, 1.), 0.);
    }
    assert_eq!(before_weak.peak_ns, 1.6);
    assert_eq!(before_weak.trough_ns, None);
    let threshold = 1.6 - 0.001;
    before_weak.adjustment(4, threshold, true, 1.);
    assert_eq!(before_weak.trough_ns, None);
    // A cumulative drop greater than the deadband starts the falling limb.
    before_weak.adjustment(5, threshold - 0.0005, true, 1.);
    let mut saturated = before_weak;
    saturated.adjustment(6, 1.3, true, 1.);
    saturated.adjustment(7, 1.35, true, 1.);
    assert!(saturated.bypassed);
    before_weak.adjustment(6, 0.62, true, 1.);
    before_weak.adjustment(7, 0.60, true, 1.);
    before_weak.adjustment(8, 0.6006, true, 1.);
    before_weak.adjustment(9, 0.60 + 0.001, true, 1.);
    assert!(!before_weak.bypassed);

    let mut rebound = before_weak;
    rebound.adjustment(10, 0.6011, true, 1.);
    assert!(rebound.bypassed);
    for (tick, load) in [(11, 0.0005), (12, 0.), (13, 0.1), (40, 0.0002)] {
        assert_eq!(rebound.adjustment(tick, load, true, 1.), 0.);
    }
    assert!(!rebound.weak_contact);
    // Noise within the deadband permits the first weak compression to latch.
    before_weak.adjustment(10, 0.001, true, 1.);
    assert!(before_weak.weak_contact);
    assert!(before_weak.adjustment(14, 0., true, 1.) > 0.);
    assert!(before_weak.adjustment(15, 1., true, 1.) < 0.);
}

#[test]
fn partial_engagement_keeps_searching_at_a_rounding_sensitive_boundary() {
    let plant: Response = serde_json::from_value(json!({
        "step_index":1, "swing_foot":0, "touchdown_tick":100, "previous_impulse_ns":0.,
        "extension_m":0., "horizontal_adjustment_m":0., "minimum_share":0.
    }))
    .unwrap();
    let mut seen = CushionCommands {
        gap: Some((100, 0.1194)),
        ..Default::default()
    };
    let mut prior = Load::default();
    prior.foot_vz_m_s[0] = -0.3474436376971121;
    prior.upward_impulse_ns[1] = MASS * GRAVITY * DT;
    let retreat =
        0.15 * 0.3474436376971121 * (1. - (0.115_f64 / 0.1194).powi(2)) * 0.03654271356783774;
    let cmd = Cushion {
        step_index: 1,
        swing_foot: 0,
        touchdown_tick: 100,
        unloaded_tick: 100,
        previous_impulse_ns: 0.,
        horizontal_adjustment_m: 0.,
        minimum_share_adjustment: 0.,
        height_adjustment_m: -0.008 + retreat,
        descent_braking_m: Some(retreat),
        withheld_seek_m: Some(0.),
        reaction_filter_adjustment_m: None,
        repeated_reaction_filter_adjustment_m: None,
    };
    let mut filtered = seen;
    let mut bad_filter = cmd;
    bad_filter.reaction_filter_adjustment_m = Some(0.0001);
    assert!(
        filtered
            .observe(130, &plant, &Some(bad_filter), &prior)
            .is_err()
    );
    bad_filter.reaction_filter_adjustment_m = Some(0.);
    let mut missing_seek = bad_filter;
    missing_seek.withheld_seek_m = None;
    assert!(
        filtered
            .observe(130, &plant, &Some(missing_seek), &prior)
            .is_err()
    );
    filtered
        .observe(130, &plant, &Some(bad_filter), &prior)
        .unwrap();
    seen.observe(130, &plant, &Some(cmd), &prior).unwrap();
    assert!(!seen.stop_seeking);
}

#[test]
fn stricter_support_checks_each_foot_even_if_bilateral_load_improves() {
    let landing = || {
        let mut row = landing_with_load(5., 22., [0.01, 0.02], Some(100));
        let first = row.first_second.as_mut().unwrap();
        first.left_right_independent_peak_1ms_ns = [3., 4.];
        first.left_right_independent_peak_20ms_ns = [17., 18.];
        row
    };
    assert!(compare_support_steps(&[landing()], &[landing()], None, true).0);
    assert!(!compare_support_steps(&[landing()], &[landing()], Some(1), true).0);
    for foot in 0..2 {
        for metric in 0..3 {
            let mut next = landing();
            next.transfer.sustained_start_offset_ms = Some(99);
            let w = next.first_second.as_mut().unwrap();
            w.peak_1ms.both_ns -= 0.1;
            w.peak_20ms.both_ns -= 0.1;
            match metric {
                0 => w.left_right_independent_peak_1ms_ns[foot] += 0.01,
                1 => w.left_right_independent_peak_20ms_ns[foot] += 0.01,
                _ => w.left_right_loaded_slip_m[foot] += 0.0001,
            }
            let (pass, r) = compare_support_steps(&[landing()], &[next], Some(1), true);
            assert!(!pass);
            assert_eq!(r["selected_step_earlier"], true);
            assert_eq!(r["steps"][0]["both_feet"]["preserved"], false);
        }
    }
}

#[test]
fn redistribution_in_the_final_twenty_ticks_is_visible_on_each_foot() {
    let mut rows = samples();
    for sample in &mut rows {
        sample.upward_impulse_ns = [0.5, 0.5];
    }
    let start = 4;
    let mut old = Landing::default();
    old.first_second = Some(FirstSecond::measure(&rows, start, 1));
    old.transfer.sustained_start_offset_ms = Some(0);
    // Move a sustained impulse from one foot to the other. Each tick's net force
    // and the loaded slide are identical, even at the 1-second observation edge.
    for sample in &mut rows[start + 980..start + 1000] {
        sample.upward_impulse_ns = [0.75, 0.25];
    }
    rows[start + 1000].upward_impulse_ns = [100., 100.];
    let mut new = Landing::default();
    new.first_second = Some(FirstSecond::measure(&rows, start, 1));
    new.transfer.sustained_start_offset_ms = Some(0);
    let (pass, report) = compare_support_steps(&[old], &[new], None, true);
    assert!(!pass);
    let step = &report["steps"][0];
    assert_eq!(step["previous"], step["current"]);
    assert_eq!(
        step["both_feet"]["current"]["left_right_peak_1ms_ns"],
        json!([0.75, 0.5])
    );
    assert_eq!(
        step["both_feet"]["current"]["left_right_peak_20ms_ns"],
        json!([15., 10.])
    );
}

#[test]
fn repeated_compression_must_carry_weight_before_weak_contact_or_opening() {
    let weight = MASS * GRAVITY * DT;
    let mut eligibility = ReturnedFoot::default();
    for (t, j) in [1., 0.6, 0.65].into_iter().enumerate() {
        assert_eq!(eligibility.adjustment(t, j, true, 1.), 0.);
    }
    for (peak, end) in [(weight - 0.00001, 0.0005), (weight, 0.)] {
        let mut foot = eligibility;
        for (i, j) in [peak, end, 2., 0.0005, 0.].into_iter().enumerate() {
            let t = i + 3;
            foot.adjustment(t, j, true, 1.);
            assert_eq!(foot.repeated_adjustment(t, j, 0.05, 1.), 0.);
        }
        assert!(foot.second == SecondPulse::Absent);
    }
    // The peak may occur on the first rising tick or later. Subsequent, larger
    // impulses must not increase the gain after weak contact has ended the pulse.
    for (first, peak, scale) in [
        (0.65, weight, 0.),
        (0.65, 1.3125 * weight, 0.5),
        (1.3125 * weight, 1.3125 * weight, 0.5),
        (2.5 * weight, 2.5 * weight, 1.),
    ] {
        let mut foot = ReturnedFoot::default();
        let mut values = vec![1., 0.6, first, peak, 0.001];
        values.resize(41, 0.);
        values.extend([1., 0.]);
        let mut filtered = 0.;
        for (t, j) in values.into_iter().enumerate() {
            let delta = 1. - (-1_f64 / 0.9).exp();
            filtered += delta * (j.min(1.) - filtered);
            assert_eq!(foot.adjustment(t, j, true, 1.), 0.);
            let correction = foot.repeated_adjustment(t, j, 0.05, 1.);
            if t < 17 {
                assert_eq!(correction, 0.);
            }
            if t >= 41 {
                let gain = if t == 41 { 0.0045 } else { 0.00225 };
                assert!((correction - scale * gain * (filtered - j)).abs() < 1e-14);
            }
        }
        assert!(foot.second == SecondPulse::Settled);
        assert_eq!(foot.settled_overload().is_some(), scale > 0.);
    }
}

#[test]
fn first_compression_sets_a_fractional_delay_without_changing_second_peak_gain() {
    let weight = MASS * GRAVITY * DT;
    let mut observed = ReturnedFoot::default();
    // The first compression reaches half of the 22%-of-weight reference.
    // Subsequent, larger impulses after its first unloading cannot change it.
    let mut samples = vec![0.03, 0.11 * weight, 0.02, 2.5 * weight, 0.0005];
    samples.extend((5..48).map(|t| if t % 2 == 0 { 0.8 } else { 0.4 }));
    let mut filtered = 0.;
    for (t, impulse) in samples.into_iter().enumerate() {
        filtered += (1. - (-1_f64 / 0.9).exp()) * (impulse.min(1.) - filtered);
        observed.adjustment(t, impulse, true, 1.);
        let age = (t + 1) as f64;
        let phase = ((age - 20.75) / 22.).clamp(0., 1.);
        let blend = 0.5 * (1. - (std::f64::consts::PI * phase).cos());
        let residual = filtered - impulse.min(1.);
        let expected = if residual < 0. { 0.0045 } else { 0.00225 } * residual * blend;
        let result = observed.repeated_adjustment(t, impulse, 0.05, 1.);
        assert!((result - expected).abs() < 1e-14, "actuator tick {t}");
    }
}

#[test]
fn only_a_strict_upward_recoil_between_weak_load_and_blend_can_qualify_the_foot() {
    let speed = 0.00125_f64 / 0.044;
    // The actuator delay is 20.75 ms. Age is one on the first returned impulse.
    // A weak reading at tick 4 has age 5. Tick 19 is the last sample before blending.
    for (weak_tick, recoil_tick, velocity, accepted) in [
        (4, 3, speed * 2., false),
        (4, 4, speed.next_up(), true),
        (4, 19, speed.next_up(), true),
        (4, 19, speed, false),
        (4, 9, -speed * 2., false),
        (4, 20, speed * 2., false),
        (20, 20, speed * 2., false),
    ] {
        let mut foot = ReturnedFoot::default();
        let weight = MASS * GRAVITY * DT;
        let mut adjusted = false;
        for tick in 0..48 {
            let j = match tick {
                0 => 0.11 * weight,
                1 => 0.02,
                2 => 2.5 * weight,
                t if t == weak_tick => 0.001,
                t if t % 2 == 0 => 0.4,
                _ => 0.8,
            };
            let vz = if tick == recoil_tick { velocity } else { 0. };
            foot.adjustment(tick, j, true, 1.);
            let result = foot.repeated_adjustment(tick, j, vz, 1.);
            if tick < 20 {
                assert_eq!(result, 0.);
            }
            adjusted |= result != 0.;
        }
        assert_eq!(
            adjusted, accepted,
            "weak {weak_tick}, upward sample {recoil_tick}: {velocity}"
        );
        assert_eq!(foot.settled_overload().is_some(), accepted);
    }
}

#[test]
fn average_load_uses_the_two_unclipped_compressions_and_excludes_weak_reaction() {
    let weight = MASS * GRAVITY * DT;
    let half_weight_over_three_ticks = 0.5 * weight * 3.;
    let second = half_weight_over_three_ticks - (0.3 + 0.06);
    assert!(second > weight);
    assert_eq!((0.3 + 0.06) + second, half_weight_over_three_ticks);
    for (strong, qualifies) in [
        (vec![0.3, 0.06, second], true),
        (vec![0.3, 0.06, second - 0.0002], false),
        (vec![2. * weight, 0.012, 0.004, 0.0041, 0.007, 0.8], true),
    ] {
        let mut foot = ReturnedFoot::default();
        let mut impulses = vec![0., 0.0005];
        impulses.extend(strong);
        impulses.push(0.0009);
        impulses.resize(44, 0.);
        for (t, impulse) in impulses.into_iter().enumerate() {
            foot.adjustment(t, impulse, true, 1.);
            foot.repeated_adjustment(t, impulse, 0.05, 1.);
        }
        assert_eq!(foot.settled_overload().is_some(), qualifies);
    }
}

#[test]
fn partial_catch_requires_planned_load_and_twice_standing_weight_before_recoil() {
    let weight = MASS * GRAVITY * DT;
    let intervals = 12;
    let target = 0.22 * (weight * intervals as f64);
    let half = 0.5 * weight * intervals as f64;
    // Feed the weak sample immediately after the measured compression integral.
    let close = |enabled, impulse_ns, peak_ns, weak_ns| {
        let mut foot = ReturnedFoot {
            model: ReturnModel {
                partial_load: if enabled {
                    PartialResponse::Standing
                } else {
                    PartialResponse::Disabled
                },
                standing_impulse_ns: weight,
            },
            first_loaded_tick: Some(0),
            second: SecondPulse::Compressing,
            bypassed: true,
            closed_return_impulse_ns: impulse_ns,
            second_peak_ns: peak_ns,
            ..Default::default()
        };
        foot.adjustment(intervals, weak_ns, true, 1.);
        foot
    };
    for (enabled, sum, peak, end) in [
        (false, target, 2. * weight, 0.001),
        (true, target - 1e-8, 2. * weight, 0.001),
        (true, target, 2. * weight - 1e-8, 0.001),
        (true, target, 2. * weight, 0.),
    ] {
        let mut foot = close(enabled, sum, peak, end);
        assert!(foot.second == SecondPulse::Absent);
        assert_eq!(foot.repeated_adjustment(42, 0.5, 0.1, 1.), 0.);
    }
    assert_eq!(
        close(true, half, 2. * weight, 0.001).partial_load_fraction,
        None
    );

    for (sum, peak, expected_gain) in [(target, 2. * weight, 0.44), (half * 0.8, 4. * weight, 1.5)]
    {
        let mut foot = close(true, sum, peak, 0.001);
        assert!(foot.second == SecondPulse::AwaitingRecoil);
        assert_eq!(foot.repeated_adjustment(intervals, 0.001, 0.05, 1.), 0.);
        let fraction = sum / half;
        let delay = 17. + 5. * (1. - fraction);
        let tick = delay.floor() as usize;
        foot.adjustment(tick, 0.8, true, 1.);
        let expected_rise = (((tick + 1) as f64 - delay) * std::f64::consts::PI / 44.)
            .sin()
            .powi(2);
        let expected = 0.0045 * (foot.repeated_filter_ns - 0.8) * expected_rise * expected_gain;
        assert!((foot.repeated_adjustment(tick, 0.8, 0., 1.) - expected).abs() < 1e-15);
        assert!(foot.second == SecondPulse::Settled);
        foot.adjustment(55, 0., true, 1.);
        assert!(
            (foot.repeated_adjustment(55, 0., 0., 1.)
                - 0.00225 * foot.repeated_filter_ns * expected_gain)
                .abs()
                < 1e-15
        );
    }
}

#[test]
fn walking_partial_catch_uses_the_measured_fraction_and_reserves_a_quarter_rise() {
    let weight = MASS * GRAVITY * DT;
    // First case is below the reaction limit. The second reaches both the
    // gain limit and the minimum delay required while the gait continues.
    for (fraction, overload, delay, scale) in [(0.49, 1., 19.55, 0.7), (0.90, 3., 18.25, 1.375)] {
        let mut foot = ReturnedFoot {
            model: ReturnModel {
                partial_load: PartialResponse::Walking,
                standing_impulse_ns: weight,
            },
            first_loaded_tick: Some(0),
            second: SecondPulse::AwaitingRecoil,
            second_peak_ns: (1. + overload) * weight,
            partial_load_fraction: Some(fraction),
            repeated_filter_ns: 0.2,
            ..Default::default()
        };
        let last_wait = delay as usize - 1;
        assert_eq!(foot.repeated_adjustment(last_wait, 0.6, 0.05, 1.), 0.);
        let tick = last_wait + 1;
        let taper = (((tick + 1) as f64 - delay) * std::f64::consts::PI / 44.)
            .sin()
            .powi(2);
        let motor = foot.repeated_adjustment(tick, 0.6, 0., 1.);
        assert!((motor - 0.0045 * (0.2 - 0.6) * taper * scale).abs() < 1e-15);
        assert!(foot.second == SecondPulse::Settled);
    }
}
