// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn only_the_uninterrupted_reloading_pulse_can_qualify_against_body_weight() {
    let weight = 0.73575_f64;
    for (second, rest, expected) in [
        (weight, &[0.25, 0.001][..], true),
        (0.15, &[weight, 0.25, 0.001], true),
        (weight.next_down(), &[0.25, 0.001, weight * 2.], false),
        (weight, &[0., 0.25, 0.001], false),
    ] {
        let mut phase = FirstReturn::Awaiting;
        // Even a full-weight first compression cannot qualify the second one.
        for (i, load) in [2. * weight, 0.04, second]
            .into_iter()
            .chain(rest.iter().copied())
            .enumerate()
        {
            assert_eq!(
                phase.observe(10 + i as u64, load, weight, PartialHandoff::Stand),
                None
            );
        }
        assert_eq!(
            matches!(phase, FirstReturn::WatchingRecoil { start: 10, .. }),
            expected
        );
    }
    let mut fresh = FirstReturn::default();
    assert_eq!(
        fresh.observe(60, LOADED_IMPULSE_NS, weight, PartialHandoff::Stand),
        None
    );
    assert!(matches!(fresh, FirstReturn::Awaiting));
}

#[test]
fn compound_filter_waits_then_yields_less_on_release_and_relaxes_at_rest() {
    let mut track = StepTracking {
        cushion_enabled: true,
        ..Default::default()
    };
    let mut plant = PlantedTransfer {
        step_index: 3,
        swing_foot: 0,
        touchdown_tick: 999,
        previous_impulse_ns: 0.,
        horizontal_adjustment_m: 0.,
        extension_m: 0.,
        minimum_share: 0.,
    };
    let mut observe = |tick, speed, load| {
        plant.previous_impulse_ns = load;
        track
            .return_command(plant, tick, speed, 1., 0.7, || Ok(0.))
            .unwrap()
            .unwrap()
    };
    observe(1000, -0.145, 0.);
    observe(1001, -0.18, 0.);
    for (i, j) in [0.35, 0.03, 0.15, 1.8, 0.25, 0.001].into_iter().enumerate() {
        let out = observe(1002 + i as u64, 0., j);
        assert_eq!(
            (
                out.reaction_filter_adjustment_m,
                out.repeated_reaction_filter_adjustment_m
            ),
            (0., 0.)
        );
    }
    for tick in 1008..1019 {
        assert_eq!(
            observe(tick, 0.04, 0.25).repeated_reaction_filter_adjustment_m,
            0.
        );
    }
    assert!(observe(1019, 0., 0.8).repeated_reaction_filter_adjustment_m < 0.);
    for tick in 1020..1051 {
        observe(tick, 0., 0.8);
    }
    let unload = observe(1051, 0., 0.2);
    let alpha_residual = (-1_f64 / 0.9).exp();
    let expected = 0.001 * 4.5 * 0.5 * 0.6 * alpha_residual;
    assert!((unload.repeated_reaction_filter_adjustment_m - expected).abs() < 1e-14);
    assert_eq!(unload.reaction_filter_adjustment_m, 0.);
    for tick in 1052..1072 {
        observe(tick, 0., 0.2);
    }
    assert!(
        observe(1072, 0., 0.2)
            .repeated_reaction_filter_adjustment_m
            .abs()
            < 1e-12
    );
}

#[test]
fn transferred_stroke_uses_measured_speed_load_and_plant_release() {
    let v = DVec3::new(0.5, 0.08, -0.1);
    let measure = |age, release, com, velocity, j| {
        SettlingSupportAdjustment::measured(age, release, com, velocity, j, 0.8)
    };
    let early = measure(22., 1., -0.12, v, 1.2);
    assert!((early.height_adjustment_m - (0.00005 * 0.12 + 0.000032 * 0.8)).abs() < 1e-15);
    assert_eq!(early.lateral_adjustment_m, 0.);
    let loaded = measure(75., 1., 0.1, v, 0.4);
    assert_eq!(loaded.height_adjustment_m, 0.);
    assert_eq!(loaded.lateral_adjustment_m, -0.033 * 0.08 * 0.5);
    let release = measure(625., 0.5, 0.1, v, 0.4);
    assert_eq!(release.height_adjustment_m, 0.002 * 0.1 * 0.5 * 0.25);
    assert_eq!(
        release.lateral_adjustment_m,
        0.5 * loaded.lateral_adjustment_m
    );
    let clipped = measure(625., 0.5, 0., DVec3::new(0., -20., 20.), 0.8);
    assert_eq!(
        clipped.height_adjustment_m,
        -PLANTED_EXTENSION_M * 0.5 * 0.25
    );
    assert_eq!(clipped.lateral_adjustment_m, 0.004 * 0.5);
    let unloaded = measure(75., 1., 0., v, 0.);
    assert_eq!(unloaded.lateral_adjustment_m, 0.);
    let finished = measure(750., 0., 0., v, 0.8);
    assert_eq!(
        (finished.height_adjustment_m, finished.lateral_adjustment_m),
        (0., 0.)
    );
}

#[test]
fn scoped_cushion_must_also_be_enabled_on_the_following_placement() {
    let mut step = StepTracking {
        previous_rebound: Some(ReboundGains::from_peak(2.5, 1.)),
        ..Default::default()
    };
    assert!(step.following_transfer().is_none());
    step.cushion_enabled = true;
    assert!(step.following_transfer().is_some());
    step.cushion_enabled = false;
    assert!(step.following_transfer().is_none());
    let new_step = StepTracking {
        cushion_enabled: true,
        ..Default::default()
    };
    assert!(new_step.following_transfer().is_none());
}

#[test]
fn measured_overload_controls_return_and_the_next_foot_independently() {
    let weight = 0.8;
    for (multiple, reaction, vertical, lateral) in [
        (1., 0., 0., 0.),
        (1.25, 0.2_f64.sqrt(), 0., 0.5),
        (1.5, 0.4_f64.sqrt(), 0., 1.),
        (2., 0.8_f64.sqrt(), 0., 1.),
        (2.25, 1., 0.5, 1.),
        (2.5, 1., 1., 1.),
        (10., 1., 1., 1.),
    ] {
        let gains = ReboundGains::from_peak(weight * multiple, weight);
        assert!((gains.reaction - reaction).abs() < 1e-14);
        assert!((gains.vertical - vertical).abs() < 1e-14);
        assert!((gains.lateral - lateral).abs() < 1e-14);
    }
    let threshold = StepTracking {
        previous_rebound: Some(ReboundGains::from_peak(weight, weight)),
        cushion_enabled: true,
        ..Default::default()
    };
    assert!(threshold.following_transfer().is_none());
}

#[test]
fn first_compression_sets_a_fractional_delay_before_the_second_pulse_is_filtered() {
    let weight = 0.8;
    for (fraction, expected_ms) in [(0.25, 21.6875), (0.5, 20.75), (1., 17.), (2., 17.)] {
        let first_peak = fraction * PLANTED_MINIMUM_SHARE * weight;
        let mut phase = FirstReturn::default();
        for (tick, impulse) in [first_peak * 0.5, first_peak, 0.01, 0.02, weight * 3., 0.001]
            .into_iter()
            .enumerate()
        {
            phase.observe(tick as u64, impulse, weight, PartialHandoff::Stand);
        }
        let FirstReturn::WatchingRecoil {
            start, delay_ms, ..
        } = phase
        else {
            panic!("unbroken, load-bearing second compression");
        };
        assert_eq!(start, 0);
        assert!((delay_ms - expected_ms).abs() < 1e-14);
        assert_eq!(
            trajectory::ramp(delay_ms.floor() - delay_ms, 0, RISE_MS),
            0.
        );
        assert!(trajectory::ramp(delay_ms.floor() + 1. - delay_ms, 0, RISE_MS) > 0.);
    }
}

#[test]
fn a_missed_observation_cannot_prove_continuous_contact() {
    let mut plant = PlantedTransfer {
        step_index: 0,
        swing_foot: 1,
        touchdown_tick: 0,
        previous_impulse_ns: 0.,
        horizontal_adjustment_m: 0.,
        extension_m: 0.,
        minimum_share: 0.,
    };
    // The pending initial peak, unloading, and reloading all need continuous observations.
    for skip in [3, 4, 5, 7, 20] {
        let mut step = StepTracking {
            cushion_enabled: true,
            ..Default::default()
        };
        for (i, (speed, load)) in [
            (-0.145, 0.),
            (-0.18, 0.),
            (0., 0.4),
            (0., 0.04),
            (0., 1.8),
            (0., 0.3),
            (0., 0.001),
            (0., 0.2),
        ]
        .into_iter()
        .chain(std::iter::repeat_n((0.04, 0.2), 15))
        .enumerate()
        {
            plant.previous_impulse_ns = load;
            let tick = i as u64 + u64::from(i >= skip);
            step.return_command(plant, tick, speed, 1., 0.7, || Ok(0.))
                .unwrap();
        }
        // A skipped solve after independently establishing the return does not
        // erase the accepted overload handed to the next placement.
        assert_eq!(
            matches!(step.first_return, FirstReturn::SettlingAfterReload { .. }),
            skip == 20
        );
        if skip != 20 {
            assert!(matches!(step.first_return, FirstReturn::Ineligible));
        }
    }
}

#[test]
fn rebound_requires_measured_upward_motion_before_the_first_blend() {
    let cutoff = PLANTED_EXTENSION_M / (2. * RISE_MS as f64 * 0.001);
    for (speed, observed_tick, qualified) in [
        (cutoff, 19, false),
        (-2. * cutoff, 19, false),
        (cutoff.next_up(), 19, true),
        (cutoff.next_up(), 20, false),
        (cutoff.next_up(), 12, true),
    ] {
        let mut phase = FirstReturn::WatchingRecoil {
            start: 3,
            delay_ms: 17.5,
            gains: ReboundGains::from_peak(2.5, 1.),
            recoiled: false,
        };
        for tick in 12..=23 {
            phase.observe_recoil(tick, if tick == observed_tick { speed } else { 0. });
        }
        assert_eq!(
            matches!(phase, FirstReturn::SettlingAfterReload { .. }),
            qualified
        );
    }
}

#[test]
fn a_reloading_spike_must_carry_half_the_standing_weight_over_its_loaded_interval() {
    for (tail, accepted) in [(0.375, true), (0.4, true), (0.375 - 1e-12, false)] {
        let mut phase = FirstReturn::default();
        // Four loaded samples at W=1. The weak sample marks the end; its
        // positive impulse must not round a below-threshold interval into a pass.
        for (i, impulse) in [0.5, 0.125, 1., tail, LOADED_IMPULSE_NS]
            .into_iter()
            .enumerate()
        {
            phase.observe(10 + i as u64, impulse, 1., PartialHandoff::Stand);
        }
        assert_eq!(
            matches!(phase, FirstReturn::WatchingRecoil { .. }),
            accepted
        );
    }
}

#[test]
fn a_partial_catch_requires_both_planned_load_and_a_double_weight_peak() {
    // With twelve contiguous loaded ticks, total load at W=1 must reach 2.64.
    // Vary the last fully loaded impulse independently of the reloading peak.
    let phase = |peak, tail, handoff| {
        let mut phase = FirstReturn::Awaiting;
        let loads = [
            0.125,
            0.03125,
            peak,
            0.03125,
            0.03125,
            0.03125,
            0.03125,
            0.03125,
            0.03125,
            0.03125,
            0.03125,
            tail,
            LOADED_IMPULSE_NS,
        ];
        for (tick, load) in loads.into_iter().enumerate() {
            phase.observe(tick as u64, load, 1., handoff);
        }
        phase
    };
    let threshold_tail = PLANTED_MINIMUM_SHARE * 12. - 2.40625;
    let FirstReturn::WatchingRecoil {
        delay_ms, gains, ..
    } = phase(2., threshold_tail, PartialHandoff::Stand)
    else {
        panic!("the first catch carrying the requested load must wait for recoil")
    };
    assert!(!gains.walking_partial);
    let FirstReturn::WatchingRecoil {
        gains: walking,
        delay_ms: walking_delay,
        ..
    } = phase(2., threshold_tail, PartialHandoff::StepThenStand)
    else {
        panic!("a moving partial catch must wait for recoil");
    };
    assert!(walking.walking_partial);
    assert!((walking.reaction - (2. * PLANTED_MINIMUM_SHARE).sqrt()).abs() < 1e-12);
    assert_eq!(walking_delay, delay_ms);
    let FirstReturn::WatchingRecoil { gains: full, .. } =
        phase(6., 0.5, PartialHandoff::StepThenStand)
    else {
        panic!("the full catch is independent of the next swing");
    };
    assert!(!full.walking_partial);
    let FirstReturn::WatchingRecoil {
        delay_ms: cruise_delay,
        gains: cruising,
        ..
    } = phase(2., threshold_tail, PartialHandoff::TwoStepsThenStand)
    else {
        panic!("the two-placement handoff must cushion the qualifying partial catch");
    };
    assert_eq!(cruise_delay, walking_delay);
    assert!(cruising.walking_partial);
    assert_eq!(cruising.reaction, walking.reaction);
    for stand in [
        PartialHandoff::Stand,
        PartialHandoff::StepThenStand,
        PartialHandoff::TwoStepsThenStand,
    ] {
        assert!(matches!(
            phase(2., threshold_tail - 1e-12, stand),
            FirstReturn::Ineligible
        ));
        assert!(matches!(
            phase(2_f64.next_down(), 0.5, stand),
            FirstReturn::Ineligible
        ));
    }
    let FirstReturn::WatchingRecoil {
        gains: sharp,
        delay_ms: moving_delay,
        ..
    } = phase(3., 1.55, PartialHandoff::StepThenStand)
    else {
        panic!("a sharp moving partial catch must wait for recoil");
    };
    assert!(sharp.walking_partial);
    assert_eq!(sharp.reaction, 1.375);
    assert_eq!(moving_delay, 18.25);
    assert!(matches!(
        phase(3., 1.55, PartialHandoff::Continuing),
        FirstReturn::Ineligible
    ));
    assert!(matches!(
        phase(6., 0.5, PartialHandoff::Continuing),
        FirstReturn::WatchingRecoil { .. }
    ));
    let fraction = PLANTED_MINIMUM_SHARE / 0.5;
    assert!((gains.reaction - fraction).abs() < 1e-12);
    assert!((delay_ms - (17. + 5. * (1. - fraction))).abs() < 1e-12);
    assert!(matches!(
        phase(2., threshold_tail - 1e-12, PartialHandoff::Stand),
        FirstReturn::Ineligible
    ));
    assert!(matches!(
        phase(2_f64.next_down(), 0.5, PartialHandoff::Stand),
        FirstReturn::Ineligible
    ));
    let FirstReturn::WatchingRecoil { gains, .. } = phase(4., 0.5, PartialHandoff::Stand) else {
        panic!("the sharper partial catch must also wait for recoil")
    };
    assert_eq!(gains.reaction, 1.5);
}
