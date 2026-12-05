// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn intervals_are_half_open_and_must_fit_the_run() {
    for s in ["3", "x..4", "3..x", "4..3", "4..4"] {
        assert!(s.parse::<Window>().is_err());
    }
    let mut a = Args::parse_from([
        "walk",
        "out",
        "--continuous",
        "--ticks",
        "10",
        "--landing-window",
        "1..10",
    ]);
    assert!(validate(&a).is_err());
    a.reference_substeps = 2;
    validate(&a).unwrap();
    a.ticks = 9;
    assert!(validate(&a).is_err());
    assert!(
        Args::try_parse_from(["walk", "out", "--auto-landing", "--landing-window", "1..2"])
            .is_err()
    );
}

#[test]
fn airborne_foot_anticipates_contact_then_releases_its_budget() {
    let mut foot = Foot::default();
    assert!(!foot.refine(0., true));
    for _ in 0..5 {
        assert!(!foot.refine(0.0001, false));
    }
    assert!(!foot.refine(0.010, false));
    assert!(!foot.refine(0.015, false));
    assert!(foot.refine(0.001, false));
    assert!(!foot.refine(0.001, false));
    for _ in 0..10 {
        assert!(foot.refine(0., true));
    }
    assert!(!foot.refine(0., true));
    assert!(!foot.refine(0.02, false));
    assert!(foot.refine(0.002, false));
}

#[test]
fn clearance_accounts_for_sole_rotation_and_finite_platform_edges() -> Result<()> {
    let mut state = gz_physics::BodyState {
        position: [0.4, 0., 0.060],
        velocity: [0.; 3],
        orientation: DQuat::IDENTITY.to_array(),
        angular_velocity: [0.; 3],
    };
    assert!((gap(state, 0.)? - 0.010).abs() < 1e-10);
    assert!((gap(state, 5.)? - 0.005).abs() < 1e-10);
    assert!((gap(state, 5.25)? - 0.00475).abs() < 1e-10);
    state.position[1] = 0.9;
    assert!((gap(state, 5.)? - 0.010).abs() < 1e-10);
    state.orientation = DQuat::from_rotation_y(0.4).to_array();
    assert_eq!(gap(state, 5.)?, 0.);
    Ok(())
}

#[test]
fn percentiles_use_nearest_rank_with_separate_clocks() {
    let value = timings(&[(4, 30), (1, 10), (1, 20)]);
    assert_eq!(value["ordinary"]["total_ns"], 30);
    assert_eq!(value["all"]["p95_ns"], 30);
    assert_eq!(value["refined"]["ticks"], 1);
    assert!(timings(&[])["all"]["p50_ns"].is_null());
}

#[test]
fn long_refinement_keeps_physical_events_and_the_end_of_the_recording() {
    let args = Args::parse_from([
        "walk",
        "out",
        "--ticks",
        "119999",
        "--push-at",
        "103781",
        "--push-ticks",
        "80",
        "--auto-transfer",
        "--continuous",
        "--reference-substeps",
        "4",
    ]);
    let mut frames = Vec::new();
    let events = [113307, 115309, 118303];
    for tick in 0..=args.ticks {
        if record_frame(&args, tick, 4, events.contains(&tick), frames.len()) {
            frames.push(tick);
        }
    }
    assert!(frames.len() <= 4096);
    assert!(frames.len() > 4000);
    for tick in (0..=args.ticks)
        .step_by(40)
        .chain([args.push_at, args.push_at + args.push_ticks, args.ticks])
        .chain(events)
    {
        assert!(frames.binary_search(&tick).is_ok(), "missing frame {tick}");
    }
    assert!(frames.contains(&1));
}
