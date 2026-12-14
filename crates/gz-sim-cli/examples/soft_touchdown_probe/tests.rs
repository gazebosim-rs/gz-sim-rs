// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn historical_reference_requires_the_original_clock_and_both_impulses() {
    let c = &CASES[0];
    let (t, j, w) = (c.first_load_ms, c.impulse_1ms_ns, c.impulse_20ms_ns);
    assert!(c.verify_baseline(t, j, w).is_ok());
    for (tick, first, sum) in [
        (t + 1, j, w),
        (t, j + 0.1, w),
        (t, j, w - 0.1),
        (t, f64::NAN, w),
    ] {
        assert!(c.verify_baseline(tick, first, sum).is_err());
    }
}

#[test]
fn softened_approach_must_follow_matched_liftoff_and_precede_changed_dynamics() {
    fn example() -> Trial {
        Trial {
            native: vec![Sample::default(); 5],
            rows: (10..15)
                .map(|tick_ms| Observation {
                    tick_ms,
                    ..Default::default()
                })
                .collect(),
            liftoff: 11,
            landing: 14,
        }
    }
    let mut a = example();
    let mut b = example();
    b.liftoff += 1;
    assert!(compare_approaches(&a, &b).is_err());
    b.liftoff = a.liftoff;
    assert!(compare_approaches(&a, &b).is_err());
    b.native[1].tilt_rad = 0.01;
    assert!(compare_approaches(&a, &b).is_err());
    b.native[1] = Sample::default();
    b.native[3].tilt_rad = 0.01;
    assert!(compare_approaches(&a, &b).is_err());
    b.rows[4].soft_height_adjustment_m = Some(-0.001);
    assert!(compare_approaches(&a, &b).is_err());
    b.rows[1].soft_height_adjustment_m = Some(-0.001);
    assert!(compare_approaches(&a, &b).is_err());
    b.rows[1].soft_height_adjustment_m = None;
    b.rows[3].soft_height_adjustment_m = Some(-0.001);
    assert_eq!(compare_approaches(&a, &b).unwrap(), (13, 13));
    a.rows[3].soft_height_adjustment_m = Some(-0.001);
    assert!(compare_approaches(&a, &b).is_err());
}

#[test]
fn outgoing_branch_refuses_an_unmatched_or_loaded_intervention_state() -> Result<()> {
    ComputeTaskPool::get_or_init(|| TaskPoolBuilder::new().num_threads(1).build());
    let course = Course::Tracked { seed: 73 };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let initial = robot.sample(&sim, 0)?;
    let mut reference = Trial {
        rows: vec![Observation::read(&sim, &robot, &initial)?],
        native: vec![initial],
        liftoff: 0,
        landing: 1,
    };
    let output = tempfile::tempdir()?;
    // At clock zero no supporting contact has been solved yet.
    let invalid = output.path().join("unloaded");
    let refusal = simulate(&invalid, course, 1, Some((Change::Approach, &reference)))
        .err()
        .unwrap();
    assert!(
        refusal
            .to_string()
            .contains("invalid airborne intervention")
    );
    assert!(!invalid.join("replay/manifest.json").exists());
    reference.landing = 0;
    let invalid = output.path().join("plant-before-contact");
    let refusal = simulate(&invalid, course, 1, Some((Change::Transfer, &reference)))
        .err()
        .unwrap();
    assert!(refusal.to_string().contains("missing double support"));
    assert!(!invalid.join("replay/manifest.json").exists());
    reference.native[0].com_m[0] += 0.01;
    let invalid = output.path().join("mismatch");
    let refusal = simulate(&invalid, course, 1, Some((Change::Approach, &reference)))
        .err()
        .unwrap();
    assert!(
        refusal
            .to_string()
            .contains("changed robot state at tick 0")
    );
    assert!(!invalid.join("replay/manifest.json").exists());
    // A caller retrying into this incomplete branch must preserve its evidence.
    assert!(simulate(&invalid, course, 1, None).is_err());
    assert!(invalid.join("world.sdf").is_file());
    Ok(())
}

#[test]
fn a_pair_requires_complete_contact_windows_and_targets_on_both_branches() {
    fn trial() -> Trial {
        Trial {
            native: vec![Sample::default(); 120],
            rows: (1000..1120)
                .map(|tick_ms| Observation {
                    tick_ms,
                    target_x_m: Some(0.2),
                    vertical_ground_impulses_ns: [0.2, 0.5],
                    ..Default::default()
                })
                .collect(),
            liftoff: 1002,
            landing: 1010,
        }
    }
    let mut a = trial();
    let mut b = trial();
    assert!(comparison(73, 4, 0, &a, &b).is_err());
    b.native[4].tilt_rad = 0.02;
    b.rows[4].soft_height_adjustment_m = Some(-0.001);
    assert!(comparison(73, 4, 0, &a, &b).is_ok());
    a.rows[10].target_x_m = None;
    assert!(comparison(73, 4, 0, &a, &b).is_err());
    a.rows[10].target_x_m = Some(0.2);
    b.rows[10].target_x_m = None;
    assert!(comparison(73, 4, 0, &a, &b).is_err());
    b.rows[10].target_x_m = Some(0.2);
    b.rows[109].tick_ms += 1;
    assert!(b.landing_report(1010, 0).is_err());
    b.rows[109].tick_ms -= 1;
    b.rows[2].tick_ms += 1;
    assert!(b.landing_report(1002, 0).is_err());
    b.rows[12].vertical_ground_impulses_ns[1] = f64::NAN;
    assert!(b.landing_report(1010, 0).is_err());
}
