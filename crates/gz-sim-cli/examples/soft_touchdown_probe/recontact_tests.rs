// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::recontact_sample::RecontactSample;

fn trial() -> Trial {
    let rows: Vec<_> = (0..1022)
        .map(|tick_ms| {
            let loads = [
                if tick_ms == 3 || tick_ms == 4 {
                    0.
                } else {
                    0.2
                },
                0.55,
            ];
            let points = (0..2)
                .filter(|&f| loads[f] > 0.)
                .map(|foot| Witness {
                    foot,
                    deck: 0,
                    upward_impulse_ns: loads[foot],
                    foot_point_m: [0.; 3],
                    support_point_m: [0.; 3],
                    gap_m: 0.,
                    slip_m_s: [0.1, 0., 0.],
                })
                .collect();
            Observation {
                tick_ms,
                vertical_ground_impulses_ns: loads,
                support_points: Some(points),
                ..Default::default()
            }
        })
        .collect();
    let mut native = vec![Sample::default(); rows.len()];
    for s in &mut native {
        s.mass_kg = 75.;
    }
    Trial {
        native,
        rows,
        liftoff: 1,
        landing: 2,
    }
}
#[test]
fn return_pulses_timestamp_the_same_window_on_both_feet() {
    let mut t = trial();
    t.rows[5].vertical_ground_impulses_ns = [2., 0.25];
    t.rows[6].vertical_ground_impulses_ns = [0.25, 1.];
    for at in [5, 6] {
        let loads = t.rows[at].vertical_ground_impulses_ns;
        for point in t.rows[at].support_points.as_mut().unwrap() {
            point.upward_impulse_ns = loads[point.foot];
        }
    }
    t.rows[5].com_velocity_m_s[2] = 0.1;
    let a = describe(&t, 0).unwrap();
    let j = &a["landing_foot_returns"][0];
    assert_eq!(j["gap_ms"], 2);
    assert_eq!(j["first_1ms"]["start_ms"], 5);
    assert_eq!(j["first_1ms"]["left_right_ns"], json!([2., 0.25]));
    assert_eq!(j["first_20ms"]["end_ms"], 24);
    assert_eq!(a["peak_1ms"]["total_ns"], 2.25);
    assert_eq!(a["peak_1ms"]["vertical_momentum_change_ns"], 7.5);
    assert!((a["integrated_loaded_slip_m"][0].as_f64().unwrap() - 0.0998).abs() < 1e-12);
    t.rows[1001].vertical_ground_impulses_ns[1] = 0.;
    assert_eq!(describe(&t, 0).unwrap()["opposite_open_gap_ms"], 1001);
    t.rows.pop();
    t.rows.pop();
    assert!(describe(&t, 0).is_err());
}
#[test]
fn a_foot_still_airborne_at_one_second_is_an_open_gap() {
    let mut t = trial();
    for row in &mut t.rows[3..] {
        row.vertical_ground_impulses_ns[0] = 0.;
    }
    let v = describe(&t, 0).unwrap();
    assert_eq!(v["landing_open_gap_ms"], 3);
    assert_eq!(v["landing_foot_returns"], json!([]));
    assert_eq!(v["first_second"]["loaded_ms"][0], 1);
    t.rows[7].support_points = None;
    assert!(describe(&t, 0).is_err());
    t.rows[7].support_points = Some(Vec::new());
    assert!(describe(&t, 0).is_err());
    t.landing = 4000;
    assert!(first_unload(&t, 0).is_err());
    t.landing = 3;
    assert!(first_unload(&t, 0).is_err());
    t.landing = 2;
    for r in &mut t.rows {
        r.vertical_ground_impulses_ns[0] = 1.;
    }
    assert!(first_unload(&t, 0).is_err());
}

#[test]
fn step_override_cannot_skip_or_misattribute_its_first_unloaded_interval() {
    let mut a = trial();
    let mut b = trial();
    b.native[4].tilt_rad = 0.01;
    let command = RecontactSample {
        step_index: 5,
        swing_foot: 0,
        touchdown_tick: 2,
        unloaded_tick: 3,
        previous_impulse_ns: 0.,
        horizontal_adjustment_m: 0.,
        height_adjustment_m: 0.001,
        descent_braking_m: 0.,
        withheld_seek_m: 0.,
        reaction_filter_adjustment_m: -0.0003,
        repeated_reaction_filter_adjustment_m: Some(-0.0001),
        minimum_share_adjustment: 0.,
    };
    assert!(comparison("test", 6, 0, &a, &b).is_err());
    b.rows[4].recontact_cushion = Some(command);
    assert!(comparison("test", 6, 0, &a, &b).is_err());
    for i in 5..153 {
        b.rows[i].recontact_cushion = Some(RecontactSample {
            previous_impulse_ns: b.rows[i - 1].vertical_ground_impulses_ns[0],
            ..command
        });
    }
    assert_eq!(
        comparison("test", 6, 0, &a, &b).unwrap()["matched_split_ms"],
        3
    );
    b.rows[6].recontact_cushion = None;
    assert!(comparison("test", 6, 0, &a, &b).is_err());
    b.rows[6].recontact_cushion = Some(RecontactSample {
        previous_impulse_ns: 0.2,
        ..command
    });
    for wrong in [
        RecontactSample {
            repeated_reaction_filter_adjustment_m: Some(f64::NAN),
            ..command
        },
        RecontactSample {
            reaction_filter_adjustment_m: f64::NAN,
            ..command
        },
        RecontactSample {
            horizontal_adjustment_m: 0.001,
            ..command
        },
        RecontactSample {
            minimum_share_adjustment: -0.01,
            ..command
        },
        RecontactSample {
            height_adjustment_m: 0.02,
            ..command
        },
        RecontactSample {
            unloaded_tick: 2,
            ..command
        },
        RecontactSample {
            touchdown_tick: 1,
            ..command
        },
        RecontactSample {
            step_index: 2,
            ..command
        },
        RecontactSample {
            swing_foot: 1,
            ..command
        },
        RecontactSample {
            previous_impulse_ns: 0.1,
            ..command
        },
        RecontactSample {
            height_adjustment_m: f64::NAN,
            ..command
        },
    ] {
        b.rows[4].recontact_cushion = Some(wrong);
        assert!(comparison("test", 6, 0, &a, &b).is_err());
    }
    b.rows[4].recontact_cushion = Some(command);
    a.rows[4].recontact_cushion = Some(command);
    assert!(comparison("test", 6, 0, &a, &b).is_err());
    a.rows[4].recontact_cushion = None;
    b.rows[3].vertical_ground_impulses_ns[0] = 0.5;
    assert!(comparison("test", 6, 0, &a, &b).is_err());
    let bad = Case {
        course: Course::Level,
        ..CASES[0]
    };
    assert!(probe(tempfile::tempdir().unwrap().path(), &bad, false).is_err());
}

#[test]
fn momentum_and_normal_maxima_use_separate_clocks_and_slip_is_impulse_weighted() {
    let mut t = trial();
    for i in 120..140 {
        t.rows[i].vertical_ground_impulses_ns[0] = 1.;
        t.rows[i].support_points.as_mut().unwrap()[0].upward_impulse_ns = 1.;
    }
    for (i, row) in t.rows.iter_mut().enumerate() {
        row.com_velocity_m_s[2] = (i.saturating_sub(399).min(20)) as f64 * 0.003;
    }
    let points = t.rows[2].support_points.as_mut().unwrap();
    let mut other = points[0].clone();
    other.deck = 1;
    other.upward_impulse_ns = 0.05;
    other.slip_m_s = [0.5, 0., 0.];
    points[0].upward_impulse_ns = 0.15;
    points.push(other);
    let a = describe(&t, 0).unwrap();
    assert_eq!(a["peak_20ms"]["start_ms"], 120);
    assert_eq!(a["peak_inferred_20ms"]["start_ms"], 400);
    assert_eq!(a["largest_20ms_disagreement"]["start_ms"], 120);
    assert!((a["integrated_loaded_slip_m"][0].as_f64().unwrap() - 0.0999).abs() < 1e-12);
}

#[test]
fn probe_refuses_to_start_a_branch_without_a_measured_unload() {
    let mut old = trial();
    for r in &mut old.rows {
        r.vertical_ground_impulses_ns[0] = 0.2;
    }
    let temp = tempfile::tempdir().unwrap();
    let path = temp.path().join("candidate");
    let result = simulate(
        &path,
        CASES[0].course,
        CASES[0].step,
        Some((Change::Return, &old)),
    )
    .err()
    .unwrap();
    assert!(result.to_string().contains("never unloaded"));
    assert!(!path.exists());
}

#[test]
fn the_shared_tread_edit_preserves_steady_geometry_and_refuses_a_missing_tile() -> Result<()> {
    let mut sim = physics::load(&Course::Level.world())?;
    physics::edit(&mut sim, TreadChange::Steady)?;
    assert!(physics::edit(&mut sim, TreadChange::Lower).is_err());
    Ok(())
}

#[test]
fn a_later_or_absent_return_cannot_substitute_for_the_first() {
    let a = json!({"landing_foot_returns":[{"first_20ms":{"total_ns":15.0}},{"first_20ms":{"total_ns":36.0}}],
        "peak_20ms":{"total_ns":38.0},"sustained_start_ms":10});
    let mut b = a.clone();
    b["landing_foot_returns"][0]["first_20ms"]["total_ns"] = json!(12.);
    b["peak_20ms"]["total_ns"] = json!(36.);
    assert_eq!(goals(&a, &b)["all_three"], true);
    b["landing_foot_returns"][0]["first_20ms"]["total_ns"] = json!(16.);
    assert_eq!(goals(&a, &b)["all_three"], false);
    b["landing_foot_returns"] = json!([]);
    assert_eq!(
        goals(&a, &b)["lower_combined_20ms_from_first_return"],
        false
    );
    b["sustained_start_ms"] = Value::Null;
    assert_eq!(goals(&a, &b)["sustained_by_400ms"], false);
}
