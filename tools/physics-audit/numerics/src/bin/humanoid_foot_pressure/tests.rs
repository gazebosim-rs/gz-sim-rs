// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
const WORLD: &[u8]=br#"<world><physics><max_step_size>0.001</max_step_size></physics><plugin><force link="default::humanoid::chest" begin_tick="3380" end_tick="3460" xyz="0 -60 0"/></plugin></world>"#;

#[test]
fn authored_world_binds_force_and_impulse_clock_even_if_both_lanes_agree() {
    verify_world(WORLD).unwrap();
    let xml = std::str::from_utf8(WORLD).unwrap();
    for (from, to) in [
        ("0.001", "0.004"),
        ("0.001", "bad"),
        ("3380", "3350"),
        ("0 -60 0", "60 0 0"),
        ("chest", "head"),
        ("3460", "3560"),
        ("<force ", "<ignore/> <ignored "),
        ("<force ", "<force/> <force "),
        ("<physics>", "<max_step_size>0.001</max_step_size><physics>"),
    ] {
        assert!(verify_world(xml.replace(from, to).as_bytes()).is_err());
    }
}

fn point(step: usize, x: f64, impulse: f64, normal: f64, surface: Surface) -> Point {
    Point {
        substep: step,
        foot: Side::Right,
        surface,
        world_m: [x, 0.30, 0.005],
        normal_z_on_foot: normal,
        normal_impulse_ns: impulse,
    }
}

fn fixture() -> (Sample, Pressure) {
    let mut s = Sample {
        tick: 4,
        floor_impulse_ns: [0., 1.],
        sill_impulse_ns: [0., 3.],
        ..Default::default()
    };
    s.foot_centers_m[1] = [0.16, 0.30, 0.05];
    let p = Pressure {
        tick: 4,
        substeps: 4,
        foot_orientations_xyzw: [
            DQuat::IDENTITY.to_array(),
            DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2).to_array(),
        ],
        cop_world_m: [None, Some([0.175, 0.30, 0.005])],
        points: vec![
            point(0, 0.1, 2., 0.5, Surface::Floor),
            point(2, 0.2, 3., 1., Surface::Sill),
            point(3, 99., 2., -1., Surface::Sill),
        ],
    };
    (s, p)
}

#[test]
fn unequal_vertical_loads_on_different_native_steps_define_the_sole_center() {
    let (s, p) = fixture();
    let [left, right] = audit_sample(&s, &p, 4, 4).unwrap();
    assert_eq!(left.world, None);
    assert_eq!(right.load, [1., 3.]);
    let xy = right.local_xy.unwrap();
    assert!(xy.distance(DVec2::new(0., -0.015)) < TOL);
    for change in [0.15, 0.2] {
        let (_, mut bad) = fixture();
        bad.cop_world_m[1].as_mut().unwrap()[0] = change;
        assert!(audit_sample(&s, &bad, 4, 4).is_err());
    }
}

#[test]
fn missing_or_stale_loads_and_mismatched_clocks_fail() {
    let (s, p) = fixture();
    assert!(audit_sample(&s, &p, 3, 4).is_err());
    assert!(audit_sample(&s, &p, 4, 1).is_err());
    for defect in 0..12 {
        let (mut s, mut p) = fixture();
        match defect {
            0 => p.cop_world_m[0] = Some([0.; 3]),
            1 => p.cop_world_m[1] = None,
            2 => p.points[0].substep = 4,
            3 => p.points[0].normal_impulse_ns = -1.,
            4 => p.points[0].normal_z_on_foot = -1.1,
            5 => p.points.truncate(1),
            6 => p.foot_orientations_xyzw[0] = [0.; 4],
            7 => s.sill_impulse_ns[1] = 2.,
            8 => p.points[0].foot = Side::Left,
            9 => p.points[1].world_m[0] -= 0.76,
            10 => s.foot_centers_m[1][1] += 0.3,
            _ => p.tick = 3,
        }
        assert!(audit_sample(&s, &p, 4, 4).is_err(), "defect {defect}");
    }
}

#[test]
fn schedules_bind_native_cuts_to_the_end_of_each_observed_interval() {
    let schedule = |start, end, refined_ticks, native_solves| {
        Some(Schedule {
            refined_intervals: vec![Interval { start, end }],
            refined_ticks,
            native_solves,
        })
    };
    assert_eq!(
        cuts("continuous_fine", None, 5).unwrap(),
        [0, 4, 4, 4, 4, 4]
    );
    assert_eq!(
        cuts("auto_transfer", schedule(1, 3, 2, 11), 5).unwrap(),
        [0, 1, 4, 4, 1, 1]
    );
    for s in [
        schedule(4, 4, 0, 5),
        schedule(3, 7, 4, 17),
        schedule(1, 3, 2, 9),
        schedule(1, 3, 3, 11),
        schedule(0, 5, 5, 20),
        Some(Schedule {
            refined_intervals: vec![],
            refined_ticks: 0,
            native_solves: 5,
        }),
        None,
    ] {
        assert!(cuts("auto_transfer", s, 5).is_err());
    }
    let overlap = Some(Schedule {
        refined_intervals: vec![Interval { start: 0, end: 3 }, Interval { start: 2, end: 4 }],
        refined_ticks: 4,
        native_solves: 17,
    });
    assert!(cuts("auto_transfer", overlap, 5).is_err());
    assert!(cuts("continuous_fine", schedule(1, 2, 1, 8), 5).is_err());
}

fn crossing() -> (Receipt, Lane) {
    let landings = vec![3500, 10500, 17500, 24500];
    let receipt = Receipt {
        foot_pressure_policy: "auto_transfer".into(),
        dynamic_solves: END,
        continuous: true,
        reference_substeps: 4,
        push_at: PUSH,
        push_ticks: 80,
        push_n: -60.,
        height_mm: 5,
        steps: 4,
        crossed: true,
        recovered: true,
        terminal_double_support_ticks: END - STRIDE_END,
        first_fall: None,
        placements: landings
            .iter()
            .map(|&t| Placement {
                landing_tick: Some(t),
            })
            .collect(),
    };
    let supported = Foot {
        load: [0., 0.02],
        world: Some(DVec3::ZERO),
        local_xy: Some(DVec2::ZERO),
    };
    let samples = (0..=END)
        .map(|t| {
            let mut sample = Sample {
                tick: t,
                pelvis_height_m: 1.,
                rear_sole_x_m: [0.2; 2],
                ..Default::default()
            };
            let mut feet = [supported; 2];
            if t <= STRIDE_END {
                feet[0] = Foot::default();
                if t < 3500 {
                    feet[1] = Foot::default();
                } else if t < 4000 {
                    feet[1].load = [0.02, 0.02];
                } else {
                    feet[1].load = [0.02, 0.];
                }
                sample.velocity_m_s[0] = if t < 3800 { -0.02 } else { 0.02 };
            }
            Observation { sample, feet }
        })
        .collect();
    (
        receipt,
        Lane {
            world: WORLD.to_vec(),
            samples,
            points: 100,
            native_solves: 100,
            landings,
            terminal_balanced_ticks: END - STRIDE_END,
        },
    )
}

#[test]
fn balance_receipt_requires_observed_landings_double_support_and_no_fall() {
    let (mut r, mut lane) = crossing();
    let (ticks, balanced) = verify_outcome(&r, &lane.samples).unwrap();
    assert_eq!(ticks, lane.landings);
    assert_eq!(balanced, r.terminal_double_support_ticks);
    r.placements[1].landing_tick = Some(100);
    assert!(verify_outcome(&r, &lane.samples).is_err());
    r.placements[1].landing_tick = Some(10500);
    lane.samples[10500].feet[0].load = [0., 0.];
    assert!(verify_outcome(&r, &lane.samples).is_err());
    r.terminal_double_support_ticks = END - 10500;
    assert!(verify_outcome(&r, &lane.samples).is_err());
    r.placements[1].landing_tick = Some(10501);
    lane.samples[17].sample.other_support_impulse_ns = LOADED + 0.01;
    assert!(verify_outcome(&r, &lane.samples).is_err());
    assert!(verify_outcome(&r, &[]).is_err());
}

#[test]
fn pressure_motion_comparison_excludes_flight_and_keeps_the_two_foot_frames_separate() {
    let (_, a) = crossing();
    let (_, mut b) = crossing();
    for r in &mut b.samples[3800..=STRIDE_END] {
        r.feet[1].world = Some(DVec3::new(1.0, 0., 0.));
        r.feet[1].local_xy = Some(DVec2::new(0., 0.01));
    }
    b.samples[3600].feet[1] = Foot::default();
    let v = report::compare(&a, &b).unwrap();
    assert_eq!(v["adaptive"]["right_shared_load_10ms_tick"], 3500);
    assert_eq!(v["adaptive"]["body_forward_recovery_50ms_tick"], 3800);
    assert_eq!(v["continuous_fine"]["right_floor_only_50ms_tick"], 4000);
    assert_eq!(
        v["first_stride_difference"][1]["cop_world_xy_difference_mm"]["p95"],
        1000.
    );
    assert_eq!(
        v["first_stride_difference"][1]["cop_sole_xy_difference_mm"]["p95"],
        10.
    );
    assert_eq!(v["first_stride_difference"][1]["only_one_loaded_ticks"], 1);
    assert!(v["first_stride_difference"][0]["cop_sole_xy_difference_mm"].is_null());
    assert!(v["snapshots"][0]["adaptive"]["combined_cop_x_m"].is_null());
    b.world.push(1);
    assert!(report::compare(&a, &b).is_err());
}

#[test]
fn missing_support_transfer_or_balance_reversal_is_refused() {
    let (_, a) = crossing();
    let (_, mut b) = crossing();
    for r in &mut b.samples[..=STRIDE_END] {
        r.sample.velocity_m_s[0] = -0.020;
    }
    assert!(report::compare(&a, &b).is_err());
    for r in &mut b.samples[..=STRIDE_END] {
        r.sample.velocity_m_s[0] = 0.020;
    }
    assert!(report::compare(&a, &b).is_err());
    for r in &mut b.samples[..=STRIDE_END] {
        r.feet[1].load[0] = 0.;
    }
    assert!(report::compare(&a, &b).is_err());
    for r in &mut b.samples[..=STRIDE_END] {
        r.feet[1].load[1] = 0.;
    }
    assert!(report::compare(&a, &b).is_err());
}
