// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn three_remaining_placements_take_weight_earlier_without_harder_later_landings() -> Result<()> {
    let course = Course::FollowThrough {
        seed: 23003,
        cushioned: true,
        extra_steps: 3,
    };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let threshold = 0.10 * robot.sample(&sim, 0)?.mass_kg * 9.81 * 0.001;
    let start = 22_912;
    sim.step_exact(start as u64)?;
    let mut loads = Vec::new();
    let mut touchdowns = [None; 4];
    let mut peak_roll = 0.0_f64;
    for tick in start..=course.ticks() {
        if tick > start {
            sim.step_exact(1)?;
        }
        let frame = Frame::observe(&sim, &robot, tick)?;
        if let Some(transfer) = frame.planted_transfer
            && transfer.step_index >= 7
        {
            touchdowns[usize::from(transfer.step_index) - 7]
                .get_or_insert(transfer.touchdown_tick as usize);
        }
        if let Some(command) = frame.footprint_support_adjustment
            && command.follow_through
        {
            assert_eq!((command.step_index, command.swing_foot), (10, 1));
            assert_eq!(command.anchor_xy_m, None);
            assert_eq!(command.bracing_leg_shortening_m, 0.);
            peak_roll = peak_roll.max(command.swing_ankle_roll_adjustment_rad.abs());
        }
        loads.push(LandingLoad {
            upward_impulse_ns: frame.robot.floor_impulse_ns,
            loaded_slip_m_s: frame.loaded_slip_m_s(),
        });
    }
    assert_eq!(touchdowns[0], Some(start + 1));
    assert!(peak_roll > 0.);
    // Per-foot and simultaneous two-foot limits from main 01ef2cfa at this walk length.
    let bounds = [
        (
            83,
            [
                [1.8860134478169241, 0.8806098910581903, 2.67827129873921],
                [12.533620060100974, 15.259411759629216, 19.03152712760022],
            ],
            [25.357957549816053, 0.1582670112813315],
        ),
        (
            20,
            [
                [0.7724915004714663, 0.7820542306688567, 1.2621326692148789],
                [14.313780600418582, 14.721198443843544, 15.835897984186811],
            ],
            [2.5784884848927563, 4.447723997122857],
        ),
        (
            62,
            [
                [0.7307878066453006, 0.7979623057912465, 1.1589078283094554],
                [14.564215632013617, 14.363086282371349, 16.897183029944227],
            ],
            [4.607930139355702, 3.0458953572212537],
        ),
        (
            37,
            [
                [0.7462843090782205, 0.7839813948707448, 1.176123832402443],
                [13.74183744252491, 14.74885196129029, 15.857797359635306],
            ],
            [5.811551338365521, 0.4178556892234197],
        ),
    ];
    for (i, (latest_hold, impacts, slide)) in bounds.into_iter().enumerate() {
        let t = touchdowns[i].expect("missing touchdown") - start;
        let side = i % 2;
        assert!(loads[t - 1].upward_impulse_ns[side] <= 0.001);
        assert!(loads[t].upward_impulse_ns[side] > 0.001);
        let window = &loads[t..t + 1000];
        let onset = window
            .windows(30)
            .position(|w| w.iter().all(|r| r.upward_impulse_ns[side] >= threshold));
        assert!(
            onset.is_some_and(|n| n <= latest_hold),
            "placement {} hold {onset:?}",
            i + 8
        );
        assert_impacts(window, impacts);
        for (actual, limit) in sliding_mm(window).into_iter().zip(slide) {
            assert!(
                actual <= limit + 1e-9,
                "placement {} travel {actual} > {limit} mm",
                i + 8
            );
        }
    }
    Ok(())
}
