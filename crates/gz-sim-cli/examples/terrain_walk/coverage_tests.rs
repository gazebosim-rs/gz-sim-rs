// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use serde_json::{Value, json};
use std::{
    collections::HashMap,
    io::{BufRead, BufReader},
};

fn rows(path: PathBuf) -> impl Iterator<Item = Value> {
    BufReader::new(File::open(path).unwrap())
        .lines()
        .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
}

/// Match both lanes and each contact marker with the two original, measured replays.
pub(super) fn verify_comparison_frames(root: &Path) -> Result<()> {
    let mut comparison = rows(root.join("comparison-replay/frames.jsonl")).skip(1);
    let modes = ["sensed", "tracked"];
    let mut originals = modes.map(|m| rows(root.join(m).join("replay/frames.jsonl")).skip(1));
    let mut samples = modes.map(|m| rows(root.join(m).join("trace.jsonl")));
    let results = modes.map(|m| {
        serde_json::from_reader::<_, Value>(File::open(root.join(m).join("result.json")).unwrap())
            .unwrap()
    });
    let mut assigned = HashMap::new();
    let mut names = HashMap::new();
    for ordinal in 1..=521 {
        let packet = comparison.next().unwrap();
        assert_eq!(packet["ordinal"], ordinal);
        let scene: Value = serde_json::from_str(packet["scene"].as_str().unwrap())?;
        let visuals = scene["visuals"].as_array().unwrap();
        let index: HashMap<_, _> = visuals
            .iter()
            .map(|v| (v["name"].as_str().unwrap(), v))
            .collect();
        assert_eq!(index.len(), visuals.len());
        for v in visuals {
            let id = v["id"].as_u64().unwrap();
            let name = v["name"].as_str().unwrap();
            assert_eq!(assigned.entry(id).or_insert_with(|| name.to_owned()), name);
            assert_eq!(*names.entry(name.to_owned()).or_insert(id), id);
        }
        let mut count = 1; // 100 mm scale
        for arm in 0..2 {
            let lane = ["Original", "Tracked"][arm];
            let dy = [0.35, -0.35][arm];
            let src = originals[arm].next().unwrap();
            let native: Value = serde_json::from_str(src["scene"].as_str().unwrap())?;
            assert_eq!(
                (&scene["seconds"], &scene["nanoseconds"]),
                (&native["seconds"], &native["nanoseconds"])
            );
            for v in native["visuals"].as_array().unwrap() {
                let name = v["name"].as_str().unwrap();
                let (name, shift, color) = if let Some(part) =
                    name.strip_prefix("default::humanoid::")
                {
                    let color = if part == "chest::shell" {
                        [json!([0.89, 0.49, 0.18, 1.]), json!([0.10, 0.74, 0.76, 1.])][arm].clone()
                    } else {
                        v["color"].clone()
                    };
                    (format!("default::{lane} {part}::visual"), dy, color)
                } else if arm == 0 {
                    (format!("default::{name}::visual"), 0., v["color"].clone())
                } else {
                    continue;
                };
                let shown = index[name.as_str()];
                let mut expected: [f64; 3] = serde_json::from_value(v["translation"].clone())?;
                expected[1] += shift;
                assert_eq!(shown["translation"], json!(expected));
                assert_eq!(shown["rotation"], v["rotation"]);
                assert_eq!(shown["shape"], v["shape"]);
                assert_eq!(shown["color"], color);
                count += 1;
            }
            let sample = samples[arm].next().unwrap();
            if let Some(step) = sample["foothold"]["step_index"].as_u64() {
                let target = &sample["foothold"]["chosen_x_m"];
                let target_name = format!("default::{lane} step {} target::visual", step + 1);
                let shown = index[target_name.as_str()];
                assert_eq!(shown["translation"][0], *target);
                assert_eq!(shown["color"], json!([1., 0.77, 0.04, 1.]));
                let arrival = format!("default::{lane} step {} touchdown::visual", step + 1);
                let landed = &results[arm]["steps"][step as usize];
                let active = sample["tick"].as_u64() >= landed["first_impact_ms"].as_u64();
                assert_eq!(index.contains_key(arrival.as_str()), active);
                if active {
                    assert_eq!(
                        index[arrival.as_str()]["translation"][0],
                        landed["landing"]["touchdown_x_m"]
                    );
                    assert_eq!(index[arrival.as_str()]["color"], json!([1., 1., 1., 1.]));
                }
                count += 1 + usize::from(active);
            }
        }
        assert_eq!(count, visuals.len());
    }
    assert_eq!(comparison.next().unwrap()["frames"], 521);
    Ok(())
}
#[test]
fn a_paused_tread_edit_changes_only_the_selected_surface() -> Result<()> {
    let mut sim = load(&Course::Level.world())?;
    assert!(changed::edit(&mut sim, TreadChange::Raise).is_err());
    changed::edit(&mut sim, TreadChange::Steady)?;
    let c = Course::Changing {
        change: TreadChange::Raise,
        refresh: true,
    };
    let mut sim = load(&c.world())?;
    let probe = |sim: &Simulation| -> Result<f64> {
        Ok(sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap()
            .terrain_height_at(0.25, 0., 1., 2.)?
            .unwrap())
    };
    let before = probe(&sim)?;
    changed::edit(&mut sim, TreadChange::Raise)?;
    assert!((probe(&sim)? - before - TreadChange::Raise.delta_m()).abs() < 1e-12);
    changed::edit(&mut sim, TreadChange::Lower)?;
    assert!(
        (probe(&sim)? - before - TreadChange::Raise.delta_m() - TreadChange::Lower.delta_m()).abs()
            < 1e-12
    );
    Ok(())
}

/// Use an existing complete native walk to corrupt only the observation or export under test.
pub(super) fn reject_inconsistent_recordings(report: &Report, trace: &[Frame]) -> Result<()> {
    let tmp = tempfile::tempdir()?;
    let frame = soft_replay::Frame::default().finish(Duration::ZERO, 1);
    let first = &trace[..1];
    assert!(comparison_view::capture(report, first, &[]).is_err());
    assert!(
        comparison_view::capture(
            report,
            first,
            &[(String::from("invalid JSON"), String::new())]
        )
        .is_err()
    );
    let mut later = first[0].clone();
    later.robot.time_ns = 1_000_000;
    let other = soft_replay::Frame::default().finish(Duration::from_millis(1), 1);
    assert!(comparison_view::capture(report, first, std::slice::from_ref(&other)).is_err());
    let views = comparison_view::capture(report, first, &[frame])?;
    let later = comparison_view::capture(report, &[later], &[other])?;
    let dst = tmp.path().join("unpaired");
    assert!(comparison_view::write(&dst, &views, &[], Pair::Tracking).is_err());
    assert!(comparison_view::write(&dst, &views, &later, Pair::Tracking).is_err());
    assert!(!dst.exists());
    fs::write(&dst, "occupied")?;
    assert!(comparison_view::write(&dst, &views, &views, Pair::Tracking).is_err());
    assert_eq!(fs::read_to_string(&dst)?, "occupied");
    // Non-generated worlds have measured steps but no sensed target.
    assert!(report.touchdown(0).is_none());
    assert!(report.touchdown(usize::MAX).is_none());

    let pair = trace
        .windows(2)
        .find(|w| (0..2).any(|i| !w[0].robot.loaded[i] && w[1].robot.loaded[i]))
        .unwrap();
    let mut bytes = vec![];
    report.write_touchdowns(&mut bytes, pair)?;
    assert!(!bytes.is_empty());
    for size in [0, bytes.len() - 1] {
        let mut short = vec![0; size];
        assert!(report.write_touchdowns(&mut short[..], pair).is_err());
    }
    // A nontracking physical walk must reject plausible telemetry attached to
    // one of its swinging feet even when its foot and target labels agree.
    use gz_sim_scene::joint_posture::footsteps::{FootholdDecision, TouchdownTracking};
    let mut bad = trace.to_vec();
    let foot = 1;
    let s = bad[1000..2000]
        .iter_mut()
        .find(|s| !s.robot.loaded[foot])
        .unwrap();
    s.foothold = Some(FootholdDecision {
        step_index: 0,
        swing_foot: foot,
        nominal_x_m: 0.12,
        chosen_x_m: 0.12,
        takeoff_z_m: 0.,
        support_z_m: 0.,
        relief_m: 0.,
        lift_height_m: 0.055,
    });
    s.tracking = Some(TouchdownTracking {
        step_index: 0,
        swing_foot: foot,
        chosen_x_m: 0.12,
        foot_x_m: s.robot.foot_centers_m[foot][0],
        foot_velocity_x_m_s: 0.,
        correction_m: 0.002,
    });
    assert!(
        Report::measure(Course::Drop, &bad)
            .unwrap_err()
            .to_string()
            .contains("unexpected touchdown feedback")
    );
    let s = bad.iter_mut().find(|s| s.tracking.is_some()).unwrap();
    s.tracking = None;
    s.soft_touchdown = Some(gz_sim_scene::joint_posture::footsteps::SoftTouchdown {
        step_index: 0,
        swing_foot: foot,
        height_adjustment_m: -0.001,
    });
    assert!(
        Report::measure(Course::Drop, &bad)
            .unwrap_err()
            .to_string()
            .contains("unexpected soft approach")
    );
    let i = bad.iter().position(|s| s.soft_touchdown.is_some()).unwrap();
    for (side, height) in [(1 - foot, -0.001), (foot, f64::NAN)] {
        let command = bad[i].soft_touchdown.as_mut().unwrap();
        command.swing_foot = side;
        command.height_adjustment_m = height;
        assert!(
            Report::measure(Course::Drop, &bad)
                .unwrap_err()
                .to_string()
                .contains("invalid terrain sample")
        );
    }
    Ok(())
}

#[test]
fn softened_walk_rejects_a_stale_or_loaded_surface_reading() -> Result<()> {
    let change = TreadChange::Raise;
    let course = Course::ChangingSoft { change };
    let mut sim = load(&course.world())?;
    let mut trace = Vec::new();
    walk(&mut sim, course, 1500, WalkOptions::default(), |_, f| {
        trace.push(f);
        Ok(())
    })?;
    assert!(changed::first_reading(&trace[..1200], change).is_err());
    let (tick, measured) = changed::first_reading(&trace, change)?;
    assert_eq!(tick, 1459);
    assert!((measured.measured_z_m - 0.010).abs() < 1e-12);
    assert!(changed::first_reading(&trace, TreadChange::Steady).is_err());
    for loaded_tick in [changed::EDIT_MS, tick - 1] {
        trace[loaded_tick].robot.loaded[1] = true;
        assert!(changed::first_reading(&trace, change).is_err());
        trace[loaded_tick].robot.loaded[1] = false;
    }
    let mut invalid = measured;
    invalid.measured_z_m = f64::NAN;
    trace[tick].surface = Some(invalid);
    assert!(changed::first_reading(&trace, change).is_err());
    invalid = measured;
    invalid.queried_x_m += 0.01;
    trace[tick].surface = Some(invalid);
    assert!(changed::first_reading(&trace, change).is_err());
    invalid = measured;
    invalid.planned_z_m += 0.01;
    invalid.measured_z_m += 0.01;
    trace[tick].surface = Some(invalid);
    assert!(changed::first_reading(&trace, change).is_err());
    trace[tick].surface = None;
    trace[tick + 1].surface.as_mut().unwrap().actuator_tick += 1;
    assert!(changed::first_reading(&trace, change).is_err());
    Ok(())
}

#[test]
fn measured_right_foot_rebound_changes_only_the_following_left_transfer() -> Result<()> {
    let course = Course::Cushioned { seed: 1_821_719 };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    fn posture(sim: &Simulation, id: u64) -> &gz_sim_scene::joint_posture::PostureController {
        sim.world().resource::<JointPostures>().get(id).unwrap()
    }
    // The seventh landing has two measured compressions and an upward recoil.
    sim.step_exact(19_900)?;
    let mut yielded = false;
    let mut withdrew = false;
    for _ in 0..175 {
        sim.step_exact(1)?;
        let ctl = posture(&sim, robot.id);
        assert!(ctl.settling_support_adjustment().is_none());
        if let Some(offset) = ctl.repeated_reaction_filter_adjustment_m()
            && offset != 0.
        {
            let cushion = ctl.recontact_cushion().unwrap();
            assert_eq!((cushion.step_index, cushion.swing_foot), (6, 1));
            yielded |= offset > 0.;
            withdrew |= offset < 0.;
        }
    }
    assert!(yielded && withdrew);

    // Before the next foot touches there is no transfer. During touchdown
    // it yields vertically, then damps lateral motion only against measured load.
    sim.step_exact(22_900 - 20_075)?;
    assert!(
        posture(&sim, robot.id)
            .settling_support_adjustment()
            .is_none()
    );
    let mut vertical = false;
    let mut lateral = false;
    for _ in 0..850 {
        sim.step_exact(1)?;
        let ctl = posture(&sim, robot.id);
        if let Some(adjustment) = ctl.settling_support_adjustment() {
            let plant = ctl.planted_transfer().unwrap();
            assert_eq!((plant.step_index, plant.swing_foot), (7, 0));
            vertical |= adjustment.height_adjustment_m > 0.;
            if adjustment.lateral_adjustment_m != 0. {
                assert!(plant.previous_impulse_ns > 0.);
                lateral = true;
            }
        }
    }
    assert!(vertical && lateral);
    assert!(
        posture(&sim, robot.id)
            .settling_support_adjustment()
            .is_none()
    );
    Ok(())
}

#[test]
fn partial_left_return_takes_weight_sooner_with_less_sliding_on_both_feet() -> Result<()> {
    let course = Course::Cushioned { seed: 23_003 };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    const TOUCHDOWN: usize = 22_913;
    sim.step_exact((TOUCHDOWN - 1) as u64)?;
    assert!(!robot.sample(&sim, TOUCHDOWN - 1)?.loaded[0]);

    let mut frames = Vec::new();
    for tick in TOUCHDOWN..=course.ticks() {
        sim.step_exact(1)?;
        frames.push(Frame::observe(&sim, &robot, tick)?);
    }
    assert!(frames[0].robot.loaded[0]);
    let threshold_ns = 0.10 * frames[0].robot.mass_kg * 9.81 * 0.001;
    let support_ms = frames.windows(30).position(|window| {
        window
            .iter()
            .all(|f| f.robot.floor_impulse_ns[0] >= threshold_ns)
    });
    assert_eq!(support_ms, Some(85)); // Published 1.4.0 takes 87 ms.
    assert!(
        frames[..85]
            .iter()
            .any(|f| f.recontact_cushion.is_some_and(|command| {
                command.step_index == 7
                    && command.swing_foot == 0
                    && command
                        .repeated_reaction_filter_adjustment_m
                        .is_some_and(|height| height != 0.)
            }))
    );

    let loads = read_landing_loads(&frames)?;
    assert_impacts(&loads[..1000], EIGHTH_IMPACTS_NS);
    // An earlier trial slid farther after the first second.
    let [left, right] = sliding_mm(&loads);
    assert!(left < 25.362855 && right < 8.008750, "{left}, {right}");
    Ok(())
}

#[derive(serde::Deserialize)]
struct LandingLoad {
    upward_impulse_ns: [f64; 2],
    loaded_slip_m_s: [f64; 2],
}

fn read_landing_loads(frames: &[Frame]) -> Result<Vec<LandingLoad>> {
    let mut rows = Vec::new();
    measure::write_loads(&mut rows, frames, Pair::Cushioned)?;
    Ok(serde_json::Deserializer::from_slice(&rows)
        .into_iter::<LandingLoad>()
        .collect::<std::result::Result<_, _>>()?)
}

// Native 1.4.0 limits for 1 and 20 ms windows, in left/right/combined order.
const EIGHTH_IMPACTS_NS: [[f64; 3]; 2] = [
    [1.8860134478169241, 0.8806098910581903, 2.67827129873921],
    [12.533620060100974, 15.259411759629216, 19.031527127600214],
];

fn assert_impacts(loads: &[LandingLoad], limits: [[f64; 3]; 2]) {
    for (width, limits) in [1, 20].into_iter().zip(limits) {
        let mut peaks = [0.0_f64; 3];
        for window in loads.windows(width) {
            let [left, right] = [0, 1].map(|side| {
                window
                    .iter()
                    .map(|row| row.upward_impulse_ns[side])
                    .sum::<f64>()
            });
            for (peak, measured) in peaks.iter_mut().zip([left, right, left + right]) {
                *peak = peak.max(measured);
            }
        }
        for (side, (measured, limit)) in peaks.into_iter().zip(limits).enumerate() {
            assert!(
                measured <= limit + 1e-12,
                "{width} ms channel {side}: {measured} > {limit}"
            );
        }
    }
}

fn sliding_mm(loads: &[LandingLoad]) -> [f64; 2] {
    // Each public interval spans 1 ms. Integrating m/s in ms gives mm.
    [0, 1].map(|foot| loads.iter().map(|row| row.loaded_slip_m_s[foot]).sum())
}

#[test]
fn partial_return_before_another_step_preserves_both_feet_through_the_next_landing() -> Result<()> {
    let course = Course::FollowThrough {
        seed: 23_003,
        cushioned: true,
        extra_steps: 1,
    };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let threshold_ns = 0.10 * robot.sample(&sim, 0)?.mass_kg * 9.81 * 0.001;
    let mut touchdown = [None; 2];
    let mut eighth_knee_active = false;
    let mut first_bracing_roll = None;
    let mut max_bracing_roll_rad = 0_f64;
    let mut max_bracing_stroke_m = 0_f64;
    let end = course.ticks();
    let mut loads = Vec::with_capacity(end + 1);
    for tick in 0..=end {
        if tick > 0 {
            sim.step_exact(1)?;
        }
        let frame = Frame::observe(&sim, &robot, tick)?;
        if frame.recontact_cushion.is_some_and(|c| {
            c.step_index == 7
                && c.swing_foot == 0
                && c.repeated_reaction_filter_adjustment_m
                    .is_some_and(|h| h != 0.)
        }) {
            eighth_knee_active = true;
        }
        if let Some(motor) = frame.walking_support_adjustment {
            assert_eq!((motor.step_index, motor.bracing_foot), (8, 0));
            max_bracing_stroke_m = max_bracing_stroke_m.max(motor.leg_shortening_m);
            if motor.ankle_roll_adjustment_rad != 0. {
                first_bracing_roll.get_or_insert(tick);
                max_bracing_roll_rad =
                    max_bracing_roll_rad.max(motor.ankle_roll_adjustment_rad.abs());
            }
        }
        if let Some(transfer) = frame.planted_transfer
            && matches!(transfer.step_index, 7 | 8)
        {
            let index = usize::from(transfer.step_index) - 7;
            assert_eq!(transfer.swing_foot, index);
            let first = touchdown[index].get_or_insert(transfer.touchdown_tick as usize);
            assert_eq!(*first, transfer.touchdown_tick as usize);
        }
        loads.push(LandingLoad {
            upward_impulse_ns: frame.robot.floor_impulse_ns,
            loaded_slip_m_s: frame.loaded_slip_m_s(),
        });
    }

    assert!(eighth_knee_active);
    let ninth_touchdown = touchdown[1].expect("missing right touchdown");
    assert!(first_bracing_roll.is_some_and(|tick| tick < ninth_touchdown));
    assert!(max_bracing_stroke_m > 0.0001 && max_bracing_roll_rad > 0.001);

    // Each landing window starts at its own first measured ground contact.
    let ninth_impacts_ns = [
        [0.7724915004714663, 0.7820542306688567, 1.2621326692148789],
        [14.313780600418584, 14.721198443843544, 15.835897984186811],
    ];
    for (foot, limits, slip_limits_mm, max_hold_delay_ms) in [
        (
            0,
            EIGHTH_IMPACTS_NS,
            [25.357957549816053, 0.1582670112813315],
            83, // The released controller takes 87 ms on this continuing left step.
        ),
        (
            1,
            ninth_impacts_ns,
            [2.5784884848927563, 4.4477239971228695],
            20, // The released controller takes 21 ms on the following right step.
        ),
    ] {
        let tick = touchdown[foot].expect("missing measured touchdown");
        assert!(loads[tick - 1].upward_impulse_ns[foot] <= 0.001);
        assert!(loads[tick].upward_impulse_ns[foot] > 0.001);
        let second = &loads[tick..tick + 1000];
        let hold = second[..400]
            .windows(30)
            .position(|window| {
                window
                    .iter()
                    .all(|r| r.upward_impulse_ns[foot] >= threshold_ns)
            })
            .expect("landing foot did not sustain weight");
        assert!(
            hold <= max_hold_delay_ms,
            "foot {foot} took {hold} ms to hold weight"
        );
        assert_impacts(second, limits);
        for (slide, limit) in sliding_mm(second).into_iter().zip(slip_limits_mm) {
            assert!(
                slide <= limit + 1e-9,
                "foot {foot} landing: {slide} > {limit} mm"
            );
        }
    }
    // Peak reactions and loaded travel can worsen during the next swing or after landing.
    assert_impacts(
        &loads,
        [
            [6.27258175666036, 6.386600486091293, 12.659182242751653],
            [16.03681698916933, 16.505530045537935, 29.072139704323163],
        ],
    );
    for (slide, limit) in sliding_mm(&loads)
        .into_iter()
        .zip([83.39391005739898, 52.041606214482634])
    {
        assert!(slide <= limit + 1e-9, "whole walk: {slide} > {limit} mm");
    }
    Ok(())
}

#[test]
fn two_remaining_placements_take_weight_sooner_and_preserve_the_next_two_landings() -> Result<()> {
    let course = Course::FollowThrough {
        seed: 23_003,
        cushioned: true,
        extra_steps: 2,
    };
    let mut sim = physics::load(&course.world())?;
    let (robot, _) = physics::bind(&mut sim, course)?;
    let threshold_ns = 0.10 * robot.sample(&sim, 0)?.mass_kg * 9.81 * 0.001;
    // Native 2.0.0 physics and the current main baseline on the same clock and terrain.
    let mut previous = 0;
    for (i, tick) in [2056, 4981, 7998, 11013, 14023, 17038, 19942]
        .into_iter()
        .enumerate()
    {
        sim.step_exact((tick - 1 - previous) as u64)?;
        let foot = 1 - i % 2;
        assert!(!robot.sample(&sim, tick - 1)?.loaded[foot]);
        sim.step_exact(1)?;
        assert!(robot.sample(&sim, tick)?.loaded[foot]);
        previous = tick;
    }
    let start = 22_912;
    sim.step_exact((start - previous) as u64)?;
    let mut touchdowns = [None; 3];
    let mut loaded = Vec::new();
    let mut peak_anchor = 0_f64;
    let mut peak_brace = 0_f64;
    for tick in start..=course.ticks() {
        if tick > start {
            sim.step_exact(1)?;
        }
        let frame = Frame::observe(&sim, &robot, tick)?;
        if let Some(plant) = frame.planted_transfer
            && (7..=9).contains(&plant.step_index)
        {
            touchdowns[usize::from(plant.step_index) - 7]
                .get_or_insert(plant.touchdown_tick as usize);
        }
        if let Some(command) = frame.footprint_support_adjustment {
            assert_eq!((command.step_index, command.swing_foot), (9, 0));
            assert!(command.handoff_peak_speed_m_s > 0.00125 / 0.044);
            peak_anchor =
                peak_anchor.max(command.anchor_offset_m[0].hypot(command.anchor_offset_m[1]));
            peak_brace = peak_brace.max(command.bracing_leg_shortening_m);
        }
        loaded.push(LandingLoad {
            upward_impulse_ns: frame.robot.floor_impulse_ns,
            loaded_slip_m_s: frame.loaded_slip_m_s(),
        });
    }
    assert_eq!(touchdowns[0], Some(22_913));
    assert!(peak_anchor > 0. && peak_brace > 0.);
    let limits = [
        (
            83,
            EIGHTH_IMPACTS_NS,
            [25.35795754981605, 0.1582670112813315],
        ),
        (
            20,
            [
                [0.7724915004714663, 0.7820542306688567, 1.2621326692148789],
                [14.313780600418584, 14.721198443843543, 15.835897984186811],
            ],
            [2.578488484892756, 4.4477239971228695],
        ),
        (
            62,
            [
                [0.7307878066453006, 0.7979623057912465, 1.1589078283094554],
                [14.564215632013617, 14.363086282371347, 16.89718302994423],
            ],
            [4.607930139355707, 3.0458953572212524],
        ),
    ];
    for (i, (delay, peak, slide)) in limits.into_iter().enumerate() {
        let idx = touchdowns[i].expect("missing measured landing") - start;
        let foot = i % 2;
        assert!(loaded[idx - 1].upward_impulse_ns[foot] <= 0.001);
        let second = &loaded[idx..idx + 1000];
        assert!(second[0].upward_impulse_ns[foot] > 0.001);
        let hold = second[..400]
            .windows(30)
            .position(|w| w.iter().all(|a| a.upward_impulse_ns[foot] >= threshold_ns));
        assert!(
            hold.is_some_and(|t| t <= delay),
            "landing {} support onset {hold:?}",
            i + 8
        );
        assert_impacts(second, peak);
        for (actual, limit) in sliding_mm(second).into_iter().zip(slide) {
            assert!(actual <= limit + 1e-9);
        }
    }
    Ok(())
}

#[path = "long_support_tests.rs"]
mod long_support_tests;
