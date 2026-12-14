// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn trial() -> Trial {
    let rows: Vec<_> = (1000..1429)
        .map(|tick_ms| Observation {
            tick_ms,
            target_x_m: Some(0.5),
            foot_positions_m: [[0.41, 0.1, 0.052], [0.5, -0.1, 0.052]],
            vertical_ground_impulses_ns: [0.6, 0.1],
            ..Default::default()
        })
        .collect();
    Trial {
        native: vec![Sample::default(); rows.len()],
        rows,
        liftoff: 1002,
        landing: 1010,
    }
}

#[test]
fn a_late_release_is_visible_even_after_sustained_transfer() -> Result<()> {
    let mut sample = trial();
    // Sustained load is reached early. Lose it again immediately before the
    // end of the window, then return exactly on the final observed tick.
    sample.rows[408].vertical_ground_impulses_ns[1] = 0.;
    sample.rows[409].foot_positions_m[1][2] += 0.002;
    sample.rows[428].vertical_ground_impulses_ns[1] = 1.1;
    sample.rows.push(Observation {
        tick_ms: 1429,
        vertical_ground_impulses_ns: [0.7, 0.],
        ..sample.rows[428].clone()
    });
    let report = describe(&sample, 1)?;
    assert_eq!(report["remainder_of_step"]["start_ms"], 1410);
    assert_eq!(report["remainder_of_step"]["end_ms_inclusive"], 1429);
    assert_eq!(report["remainder_of_step"]["loaded_ms"], json!([20, 19]));
    let right = &report["feet"][1];
    assert_eq!(right["transfer"]["sustained_start_offset_ms"], 0);
    assert_eq!(right["transfer"]["reload_count"], 0);
    assert_eq!(right["reload_offsets_ms"], json!([399]));
    assert_eq!(right["continuity"]["unloaded_ms"], 1);
    let pulse = right["continuity"]["worst_reload_20ms_ns"]
        .as_f64()
        .unwrap();
    assert!((pulse - 3.).abs() < 1e-12);
    let drift = right["max_displacement_from_touchdown_m"].as_f64().unwrap();
    assert!((drift - 0.002).abs() < 1e-12);
    assert_eq!(report["feet"][0]["reload_offsets_ms"], json!([]));
    assert_eq!(report["first_400_ms"]["loaded_ms"], json!([400, 399]));
    Ok(())
}

#[test]
fn incomplete_or_corrupt_reload_tails_cannot_seal_a_transfer() {
    let mut t = trial();
    // The extra 19 ticks cover the last possible 20 ms reload. A hole
    // beyond them could still hide an unloading before the next gait cycle.
    t.rows.push(Observation {
        tick_ms: 1430,
        ..t.rows[428].clone()
    });
    assert!(describe(&t, 1).is_err());
    t.rows.pop();
    t.rows[10].target_x_m = None;
    assert!(describe(&t, 1).is_err());
    t.rows[10].target_x_m = Some(0.5);
    t.rows[30].tick_ms += 1;
    assert!(describe(&t, 1).is_err());
    t.rows[30].tick_ms -= 1;
    t.rows[428].tick_ms += 1;
    assert!(describe(&t, 1).is_err());
    t.rows[428].tick_ms -= 1;
    t.rows[428].vertical_ground_impulses_ns[1] = f64::NAN;
    assert!(describe(&t, 1).is_err());
    t.rows[428].vertical_ground_impulses_ns[1] = 0.;
    t.rows[409].foot_positions_m[0][2] = f64::NAN;
    assert!(describe(&t, 1).is_err());
    t.rows.pop();
    assert!(describe(&t, 1).is_err());
}

#[test]
fn a_planted_pair_requires_the_same_first_load_and_a_later_native_command() {
    use gz_sim_scene::joint_posture::footsteps::PlantedTransfer;
    let mut a = trial();
    let mut b = trial();
    let case = &CASES[0];
    b.landing += 1;
    assert!(comparison(case, 1, &a, &b).is_err());
    b.landing = a.landing;
    b.native[10].tilt_rad = 0.1;
    assert!(comparison(case, 1, &a, &b).is_err());
    b.native[10].tilt_rad = 0.;
    b.native[11].tilt_rad = 0.1;
    assert!(comparison(case, 1, &a, &b).is_err());
    let command = PlantedTransfer {
        step_index: 4,
        swing_foot: 1,
        touchdown_tick: 1010,
        previous_impulse_ns: 0.1,
        horizontal_adjustment_m: 0.,
        minimum_share: 0.1,
        extension_m: 0.001,
    };
    b.rows[11].planted_transfer = Some(command);
    let pair = comparison(case, 1, &a, &b).unwrap();
    assert_eq!(pair["first_planted_command_ms"], 1011);
    assert_eq!(pair["last_identical_native_ms"], 1010);
    b.rows[10].planted_transfer = Some(command);
    assert!(comparison(case, 1, &a, &b).is_err());
    b.rows[10].planted_transfer = None;
    a.rows[11].planted_transfer = Some(command);
    assert!(comparison(case, 1, &a, &b).is_err());
    a.rows[11].planted_transfer = None;
    b.rows[11].planted_transfer = Some(PlantedTransfer {
        touchdown_tick: 1009,
        ..command
    });
    assert!(comparison(case, 1, &a, &b).is_err());
    b.rows[11].planted_transfer = Some(command);
    b.rows[12].planted_transfer = Some(PlantedTransfer {
        previous_impulse_ns: 0.2,
        ..command
    });
    assert!(comparison(case, 1, &a, &b).is_err());
    b.rows[12].planted_transfer = Some(PlantedTransfer {
        minimum_share: f64::NAN,
        ..command
    });
    assert!(comparison(case, 1, &a, &b).is_err());
    b.rows[12].planted_transfer = None;
    b.rows[13].planted_transfer = Some(command);
    assert!(comparison(case, 1, &a, &b).is_err());
    b.rows[13].planted_transfer = None;
    b.rows[10].target_x_m = None;
    assert!(comparison(case, 1, &a, &b).is_err());
    a.rows[10].target_x_m = None;
    assert!(comparison(case, 1, &a, &b).is_err());
}
