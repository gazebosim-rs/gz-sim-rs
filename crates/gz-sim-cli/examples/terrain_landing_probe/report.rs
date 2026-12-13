// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use serde_json::{Value, json};

fn landing(run: &Capture, nominal_x_m: f64) -> Result<Value> {
    let t = run.landing;
    let release = run.liftoff.tick;
    let peak = run
        .rows
        .iter()
        .filter(|r| (release..t).contains(&r.tick_ms))
        .max_by(|a, b| a.lowest_corner_z_m.total_cmp(&b.lowest_corner_z_m))
        .ok_or("no swing apex")?;
    let first = run
        .rows
        .iter()
        .find(|r| r.tick_ms >= peak.tick_ms && r.ground_impulse_ns > 0.)
        .ok_or("no physical contact after apex")?;
    let d = run.decision;
    let shifted = matches!(run.branch, Branch::Shift | Branch::Sensed | Branch::Tracked);
    let raised = matches!(
        run.branch,
        Branch::Height | Branch::Sensed | Branch::Tracked
    );
    let target = if shifted {
        d.ok_or("missing sensed target")?.chosen_x_m
    } else {
        nominal_x_m
    };
    Ok(json!({
        "mode":run.branch, "liftoff_ms":release, "liftoff":run.at(release),
        "first_positive_contact_ms":first.tick_ms, "precontact":run.at(first.tick_ms-1),
        "first_loaded":run.at(t), "preload":run.at(t-1), "apex":peak,
        "sole_rise_m":run.rise(), "original_decision":d,
        "effective_target_x_m":target, "touchdown_error_m":run.at(t).position_m[0]-target,
        "effective_lift_height_m":d.map(|d|if raised { d.lift_height_m } else { 0.052 }),
        "effective_support_z_m":d.map(|d|if raised { d.support_z_m } else { d.takeoff_z_m }),
        "max_tracking_correction_m":run.rows.iter().filter_map(|f|f.tracking_correction_m)
            .max_by(|a,b|a.abs().total_cmp(&b.abs())),
    }))
}

// Both terms are observations from native ticks. The second term is the
// later-arriving foot's travel between the two landing times, signed by lane.
fn difference(a: &Capture, b: &Capture) -> Value {
    let common = a.landing.min(b.landing);
    let xa = a.at(common).position_m[0];
    let xb = b.at(common).position_m[0];
    let at_a = a.at(a.landing).position_m[0];
    let at_b = b.at(b.landing).position_m[0];
    json!({"from":a.branch,"to":b.branch,"common_time_ms":common,
        "contact_time_change_ms":b.landing as i64-a.landing as i64,
        "common_time_x_change_m":xb-xa, "later_foot_travel_term_m":(at_b-xb)-(at_a-xa),
        "touchdown_x_change_m":at_b-at_a,"sole_rise_change_m":b.rise()-a.rise()})
}

pub(super) fn case(
    seed: u64,
    step: usize,
    fixed: &Capture,
    sensed: &Capture,
    other: &[Capture],
) -> Result<Value> {
    let find = |branch| {
        other
            .iter()
            .find(|run| run.branch == branch)
            .ok_or("missing branch")
    };
    let neither = find(Branch::Neither)?;
    let shift = find(Branch::Shift)?;
    let height = find(Branch::Height)?;
    let tracked = find(Branch::Tracked)?;
    let target = sensed.decision.ok_or("missing sensed decision")?;
    let x = |r: &Capture| r.at(r.landing).position_m[0];
    let time = |r: &Capture| r.landing as i64;
    let lanes = [fixed, sensed, neither, shift, height, tracked]
        .into_iter()
        .map(|run| landing(run, target.nominal_x_m))
        .collect::<Result<Vec<_>>>()?;
    Ok(
        json!({"seed":seed,"step":step,"swing_foot":target.swing_foot,"commanded_shift_m":target.chosen_x_m-target.nominal_x_m,
        "matched_liftoff_ms":sensed.liftoff.tick, "matched_lanes":["sensed","neither","shift","height","tracked"],
        "historical_fixed_sensed":difference(fixed,sensed),
        "matched_differences":[difference(neither,shift),difference(neither,height),difference(neither,sensed),
            difference(height,sensed),difference(shift,sensed),difference(sensed,tracked)],
        "interaction_touchdown_x_m":(x(sensed)-x(height))-(x(shift)-x(neither)),
        "interaction_touchdown_ms":(time(sensed)-time(height))-(time(shift)-time(neither)),
        "lanes":lanes}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use observe::Foot;

    fn capture(xs: [f64; 3], landing: usize) -> Capture {
        let rows = xs
            .into_iter()
            .enumerate()
            .map(|(tick_ms, x)| Foot {
                tick_ms,
                position_m: [x, 0., 0.],
                velocity_m_s: [0.; 3],
                lowest_corner_z_m: 0.,
                ground_impulse_ns: if tick_ms < landing { 0. } else { 1. },
                support_impulse_ns: 1.,
                tracking_correction_m: None,
            })
            .collect();
        Capture {
            branch: Branch::Sensed,
            liftoff: Sample::default(),
            landing,
            rows,
            decision: None,
        }
    }

    #[test]
    fn delayed_contact_can_reverse_the_sign_of_the_position_change() {
        let earlier = capture([0., 0.10, 0.11], 1);
        let later = capture([0., 0.12, 0.08], 2);
        for (a, b, sgn) in [(&earlier, &later, 1.), (&later, &earlier, -1.)] {
            let r = difference(a, b);
            assert_eq!(r["common_time_ms"], 1);
            for (field, expected) in [
                ("common_time_x_change_m", 0.02),
                ("later_foot_travel_term_m", -0.04),
                ("touchdown_x_change_m", -0.02),
            ] {
                assert!((r[field].as_f64().unwrap() - sgn * expected).abs() < 1e-14);
            }
        }
        let mut archived = Landing {
            tick: 1,
            touchdown_x_m: 0.10,
            sole_rise_m: 0.,
        };
        assert!(earlier.check_archive(&archived).is_ok());
        archived.tick += 1;
        assert!(earlier.check_archive(&archived).is_err());
    }

    #[test]
    fn incomplete_measurements_do_not_produce_a_comparison() {
        let mut example = capture([0., 0.1, 0.13], 1);
        let fixed = capture([0., 0.09, 0.1], 2);
        let mut lanes: Vec<_> = [
            Branch::Neither,
            Branch::Shift,
            Branch::Height,
            Branch::Tracked,
        ]
        .into_iter()
        .map(|branch| {
            let mut c = capture([0., 0.09, 0.13], 1);
            c.branch = branch;
            c
        })
        .collect();
        // Every arm is required for the two independent effects and their interaction.
        for missing in 0..4 {
            let removed = lanes.remove(missing);
            assert!(case(127, 1, &fixed, &example, &lanes).is_err());
            lanes.insert(missing, removed);
        }
        assert!(case(127, 1, &fixed, &example, &lanes).is_err());
        assert!(landing(&example, 0.12).is_err());
        example.decision = Some(gz_sim_scene::joint_posture::footsteps::FootholdDecision {
            step_index: 0,
            swing_foot: 1,
            nominal_x_m: 0.12,
            chosen_x_m: 0.132,
            takeoff_z_m: 0.,
            support_z_m: 0.008,
            relief_m: 0.008,
            lift_height_m: 0.06,
        });
        // The other reference has no sensed command, even though it declares that mode.
        assert!(case(127, 1, &fixed, &example, &lanes).is_err());
        for row in &mut example.rows {
            row.ground_impulse_ns = 0.;
        }
        assert!(landing(&example, 0.12).is_err());
        example.liftoff.tick = example.landing;
        assert!(landing(&example, 0.12).is_err());
    }
}
