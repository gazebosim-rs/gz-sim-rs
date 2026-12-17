// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Apply one step-local controller override after the first native unloaded interval.
use super::*;
use serde_json::{Value, json};

pub(super) const CASES: [Case; 2] = [
    Case {
        course: Course::Planted { seed: 1373 },
        step: 6,
        first_load_ms: 16928,
        impulse_1ms_ns: 0.0983945357382494,
        impulse_20ms_ns: 0.0983945357382494,
    },
    Case {
        course: Course::ChangingPlanted {
            change: TreadChange::Lower,
        },
        step: 8,
        first_load_ms: 22908,
        impulse_1ms_ns: 0.07986944484903626,
        impulse_20ms_ns: 0.07986944484903626,
    },
];

#[derive(Clone, Serialize)]
pub(super) struct Witness {
    foot: usize,
    deck: usize,
    upward_impulse_ns: f64,
    // Closest geometric points on the shapes at the end of this public tick.
    // The normal reaction integrates the interval, including all its substeps.
    foot_point_m: [f64; 3],
    support_point_m: [f64; 3],
    gap_m: f64,
    slip_m_s: [f64; 3],
}
pub(super) fn support_points(sim: &Simulation, robot: &Robot) -> Result<Vec<Witness>> {
    let be = sim.world().resource::<PhysicsBackend>();
    let native = be
        .downcast_ref::<MultiFidelityBackend>()
        .ok_or("missing local physics")?;
    let mut points = Vec::new();
    for (foot, &f) in robot.feet.iter().enumerate() {
        for (deck, &g) in robot.grounds.iter().enumerate() {
            let j = native
                .normal_reaction_on(f, g)?
                .ok_or("missing normal reaction")?
                .impulse[2];
            if j > 0. {
                let p = native
                    .terrain_contact(f, g, 0.20)?
                    .ok_or("missing loaded support witness")?;
                points.push(Witness {
                    foot,
                    deck,
                    upward_impulse_ns: j,
                    gap_m: p.gap_m,
                    foot_point_m: p.foot_point_m,
                    support_point_m: p.support_point_m,
                    slip_m_s: p.slip_m_s,
                });
            }
        }
    }
    Ok(points)
}

pub(super) fn first_unload(trial: &Trial, side: usize) -> Result<usize> {
    let i = trial
        .rows
        .iter()
        .position(|r| r.tick_ms == trial.landing)
        .ok_or("touchdown clock outside recording")?;
    let j = trial.rows[i].vertical_ground_impulses_ns[side];
    if !j.is_finite() || j <= LOADED_NS {
        return Err("first touchdown has no ground load".into());
    }
    trial.rows[i + 1..]
        .iter()
        .find(|r| r.vertical_ground_impulses_ns[side] <= LOADED_NS)
        .map(|r| r.tick_ms)
        .ok_or_else(|| "foot never unloaded after the first contact".into())
}

fn pulse(rows: &[Observation], start: usize, width: usize, mass: f64) -> Value {
    let w = &rows[start..start + width];
    let first = &w[0];
    let last = &w[width - 1];
    let loads = [0, 1].map(|i| {
        w.iter()
            .map(|r| r.vertical_ground_impulses_ns[i])
            .sum::<f64>()
    });
    let total = loads[0] + loads[1];
    let dp = mass * (last.com_velocity_m_s[2] - rows[start - 1].com_velocity_m_s[2]);
    json!({"start_ms":first.tick_ms,"end_ms":last.tick_ms,"left_right_ns":loads,"total_ns":total,
        "gravity_impulse_ns":-mass*9.81*width as f64/1000.,"vertical_momentum_change_ns":dp,
        "com_inferred_upward_support_ns":dp+mass*9.81*width as f64/1000.,
        "vertical_momentum_residual_ns":total-mass*9.81*width as f64/1000.-dp,
        "first_foot_centers_m":first.foot_positions_m,"last_foot_centers_m":last.foot_positions_m,
        "first_support_points":first.support_points,"last_support_points":last.support_points})
}

enum Peak {
    Normal,
    Inferred,
    Disagreement,
}

pub(super) fn describe(t: &Trial, side: usize) -> Result<Value> {
    let i = t.landing - t.first();
    let mass = t.native[i].mass_kg;
    let rows = &t.rows;
    let w = Window::measure(rows, i, 1000, side)?;
    // Require a complete 20 ms pulse even for the last observed return.
    Window::measure(rows, i, 1019, side)?;
    let end = i + 1000;
    let impacts = |foot: usize| {
        let mut out = vec![];
        let mut unloaded = None;
        for at in i..end {
            if rows[at].vertical_ground_impulses_ns[foot] <= LOADED_NS {
                unloaded.get_or_insert(rows[at].tick_ms);
            } else if let Some(loss) = unloaded.take() {
                out.push(json!({"unloaded_ms":loss,"gap_ms":rows[at].tick_ms-loss,
                   "first_1ms":pulse(rows,at,1,mass),"first_20ms":pulse(rows,at,20,mass)}));
            }
        }
        (out, unloaded)
    };
    let (swing, open) = impacts(side);
    let (stance, stance_open) = impacts(1 - side);
    let peak = |width: usize, objective: Peak| {
        let mut best = i;
        let mut largest = f64::NEG_INFINITY;
        for at in i..=end - width {
            let sum = rows[at..at + width]
                .iter()
                .map(|r| r.vertical_ground_impulses_ns.iter().sum::<f64>())
                .sum::<f64>();
            let inferred = mass
                * (rows[at + width - 1].com_velocity_m_s[2] - rows[at - 1].com_velocity_m_s[2]
                    + 9.81 * width as f64 / 1000.);
            let metric = match objective {
                Peak::Normal => sum,
                Peak::Inferred => inferred,
                Peak::Disagreement => (sum - inferred).abs(),
            };
            if metric > largest {
                largest = metric;
                best = at;
            }
        }
        pulse(rows, best, width, mass)
    };
    let drift = [0, 1].map(|foot| {
        let initial = DVec3::from(rows[i].foot_positions_m[foot]);
        rows[i..end]
            .iter()
            .map(|r| DVec3::from(r.foot_positions_m[foot]).distance(initial))
            .fold(0., f64::max)
    });
    let mut loaded_slip = [0.; 2];
    let mut swing_slip_m = Vec::new();
    let measure_vectors = rows[i].ground_reactions.is_some();
    for row in &rows[i..end] {
        let mut swing_travel = 0.;
        let points = row
            .support_points
            .as_ref()
            .ok_or("missing loaded slip witnesses")?;
        for (foot, distance) in loaded_slip.iter_mut().enumerate() {
            if row.vertical_ground_impulses_ns[foot] > LOADED_NS {
                // Weight tangential speed by each deck's share of the upward impulse.
                let (weight, speed) =
                    points
                        .iter()
                        .filter(|p| p.foot == foot)
                        .fold((0., 0.), |(w, v), p| {
                            (
                                w + p.upward_impulse_ns,
                                v + p.upward_impulse_ns * DVec3::from(p.slip_m_s).length(),
                            )
                        });
                if !speed.is_finite()
                    || (row.vertical_ground_impulses_ns[foot] - weight).abs() > 1e-12
                {
                    return Err(
                        "loaded slip weights do not reconcile with the foot reaction".into(),
                    );
                }
                let travel = 0.001 * speed / weight;
                *distance += travel;
                if foot == side {
                    swing_travel = travel;
                }
            }
        }
        if measure_vectors {
            swing_slip_m.push(swing_travel);
        }
    }
    let sustained = rows[i..i + 400]
        .windows(30)
        .find(|w| {
            w.iter()
                .all(|r| r.vertical_ground_impulses_ns[side] >= 0.1 * mass * 9.81 * 0.001)
        })
        .map(|w| w[0].tick_ms);
    let mut response = json!({"sustained_start_ms":sustained,"integrated_loaded_slip_m":loaded_slip,"initial_pulse":pulse(rows,i,1,mass),"first_100ms":Window::measure(rows,i,100,side)?,
       "first_400ms":Window::measure(rows,i,400,side)?,"first_second":w,"net_second":pulse(rows,i,1000,mass),
       "peak_1ms":peak(1,Peak::Normal),"peak_20ms":peak(20,Peak::Normal),"peak_100ms":peak(100,Peak::Normal),
       "peak_inferred_20ms":peak(20,Peak::Inferred),"largest_20ms_disagreement":peak(20,Peak::Disagreement),"max_drift_3d_m":drift,
       "landing_foot_returns":swing,"opposite_foot_returns":stance,"landing_open_gap_ms":open,
       "opposite_open_gap_ms":stance_open,"mass_kg":mass});
    if measure_vectors {
        response["ground_vectors"] = vectors::report(rows, i, mass, &swing_slip_m, &response)?;
    }
    Ok(response)
}

/// Compare the first observed return in each branch, even if their clocks differ.
/// Any additional later returns remain in the report and full-second peak.
fn goals(base: &Value, changed: &Value) -> Value {
    let first = |v: &Value| v["landing_foot_returns"][0]["first_20ms"]["total_ns"].as_f64();
    let first_drop = first(base).zip(first(changed)).is_some_and(|(a, b)| b < a);
    let maximum = |v: &Value| v["peak_20ms"]["total_ns"].as_f64();
    let peak_drop = maximum(base)
        .zip(maximum(changed))
        .is_some_and(|(a, b)| b < a);
    let supported = changed["sustained_start_ms"].is_u64();
    json!({"lower_combined_20ms_from_first_return":first_drop,"lower_combined_peak_20ms_in_first_second":peak_drop,
        "sustained_by_400ms":supported,"all_three":first_drop && peak_drop && supported})
}

pub(super) fn command_window(
    candidate: &Trial,
    side: usize,
    step: usize,
    loss: usize,
) -> Result<(usize, usize, usize)> {
    let mut first = None;
    let mut last = 0;
    let mut count = 0;
    for pair in candidate.rows.windows(2) {
        let Some(c) = pair[1].recontact_cushion else {
            continue;
        };
        let now = pair[1].tick_ms;
        if now <= loss
            || (first.is_some() && now != last + 1)
            || c.unloaded_tick != loss as u64
            || c.touchdown_tick != candidate.landing as u64
            || usize::from(c.step_index) + 1 != step
            || c.swing_foot != side
            || c.previous_impulse_ns != pair[0].vertical_ground_impulses_ns[side]
            || !(0.0..=gz_sim_scene::joint_posture::footsteps::RecontactCushion::MAX_HEIGHT_M)
                .contains(&c.height_adjustment_m.abs())
            || !c.reaction_filter_adjustment_m.is_finite()
            || c.repeated_reaction_filter_adjustment_m
                .is_some_and(|value| !value.is_finite())
            || c.horizontal_adjustment_m != 0.
            || c.minimum_share_adjustment != 0.
        {
            return Err("return command does not match the loaded foot and incoming clock".into());
        }
        first.get_or_insert(now);
        last = now;
        count += 1;
    }
    let first = first
        .filter(|&ms| ms == loss + 1)
        .ok_or("missing first return command after the matched unload")?;
    Ok((first, last, count))
}

pub(super) fn comparison(
    label: &str,
    step: usize,
    side: usize,
    baseline: &Trial,
    candidate: &Trial,
) -> Result<Value> {
    let loss = first_unload(baseline, side)?;
    if baseline.landing != candidate.landing || first_unload(candidate, side)? != loss {
        return Err("first ground contact or unload changed before the override".into());
    }
    let first_changed = first_change(baseline, candidate, loss)?;
    if baseline.rows.iter().any(|r| r.recontact_cushion.is_some()) {
        return Err("baseline reported a return intervention".into());
    }
    let (first, last, count) = command_window(candidate, side, step, loss)?;
    // These selected landings finish the response before the planted command retires.
    if count != 149 {
        return Err("incomplete return command sequence after the matched unload".into());
    }
    let base = describe(baseline, side)?;
    let changed = describe(candidate, side)?;
    Ok(
        json!({"criteria":goals(&base,&changed),"case":label,"step":step,"swing_foot":side,"liftoff_ms":baseline.liftoff,
       "landing_ms":baseline.landing,"matched_split_ms":loss,"first_changed_native_ms":first_changed,
       "first_command_ms":first,"last_command_ms":last,"command_count":count,
       "planted":base,"cushioned":changed}),
    )
}

#[cfg(test)]
#[path = "recontact_tests.rs"]
mod tests;
