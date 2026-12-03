// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use std::collections::BTreeSet;

pub(super) fn events(rows: &[Observation], end: usize) -> [Option<usize>; 4] {
    let sustained = |start: usize, duration: usize, predicate: fn(&Observation) -> bool| {
        rows.get(start..=end)?
            .windows(duration)
            .position(|w| w.iter().all(predicate))
            .map(|i| i + start)
    };
    let landing = sustained(PUSH + 1, 1, |r| r.feet[1].load[1] > LOADED);
    let bridge =
        landing.and_then(|t| sustained(t, 10, |r| r.feet[1].load.iter().all(|&v| v > LOADED)));
    let floor = bridge.and_then(|t| {
        sustained(t, 50, |r| {
            r.feet[1].load[0] > LOADED && r.feet[1].load[1] <= LOADED
        })
    });
    let backward = bridge.and_then(|t| sustained(t, 100, |r| r.sample.velocity_m_s[0] < -0.010));
    let forward =
        backward.and_then(|t| sustained(t + 100, 50, |r| r.sample.velocity_m_s[0] > 0.010));
    [landing, bridge, floor, forward]
}

pub(super) fn snapshot(r: &Observation) -> Value {
    let load = r.feet.map(|f| f.load.iter().sum::<f64>());
    let feet = r.feet.map(|f| {
        json!({
            "floor_N":f.load[0]*1000., "platform_N":f.load[1]*1000.,
            "cop_world_m":f.world.map(|p|p.to_array()),
            "cop_sole_xy_mm":f.local_xy.map(|p|(p*1000.).to_array())
        })
    });
    let combined = if load.iter().sum::<f64>() > 0. {
        let moment = r
            .feet
            .into_iter()
            .zip(load)
            .filter_map(|(f, w)| f.world.map(|p| p * w))
            .sum::<DVec3>();
        Some(moment / load.iter().sum::<f64>())
    } else {
        None
    };
    json!({"feet":feet, "body_com_x_m":r.sample.com_m[0], "body_velocity_x_m_s":r.sample.velocity_m_s[0],
           "combined_cop_x_m":combined.map(|p|p.x),"body_com_minus_combined_cop_x_mm":combined.map(|p|1000.*(r.sample.com_m[0]-p.x))})
}

pub(super) fn describe(lane: &Lane, event_ticks: [Option<usize>; 4], end: usize) -> Value {
    let [landing, bridge, floor, reversal] = event_ticks;
    let stride = lane.samples.get(PUSH + 1..=end).unwrap_or_default();
    let feet = [0, 1].map(|i| {
        let mut load = DVec2::ZERO;
        let mut min = DVec2::splat(f64::INFINITY);
        let mut max = DVec2::splat(f64::NEG_INFINITY);
        let mut loaded = 0;
        let mut no_pressure = 0;
        for r in stride {
            let foot = r.feet[i];
            load += DVec2::from(foot.load);
            if let Some(p) = foot.local_xy {
                if foot.load.iter().sum::<f64>() > LOADED {
                    min = min.min(p);
                    max = max.max(p);
                    loaded += 1;
                }
            } else {
                no_pressure += 1;
            }
        }
        json!({"no_pressure_ticks":no_pressure,"above_1N_ticks":loaded,
            "floor_impulse_Ns":load.x,"platform_impulse_Ns":load.y,
            "loaded_sole_xy_min_mm":(loaded>0).then(||(min*1000.).to_array()),
            "loaded_sole_xy_max_mm":(loaded>0).then(||(max*1000.).to_array())})
    });
    json!({"native_solves":lane.native_solves, "solver_points_checked":lane.points, "placement_ticks":lane.outcome.landings,
           "terminal_balanced_ticks":lane.outcome.terminal_balanced_ticks, "crossed_and_recovered":lane.outcome.recovered,
           "first_stride_feet":feet,
           "right_platform_load_tick":landing, "right_shared_load_10ms_tick":bridge, "right_floor_only_50ms_tick":floor,
           "body_forward_recovery_50ms_tick":reversal})
}

pub(super) fn differences(a: &[Observation], b: &[Observation], side: usize) -> Value {
    let mut world = Vec::new();
    let mut local = Vec::new();
    let mut single = 0;
    let mut neither = 0;
    for (ra, rb) in a.iter().zip(b) {
        let x = ra.feet[side];
        let y = rb.feet[side];
        let loaded = |f: Foot| f.load.iter().sum::<f64>() > LOADED;
        match (loaded(x), loaded(y)) {
            (true, true) => {
                world.push(
                    x.world
                        .unwrap()
                        .truncate()
                        .distance(y.world.unwrap().truncate())
                        * 1000.,
                );
                local.push(x.local_xy.unwrap().distance(y.local_xy.unwrap()) * 1000.);
            }
            (false, false) => neither += 1,
            _ => single += 1,
        }
    }
    let stats = |mut values: Vec<f64>| {
        if values.is_empty() {
            return None;
        }
        values.sort_unstable_by(f64::total_cmp);
        Some(json!({"p95":values[(values.len()*95).div_ceil(100)-1],"max":values.last()}))
    };
    json!({"both_loaded_ticks":world.len(), "only_one_loaded_ticks":single, "neither_loaded_ticks":neither,
        "cop_world_xy_difference_mm":stats(world),"cop_sole_xy_difference_mm":stats(local)})
}

pub(super) fn compare(a: &Lane, b: &Lane) -> Result<Value> {
    if a.world != b.world {
        return Err("world or command inputs differ".into());
    }
    let ea = events(&a.samples, STRIDE_END);
    let eb = events(&b.samples, STRIDE_END);
    for (lane, events) in [(a, ea), (b, eb)] {
        if lane.height_mm != 5. || !lane.outcome.recovered || events[3].is_none() {
            return Err(
                "expected the recovered 5 mm crossing with sustained forward reversal".into(),
            );
        }
    }
    let ticks = [PUSH, 5500, STRIDE_END, END]
        .into_iter()
        .chain(ea.into_iter().flatten())
        .chain(eb.into_iter().flatten())
        .collect::<BTreeSet<_>>();
    let snapshots=ticks.into_iter().map(|tick|json!({"tick":tick,"adaptive":snapshot(&a.samples[tick]),"continuous_fine":snapshot(&b.samples[tick])})).collect::<Vec<_>>();
    let range = PUSH + 1..=STRIDE_END;
    let differences =
        [0, 1].map(|i| differences(&a.samples[range.clone()], &b.samples[range.clone()], i));
    Ok(
        json!({"public_step_ms":1, "public_solves_per_lane":END,"foot_order":["left","right"],
        "stride_comparison_ticks":[PUSH+1,STRIDE_END],"comparison_load_threshold_N":1.0,
        "com_difference_at_push_onset_mm":1000.*DVec3::from(a.samples[PUSH].sample.com_m).distance(DVec3::from(b.samples[PUSH].sample.com_m)),
        "adaptive":describe(a,ea,STRIDE_END),"continuous_fine":describe(b,eb,STRIDE_END),"first_stride_difference":differences,"snapshots":snapshots}),
    )
}
