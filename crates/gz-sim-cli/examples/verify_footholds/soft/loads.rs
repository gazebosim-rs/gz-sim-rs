// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::super::observations::{Lane, Run, Step, TICKS};
use super::super::{Result, STEPS};
use super::continuity::Continuity;
use super::planted::{FootPlant, Late, RESPONSE_TICKS, Response};
use super::transfer::{HORIZON, Transfer};
use serde::{Deserialize, Serialize};
use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

#[derive(Deserialize)]
struct Load {
    planted_transfer: Option<Response>,
    landing_substeps: Option<u32>,
    tick_ms: usize,
    deck_impulse_ns: [[f64; 2]; 4],
    upward_impulse_ns: [f64; 2],
    foot_x_m: [f64; 2],
    foot_vz_m_s: [f64; 2],
    com_z_m: f64,
    com_vz_m_s: f64,
}

#[derive(Deserialize)]
struct Adjustment {
    step_index: usize,
    swing_foot: usize,
    height_adjustment_m: f64,
}

#[derive(Deserialize)]
struct Height {
    takeoff_z_m: f64,
    support_z_m: f64,
    lift_height_m: f64,
}

#[derive(Deserialize)]
struct Sample {
    tick: usize,
    soft_touchdown: Option<Adjustment>,
    planted_transfer: Option<Response>,
    landing_substeps: Option<u32>,
    foothold: Option<Height>,
    floor_impulse_ns: [f64; 2],
    deck_impulse_ns: [[f64; 2]; 4],
    foot_centers_m: [[f64; 3]; 2],
    foot_com_velocity_m_s: [[f64; 3]; 2],
    com_m: [f64; 3],
    velocity_m_s: [f64; 3],
}

#[cfg_attr(test, derive(Default))]
#[derive(Serialize, Clone)]
pub(super) struct Landing {
    pub touchdown_ms: usize,
    pub transfer: Transfer,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub full_400ms: Option<FootPlant>,
    pub target_m: f64,
    pub touchdown_m: f64,
    pub signed_error_m: f64,
    pub incoming_vertical_speed_m_s: f64,
    /// Landing-foot and other-foot contributions over [touchdown, touchdown + N).
    pub landing_1_20_100ms_ns: [f64; 3],
    pub other_1_20_100ms_ns: [f64; 3],
    pub both_feet_1_20_100ms_ns: [f64; 3],
    pub sampled_peak_height_adjustment_m: f64,
    pub soft_approach_ticks: usize,
    pub vertical_momentum_residual_100ms_ns: f64,
    pub peak_20ms_within_100ms_ns: f64,
    pub peak_20ms_start_offset_ms: usize,
    pub peak_1ms_within_100ms_ns: f64,
    pub peak_offset_ms: usize,
    pub opposite_support_fraction: f64,
    pub both_unloaded_ms_within_100ms: usize,
}

fn close(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && (a - b).abs() <= 1e-12 * (1. + a.abs().max(b.abs()))
}

#[derive(Clone, Copy, Default)]
struct Commands {
    peak_m: f64,
    in_flight: usize,
    plant_ticks: usize,
    peak_extension_m: f64,
    peak_horizontal_adjustment_m: f64,
    peak_minimum_share: f64,
}

impl Sample {
    fn check(
        &self,
        f: &Load,
        run: &Run,
        softened: bool,
        commands: &mut [Commands; STEPS],
    ) -> Result<()> {
        let tick = f.tick_ms;
        if let Some(c) = &self.soft_touchdown {
            // Frames describe the actuator command issued on the preceding tick.
            if !softened
                || tick == 0
                || c.step_index >= STEPS
                || (tick - 1) / 3000 != c.step_index
                || c.swing_foot != 1 - c.step_index % 2
            {
                return Err(format!("unexpected soft-touchdown command at {tick} ms").into());
            }
            let h = self
                .foothold
                .as_ref()
                .ok_or("soft-touchdown sample lacks foothold")?;
            // The actuator reads state at tick-1, before the 1 ms public solve.
            let phase = ((tick - 1) % 3000) as f64 * (7000. / 3000.);
            let ramp = |start: f64, end: f64| {
                let u = ((phase - start) / (end - start)).clamp(0.0_f64, 1.0);
                0.5 * (1.0 - (std::f64::consts::PI * u).cos())
            };
            let dz = (h.takeoff_z_m + h.lift_height_m - h.support_z_m)
                * (ramp(4030., 4880.) - ramp(3400., 4730.));
            if dz >= 0. || !close(dz, c.height_adjustment_m) {
                return Err(format!(
                    "soft descent height or actuator clock disagrees at {tick} ms"
                )
                .into());
            }
            let step = &run.report.steps[c.step_index];
            if (step.liftoff_ms..step.first_impact_ms).contains(&tick) {
                commands[c.step_index].in_flight += 1;
            }
            commands[c.step_index].peak_m = commands[c.step_index]
                .peak_m
                .max(c.height_adjustment_m.abs());
        }
        if self.tick != tick
            || self.planted_transfer != f.planted_transfer
            || (f.landing_substeps.is_some() && self.landing_substeps != f.landing_substeps)
            || self.com_m[2] != f.com_z_m
            || self.velocity_m_s[2] != f.com_vz_m_s
            || self.deck_impulse_ns != f.deck_impulse_ns
            || self.floor_impulse_ns != f.upward_impulse_ns
            || self.foot_centers_m.map(|p| p[0]) != f.foot_x_m
            || self.foot_com_velocity_m_s.map(|v| v[2]) != f.foot_vz_m_s
        {
            return Err(
                format!("decimated trace and full-rate loads disagree at {tick} ms").into(),
            );
        }

        Ok(())
    }
}

pub(super) fn read(dir: &Path, run: &Run, full_window: bool) -> Result<Vec<Landing>> {
    let softened = matches!(run.lane, Lane::Softened | Lane::Planted);
    let mut refined = 0;
    let trace = BufReader::new(File::open(dir.join("trace.jsonl"))?);
    let mut trace = trace.lines();
    let mut loads: Vec<Load> = Vec::with_capacity(TICKS + 1);
    let mut deck_totals = [0.; 4];
    let mut terminal_support = 0;
    let mut commands = [Commands::default(); STEPS];
    for (tick, line) in BufReader::new(File::open(dir.join("contact-loads.jsonl"))?)
        .lines()
        .enumerate()
    {
        let f: Load = serde_json::from_str(&line?)?;
        let loaded = f.upward_impulse_ns.map(|j| j > 0.001);
        if f.tick_ms != tick || tick > TICKS || loaded != run.loaded(tick) {
            return Err(
                format!("load history clock or contact state disagrees at {tick} ms").into(),
            );
        }
        if full_window {
            if !matches!(
                (tick, f.landing_substeps),
                (0, Some(0)) | (1.., Some(1 | 4))
            ) {
                return Err(format!("missing or invalid solver count at {tick} ms").into());
            }
            refined += usize::from(f.landing_substeps == Some(4));
        }
        if let Some(p) = f.planted_transfer {
            p.validate(
                run,
                tick,
                loads.last().map(|r| (r.upward_impulse_ns, r.foot_x_m)),
            )?;
            let seen = &mut commands[p.step_index];
            seen.plant_ticks += 1;
            if tick != p.touchdown_tick + seen.plant_ticks {
                return Err(format!("delayed or interrupted planted response at {tick} ms").into());
            }
            seen.peak_minimum_share = seen.peak_minimum_share.max(p.minimum_share);
            seen.peak_extension_m = seen.peak_extension_m.max(p.extension_m);
            seen.peak_horizontal_adjustment_m = seen
                .peak_horizontal_adjustment_m
                .max(p.horizontal_adjustment_m.abs());
        }
        let mut total = [0.; 2];
        for (j, pair) in f.deck_impulse_ns.iter().enumerate() {
            for (foot, &value) in pair.iter().enumerate() {
                if value < 0. {
                    return Err(format!("negative deck reaction at {tick} ms").into());
                }
                total[foot] += value;
                deck_totals[j] += value;
            }
        }
        if !total
            .into_iter()
            .zip(f.upward_impulse_ns)
            .all(|(a, b)| b >= 0. && close(a, b))
        {
            return Err(format!("foot and deck reactions disagree at {tick} ms").into());
        }
        if tick.is_multiple_of(50) {
            let line = trace.next().ok_or("missing decimated load sample")??;
            let s: Sample = serde_json::from_str(&line)?;
            s.check(&f, run, softened, &mut commands)?;
        }
        terminal_support = if loaded == [true; 2] {
            terminal_support + 1
        } else {
            0
        };
        loads.push(f);
    }
    if full_window && refined != run.report.refined_ticks {
        return Err("full-rate solver counts disagree with refined total".into());
    }
    if loads.len() != TICKS + 1
        || terminal_support != run.report.final_double_support_ms
        || !deck_totals
            .into_iter()
            .zip(&run.report.supports)
            .all(|(a, b)| close(a, b.vertical_normal_impulse_ns))
    {
        return Err("full-rate duration, final support or deck totals disagree".into());
    }
    run.report
        .steps
        .iter()
        .zip(commands)
        .enumerate()
        .map(|(index, (step, command))| {
            if step.planted_transfer_ticks
                != (run.lane == Lane::Planted).then_some(command.plant_ticks)
                || (run.lane == Lane::Planted && command.plant_ticks != RESPONSE_TICKS)
            {
                return Err(format!("missing planted response on placement {}", index + 1).into());
            }
            measure(&loads, step, index, softened, command, full_window)
        })
        .collect()
}

fn measure(
    loads: &[Load],
    step: &Step,
    i: usize,
    softened: bool,
    command: Commands,
    full_window: bool,
) -> Result<Landing> {
    let foot = 1 - i % 2;
    let t = step.first_impact_ms;
    let before = &loads[step.liftoff_ms..t];
    let fraction = before
        .iter()
        .filter(|r| r.upward_impulse_ns[1 - foot] > 0.001)
        .count() as f64
        / before.len() as f64;
    let window = &loads[t..t + 100];
    let sums = |f: usize| {
        [1, 20, 100].map(|n| {
            window[..n]
                .iter()
                .map(|v| v.upward_impulse_ns[f])
                .sum::<f64>()
        })
    };
    let impulse = sums(foot);
    let x = loads[t].foot_x_m[foot];
    let vz = loads[t - 1].foot_vz_m_s[foot];
    let soft_ticks = step
        .soft_approach_ticks
        .ok_or("missing soft approach tick count")?;
    if softened != (command.peak_m > 0.)
        || softened != (soft_ticks > 0)
        || soft_ticks < command.in_flight
        || soft_ticks > before.len()
    {
        return Err(format!("missing soft-touchdown command on placement {}", i + 1).into());
    }
    if x != step.landing.touchdown_x_m
        || vz != step.incoming_foot_com_velocity_m_s[2]
        || fraction != step.opposite_support_fraction
        || step.impulse_100ms_ns != Some(impulse[2])
        || step.impact_impulse_ns != impulse[0]
        || step.impulse_20ms_ns != impulse[1]
    {
        return Err(format!(
            "full-rate landing or support disagrees on placement {}",
            i + 1
        )
        .into());
    }
    let mut peak_offset_ms = 0;
    for j in 1..100 {
        if window[j].upward_impulse_ns[foot] > window[peak_offset_ms].upward_impulse_ns[foot] {
            peak_offset_ms = j;
        }
    }
    let other = sums(1 - foot);
    let both = [0, 1, 2].map(|i| impulse[i] + other[i]);
    let expected = 75. * (loads[t + 99].com_vz_m_s - loads[t - 1].com_vz_m_s + 9.81 * 0.100);
    let sum20 = |w: &[Load]| w.iter().map(|f| f.upward_impulse_ns[foot]).sum::<f64>();
    let mut peak_20ms_start_offset_ms = 0;
    let mut peak_20ms_within_100ms_ns = impulse[1];
    for (offset, w) in window.windows(20).enumerate().skip(1) {
        let sum = sum20(w);
        if sum > peak_20ms_within_100ms_ns {
            peak_20ms_start_offset_ms = offset;
            peak_20ms_within_100ms_ns = sum;
        }
    }
    let load = std::array::from_fn(|i| loads[t + i].upward_impulse_ns[foot]);
    let full_400ms = full_window.then(|| {
        let x = std::array::from_fn(|i| loads[t + i].foot_x_m[foot]);
        let history = &loads[t..t + HORIZON];
        let total = |f: usize| history.iter().map(|r| r.upward_impulse_ns[f]).sum::<f64>();
        let landing = total(foot);
        let other = total(1 - foot);
        let both = landing + other;
        let expected =
            75. * (loads[t + HORIZON - 1].com_vz_m_s - loads[t - 1].com_vz_m_s + 9.81 * 0.400);
        FootPlant {
            continuity: Continuity::measure(&load, &x),
            landing_impulse_ns: landing,
            other_impulse_ns: other,
            both_impulse_ns: both,
            vertical_momentum_residual_ns: both - expected,
            both_unloaded_ms: history
                .iter()
                .filter(|r| r.upward_impulse_ns.iter().all(|&j| j <= 0.001))
                .count(),
            other_unloaded_ms: history
                .iter()
                .filter(|r| r.upward_impulse_ns[1 - foot] <= 0.001)
                .count(),
            refined_ticks: history
                .iter()
                .filter(|r| r.landing_substeps == Some(4))
                .count(),
            cycle_refined_ticks: loads[i * 3000 + 1..=(i + 1) * 3000]
                .iter()
                .filter(|r| r.landing_substeps == Some(4))
                .count(),
            plant_ticks: command.plant_ticks,
            peak_extension_m: command.peak_extension_m,
            peak_horizontal_adjustment_m: command.peak_horizontal_adjustment_m,
            peak_minimum_share: command.peak_minimum_share,
            late: measure_late(&loads[t..t + 1000], foot),
        }
    });
    Ok(Landing {
        touchdown_ms: t,
        transfer: Transfer::measure(&load),
        full_400ms,
        target_m: step.landing.decision.chosen_x_m,
        touchdown_m: x,
        signed_error_m: x - step.landing.decision.chosen_x_m,
        incoming_vertical_speed_m_s: vz,
        landing_1_20_100ms_ns: impulse,
        other_1_20_100ms_ns: other,
        both_feet_1_20_100ms_ns: both,
        sampled_peak_height_adjustment_m: command.peak_m,
        soft_approach_ticks: soft_ticks,
        vertical_momentum_residual_100ms_ns: both[2] - expected,
        peak_20ms_within_100ms_ns,
        peak_20ms_start_offset_ms,
        peak_1ms_within_100ms_ns: window[peak_offset_ms].upward_impulse_ns[foot],
        peak_offset_ms,
        opposite_support_fraction: fraction,
        both_unloaded_ms_within_100ms: window
            .iter()
            .filter(|r| r.upward_impulse_ns.iter().all(|&j| j <= 0.001))
            .count(),
    })
}

fn measure_late(first_second: &[Load], foot: usize) -> Late {
    let touchdown_x_m = first_second[0].foot_x_m[foot];
    let interval = &first_second[HORIZON..];
    let max_absolute_drift_m = interval
        .iter()
        .map(|r| (r.foot_x_m[foot] - touchdown_x_m).abs())
        .fold(0., f64::max);
    let unloaded_ms = interval
        .iter()
        .filter(|r| r.upward_impulse_ns[foot] <= 0.001)
        .count();
    // Windows ending at or beyond 400 ms include a possible straddling pulse.
    let peak_20ms_ns = first_second[HORIZON - 19..]
        .windows(20)
        .map(|w| w.iter().map(|r| r.upward_impulse_ns[foot]).sum::<f64>())
        .fold(0., f64::max);
    // The share of total load is the ratio of mean vertical forces in the last 30 ms.
    let mut landing = 0.;
    let mut both = 0.;
    for r in &interval[interval.len() - 30..] {
        landing += r.upward_impulse_ns[foot];
        both += r.upward_impulse_ns.iter().sum::<f64>();
    }
    Late {
        max_absolute_drift_m,
        unloaded_ms,
        peak_20ms_ns,
        final_share: (both > 0.).then(|| landing / both),
    }
}
