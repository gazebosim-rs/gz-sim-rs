// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::super::Result;
use super::super::observations::{Lane, RecontactModel, Run, Step, Tracking, walk_ticks};
use super::continuity::Continuity;
use super::footprint::{FootprintAudit, FootprintCommand};
use super::planted::{FootPlant, Late, Response, SettlingAdjustment, expected_response_ticks};
use super::recontact::{Cushion, CushionCommands};
use super::slide_history::SlideHistory;
use super::transfer::{HORIZON, Transfer};
use super::walking::WalkingSupport;
use serde::{Deserialize, Serialize};
use std::{
    fs::File,
    io::{BufRead, BufReader},
    path::Path,
};

/// Gait state on the motor tick preceding a solved load sample.
#[derive(Clone, Copy)]
pub(super) struct ControlInterval {
    pub tick: usize,
    pub step: usize,
    pub steps: usize,
    pub touchdown: usize,
    pub mass_kg: f64,
    pub follows_partial: bool,
}

impl ControlInterval {
    pub fn phase(self) -> f64 {
        (self.tick - self.step * 3000) as f64 * 7000. / 3000.
    }
    pub fn age(self) -> Option<usize> {
        self.tick.checked_sub(self.touchdown).map(|d| d + 1)
    }
    pub fn weight_impulse(self) -> f64 {
        self.mass_kg * 9.81 * 0.001
    }
}

#[derive(Deserialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct Load {
    tracking: Option<Tracking>,
    pub(super) roll_targets_rad: Option<[[f64; 2]; 2]>,
    pub(super) sole_up_local: Option<[[f64; 3]; 2]>,
    pub(super) loaded_slip_m_s: Option<[f64; 2]>,
    recontact_cushion: Option<Cushion>,
    planted_transfer: Option<Response>,
    settling_support_adjustment: Option<SettlingAdjustment>,
    pub(super) walking_support_adjustment: Option<WalkingSupport>,
    pub(super) footprint_support_adjustment: Option<FootprintCommand>,
    pub(super) foot_y_m: Option<[f64; 2]>,
    pub(super) sole_forward_xy: Option<[[f64; 2]; 2]>,
    pub(super) leg_motor_targets_rad: Option<[[f64; 5]; 2]>,
    pub(super) foot_roll_rate_rad_s: Option<[f64; 2]>,
    pub(super) foot_origin_velocity_m_s: Option<[[f64; 3]; 2]>,
    landing_substeps: Option<u32>,
    tick_ms: usize,
    deck_impulse_ns: [[f64; 2]; 4],
    pub(super) upward_impulse_ns: [f64; 2],
    pub(super) foot_x_m: [f64; 2],
    pub(super) foot_vz_m_s: [f64; 2],
    com_z_m: f64,
    pub(super) com_vz_m_s: f64,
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
    tracking: Option<Tracking>,
    witness_slip_m_s: Option<[[f64; 2]; 4]>,
    tick: usize,
    soft_touchdown: Option<Adjustment>,
    recontact_cushion: Option<Cushion>,
    planted_transfer: Option<Response>,
    settling_support_adjustment: Option<SettlingAdjustment>,
    walking_support_adjustment: Option<WalkingSupport>,
    footprint_support_adjustment: Option<FootprintCommand>,
    sole_forward_xy: Option<[[f64; 2]; 2]>,
    leg_motor_targets_rad: Option<[[f64; 5]; 2]>,
    foot_roll_rate_rad_s: Option<[f64; 2]>,
    foot_origin_velocity_m_s: Option<[[f64; 3]; 2]>,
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first_second: Option<super::recontact::FirstSecond>,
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
    tracking_ticks: usize,
    peak_tracking_m: f64,
    peak_extension_m: f64,
    peak_horizontal_adjustment_m: f64,
    peak_minimum_share: f64,
}

impl Sample {
    fn check(&self, f: &Load, run: &Run, softened: bool, commands: &mut [Commands]) -> Result<()> {
        let tick = f.tick_ms;
        if let Some(c) = &self.soft_touchdown {
            // Frames describe the actuator command issued on the preceding tick.
            if !softened
                || tick == 0
                || c.step_index >= commands.len()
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
        if let Some(slip) = f.loaded_slip_m_s {
            let speeds = self
                .witness_slip_m_s
                .ok_or("missing decimated contact witness speeds")?;
            for (side, &speed) in slip.iter().enumerate() {
                let total = self.floor_impulse_ns[side];
                let mut weighted = 0.;
                for (w, j) in speeds.iter().zip(self.deck_impulse_ns) {
                    if !w[side].is_finite() || w[side] < 0. {
                        return Err("invalid decimated contact speed".into());
                    }
                    weighted += w[side] * j[side];
                }
                let expected = if total > 0.001 { weighted / total } else { 0. };
                if !close(speed, expected) {
                    return Err(
                        format!("loaded slip disagrees with deck witnesses at {tick} ms").into(),
                    );
                }
            }
        }
        if f.loaded_slip_m_s.is_some() && self.tracking != f.tracking {
            return Err(
                format!("controller feedback disagrees with the trace at {tick} ms").into(),
            );
        }
        if self.tick != tick
            || self.recontact_cushion != f.recontact_cushion
            || self.planted_transfer != f.planted_transfer
            || self.settling_support_adjustment != f.settling_support_adjustment
            || self.walking_support_adjustment != f.walking_support_adjustment
            || self.footprint_support_adjustment != f.footprint_support_adjustment
            || f.foot_y_m
                .is_some_and(|y| self.foot_centers_m.map(|p| p[1]) != y)
            || (f.sole_forward_xy.is_some() && f.sole_forward_xy != self.sole_forward_xy)
            || (f.leg_motor_targets_rad.is_some()
                && f.leg_motor_targets_rad != self.leg_motor_targets_rad)
            || (f.foot_roll_rate_rad_s.is_some()
                && self.foot_roll_rate_rad_s != f.foot_roll_rate_rad_s)
            || (f.loaded_slip_m_s.is_some()
                && self.foot_origin_velocity_m_s != f.foot_origin_velocity_m_s)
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

fn check_braking_format(recorded: &mut Option<[bool; 4]>, command: Option<&Cushion>) -> Result<()> {
    if let Some(command) = command {
        let present = command.response_fields();
        if *recorded.get_or_insert(present) != present {
            return Err("recontact braking field changes format within one recording".into());
        }
    }
    Ok(())
}

pub(super) fn read(
    dir: &Path,
    run: &Run,
    new_lane: Lane,
    require_rebound: bool,
    capture_walk: bool,
) -> Result<(Vec<Landing>, Option<super::WholeWalk>)> {
    let planting = matches!(run.lane, Lane::Planted | Lane::Cushioned);
    let full_window = matches!(new_lane, Lane::Planted | Lane::Cushioned);
    let softened = run.lane == Lane::Softened || planting;
    let mut refined = 0;
    let trace = BufReader::new(File::open(dir.join("trace.jsonl"))?);
    let mut trace = trace.lines();
    let steps = run.report.steps.len();
    let ticks = walk_ticks(steps);
    let mut loads: Vec<Load> = Vec::with_capacity(ticks + 1);
    let mut deck_totals = [0.; 4];
    let mut slide_history = SlideHistory::default();
    let mut terminal_support = 0;
    let mut commands = vec![Commands::default(); steps];
    let model = run.report.recontact_model;
    if model.is_some() && run.lane != Lane::Cushioned {
        return Err("recontact model on a lane without a cushion".into());
    }
    let mut cushions: Vec<_> = (0..steps)
        .map(|step| {
            let partial = model
                .map(|law| law.partial_response(step, steps))
                .unwrap_or_default();
            CushionCommands::for_recording(partial, run.report.mass_kg)
        })
        .collect();
    let mut braking_recorded = None;
    let mut origin_recorded = None;
    let mut roll_limits = None;
    let horizon = match model {
        Some(RecontactModel::FourStepFootprint) => 4,
        Some(RecontactModel::ThreeStepFootprint) => 3,
        Some(RecontactModel::Footprint) => 2,
        _ => 0,
    };
    let has_footprint = horizon > 0;
    let mut footprint = FootprintAudit::new(horizon);
    for (tick, line) in BufReader::new(File::open(dir.join("contact-loads.jsonl"))?)
        .lines()
        .enumerate()
    {
        let f: Load = serde_json::from_str(&line?)?;
        check_braking_format(&mut braking_recorded, f.recontact_cushion.as_ref())?;
        let has_origin = f.foot_origin_velocity_m_s.is_some();
        if (require_rebound || model.is_some()) && !has_origin {
            return Err(
                format!("missing current candidate foot-origin velocity at {tick} ms").into(),
            );
        }
        if require_rebound && model != Some(RecontactModel::FourStepFootprint) {
            return Err(
                "missing current candidate recontact model (four-step-footprint-v1)".into(),
            );
        }
        if *origin_recorded.get_or_insert(has_origin) != has_origin
            || f.recontact_cushion
                .is_some_and(|c| c.response_fields()[3] != has_origin)
            || (f.settling_support_adjustment.is_some() && f.planted_transfer.is_none())
        {
            return Err(format!("inconsistent repeated-contact sensors at {tick} ms").into());
        }
        let loaded = f.upward_impulse_ns.map(|j| j > 0.001);
        if f.tick_ms != tick || tick > ticks || loaded != run.loaded(tick) {
            return Err(
                format!("load history clock or contact state disagrees at {tick} ms").into(),
            );
        }
        if new_lane == Lane::Cushioned {
            let speeds = super::recontact::check_slip(&f, loaded)?;
            if capture_walk && tick > 0 {
                slide_history.push_interval(speeds);
            }
            if let Some(t) = f.tracking {
                let step = run
                    .report
                    .steps
                    .get(t.step_index)
                    .ok_or("invalid full-rate tracking index")?;
                let foot = 1 - t.step_index % 2;
                let before = loads.last().ok_or("tracking on reset")?;
                if (tick - 1) / 3000 != t.step_index
                    || t.swing_foot != foot
                    || t.chosen_x_m != step.landing.decision.chosen_x_m
                    || t.foot_x_m != Some(before.foot_x_m[foot])
                    || !t.foot_velocity_x_m_s.is_some_and(f64::is_finite)
                    || !(-0.05..=0.05).contains(&t.correction_m)
                {
                    return Err(format!("invalid full-rate tracking command at {tick} ms").into());
                }
                if (step.liftoff_ms..step.first_impact_ms).contains(&tick) {
                    let c = &mut commands[t.step_index];
                    c.tracking_ticks += 1;
                    c.peak_tracking_m = c.peak_tracking_m.max(t.correction_m.abs());
                }
            }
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
        if matches!(
            model,
            Some(
                RecontactModel::Walking
                    | RecontactModel::Penultimate
                    | RecontactModel::Footprint
                    | RecontactModel::ThreeStepFootprint
            )
        ) {
            super::walking::check_sensors(&f)?;
        }
        let control_tick = tick.saturating_sub(1);
        let step = (control_tick / 3000).min(steps - 1);
        let follows_partial = step
            .checked_sub(1)
            .is_some_and(|i| cushions[i].accepted_walking_partial());
        if (follows_partial || has_footprint) && roll_limits.is_none() {
            roll_limits = Some(run.ankle_roll_limits()?);
        }
        let bounds = roll_limits
            .filter(|_| follows_partial)
            .map(|limits| limits[step % 2]);
        let interval = ControlInterval {
            tick: control_tick,
            step,
            steps,
            touchdown: run.report.steps[step].first_impact_ms,
            mass_kg: run.report.mass_kg,
            follows_partial,
        };
        let mut prior_bracing_ankle = None;
        if has_footprint {
            prior_bracing_ankle = footprint
                .check(
                    &f,
                    loads.last(),
                    interval,
                    roll_limits.expect("current footprint model has joint limits"),
                )
                .map_err(|e| format!("{e} at {tick} ms"))?;
        } else if f.footprint_support_adjustment.is_some() {
            return Err("footprint command under an older controller law".into());
        }
        super::walking::check_command(&f, bounds, interval, loads.last(), prior_bracing_ankle)?;
        if let Some(p) = f.planted_transfer {
            p.validate(
                run,
                tick,
                loads.last().map(|r| (r.upward_impulse_ns, r.foot_x_m)),
            )?;
            if run.lane == Lane::Cushioned {
                cushions[p.step_index].observe(
                    tick,
                    &p,
                    &f.recontact_cushion,
                    loads.last().unwrap(),
                )?;
            }
            let before = loads
                .last()
                .expect("plant response has a validated previous tick");
            let foot = 1 - p.step_index % 2;
            let overload = p
                .step_index
                .checked_sub(1)
                .and_then(|i| cushions[i].settled_overload());
            let successor = overload.filter(|_| has_origin && run.lane == Lane::Cushioned);
            SettlingAdjustment::check(
                f.settling_support_adjustment,
                successor,
                tick - p.touchdown_tick,
                before.upward_impulse_ns[foot],
                before.foot_vz_m_s[foot],
                before.foot_origin_velocity_m_s.map(|v| v[foot]),
            )
            .map_err(|error| format!("{error} at {tick} ms"))?;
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
        if f.recontact_cushion.is_some()
            && (run.lane != Lane::Cushioned || f.planted_transfer.is_none())
        {
            return Err(format!("unexpected recontact command at {tick} ms").into());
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
    if loads.len() != ticks + 1
        || terminal_support != run.report.final_double_support_ms
        || !deck_totals
            .into_iter()
            .zip(&run.report.supports)
            .all(|(a, b)| close(a, b.vertical_normal_impulse_ns))
    {
        return Err("full-rate duration, final support or deck totals disagree".into());
    }
    let landings = run
        .report
        .steps
        .iter()
        .zip(commands)
        .enumerate()
        .map(|(index, (step, command))| {
            if new_lane == Lane::Cushioned
                && (step.tracking_ticks != command.tracking_ticks
                    || step.peak_tracking_correction_m != command.peak_tracking_m)
            {
                return Err(format!(
                    "full-rate feedback count or peak disagrees on placement {}",
                    index + 1
                )
                .into());
            }
            if step.planted_transfer_ticks != planting.then_some(command.plant_ticks)
                || (planting
                    && command.plant_ticks != expected_response_ticks(index, step.first_impact_ms))
            {
                return Err(format!("missing planted response on placement {}", index + 1).into());
            }
            if step.recontact_cushion_ticks
                != (run.lane == Lane::Cushioned).then_some(cushions[index].ticks)
            {
                return Err(format!(
                    "incorrect recontact command count on placement {}",
                    index + 1
                )
                .into());
            }
            let mut landing = measure(&loads, step, index, softened, command, full_window)?;
            if new_lane == Lane::Cushioned {
                let mut first_second = super::recontact::FirstSecond::measure(
                    &loads,
                    step.first_impact_ms,
                    1 - index % 2,
                );
                first_second.set_commands(&cushions[index], step.first_impact_ms);
                landing.first_second = Some(first_second);
            }
            Ok(landing)
        })
        .collect::<Result<Vec<_>>>()?;
    let whole_walk = capture_walk.then(|| super::WholeWalk {
        slide: slide_history,
        peaks: super::recontact::WalkPeaks::measure(&loads),
    });
    Ok((landings, whole_walk))
}

#[cfg(test)]
#[test]
fn braking_format_survives_inactive_ticks_and_step_boundaries() {
    let command = |step: usize, braking: Option<f64>| {
        let mut value = serde_json::json!({
            "step_index":step, "swing_foot":1 - step % 2, "touchdown_tick":step * 3000 + 1900,
            "unloaded_tick":step * 3000 + 1910, "previous_impulse_ns":0.,
            "horizontal_adjustment_m":0., "height_adjustment_m":0., "minimum_share_adjustment":0.
        });
        if let Some(value_m) = braking {
            value["descent_braking_m"] = value_m.into();
        }
        serde_json::from_value::<Cushion>(value).unwrap()
    };
    for (initial, other) in [(None, Some(0.)), (Some(0.), None)] {
        let mut seen = None;
        check_braking_format(&mut seen, None).unwrap();
        check_braking_format(&mut seen, Some(&command(0, initial))).unwrap();
        check_braking_format(&mut seen, None).unwrap();
        check_braking_format(&mut seen, Some(&command(2, initial))).unwrap();
        assert!(check_braking_format(&mut seen, Some(&command(4, other))).is_err());
    }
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
        first_second: None,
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
