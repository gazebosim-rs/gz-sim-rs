// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Measure both feet over one second, including every return after a loss of load.
use super::planted::Response;
use super::{
    Result, Value, json,
    loads::{Landing, Load},
    summarize,
};
use crate::observations::PartialResponse;
use serde::{Deserialize, Serialize};

const TICKS: usize = 1000;
const DT: f64 = 0.001;
const MASS: f64 = 75.;
const GRAVITY: f64 = 9.81;

pub(super) fn check_slip(row: &Load, loaded: [bool; 2]) -> Result<[f64; 2]> {
    let speeds = row.loaded_slip_m_s.ok_or("missing loaded contact speeds")?;
    if speeds
        .into_iter()
        .zip(loaded)
        .any(|(v, on)| !v.is_finite() || v < 0. || (!on && v != 0.))
    {
        return Err("invalid loaded contact speed".into());
    }
    Ok(speeds)
}

#[derive(Clone, Copy, PartialEq, Deserialize)]
pub(super) struct Cushion {
    step_index: usize,
    swing_foot: usize,
    touchdown_tick: usize,
    unloaded_tick: usize,
    previous_impulse_ns: f64,
    horizontal_adjustment_m: f64,
    height_adjustment_m: f64,
    // Absent in recordings made before speed-dependent braking was added.
    pub(super) descent_braking_m: Option<f64>,
    pub(super) withheld_seek_m: Option<f64>,
    reaction_filter_adjustment_m: Option<f64>,
    repeated_reaction_filter_adjustment_m: Option<f64>,
    minimum_share_adjustment: f64,
}

impl Cushion {
    pub(super) fn response_fields(&self) -> [bool; 4] {
        [
            self.descent_braking_m.is_some(),
            self.withheld_seek_m.is_some(),
            self.reaction_filter_adjustment_m.is_some(),
            self.repeated_reaction_filter_adjustment_m.is_some(),
        ]
    }
}

#[derive(Clone, Copy, Default, PartialEq)]
enum SecondPulse {
    #[default]
    Absent,
    Compressing,
    AwaitingRecoil,
    Settled,
}

#[derive(Clone, Copy)]
struct ReturnModel {
    partial_load: PartialResponse,
    standing_impulse_ns: f64,
}

impl Default for ReturnModel {
    fn default() -> Self {
        Self {
            partial_load: PartialResponse::Disabled,
            standing_impulse_ns: MASS * GRAVITY * DT,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct ReturnedFoot {
    filtered_impulse_ns: f64,
    repeated_filter_ns: f64,
    second: SecondPulse,
    second_peak_ns: f64,
    closed_return_impulse_ns: f64,
    sufficient_recoil: bool,
    model: ReturnModel,
    partial_load_fraction: Option<f64>,
    first_loaded_tick: Option<usize>,
    peak_ns: f64,
    trough_ns: Option<f64>,
    bypassed: bool,
    weak_contact: bool,
}

impl ReturnedFoot {
    /// Use only the already-solved impulse. Its timestamp is one before the actuator tick.
    fn adjustment(
        &mut self,
        sample_tick: usize,
        impulse: f64,
        stopped: bool,
        engagement: f64,
    ) -> f64 {
        const CONTACT_NS: f64 = 0.001;
        let capped_ns = impulse.min(1.);
        self.filtered_impulse_ns = 0.5 * (self.filtered_impulse_ns + capped_ns);
        // Independent decay form of a first-order filter with a 0.9 ms time constant.
        let decay = (-1.0_f64 / 0.9).exp();
        self.repeated_filter_ns = capped_ns + (self.repeated_filter_ns - capped_ns) * decay;
        if stopped && impulse > CONTACT_NS {
            self.first_loaded_tick.get_or_insert(sample_tick);
        }
        let Some(start) = self.first_loaded_tick else {
            return 0.;
        };
        // Integrate the raw reaction while the two compression pulses remain
        // closed. The weak sample ends this interval, so it contributes no load.
        if impulse > CONTACT_NS
            && !self.weak_contact
            && (!self.bypassed || self.second == SecondPulse::Compressing)
        {
            self.closed_return_impulse_ns += impulse;
        }
        if self.bypassed {
            if self.second == SecondPulse::Compressing {
                if impulse <= CONTACT_NS {
                    let weight = self.model.standing_impulse_ns;
                    let standing = weight * (sample_tick - start) as f64;
                    let required = 0.5 * standing;
                    // The partial-load law applies only when this closed catch
                    // carried the planned share on average but missed an equal
                    // share, and its second compression reached twice standing weight.
                    let full_load = self.closed_return_impulse_ns >= required;
                    if self.model.partial_load != PartialResponse::Disabled
                        && !full_load
                        && self.second_peak_ns >= 2. * weight
                        && self.closed_return_impulse_ns >= 0.22 * standing
                    {
                        self.partial_load_fraction = Some(self.closed_return_impulse_ns / required);
                    }
                    self.second = if impulse > 0.
                        && self.second_peak_ns >= weight
                        && (full_load || self.partial_load_fraction.is_some())
                    {
                        SecondPulse::AwaitingRecoil
                    } else {
                        SecondPulse::Absent
                    };
                } else {
                    self.second_peak_ns = self.second_peak_ns.max(impulse);
                }
            }
            return 0.;
        }
        if !self.weak_contact {
            // The first pulse must stay compressive until it reaches weak load.
            // Compare to the extrema so small successive changes still accumulate.
            if impulse <= 0. {
                self.bypassed = true;
            } else if impulse <= CONTACT_NS {
                self.weak_contact = true;
            } else if let Some(low) = self.trough_ns {
                self.bypassed = impulse > low + CONTACT_NS;
                if self.bypassed {
                    self.second = SecondPulse::Compressing;
                    self.second_peak_ns = impulse;
                }
                self.trough_ns = Some(low.min(impulse));
            } else {
                self.peak_ns = self.peak_ns.max(impulse);
                if impulse < self.peak_ns - CONTACT_NS {
                    self.trough_ns = Some(impulse);
                }
            }
            if !self.weak_contact {
                return 0.;
            }
        }
        let age = sample_tick - start + 1;
        let phase = (age.saturating_sub(11) as f64 / 22.).min(1.);
        let rise = (phase * std::f64::consts::FRAC_PI_2).sin().powi(2);
        0.006 * (self.filtered_impulse_ns - capped_ns) * engagement * rise
    }
    /// Excess in body weights, measured over the second compression alone.
    fn settled_overload(&self) -> Option<f64> {
        let weight = self.model.standing_impulse_ns;
        (self.second == SecondPulse::Settled && self.second_peak_ns > weight)
            .then(|| self.second_peak_ns / weight - 1.)
    }

    fn repeated_adjustment(
        &mut self,
        tick: usize,
        impulse: f64,
        upward_speed_m_s: f64,
        engagement: f64,
    ) -> f64 {
        if !matches!(
            self.second,
            SecondPulse::AwaitingRecoil | SecondPulse::Settled
        ) {
            return 0.;
        }
        let age = tick
            - self
                .first_loaded_tick
                .expect("settling follows the first return")
            + 1;
        // A lightly loaded first compression delays the reaction. Keep the
        // fractional onset when evaluating the 22 ms rise on the actuator clock.
        let first = (self.peak_ns / (0.22 * self.model.standing_impulse_ns)).clamp(0., 1.);
        let mut margin = 1. - self.partial_load_fraction.unwrap_or(first.powi(2));
        if self.model.partial_load == PartialResponse::Walking
            && self.partial_load_fraction.is_some()
        {
            margin = margin.max(0.25);
        }
        let delay_ms = 17. + 5. * margin;
        if self.second == SecondPulse::AwaitingRecoil {
            if age as f64 <= delay_ms {
                // Only a measured upward speed large enough to cover the normal
                // plant stroke in two rise intervals counts as rebound.
                self.sufficient_recoil |= upward_speed_m_s > 0.00125 / 0.044;
                return 0.;
            }
            self.second = if self.sufficient_recoil {
                SecondPulse::Settled
            } else {
                SecondPulse::Absent
            };
        }
        let Some(overload) = self.settled_overload() else {
            return 0.;
        };
        let phase = ((age as f64 - delay_ms) / 22.).clamp(0., 1.);
        let window = (phase * std::f64::consts::FRAC_PI_2).sin().powi(2);
        let residual = self.repeated_filter_ns - impulse.min(1.);
        let gain = if residual < 0. { 0.0045 } else { 0.00225 };
        let scale = match self.partial_load_fraction {
            Some(fraction) if self.model.partial_load == PartialResponse::Walking => {
                (fraction.sqrt() * overload).clamp(0., 1.375)
            }
            Some(fraction) => (fraction * overload).clamp(0., 1.5),
            None => (overload / 1.25).clamp(0., 1.).sqrt(),
        };
        gain * residual * engagement * window * scale
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct CushionCommands {
    gap: Option<(usize, f64)>,
    pub ticks: usize,
    peak_up_m: f64,
    peak_down_m: f64,
    filtered_excess_ns: f64,
    braking_recorded: Option<[bool; 4]>,
    stop_seeking: bool,
    returned_foot: ReturnedFoot,
}
impl CushionCommands {
    pub(super) fn for_recording(partial_load: PartialResponse, mass_kg: f64) -> Self {
        Self {
            returned_foot: ReturnedFoot {
                model: ReturnModel {
                    partial_load,
                    standing_impulse_ns: mass_kg * GRAVITY * DT,
                },
                ..Default::default()
            },
            ..Default::default()
        }
    }

    pub(super) fn settled_overload(&self) -> Option<f64> {
        self.returned_foot.settled_overload()
    }

    pub(super) fn accepted_walking_partial(&self) -> bool {
        let foot = &self.returned_foot;
        foot.model.partial_load == PartialResponse::Walking
            && foot.partial_load_fraction.is_some()
            && foot.settled_overload().is_some()
    }

    pub(super) fn observe(
        &mut self,
        tick: usize,
        plant: &Response,
        recorded: &Option<Cushion>,
        previous: &Load,
    ) -> Result<()> {
        let foot = 1 - plant.step_index % 2;
        let previous_ns = previous.upward_impulse_ns[foot];
        if previous_ns <= 0.001 && self.gap.is_none() {
            let closing_m_s = -previous.foot_vz_m_s[foot];
            self.gap = Some((tick - 1, closing_m_s));
        }
        // Reconstruct the motor height with squared half-sines from the measured
        // speed on the first unloaded tick and the immediately preceding reaction.
        let expected = self.gap.and_then(|(gap, incident_speed)| {
            let scale = ((incident_speed - 0.100) / 0.015).clamp(0., 1.);
            let age = (tick - gap) as f64;
            if scale <= 0. || age >= 150. {
                return None;
            }
            let ramp = |phase: f64| {
                (phase.clamp(0., 1.) * std::f64::consts::FRAC_PI_2)
                    .sin()
                    .powi(2)
            };
            let plant_age = (tick - plant.touchdown_tick) as f64;
            let release = ramp((750. - plant_age) / 250.);
            let excess = previous.upward_impulse_ns.iter().sum::<f64>()
                - self.returned_foot.model.standing_impulse_ns;
            let filtered = (self.filtered_excess_ns + 0.12 * (excess - self.filtered_excess_ns))
                .clamp(-0.5, 1.);
            let envelope = scale * ramp(age / 22.) * ramp((150. - age) / 75.) * release;
            let base_mm = -8. + 10. * filtered + 6. * previous_ns.min(1.);
            let braking = recorded.as_ref().and_then(|c| c.descent_braking_m);
            // The excess fraction is expressed as a difference of specific kinetic
            // energies. Both use the same effective foot mass, so it cancels.
            let energy = incident_speed * incident_speed;
            let fraction = ((energy - 0.115_f64.powi(2)) / energy).max(0.);
            // Reproduce the f64 order of the discrete switch: one ULP at this
            // boundary changes every command through the rest of the response.
            let incident_mm =
                150. * incident_speed * (1. - (0.115 / incident_speed).powi(2)).max(0.);
            let engagement = ((incident_mm - 1.25) / 1.25).clamp(0., 1.);
            let current_speed = (-previous.foot_vz_m_s[foot]).max(0.);
            let retreat_m = engagement * (0.150 * current_speed * fraction).min(0.008);
            let stop =
                self.stop_seeking || 150. * (current_speed - incident_speed) * engagement > 1.25;
            let withheld_m = if stop { 0.008 * engagement } else { 0. };
            let seek = if recorded
                .as_ref()
                .is_some_and(|c| c.withheld_seek_m.is_some())
            {
                withheld_m
            } else {
                0.
            };
            let mut returned_foot = self.returned_foot;
            let correction = returned_foot.adjustment(tick - 1, previous_ns, stop, engagement);
            let filter = if recorded
                .as_ref()
                .is_some_and(|c| c.reaction_filter_adjustment_m.is_some())
            {
                correction
            } else {
                0.
            };
            let repeated = returned_foot.repeated_adjustment(
                tick - 1,
                previous_ns,
                previous.foot_vz_m_s[foot],
                engagement,
            );
            let repeated_filter = if recorded
                .as_ref()
                .is_some_and(|c| c.repeated_reaction_filter_adjustment_m.is_some())
            {
                repeated
            } else {
                0.
            };
            let height_m = if braking.is_some() {
                (0.001 * base_mm + retreat_m + seek + filter + repeated_filter).clamp(-0.013, 0.013)
            } else {
                0.001 * base_mm
            };
            Some((
                gap,
                height_m * envelope,
                retreat_m * envelope,
                withheld_m * envelope,
                correction * envelope,
                repeated * envelope,
                filtered,
                stop,
                returned_foot,
            ))
        });
        match (recorded, expected) {
            (None, None) => {}
            (
                Some(command),
                Some((
                    gap,
                    height,
                    retreat,
                    withheld,
                    correction,
                    repeated,
                    filtered,
                    stop,
                    returned_foot,
                )),
            ) if command
                .descent_braking_m
                .is_none_or(|v| (v - retreat).abs() <= 1e-14)
                && command.withheld_seek_m.is_none_or(|v| {
                    command.descent_braking_m.is_some() && (v - withheld).abs() <= 1e-14
                })
                && command.reaction_filter_adjustment_m.is_none_or(|v| {
                    command.withheld_seek_m.is_some() && (v - correction).abs() <= 1e-14
                })
                && command
                    .repeated_reaction_filter_adjustment_m
                    .is_none_or(|v| {
                        command.reaction_filter_adjustment_m.is_some()
                            && (v - repeated).abs() <= 1e-14
                    })
                && self
                    .braking_recorded
                    .is_none_or(|fields| fields == command.response_fields())
                && command.unloaded_tick == gap
                && command.step_index == plant.step_index
                && command.swing_foot == foot
                && command.touchdown_tick == plant.touchdown_tick
                && (command.previous_impulse_ns - previous_ns).abs()
                    <= 1e-12 * (1. + previous_ns)
                && (command.height_adjustment_m - height).abs() <= 1e-14
                && command.horizontal_adjustment_m == 0.
                && command.minimum_share_adjustment == 0. =>
            {
                self.returned_foot = returned_foot;
                self.braking_recorded = Some(command.response_fields());
                self.stop_seeking = stop;
                self.ticks += 1;
                self.peak_up_m = self.peak_up_m.max(command.height_adjustment_m);
                self.peak_down_m = self.peak_down_m.max(-command.height_adjustment_m);
                self.filtered_excess_ns = filtered;
            }
            _ => {
                return Err(format!(
                    "recontact command contradicts preceding observations at {tick} ms"
                )
                .into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
struct Pulse {
    start_offset_ms: usize,
    left_right_ns: [f64; 2],
    both_ns: f64,
    com_delta_vz_m_s: f64,
    com_inferred_vertical_support_ns: f64,
    vertical_momentum_residual_ns: f64,
}

fn pulse(rows: &[Load], start: usize, offset: usize, width: usize) -> Pulse {
    let i = start + offset;
    let w = &rows[i..i + width];
    let left_right_ns = [0, 1].map(|side| w.iter().map(|r| r.upward_impulse_ns[side]).sum::<f64>());
    let both_ns = left_right_ns.iter().sum::<f64>();
    let com_delta_vz_m_s = rows[i + width - 1].com_vz_m_s - rows[i - 1].com_vz_m_s;
    let com_inferred_vertical_support_ns = MASS * (com_delta_vz_m_s + GRAVITY * DT * width as f64);
    Pulse {
        com_inferred_vertical_support_ns,
        start_offset_ms: offset,
        left_right_ns,
        both_ns,
        com_delta_vz_m_s,
        vertical_momentum_residual_ns: both_ns - com_inferred_vertical_support_ns,
    }
}

/// Keep the earliest tied maximum, considering windows wholly inside the interval.
struct Peaks {
    normal: Pulse,
    inferred: Pulse,
    disagreement: Pulse,
    left_right_ns: [f64; 2],
    left_right_start_offset_ms: [usize; 2],
}

fn peaks(rows: &[Load], start: usize, len: usize, width: usize) -> Peaks {
    let mut normal = pulse(rows, start, 0, width);
    let mut left_right_ns = normal.left_right_ns;
    let mut left_right_start_offset_ms = [0; 2];
    let mut inferred = normal.clone();
    let mut disagreement = normal.clone();
    for offset in 1..=len - width {
        let next = pulse(rows, start, offset, width);
        for (side, value) in next.left_right_ns.iter().copied().enumerate() {
            if value > left_right_ns[side] {
                left_right_ns[side] = value;
                left_right_start_offset_ms[side] = offset;
            }
        }
        if next.com_inferred_vertical_support_ns > inferred.com_inferred_vertical_support_ns {
            inferred = next.clone();
        }
        if next.vertical_momentum_residual_ns.abs()
            > disagreement.vertical_momentum_residual_ns.abs()
        {
            disagreement = next.clone();
        }
        if next.both_ns > normal.both_ns {
            normal = next;
        }
    }
    Peaks {
        normal,
        inferred,
        disagreement,
        left_right_ns,
        left_right_start_offset_ms,
    }
}

#[derive(Serialize)]
pub(super) struct WalkPeaks {
    left_right_combined_1ms_ns: [f64; 3],
    left_right_combined_20ms_ns: [f64; 3],
}

impl WalkPeaks {
    pub(super) fn measure(rows: &[Load]) -> Self {
        // Row zero is the reset state and carries no interval impulse.
        let maximum = |width| {
            let peaks = peaks(rows, 1, rows.len() - 1, width);
            let [left, right] = peaks.left_right_ns;
            [left, right, peaks.normal.both_ns]
        };
        Self {
            left_right_combined_1ms_ns: maximum(1),
            left_right_combined_20ms_ns: maximum(20),
        }
    }

    pub(super) fn preserved(&self, reference: &Self) -> bool {
        (0..3).all(|i| {
            self.left_right_combined_1ms_ns[i] <= reference.left_right_combined_1ms_ns[i]
                && self.left_right_combined_20ms_ns[i] <= reference.left_right_combined_20ms_ns[i]
        })
    }
}

#[cfg(test)]
mod whole_walk_tests {
    use super::*;
    #[test]
    fn final_interval_and_separate_peak_times_contribute_to_the_whole_walk() {
        let mut rows: Vec<Load> = (0..=1100).map(|_| Load::default()).collect();
        rows[0].upward_impulse_ns = [99., 99.];
        rows[1].upward_impulse_ns = [2., 0.];
        rows[1100].upward_impulse_ns = [0., 3.];
        let baseline = WalkPeaks::measure(&rows);
        assert_eq!(baseline.left_right_combined_1ms_ns, [2., 3., 3.]);
        assert_eq!(baseline.left_right_combined_20ms_ns, [2., 3., 3.]);
        rows[1081].upward_impulse_ns = [1., 0.];
        let current = WalkPeaks::measure(&rows);
        assert_eq!(current.left_right_combined_20ms_ns, [2., 3., 4.]);
        assert!(!current.preserved(&baseline));
        assert!(baseline.preserved(&current));
        rows[1100].upward_impulse_ns = [3., 0.];
        assert!(!WalkPeaks::measure(&rows).preserved(&baseline));
    }
}

#[derive(Clone, Serialize)]
struct Reload {
    unloaded_offset_ms: usize,
    reload_offset_ms: usize,
    first_1ms: Pulse,
    first_20ms: Pulse,
}

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct FirstSecond {
    qualifying_gap_offset_ms: Option<usize>,
    cushion_ticks: usize,
    peak_cushion_up_m: f64,
    peak_cushion_down_m: f64,
    peak_1ms: Pulse,
    peak_20ms: Pulse,
    peak_com_inferred_1ms: Pulse,
    peak_com_inferred_20ms: Pulse,
    largest_20ms_disagreement: Pulse,
    full_second: Pulse,
    left_right_independent_peak_1ms_ns: [f64; 2],
    left_right_peak_1ms_start_offset_ms: [usize; 2],
    left_right_peak_20ms_start_offset_ms: [usize; 2],
    left_right_independent_peak_20ms_ns: [f64; 2],
    reloads: Vec<Reload>,
    opposite_reloads: usize,
    open_gap_start_offset_ms: Option<usize>,
    opposite_open_gap_start_offset_ms: Option<usize>,
    landing_unloaded_ms: usize,
    opposite_unloaded_ms: usize,
    both_unloaded_ms: usize,
    left_right_loaded_slip_m: [f64; 2],
    left_right_loaded_slip_first_400ms_m: [f64; 2],
    left_right_max_forward_displacement_m: [f64; 2],
}

impl FirstSecond {
    pub(super) fn set_commands(&mut self, commands: &CushionCommands, touchdown_ms: usize) {
        self.qualifying_gap_offset_ms = commands
            .gap
            .filter(|(_, speed)| *speed > 0.100)
            .map(|(gap, _)| gap - touchdown_ms);
        self.cushion_ticks = commands.ticks;
        self.peak_cushion_up_m = commands.peak_up_m;
        self.peak_cushion_down_m = commands.peak_down_m;
    }

    pub(super) fn measure(rows: &[Load], start: usize, foot: usize) -> Self {
        let mut open_gap = None;
        let mut opposite_open_gap = None;
        let mut opposite_reloads = 0;
        let mut reloads = Vec::new();
        let mut unloaded = [0; 2];
        let mut both_unloaded_ms = 0;
        let mut slip = [0.; 2];
        let mut first_400 = [0.; 2];
        let mut displacement = [0.0_f64; 2];
        for (i, row) in rows[start..start + TICKS].iter().enumerate() {
            let loaded = row.upward_impulse_ns.map(|x| x > 0.001);
            let speeds = row
                .loaded_slip_m_s
                .expect("full-rate loaded slip was validated");
            for side in [0, 1] {
                unloaded[side] += usize::from(!loaded[side]);
                slip[side] += speeds[side] * DT;
                if i < 400 {
                    first_400[side] = slip[side];
                }
                displacement[side] =
                    displacement[side].max((row.foot_x_m[side] - rows[start].foot_x_m[side]).abs());
            }
            both_unloaded_ms += usize::from(loaded == [false; 2]);
            if !loaded[1 - foot] {
                opposite_open_gap.get_or_insert(i);
            } else if opposite_open_gap.take().is_some() {
                opposite_reloads += 1;
            }
            if !loaded[foot] {
                open_gap.get_or_insert(i);
            } else if let Some(gap) = open_gap.take() {
                // For a return in the last 19 ticks we still retain its full pulse.
                reloads.push(Reload {
                    unloaded_offset_ms: gap,
                    reload_offset_ms: i,
                    first_1ms: pulse(rows, start, i, 1),
                    first_20ms: pulse(rows, start, i, 20),
                });
            }
        }
        let tick = peaks(rows, start, TICKS, 1);
        let window = peaks(rows, start, TICKS, 20);
        Self {
            qualifying_gap_offset_ms: None,
            cushion_ticks: 0,
            peak_cushion_up_m: 0.,
            peak_cushion_down_m: 0.,
            peak_1ms: tick.normal,
            peak_20ms: window.normal,
            peak_com_inferred_1ms: tick.inferred,
            peak_com_inferred_20ms: window.inferred,
            largest_20ms_disagreement: window.disagreement,
            left_right_independent_peak_1ms_ns: tick.left_right_ns,
            left_right_peak_1ms_start_offset_ms: tick.left_right_start_offset_ms,
            left_right_peak_20ms_start_offset_ms: window.left_right_start_offset_ms,
            left_right_independent_peak_20ms_ns: window.left_right_ns,
            opposite_reloads,
            opposite_open_gap_start_offset_ms: opposite_open_gap,
            full_second: pulse(rows, start, 0, TICKS),
            reloads,
            open_gap_start_offset_ms: open_gap,
            landing_unloaded_ms: unloaded[foot],
            opposite_unloaded_ms: unloaded[1 - foot],
            both_unloaded_ms,
            left_right_loaded_slip_m: slip,
            left_right_loaded_slip_first_400ms_m: first_400,
            left_right_max_forward_displacement_m: displacement,
        }
    }
}
fn measured(l: &Landing) -> &FirstSecond {
    l.first_second
        .as_ref()
        .expect("both recontact lanes have full histories")
}

fn score(landings: &[Landing]) -> Value {
    let mut report = summarize(landings);
    let measurements: Vec<_> = landings.iter().map(measured).collect();
    let max = |f: fn(&FirstSecond) -> f64| measurements.iter().map(|w| f(w)).fold(0., f64::max);
    let mean = |f: fn(&FirstSecond) -> f64| {
        measurements.iter().map(|w| f(w)).sum::<f64>() / measurements.len() as f64
    };
    let total = |f: fn(&FirstSecond) -> usize| measurements.iter().map(|w| f(w)).sum::<usize>();
    let reload = |get: fn(&Reload) -> f64| {
        measurements
            .iter()
            .flat_map(|m| &m.reloads)
            .map(get)
            .max_by(f64::total_cmp)
    };
    report["first_second"] = json!({
        "worst_combined_1ms_ns":max(|w|w.peak_1ms.both_ns),
        "worst_com_inferred_1ms_ns":max(|w|w.peak_com_inferred_1ms.com_inferred_vertical_support_ns),
        "worst_com_inferred_20ms_ns":max(|w|w.peak_com_inferred_20ms.com_inferred_vertical_support_ns),
        "largest_20ms_disagreement_ns":max(|w|w.largest_20ms_disagreement.vertical_momentum_residual_ns.abs()),
        "worst_combined_20ms_ns":max(|w|w.peak_20ms.both_ns),
        "mean_peak_combined_1ms_ns":mean(|w|w.peak_1ms.both_ns),
        "mean_peak_combined_20ms_ns":mean(|w|w.peak_20ms.both_ns),
        "worst_combined_1ms_from_reload_ns":reload(|r|r.first_1ms.both_ns),
        "worst_combined_20ms_from_reload_ns":reload(|r|r.first_20ms.both_ns),
        "total_reloads":total(|w|w.reloads.len()),
        "opposite_reloads":total(|w|w.opposite_reloads),
        "placements_with_cushion_commands":total(|w|usize::from(w.cushion_ticks>0)),
        "cushion_command_ticks":total(|w|w.cushion_ticks),
        "peak_cushion_up_m":max(|w|w.peak_cushion_up_m),
        "peak_cushion_down_m":max(|w|w.peak_cushion_down_m),
        "worst_individual_foot_1ms_ns":max(|w|w.left_right_independent_peak_1ms_ns[0].max(w.left_right_independent_peak_1ms_ns[1])),
        "worst_individual_foot_20ms_ns":max(|w|w.left_right_independent_peak_20ms_ns[0].max(w.left_right_independent_peak_20ms_ns[1])),
        "unclosed_gaps":total(|w|usize::from(w.open_gap_start_offset_ms.is_some())),
        "landing_unloaded_ms":total(|w|w.landing_unloaded_ms),
        "opposite_unloaded_ms":total(|w|w.opposite_unloaded_ms),
        "both_unloaded_ms":total(|w|w.both_unloaded_ms),
        "mean_both_feet_loaded_slip_m":mean(|w|w.left_right_loaded_slip_m.iter().sum()),
        "max_single_foot_loaded_slip_m":max(|w|w.left_right_loaded_slip_m[0].max(w.left_right_loaded_slip_m[1])),
        "max_magnitude_peak_20ms_delta_vz_m_s":max(|w|w.peak_20ms.com_delta_vz_m_s.abs()),
        "max_absolute_momentum_residual_ns":max(|w|w.full_second.vertical_momentum_residual_ns.abs()),
    });
    report
}

#[derive(Serialize)]
struct ReturnLoad {
    peak_1ms_ns: f64,
    peak_20ms_ns: f64,
    loaded_slip_m: f64,
    sustained_start_offset_ms: Option<usize>,
}

impl ReturnLoad {
    fn measure(landing: &Landing, side: usize) -> Self {
        let sample = measured(landing);
        Self {
            peak_1ms_ns: sample.peak_1ms.both_ns,
            peak_20ms_ns: sample.peak_20ms.both_ns,
            loaded_slip_m: sample.left_right_loaded_slip_m[side],
            sustained_start_offset_ms: landing.transfer.sustained_start_offset_ms,
        }
    }

    fn preserves(&self, previous: &Self) -> bool {
        self.peak_1ms_ns <= previous.peak_1ms_ns
            && self.peak_20ms_ns <= previous.peak_20ms_ns
            && self.loaded_slip_m <= previous.loaded_slip_m
            && self.sustained_start_offset_ms.is_some()
    }
}

/// Score one specified return over a full second. The chronological maxima
/// of the two different window lengths may occur on different ticks.
pub(super) fn compare_return_step(old: &Landing, new: &Landing, step: u8) -> (bool, Value) {
    // The first step swings the right foot (index 1). Run::read validates each side.
    let side = usize::from(step % 2);
    let previous = ReturnLoad::measure(old, side);
    let current = ReturnLoad::measure(new, side);
    let passed = current.preserves(&previous) && current.peak_20ms_ns < previous.peak_20ms_ns;
    (
        passed,
        json!({"step":step,"swing_foot":(["left","right"][side]),
        "previous":previous,"current":current,"passed":passed}),
    )
}

/// These are independent rolling maxima for each foot, which can occur at
/// different times from one another and from the simultaneous bilateral peaks.
#[derive(Serialize)]
struct BothFeet {
    left_right_peak_1ms_ns: [f64; 2],
    left_right_peak_20ms_ns: [f64; 2],
    left_right_loaded_slip_m: [f64; 2],
}

impl BothFeet {
    fn measure(landing: &Landing) -> Self {
        let first = measured(landing);
        Self {
            left_right_peak_1ms_ns: first.left_right_independent_peak_1ms_ns,
            left_right_peak_20ms_ns: first.left_right_independent_peak_20ms_ns,
            left_right_loaded_slip_m: first.left_right_loaded_slip_m,
        }
    }

    fn preserves(&self, previous: &Self) -> bool {
        (0..2).all(|foot| {
            self.left_right_peak_1ms_ns[foot] <= previous.left_right_peak_1ms_ns[foot]
                && self.left_right_peak_20ms_ns[foot] <= previous.left_right_peak_20ms_ns[foot]
                && self.left_right_loaded_slip_m[foot] <= previous.left_right_loaded_slip_m[foot]
        })
    }
}

pub(super) fn compare_support_steps(
    old: &[Landing],
    new: &[Landing],
    selected: Option<u8>,
    both_feet: bool,
) -> (bool, Value) {
    let mut all_preserved = true;
    let mut selected_earlier = false;
    let mut steps = Vec::with_capacity(old.len());
    for (i, (a, b)) in old.iter().zip(new).enumerate() {
        let side = 1 - i % 2;
        let swing_foot = ["left", "right"][side];
        let previous = ReturnLoad::measure(a, side);
        let current = ReturnLoad::measure(b, side);
        let earlier = current
            .sustained_start_offset_ms
            .zip(previous.sustained_start_offset_ms)
            .is_some_and(|(now, before)| now < before);
        let no_later = current.sustained_start_offset_ms.is_some_and(|now| {
            previous
                .sustained_start_offset_ms
                .is_none_or(|before| now <= before)
        });
        let foot_metrics = both_feet.then(|| (BothFeet::measure(a), BothFeet::measure(b)));
        let feet_preserved = foot_metrics
            .as_ref()
            .is_none_or(|(old, new)| new.preserves(old));
        let preserved = current.preserves(&previous) && no_later && feet_preserved;
        all_preserved &= preserved;
        if selected.map(usize::from) == Some(i + 1) {
            selected_earlier = earlier;
        }
        let mut entry = json!({
            "step": i + 1,
            "swing_foot": swing_foot,
            "previous": previous,
            "current": current,
            "earlier_sustained_weight": earlier,
            "no_later_sustained_weight": no_later,
            "preserved_support_impact_and_slip": preserved,
        });
        if let Some((old, new)) = foot_metrics {
            entry["both_feet"] = json!({"previous":old,"current":new,"preserved":feet_preserved});
        }
        steps.push(entry);
    }
    let passed = all_preserved && (selected.is_none() || selected_earlier);
    (
        passed,
        json!({"step":selected,"passed":passed,"selected_step_earlier":selected.map(|_| selected_earlier),
        "all_steps_preserved_support_impact_and_slip":all_preserved,"steps":steps}),
    )
}

/// Compare closed-loop revisions over every paired landing. A shift in the
/// worst window or the worst step must still be visible in the result.
pub(super) fn compare_peaks(previous: &[Landing], current: &[Landing]) -> (bool, Value) {
    let worst = |rows: &[Landing]| {
        rows.iter()
            .map(|l| measured(l).peak_1ms.both_ns)
            .fold(0., f64::max)
    };
    let old = worst(previous);
    let new = worst(current);
    (
        new < old,
        json!({"lower_worst_combined_1ms":new < old,"previous_worst_1ms_ns":old,
            "current_worst_1ms_ns":new,"change_ns":new-old,"previous":score(previous)}),
    )
}

pub(super) fn compare(base: &[Landing], candidate: &[Landing]) -> (bool, Value) {
    let a = score(base);
    let b = score(candidate);
    let worst = |l: &[Landing]| {
        l.iter()
            .map(|v| measured(v).peak_20ms.both_ns)
            .fold(0., f64::max)
    };
    let lower = worst(candidate) < worst(base);
    let support = candidate
        .iter()
        .all(|l| l.transfer.sustained_start_offset_ms.is_some());
    let accuracy = candidate
        .iter()
        .map(|l| l.signed_error_m.abs())
        .sum::<f64>()
        / (candidate.len() as f64)
        < 0.001;
    let higher = |metric: fn(&FirstSecond) -> f64| {
        base.iter()
            .zip(candidate)
            .filter(|(a, b)| metric(measured(b)) > metric(measured(a)))
            .count()
    };
    let changes: Vec<_> = base
        .iter()
        .zip(candidate)
        .map(|(a, b)| measured(b).peak_20ms.both_ns - measured(a).peak_20ms.both_ns)
        .collect();
    (
        lower && support && accuracy,
        json!({
            "planted":a,"cushioned":b, "criteria":{"lower_worst_combined_20ms":lower,"all_sustained_by_400ms":support,"sub_millimetre_mean_placement_error":accuracy},
            "higher_peak_20ms_steps":higher(|x|x.peak_20ms.both_ns),"higher_peak_1ms_steps":higher(|x|x.peak_1ms.both_ns),
            "more_loaded_slip_steps":higher(|x|x.left_right_loaded_slip_m.iter().sum()),
            "larger_placement_error_steps":base.iter().zip(candidate).filter(|(x,y)|y.signed_error_m.abs()>x.signed_error_m.abs()).count(),
            "largest_step_increase_in_peak_20ms_ns":changes.into_iter().fold(0., f64::max),
            "worst_combined_20ms_change_fraction":(worst(base)>0.).then(||(worst(candidate)-worst(base))/worst(base))
        }),
    )
}

#[cfg(test)]
#[path = "recontact_tests.rs"]
mod tests;
