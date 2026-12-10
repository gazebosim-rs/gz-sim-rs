// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[derive(Debug, Serialize)]
pub(super) struct Placement {
    pub foot: &'static str,
    pub liftoff_tick: usize,
    pub touchdown_tick: usize,
    pub peak_clearance_m: f64,
    /// Whole first public tick above 0.001 N·s after swing. Includes every
    /// native slice of that millisecond. This is neither a peak force nor
    /// the impulse of the entire weight transfer.
    pub landing_impulse_ns: f64,
    pub touchdown_substeps: u32,
    pub advance_m: f64,
    pub step_length_m: f64,
    pub stance_drift_m: f64,
}

impl Placement {
    // Use the command period only to group the steps. Both boundaries are
    // measured load transitions, independent of the commanded lift profile.
    fn measure(cycle: &[Sample], stance: usize) -> Result<Self> {
        let swing = 1 - stance;
        let single = |s: &Sample| !s.loaded[swing] && s.floor_impulse_ns[stance] > 0.1;
        let flight = cycle
            .split(|s| !single(s))
            .max_by_key(|span| span.len())
            .filter(|span| span.len() >= 500)
            .ok_or("missing sustained single support")?;
        let start = &flight[0];
        let i = start.tick - cycle[0].tick;
        let end = i + flight.len();
        if i == 0 || !cycle[i - 1].loaded[swing] || end == cycle.len() || !cycle[end].loaded[swing]
        {
            return Err("missing liftoff or touchdown".into());
        }
        let landing = &cycle[end];
        let origin = DVec3::from(start.foot_centers_m[stance]).truncate();
        let stance_drift_m = flight
            .iter()
            .map(|s| origin.distance(DVec3::from(s.foot_centers_m[stance]).truncate()))
            .fold(0., f64::max);
        let peak_clearance_m = flight
            .iter()
            .map(|s| s.sole_clearance_m[swing])
            .fold(0., f64::max);
        let advance_m = landing.foot_centers_m[swing][0] - start.foot_centers_m[swing][0];
        let step_length_m = landing.foot_centers_m[swing][0] - landing.foot_centers_m[stance][0];
        if !advance_m.is_finite()
            || !step_length_m.is_finite()
            || peak_clearance_m < 0.025
            || stance_drift_m > 0.005
            || advance_m < 0.05
            || step_length_m < 0.03
        {
            return Err(format!("bad swing at tick {}: clearance {peak_clearance_m}, drift {stance_drift_m}, advance {advance_m}, step {step_length_m}",start.tick).into());
        }
        Ok(Self {
            foot: ["left", "right"][swing],
            liftoff_tick: start.tick,
            touchdown_tick: landing.tick,
            peak_clearance_m,
            advance_m,
            step_length_m,
            stance_drift_m,
            landing_impulse_ns: landing.floor_impulse_ns[swing],
            touchdown_substeps: landing.landing_substeps,
        })
    }
}

#[derive(Debug, Serialize)]
pub(super) struct Report {
    pub steps: usize,
    pub ticks: usize,
    pub frames: usize,
    pub refined_ticks: usize,
    pub mass_kg: f64,
    pub commanded_step_length_m: f64,
    pub placements: Vec<Placement>,
    pub forward_m: f64,
    pub lateral_m: f64,
    pub peak_tilt_rad: f64,
    pub peak_foot_roll_rate_rad_s: f64,
    pub peak_effort_nm: f64,
    pub min_sole_clearance_m: f64,
    pub total_floor_impulse_ns: [f64; 2],
    pub vertical_momentum_residual_ns: f64,
    pub terminal_double_support_ticks: usize,
    pub reset_verified: bool,
}

impl Sample {
    pub(super) fn validate(&self, tick: usize, mass: f64) -> Result<()> {
        if self.tick != tick
            || self.time_ns != tick as u64 * 1_000_000
            || !mass.is_finite()
            || mass <= 0.
            || self.mass_kg != mass
            || self.loaded != self.floor_impulse_ns.map(|v| v > LOADED_NS)
            || (tick == 0 && self.landing_substeps != 0)
            || (tick > 0 && !matches!(self.landing_substeps, 1 | 4))
            || !DVec3::from(self.com_m).is_finite()
            || !DVec3::from(self.velocity_m_s).is_finite()
            || !DVec3::from(self.pelvis_m).is_finite()
            || self.pelvis_m[2] < 0.75
            || !(0.0..0.2).contains(&self.tilt_rad)
            || !self.peak_effort_nm.is_finite()
            || self.peak_effort_nm < 0.
        {
            return Err(format!("invalid clock, actuator or balance at tick {tick}").into());
        }
        for i in 0..2 {
            let toe = self.toe_clearance_m[i];
            let heel = self.heel_clearance_m[i];
            if !DVec3::from(self.foot_centers_m[i]).is_finite()
                || !toe.is_finite()
                || !heel.is_finite()
                || self.sole_clearance_m[i] != toe.min(heel)
                || self.sole_clearance_m[i] < -0.010
                || !(-5.0..=5.0).contains(&self.foot_roll_rate_rad_s[i])
                || !self.floor_impulse_ns[i].is_finite()
                || self.floor_impulse_ns[i] < 0.
            {
                return Err(format!("invalid foot {i} state or load at tick {tick}").into());
            }
        }
        Ok(())
    }
}

impl Report {
    pub fn measure(trace: &[Sample]) -> Result<Self> {
        if trace.len() != TICKS + 1 {
            return Err("incomplete walk".into());
        }
        let first = &trace[0];
        let last = &trace[TICKS];
        let mut peak_tilt_rad: f64 = 0.;
        let mut peak_foot_roll_rate_rad_s: f64 = 0.;
        let mut peak_effort_nm: f64 = 0.;
        let mut min_sole_clearance_m: f64 = 0.;
        let mut total_floor_impulse_ns = [0.; 2];
        for (tick, s) in trace.iter().enumerate() {
            s.validate(tick, first.mass_kg)?;
            peak_tilt_rad = peak_tilt_rad.max(s.tilt_rad);
            peak_effort_nm = peak_effort_nm.max(s.peak_effort_nm);
            for (i, total) in total_floor_impulse_ns.iter_mut().enumerate() {
                peak_foot_roll_rate_rad_s =
                    peak_foot_roll_rate_rad_s.max(s.foot_roll_rate_rad_s[i].abs());
                *total += s.floor_impulse_ns[i];
                min_sole_clearance_m = min_sole_clearance_m.min(s.sole_clearance_m[i]);
            }
        }
        let placements = trace
            .chunks_exact(CYCLE)
            .enumerate()
            .map(|(i, c)| Placement::measure(c, i % 2))
            .collect::<Result<Vec<_>>>()?;
        let forward_m = last.com_m[0] - first.com_m[0];
        let lateral_m = last.com_m[1] - first.com_m[1];
        let terminal_double_support_ticks = trace
            .iter()
            .rev()
            .take_while(|s| {
                s.floor_impulse_ns.iter().all(|&v| v > 0.01)
                    && DVec3::from(s.velocity_m_s).length() < 0.05
            })
            .count();
        let mass_kg = first.mass_kg;
        let expected =
            mass_kg * (9.81 * TICKS as f64 * 0.001 + last.velocity_m_s[2] - first.velocity_m_s[2]);
        let vertical_momentum_residual_ns = total_floor_impulse_ns.iter().sum::<f64>() - expected;
        if !forward_m.is_finite()
            || !vertical_momentum_residual_ns.is_finite()
            || forward_m < 0.35
            || lateral_m.abs() > 0.08
            || terminal_double_support_ticks < 1000
            || peak_effort_nm < 1.
            // Allow up to 0.05% of weight impulse for finite solver iterations.
            || vertical_momentum_residual_ns.abs() > 0.0005 * expected
        {
            return Err(format!("walk failed: travel {forward_m}, lateral {lateral_m}, hold {terminal_double_support_ticks}, peak effort {peak_effort_nm}, impulse residual {vertical_momentum_residual_ns}").into());
        }
        Ok(Self {
            steps: placements.len(),
            ticks: TICKS,
            frames: TICKS / FRAME_PERIOD + 1,
            refined_ticks: trace.iter().filter(|s| s.landing_substeps > 1).count(),
            mass_kg,
            commanded_step_length_m: LENGTH,
            placements,
            forward_m,
            lateral_m,
            peak_tilt_rad,
            peak_foot_roll_rate_rad_s,
            peak_effort_nm,
            min_sole_clearance_m,
            total_floor_impulse_ns,
            vertical_momentum_residual_ns,
            terminal_double_support_ticks,
            reset_verified: false,
        })
    }
}
