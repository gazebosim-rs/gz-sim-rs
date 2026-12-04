// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Local step doubling after Bevy has prepared the forces for this tick.
use super::*;
use bevy_ecs::prelude::Resource;
use gz_physics::PhysicsError;
use gz_physics_multifidelity::{StepEstimate, StepTolerance};
use std::time::Duration;

#[derive(Resource)]
pub(super) struct Control {
    range: std::ops::Range<u64>,
    limit: u32,
    tolerance: StepTolerance,
    last: Option<StepEstimate>,
    pub(super) summary: Summary,
}

#[derive(Serialize)]
pub(super) struct Summary {
    window: std::ops::Range<u64>,
    limit: u32,
    scale: f64,
    controlled_ticks: u64,
    over_budget_ticks: u64,
    worst_ratio: f64,
    trial_solves: u64,
    committed_solves: u64,
    selected_grids: std::collections::BTreeMap<u32, u64>,
}

impl Control {
    pub(super) fn new(args: &Args) -> Result<Option<Self>> {
        let Some(scale) = args.error_control else {
            return Ok(None);
        };
        let range = args.error_window.map_or(0..args.ticks, |w| w.start..w.end);
        let limit = args.error_limit.unwrap_or(16);
        if !(scale.is_finite() && scale > 0.)
            || scale * 1e-6 == 0.
            || range.end > args.ticks
            || !(2..=64).contains(&limit)
            || !limit.is_power_of_two()
        {
            return Err("error control needs a positive finite scale, an in-trial window, and a power-of-two limit from 2 to 64".into());
        }
        let summary = Summary {
            window: range.clone(),
            limit,
            scale,
            controlled_ticks: 0,
            over_budget_ticks: 0,
            worst_ratio: 0.,
            trial_solves: 0,
            committed_solves: 0,
            selected_grids: Default::default(),
        };
        Ok(Some(Self {
            range,
            limit,
            summary,
            tolerance: StepTolerance {
                position_m: scale * 1e-6,
                angle_rad: scale * 1e-5,
                velocity_m_s: scale * 1e-3,
                angular_velocity_rad_s: scale * 1e-2,
                normal_impulse_ns: scale * 1e-3,
            },
            last: None,
        }))
    }

    pub(super) fn select(
        &mut self,
        be: &MultiFidelityBackend,
        start: Duration,
        dt: Duration,
        fixed: u32,
    ) -> std::result::Result<u32, PhysicsError> {
        self.last = None;
        if dt.is_zero() || !self.range.contains(&(start.as_millis() as u64)) {
            return Ok(fixed);
        }
        let estimate = be.estimate_contact_grid(dt, self.limit, self.tolerance)?;
        self.last = Some(estimate);
        Ok(estimate.substeps)
    }

    pub(super) fn record(&mut self, out: &mut impl Write, tick: u64, fixed: u32) -> Result<u32> {
        let s = &mut self.summary;
        let Some(e) = self.last.take() else {
            s.committed_solves += u64::from(fixed);
            return Ok(fixed);
        };
        s.controlled_ticks += 1;
        s.over_budget_ticks += u64::from(e.max_ratio > 1.);
        s.worst_ratio = s.worst_ratio.max(e.max_ratio);
        s.trial_solves += u64::from(2 * e.substeps - 1);
        s.committed_solves += u64::from(e.substeps);
        *s.selected_grids.entry(e.substeps).or_default() += 1;
        let d = e.difference;
        serde_json::to_writer(
            &mut *out,
            &serde_json::json!({
                "start_tick":tick,"substeps":e.substeps,"trial_solves":2*e.substeps-1,
                "max_ratio":e.max_ratio,"over_budget":e.max_ratio>1.,
                "position_m":d.position_m,"angle_rad":d.angle_rad,"velocity_m_s":d.velocity_m_s,
                "angular_velocity_rad_s":d.angular_velocity_rad_s,"normal_impulse_ns":d.normal_impulse_ns,
            }),
        )?;
        out.write_all(b"\n")?;
        Ok(e.substeps)
    }
}

#[cfg(test)]
#[path = "error_control_tests.rs"]
mod tests;
