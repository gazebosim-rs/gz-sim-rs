// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Choose the native contact resolution before the next public solve.
use super::*;
use parry3d_f64::{
    math::{Pose, Rotation, Vector},
    query,
    shape::Cuboid,
};

#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub(super) struct Window {
    pub(super) start: u64,
    pub(super) end: u64,
}
impl std::str::FromStr for Window {
    type Err = &'static str;
    fn from_str(s: &str) -> std::result::Result<Self, Self::Err> {
        let (a, b) = s.split_once("..").ok_or("use START..END")?;
        let start = a.parse().map_err(|_| "invalid start tick")?;
        let end = b.parse().map_err(|_| "invalid end tick")?;
        if start >= end {
            return Err("window must have positive duration");
        }
        Ok(Self { start, end })
    }
}

pub(super) fn validate(args: &Args) -> Result<()> {
    if let Some(count) = args.window_substeps
        && (!args.reference_substeps.is_power_of_two()
            || !count.is_power_of_two()
            || !(2..=64).contains(&count)
            || count <= args.reference_substeps)
    {
        return Err(
            "window-substeps must be a power of two through 64 above reference-substeps".into(),
        );
    }
    if (args.auto_landing
        || args.auto_transfer
        || args.pressure_transfer
        || args.landing_window.is_some())
        && args.reference_substeps <= 1
        && args.window_substeps.is_none()
    {
        return Err("landing refinement requires 2, 4, 8 or 16 native substeps".into());
    }
    if args.landing_window.is_some_and(|w| w.end > args.ticks) {
        return Err("landing window exceeds trial duration".into());
    }
    Ok(())
}

#[derive(Default)]
struct Foot {
    airborne: bool,
    previous_gap: f64,
    tail: u8,
}
impl Foot {
    fn refine(&mut self, gap: f64, loaded: bool) -> bool {
        // Arm only after true clearance. A nearby foot carrying the body at rest
        // must never request perpetual refinement.
        if !loaded && gap > 0.003 {
            self.airborne = true;
        }
        let closing = self.previous_gap - gap;
        self.previous_gap = gap;
        if self.airborne && loaded {
            self.airborne = false;
            self.tail = 10;
        }
        if self.tail > 0 {
            self.tail -= 1;
            return true;
        }
        self.airborne && closing > 0. && gap <= 0.001 + closing * 2.
    }
}

#[derive(Default, Serialize)]
pub(super) struct Schedule {
    #[serde(skip)]
    feet: [Foot; 2],
    #[serde(skip)]
    transfer: super::transfer::Transfer,
    refined_intervals: Vec<Window>,
    refined_ticks: u64,
    native_solves: u64,
}

fn gap(state: gz_physics::BodyState, height_mm: f64) -> Result<f64> {
    let rotation = DQuat::from_array(state.orientation);
    let vertical = rotation.inverse() * DVec3::Z;
    let floor = state.position[2] - vertical.abs().dot(DVec3::from(SOLE_HALF));
    if height_mm == 0. || floor <= 0. {
        return Ok(floor.max(0.));
    }
    let h = height_mm * 0.001;
    let foot = Pose::from_parts(
        Vector::from_array(state.position),
        Rotation::from_array(state.orientation),
    );
    let sill = Pose::translation(EDGE + 0.6, 0., h * 0.5);
    let distance = query::distance(
        &foot,
        &Cuboid::new(Vector::from_array(SOLE_HALF)),
        &sill,
        &Cuboid::new(Vector::new(0.6, 0.5, h * 0.5)),
    )?
    .distance;
    Ok(floor.min(distance))
}
impl Schedule {
    pub(super) fn next(
        &mut self,
        args: &Args,
        robot: &Robot,
        sim: &Simulation,
        sample: &Sample,
    ) -> Result<u32> {
        let tick = sample.tick;
        let refine = if args.auto_transfer || args.pressure_transfer {
            let edge = args.pressure_transfer
                && super::transfer::moving_edge_load(
                    sample,
                    sim.world().resource::<pressure::FootPressure>().centers(),
                );
            self.transfer.refine(sample, edge)
        } else if args.auto_landing {
            let physics = sim.world().resource::<PhysicsBackend>();
            let mut active = false;
            for (i, foot) in self.feet.iter_mut().enumerate() {
                let state = physics
                    .state(robot.feet[i])
                    .ok_or("missing foot at landing")?;
                let loaded = sample.floor_impulse_ns[i] + sample.sill_impulse_ns[i] > 0.001;
                active |= foot.refine(gap(state, args.height_mm)?, loaded);
            }
            active
        } else {
            args.landing_window
                .is_none_or(|w| (w.start..w.end).contains(&tick))
        };
        let cuts = match (refine, args.window_substeps) {
            (true, Some(count)) => count,
            (true, None) | (false, Some(_)) => args.reference_substeps,
            (false, None) => 1,
        };
        self.native_solves += u64::from(cuts);
        if cuts > 1 {
            self.refined_ticks += 1;
            match self.refined_intervals.last_mut() {
                Some(w) if w.end == tick => w.end += 1,
                _ => self.refined_intervals.push(Window {
                    start: tick,
                    end: tick + 1,
                }),
            }
        }
        Ok(cuts)
    }
}

/// Keep evenly spaced playback and physical events through the end of long trials.
pub(super) fn record_frame(
    args: &Args,
    tick: u64,
    cuts: u32,
    event: bool,
    recorded: usize,
) -> bool {
    const PERIOD: u64 = 40;
    const FRAME_LIMIT: u64 = 4096; // Native replay format v1.
    if event
        || tick.is_multiple_of(PERIOD)
        || tick == args.ticks
        || tick == args.push_at
        || tick == args.push_at + args.push_ticks
    {
        return true;
    }
    // Reserve every remaining periodic frame and up to six exceptional frames:
    // first load on each foot, first fall, two push boundaries, and the final tick.
    let reserve = args.ticks / PERIOD - tick / PERIOD + 6;
    cuts > 1
        && (args.landing_window.is_some()
            || args.auto_landing
            || args.auto_transfer
            || args.pressure_transfer)
        && (recorded as u64 + reserve < FRAME_LIMIT)
}

pub(super) fn timings(costs: &[(u32, u64)]) -> serde_json::Value {
    let summary = |mut ns: Vec<u64>| {
        ns.sort_unstable();
        let quantile = |p: usize| {
            ns.len()
                .checked_mul(p)
                .and_then(|n| n.div_ceil(100).checked_sub(1))
                .map(|i| ns[i])
        };
        serde_json::json!({"ticks":ns.len(),"p50_ns":quantile(50),"p95_ns":quantile(95),"p99_ns":quantile(99),"total_ns":ns.iter().sum::<u64>()})
    };
    serde_json::json!({
        "all":summary(costs.iter().map(|x|x.1).collect()),
        "ordinary":summary(costs.iter().filter(|x|x.0==1).map(|x|x.1).collect()),
        "refined":summary(costs.iter().filter(|x|x.0>1).map(|x|x.1).collect())
    })
}

#[cfg(test)]
#[path = "landing_tests.rs"]
mod tests;
