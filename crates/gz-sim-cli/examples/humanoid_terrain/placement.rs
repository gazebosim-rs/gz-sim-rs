// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

/// Longest contiguous physically loaded stance inside this gait's swing window.
/// Compare actual centers to the first loaded stance pose in that same interval.
#[derive(Default, Serialize)]
pub(super) struct Placement {
    pub(super) unloaded_ticks: u64,
    pub(super) stance_drift_m: f64,
    pub(super) landing_tick: Option<u64>,
    #[serde(skip)]
    current_ticks: u64,
    #[serde(skip)]
    origin: [f64; 2],
    #[serde(skip)]
    drift: f64,
}
impl Placement {
    pub(super) fn observe(&mut self, phase: u64, stance: usize, s: &Sample) {
        if !(2200..=5500).contains(&phase) || self.landing_tick.is_some() {
            return;
        }
        let load = |i: usize| s.floor_impulse_ns[i] + s.sill_impulse_ns[i];
        let swing = 1 - stance;
        if load(swing) < 0.001 && load(stance) > 0.1 && s.other_support_impulse_ns < 0.001 {
            let [x, y, _] = s.foot_centers_m[stance];
            if self.current_ticks == 0 {
                self.origin = [x, y];
                self.drift = 0.;
            }
            self.current_ticks += 1;
            self.drift = self
                .drift
                .max((x - self.origin[0]).hypot(y - self.origin[1]));
            if self.current_ticks >= self.unloaded_ticks {
                self.unloaded_ticks = self.current_ticks;
                self.stance_drift_m = self.drift;
            }
        } else {
            if self.current_ticks >= 500 && load(swing) > 0.001 {
                self.landing_tick = Some(s.tick);
            }
            self.current_ticks = 0;
        }
    }
}
