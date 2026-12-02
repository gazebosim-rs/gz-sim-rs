// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Refine a threatened lateral weight transfer from the last public observation.
use super::{DQuat, DVec3, SOLE_HALF, Sample};

/// A moving robot loading the outer quarter of a sole has little remaining
/// room to shift its normal force before the active contact set changes.
pub(super) fn moving_edge_load(sample: &Sample, cop: [Option<[f64; 3]>; 2]) -> bool {
    DVec3::from(sample.velocity_m_s).truncate().length() > 0.01
        && cop.into_iter().enumerate().any(|(i, center)| {
            center.is_some_and(|center| {
                let q = DQuat::from_array(sample.foot_orientations_xyzw[i]);
                let local =
                    q.inverse() * (DVec3::from(center) - DVec3::from(sample.foot_centers_m[i]));
                local.x.abs() > 0.75 * SOLE_HALF[0] || local.y.abs() > 0.75 * SOLE_HALF[1]
            })
        })
}

#[derive(Default)]
pub(super) struct Transfer {
    active: bool,
    shared_ticks: u32,
}

impl Transfer {
    pub(super) fn refine(&mut self, sample: &Sample, edge: bool) -> bool {
        let loads = [0, 1].map(|i| sample.floor_impulse_ns[i] + sample.sill_impulse_ns[i]);
        let [left, right] = sample.foot_centers_m;
        // This fixed upright walking course uses the same inverted-pendulum
        // capture estimate and lateral sole width as the gait controller.
        let capture =
            sample.com_m[1] + sample.velocity_m_s[1] * (sample.com_m[2].max(0.) / 9.81).sqrt();
        if !self.active {
            let stance = usize::from(loads[1] > loads[0]);
            let swing = 1 - stance;
            let separation = sample.foot_centers_m[swing][1] - sample.foot_centers_m[stance][1];
            let moving_toward_swing = separation * sample.velocity_m_s[1] > 0.;
            let projected = separation.signum() * (capture - sample.foot_centers_m[stance][1]);
            self.active = loads[stance] > 0.1
                && loads[swing] < 0.001
                && sample.foot_centers_m[swing][2] - sample.foot_centers_m[stance][2] > 0.003
                && moving_toward_swing
                && projected > SOLE_HALF[1] * 0.5;
        }
        if !self.active {
            return false;
        }
        let shared = loads
            .iter()
            .all(|&j| j > 0.1 * (loads[0] + loads[1]) && j > 0.001)
            && (left[1].min(right[1])..=left[1].max(right[1])).contains(&capture);
        self.shared_ticks = if shared && !edge {
            self.shared_ticks + 1
        } else {
            0
        };
        if self.shared_ticks >= 50 || sample.fallen() {
            self.active = false;
            self.shared_ticks = 0;
        }
        self.active
    }
}

#[cfg(test)]
#[path = "transfer_tests.rs"]
mod tests;
