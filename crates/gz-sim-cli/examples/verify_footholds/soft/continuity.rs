// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Foot loading and forward drift over the *entire* landing horizon.
use super::transfer::HORIZON;
use serde::Serialize;

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct Continuity {
    pub gaps: usize,
    pub reloads: usize,
    pub unloaded_ms: usize,
    pub longest_gap_ms: usize,
    pub worst_reload_1ms_ns: Option<f64>,
    pub worst_reload_20ms_ns: Option<f64>,
    pub peak_100ms_within_400ms_ns: f64,
    pub last_minus_first_x_m: f64,
    pub max_absolute_drift_m: f64,
    pub max_absolute_loaded_drift_m: f64,
}

impl Continuity {
    /// Index zero is the first loaded tick. A gap still open on the last tick
    /// counts toward the gap total even when its reload is outside the horizon.
    pub fn measure(load: &[f64; HORIZON + 19], x: &[f64; HORIZON]) -> Self {
        let mut gaps = 0;
        let mut reloads = 0;
        let mut unloaded_ms = 0;
        let mut current_gap = 0;
        let mut longest_gap_ms = 0;
        let mut peak_reload = 0.0_f64;
        let mut peak_reload_20 = 0.0_f64;
        let mut max_absolute_drift_m = 0.0_f64;
        let mut max_absolute_loaded_drift_m = 0.0_f64;
        for i in 0..HORIZON {
            let drift = (x[i] - x[0]).abs();
            max_absolute_drift_m = max_absolute_drift_m.max(drift);
            if load[i] <= 0.001 {
                gaps += usize::from(current_gap == 0);
                unloaded_ms += 1;
                current_gap += 1;
                longest_gap_ms = longest_gap_ms.max(current_gap);
            } else {
                max_absolute_loaded_drift_m = max_absolute_loaded_drift_m.max(drift);
                if current_gap != 0 {
                    reloads += 1;
                    current_gap = 0;
                    peak_reload = peak_reload.max(load[i]);
                    peak_reload_20 = peak_reload_20.max(load[i..i + 20].iter().sum());
                }
            }
        }
        Self {
            gaps,
            reloads,
            unloaded_ms,
            longest_gap_ms,
            worst_reload_1ms_ns: (reloads > 0).then_some(peak_reload),
            worst_reload_20ms_ns: (reloads > 0).then_some(peak_reload_20),
            peak_100ms_within_400ms_ns: load[..HORIZON]
                .windows(100)
                .map(|w| w.iter().sum::<f64>())
                .fold(0., f64::max),
            last_minus_first_x_m: x[HORIZON - 1] - x[0],
            max_absolute_drift_m,
            max_absolute_loaded_drift_m,
        }
    }
}
