// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use serde::Serialize;

pub(super) const HORIZON: usize = 400;
const DWELL: usize = 30;
const LOADED: f64 = 0.001;
const TEN_PERCENT_BODY_WEIGHT_NS: f64 = 0.10 * 75.0 * 9.81 * 0.001;

#[derive(Clone, Serialize)]
#[cfg_attr(test, derive(Default))]
pub(super) struct Transfer {
    pub sustained_start_offset_ms: Option<usize>,
    pub initial_contact_dwell_ms: usize,
    pub reload_count: usize,
    pub longest_unloaded_gap_ms: usize,
    pub worst_reload_1ms_ns: Option<f64>,
    pub worst_reload_20ms_ns: Option<f64>,
    pub peak_1ms_within_400ms_ns: f64,
    pub peak_20ms_within_400ms_ns: f64,
}

impl Transfer {
    /// A reload may start on the last observed tick; retain its complete 20 ms pulse.
    pub fn measure(load: &[f64; HORIZON + 19]) -> Self {
        let interval = &load[..HORIZON];
        let sustained_start_offset_ms = interval
            .windows(DWELL)
            .position(|block| block.iter().all(|&v| v >= TEN_PERCENT_BODY_WEIGHT_NS));
        let stop = sustained_start_offset_ms.map_or(HORIZON, |i| i + DWELL);
        let initial_contact_dwell_ms = interval.iter().take_while(|&&v| v > LOADED).count();
        let mut reload_count = 0;
        let mut gap = 0;
        let mut longest_unloaded_gap_ms = 0;
        let mut worst_reload_1ms_ns: Option<f64> = None;
        let mut worst_reload_20ms_ns: Option<f64> = None;
        for i in 1..stop {
            if load[i] <= LOADED {
                gap += 1;
                longest_unloaded_gap_ms = longest_unloaded_gap_ms.max(gap);
            } else if gap > 0 {
                reload_count += 1;
                gap = 0;
                let sum = load[i..i + 20].iter().sum::<f64>();
                worst_reload_1ms_ns =
                    Some(worst_reload_1ms_ns.map_or(load[i], |peak| peak.max(load[i])));
                worst_reload_20ms_ns = Some(worst_reload_20ms_ns.map_or(sum, |peak| peak.max(sum)));
            }
        }
        Self {
            sustained_start_offset_ms,
            initial_contact_dwell_ms,
            reload_count,
            longest_unloaded_gap_ms,
            worst_reload_1ms_ns,
            worst_reload_20ms_ns,
            peak_1ms_within_400ms_ns: interval.iter().copied().fold(0., f64::max),
            peak_20ms_within_400ms_ns: interval
                .windows(20)
                .map(|w| w.iter().sum::<f64>())
                .fold(0., f64::max),
        }
    }
}
