// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Pure bounded acquisition witnesses retained across one fixture lifecycle.
//! Record before and after fixture updates, including no-demand intervals. None and
//! the unchanged held sample add no witness; reset epochs remain distinct.
//! The 257-witness cap fails closed and never evicts a prior acquisition.
use std::time::Duration;

pub fn record<T: Copy>(history: &mut Vec<(Duration, u64, T)>, reading: Option<(Duration, u64, T)>) {
    if let Some(reading) = reading
        && history
            .last()
            .is_none_or(|old| (old.0, old.1) != (reading.0, reading.1))
    {
        // A strict total lifecycle evidence budget; overflow never evicts a witness.
        assert!(history.len() < 257, "bounded priming sample history");
        history.push(reading);
    }
}

pub fn at<T: Copy>(
    history: &[(Duration, u64, T)],
    time: Duration,
    epoch: u64,
) -> Option<(Duration, u64, T)> {
    history
        .iter()
        .find(|reading| reading.0 == time && reading.1 == epoch)
        .copied()
}
