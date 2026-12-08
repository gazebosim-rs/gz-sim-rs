// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Pure sample bookkeeping for a bounded first-packet acquisition window.
use std::time::Duration;

pub fn record<T: Copy>(history: &mut Vec<(Duration, u64, T)>, reading: Option<(Duration, u64, T)>) {
    if let Some(reading) = reading
        && history
            .last()
            .is_none_or(|old| (old.0, old.1) != (reading.0, reading.1))
    {
        // One entry witness plus the existing maximum of 256 advances.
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
