// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Distances at the ends of measured 1 ms solves, in left/right foot order.
use serde::Serialize;

#[derive(Default)]
pub(super) struct SlideHistory {
    distances_m: Vec<[f64; 2]>,
}

impl SlideHistory {
    pub(super) fn push_interval(&mut self, speed_m_s: [f64; 2]) {
        let previous = self.total_m();
        self.distances_m
            .push(std::array::from_fn(|i| previous[i] + 0.001 * speed_m_s[i]));
    }

    fn total_m(&self) -> [f64; 2] {
        self.distances_m.last().copied().unwrap_or_default()
    }

    pub(super) fn compare(&self, previous: &Self) -> SlipComparison {
        // Both histories were validated against the same full walk clock.
        assert_eq!(self.distances_m.len(), previous.distances_m.len());
        let mut feet = [FootExcess::default(); 2];
        for (offset, (current, old)) in self
            .distances_m
            .iter()
            .zip(&previous.distances_m)
            .enumerate()
        {
            let tick_ms = offset + 1;
            for (i, foot) in feet.iter_mut().enumerate() {
                let excess_m = current[i] - old[i];
                if excess_m > 0. {
                    foot.first_excess_ms.get_or_insert(tick_ms);
                    foot.final_excess_since_ms.get_or_insert(tick_ms);
                    if excess_m > foot.peak_excess_m {
                        foot.peak_excess_m = excess_m;
                        foot.peak_excess_ms = Some(tick_ms);
                    }
                } else {
                    foot.final_excess_since_ms = None;
                }
            }
        }
        SlipComparison {
            preserved: feet.iter().all(|foot| foot.final_excess_since_ms.is_none()),
            previous_left_right_m: previous.total_m(),
            current_left_right_m: self.total_m(),
            left_right_history: feet,
        }
    }
}

#[derive(Serialize)]
pub(super) struct SlipComparison {
    pub(super) preserved: bool,
    previous_left_right_m: [f64; 2],
    current_left_right_m: [f64; 2],
    left_right_history: [FootExcess; 2],
}

#[derive(Clone, Copy, Default, Serialize)]
struct FootExcess {
    /// All times are absolute simulation milliseconds. Ties keep the first maximum.
    first_excess_ms: Option<usize>,
    peak_excess_ms: Option<usize>,
    peak_excess_m: f64,
    /// Start of the uninterrupted positive excess that lasts to the final solve.
    final_excess_since_ms: Option<usize>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transient_and_persistent_excess_are_distinguished_for_each_foot() {
        let mut release = SlideHistory::default();
        let mut candidate = SlideHistory::default();
        for speed in [[1., 0.], [0., 0.], [0., 2.], [0., 0.], [1., 2.], [1., 2.]] {
            release.push_interval([0.5, 1.]);
            candidate.push_interval(speed);
        }
        let result = candidate.compare(&release);
        let [left, right] = result.left_right_history;
        assert_eq!(
            (left.first_excess_ms, left.peak_excess_ms),
            (Some(1), Some(1))
        );
        assert_eq!(left.final_excess_since_ms, None);
        assert_eq!((right.first_excess_ms, right.peak_excess_ms), (None, None));
        assert!(result.preserved);
        release.push_interval([0., 0.]);
        candidate.push_interval([0.25, 1.]);
        let result = candidate.compare(&release);
        assert!(!result.preserved);
        assert_eq!(result.left_right_history[0].final_excess_since_ms, Some(7));
        assert_eq!(result.left_right_history[0].peak_excess_ms, Some(1));
        assert_eq!(result.left_right_history[1].peak_excess_ms, Some(7));
        assert_eq!(result.left_right_history[1].final_excess_since_ms, Some(7));
    }
}
