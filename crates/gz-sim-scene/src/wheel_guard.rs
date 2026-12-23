// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Conservative, forward-only demonstration controller, not a general collision planner.
use std::time::Duration;

/// A forward-facing scan covering the robot's path. Callers must validate wire metadata.
pub struct Scan<'a> {
    pub time: Duration,
    pub epoch: u64,
    pub ranges: &'a [f64],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopReason {
    MissingScan,
    StaleScan,
    InvalidScan,
    InvalidCommand,
    Obstacle,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    pub velocity: [f64; 2],
    pub reason: Option<StopReason>,
    pub nearest_m: Option<f64>,
}

/// Stops at 0.75 m, allowing clearance beyond the course chassis at 0.4 m/s.
/// An obstacle stop remains latched until the caller explicitly resets this state.
#[derive(Default)]
pub struct WheelGuard {
    stopped: bool,
}
impl WheelGuard {
    pub fn reset(&mut self) {
        self.stopped = false;
    }

    pub fn command(
        &mut self,
        now: Duration,
        epoch: u64,
        scan: Option<Scan<'_>>,
        requested: [f64; 2],
    ) -> Decision {
        let mut decision = Decision {
            velocity: [0.0; 2],
            reason: None,
            nearest_m: None,
        };
        let reason = if !requested.into_iter().all(f64::is_finite)
            || !(0.0..=0.4).contains(&requested[0])
            || requested[1].abs() > 0.4
        {
            Some(StopReason::InvalidCommand)
        } else if let Some(scan) = scan {
            if scan.epoch != epoch
                || now
                    .checked_sub(scan.time)
                    .is_none_or(|age| age > Duration::from_millis(150))
            {
                Some(StopReason::StaleScan)
            } else if scan.ranges.is_empty()
                || scan
                    .ranges
                    .iter()
                    .any(|range| range.is_nan() || *range < 0.0)
            {
                Some(StopReason::InvalidScan)
            } else {
                decision.nearest_m = scan
                    .ranges
                    .iter()
                    .copied()
                    .filter(|r| r.is_finite())
                    .reduce(f64::min);
                if decision.nearest_m.is_some_and(|r| r <= 0.75) {
                    self.stopped = true;
                }
                self.stopped.then_some(StopReason::Obstacle)
            }
        } else {
            Some(StopReason::MissingScan)
        };
        decision.reason = reason;
        if reason.is_none() {
            decision.velocity = requested;
        }
        decision
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn decide(guard: &mut WheelGuard, ranges: &[f64]) -> Decision {
        guard.command(
            Duration::from_secs(1),
            3,
            Some(Scan {
                time: Duration::from_secs(1),
                epoch: 3,
                ranges,
            }),
            [0.4, 0.1],
        )
    }
    #[test]
    fn obstacle_latches_until_reset_and_all_beams_participate() {
        let mut guard = WheelGuard::default();
        assert_eq!(
            decide(&mut guard, &[2.0, f64::INFINITY]).velocity,
            [0.4, 0.1]
        );
        assert_eq!(
            decide(&mut guard, &[2.0, 0.75]).reason,
            Some(StopReason::Obstacle)
        );
        assert_eq!(decide(&mut guard, &[3.0]).velocity, [0.0; 2]);
        guard.reset();
        assert_eq!(decide(&mut guard, &[3.0]).velocity, [0.4, 0.1]);
    }
    #[test]
    fn missing_stale_foreign_future_and_invalid_scans_never_move() {
        let mut guard = WheelGuard::default();
        assert_eq!(
            guard.command(Duration::ZERO, 0, None, [0.4, 0.0]).reason,
            Some(StopReason::MissingScan)
        );
        for ranges in [&[][..], &[f64::NAN], &[-1.0], &[f64::NEG_INFINITY]] {
            assert_eq!(
                decide(&mut guard, ranges).reason,
                Some(StopReason::InvalidScan)
            );
        }
        for (time, epoch) in [
            (Duration::ZERO, 3),
            (Duration::from_secs(2), 3),
            (Duration::from_secs(1), 2),
        ] {
            assert_eq!(
                guard
                    .command(
                        Duration::from_secs(1),
                        3,
                        Some(Scan {
                            time,
                            epoch,
                            ranges: &[5.0]
                        }),
                        [0.4, 0.0]
                    )
                    .reason,
                Some(StopReason::StaleScan)
            );
        }
        assert_eq!(decide(&mut guard, &[f64::INFINITY]).velocity, [0.4, 0.1]);
    }
    #[test]
    fn out_of_contract_commands_are_rejected_not_clamped() {
        for requested in [
            [-0.1, 0.0],
            [0.41, 0.0],
            [0.1, 0.41],
            [f64::NAN, 0.0],
            [0.0, f64::INFINITY],
        ] {
            assert_eq!(
                WheelGuard::default()
                    .command(Duration::ZERO, 0, None, requested)
                    .reason,
                Some(StopReason::InvalidCommand)
            );
        }
    }
}
