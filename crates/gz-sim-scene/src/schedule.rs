// Copyright (C) 2017, 2019, 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use std::time::Duration;

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ScheduleError {
    #[error("sensor rate has no finite representable sampling period")]
    InvalidRate,
    #[error("sensor sampling time overflow")]
    TimeOverflow,
}

#[derive(Debug, Clone)]
/// Native nanosecond sensor cadence, without callbacks or an executor.
pub struct SampleSchedule {
    period: Option<Duration>,
    next: Duration,
}

impl SampleSchedule {
    /// Runtime control preserves phase. Native NaN is continuous; positive
    /// infinity has a zero reciprocal, clamped to one native clock tick.
    pub fn change_runtime_rate(&mut self, rate_hz: f64) -> Result<(), ScheduleError> {
        let period = if rate_hz.is_nan() {
            None
        } else if rate_hz == f64::INFINITY {
            Some(Duration::from_nanos(1))
        } else {
            Self::new(rate_hz)?.period
        };
        self.period = period;
        Ok(())
    }

    pub fn reset(&mut self) {
        self.next = Duration::ZERO;
    }

    pub fn new(rate_hz: f64) -> Result<Self, ScheduleError> {
        if !rate_hz.is_finite() {
            return Err(ScheduleError::InvalidRate);
        }
        let period = if rate_hz <= 0.0 {
            None
        } else {
            let nanoseconds = (1.0 / rate_hz) * 1_000_000_000.0;
            // Native Linux steady_clock casts double seconds to signed ns.
            if !nanoseconds.is_finite() || nanoseconds >= i64::MAX as f64 {
                return Err(ScheduleError::InvalidRate);
            }
            Some(Duration::from_nanos((nanoseconds as u64).max(1)))
        };
        Ok(Self {
            period,
            next: Duration::ZERO,
        })
    }

    /// Raw pending-deadline readiness for collective sensor-manager admission.
    /// A runtime continuous rate does not erase or bypass that raw deadline.
    pub fn is_due(&self, now: Duration) -> bool {
        now >= self.next
    }

    /// Cadence admission for a direct sensor update, such as a camera request.
    /// Continuous rates bypass a future deadline without changing its phase;
    /// collective manager gates must continue to use the raw `is_due` predicate.
    pub fn is_direct_update_due(&self, now: Duration) -> bool {
        self.period.is_none() || self.is_due(now)
    }

    pub fn take_sample(&mut self, now: Duration, forced: bool) -> Result<bool, ScheduleError> {
        let Some(period) = self.period else {
            return Ok(true);
        };
        if forced {
            return Ok(true);
        }
        if now < self.next {
            return Ok(false);
        }
        let next = self
            .next
            .checked_add(period)
            .ok_or(ScheduleError::TimeOverflow)?;
        self.next = if next <= now {
            // Preserve native phase without multiplying a possibly huge tick count.
            let remainder = (now - next).as_nanos() % period.as_nanos();
            now.checked_add(period - Duration::from_nanos(remainder as u64))
                .ok_or(ScheduleError::TimeOverflow)?
        } else {
            next
        };
        Ok(true)
    }
}

#[cfg(test)]
#[path = "../tests/private/schedule.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/m118_schedule.rs"]
mod m118_tests;
