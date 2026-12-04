// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Manufacture a collision at an integer nanosecond. The solver gets only
//! position and velocity, never the time or the expected impulse.
use super::*;

impl Case {
    pub(super) fn step_ns(self) -> u64 {
        self.step_us * 1000
    }

    pub(super) fn impact_impulse(self) -> f64 {
        MASS * (1. + self.restitution) * SPEED
    }

    fn support(self, duration_ns: u64) -> f64 {
        if self.restitution == 0. {
            MASS * self.gravity * duration_ns as f64 * 1e-9
        } else {
            0.
        }
    }

    pub(super) fn total_impulse(self) -> f64 {
        self.impact_impulse() + self.support(END_NS - self.impact_ns)
    }

    // Intervals are (start, end], except that the first owns t = 0.
    fn lands(self, end: u64) -> bool {
        end != 0
            && self.impact_ns <= end
            && (end == self.step_ns() || self.impact_ns > end - self.step_ns())
    }

    pub(super) fn exact(self, end: u64) -> Sample {
        let seconds = (end as f64 - self.impact_ns as f64) * 1e-9;
        let incoming = end == 0 || end < self.impact_ns;
        let v = if incoming {
            -SPEED
        } else {
            self.restitution * SPEED
        };
        let g = if incoming || self.restitution != 0. {
            self.gravity
        } else {
            0.
        };
        let j = if self.lands(end) {
            self.impact_impulse()
        } else {
            0.
        };
        Sample {
            z_m: RADIUS + seconds * (v - 0.5 * g * seconds),
            vz_m_s: v - g * seconds,
            impulse_ns: j + self.support(end.saturating_sub(self.impact_ns).min(self.step_ns())),
        }
    }

    pub(super) fn verify_clock(self, end: u64, seconds: Option<f64>) -> Result<Option<f64>> {
        match (self.lands(end), seconds) {
            (false, None) => Ok(None),
            (true, Some(t)) if (0.0..=self.step_ns() as f64 * 1e-9).contains(&t) => {
                let clock = (end - self.step_ns()) as f64 + t * 1e9;
                check("impact time (ns)", clock, self.impact_ns as f64, 0.001)?;
                Ok(Some(clock))
            }
            _ => Err(
                format!("unexpected or missing impact at tick ending {end} ns: {seconds:?}").into(),
            ),
        }
    }

    pub(super) fn verify(self, result: &Summary) -> Result<()> {
        check(
            "resolved position error (m)",
            result.max_position_error_m,
            0.,
            1e-10,
        )?;
        check(
            "resolved velocity error (m/s)",
            result.max_velocity_error_m_s,
            0.,
            1e-10,
        )?;
        check(
            "resolved impulse error (N s)",
            result.max_impulse_error_ns,
            0.,
            IMPULSE_TOL,
        )?;
        check(
            "integrated reaction (N s)",
            result.total_impulse_ns,
            self.total_impulse(),
            IMPULSE_TOL,
        )
    }
}
