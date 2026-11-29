// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::SupportedRelease;
use std::time::Duration;

/// Response for a single loss of both pads during carriage travel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AirbornePhase {
    #[default]
    Holding,
    Sensed,
    Closing,
    Caught,
    Missed,
    Placed,
}

/// Observations in the carriage frame. Relative height and speed increase upward.
/// The support force is measured upward on the parcel from its designated receiver.
#[derive(Clone, Copy, Debug)]
pub struct AirborneReading {
    pub jaw_n: [f64; 2],
    pub relative_z_m: f64,
    pub relative_v_m_s: f64,
    pub receiver_n: f64,
}

/// Detect a falling parcel after an established grasp, wait out the configured response
/// latency and request reclosure. Compare actual pad/parcel overlap to the reach limit
/// before authorizing a catch. Construct a fresh guard for each manipulation.
pub struct AirborneCatch {
    phase: AirbornePhase,
    held_z: Option<f64>,
    delay: Duration,
    reach: f64,
    weight: f64,
    elapsed: Duration,
    settled: Duration,
    release: SupportedRelease,
}
impl AirborneCatch {
    /// Reach is the greatest downward COM displacement from the held pose at
    /// which the object can still intersect both pads.
    pub fn new(delay: Duration, reach_m: f64, weight_n: f64) -> Option<Self> {
        if !reach_m.is_finite() || reach_m <= 0. || !weight_n.is_finite() || weight_n <= 0. {
            return None;
        }
        Some(Self {
            phase: AirbornePhase::Holding,
            held_z: None,
            delay,
            reach: reach_m,
            weight: weight_n,
            elapsed: Duration::ZERO,
            settled: Duration::ZERO,
            release: SupportedRelease::default(),
        })
    }
    /// Call after a committed public interval. Missing/invalid readings cannot
    /// confirm a catch or authorize opening; a zero step leaves all history intact.
    pub fn observe(&mut self, dt: Duration, r: AirborneReading) -> AirbornePhase {
        use AirbornePhase::*;
        if dt.is_zero() {
            return self.phase;
        }
        if !r.jaw_n.iter().all(|n| n.is_finite() && *n >= 0.)
            || !r.relative_z_m.is_finite()
            || !r.relative_v_m_s.is_finite()
            || !r.receiver_n.is_finite()
        {
            self.settled = Duration::ZERO;
            self.release = SupportedRelease::default();
            return self.phase;
        }
        let bilateral = r.jaw_n.iter().all(|n| *n > 0.25);
        let free = r.jaw_n.iter().all(|n| *n < 0.01);
        let drop = self.held_z.unwrap_or(r.relative_z_m) - r.relative_z_m;
        match self.phase {
            Holding if bilateral => self.held_z = Some(r.relative_z_m),
            Holding
                if free && drop > 0.00015 && r.relative_v_m_s < -0.015 && r.receiver_n < 0.01 =>
            {
                self.phase = if self.delay.is_zero() {
                    Closing
                } else {
                    Sensed
                };
            }
            Sensed | Closing if free && drop > self.reach => self.phase = Missed,
            Sensed | Closing
                if self
                    .release
                    .observe(dt, r.receiver_n * dt.as_secs_f64(), self.weight) =>
            {
                self.phase = Missed
            }
            Sensed => {
                self.elapsed = self.elapsed.saturating_add(dt);
                if self.elapsed >= self.delay {
                    self.phase = Closing;
                }
            }
            Closing => {
                self.settled = if bilateral && r.relative_v_m_s.abs() < 0.012 && r.receiver_n < 0.01
                {
                    self.settled.saturating_add(dt)
                } else {
                    Duration::ZERO
                };
                if self.settled >= Duration::from_millis(10) {
                    self.release = SupportedRelease::default();
                    self.phase = Caught;
                }
            }
            Caught
                if self
                    .release
                    .observe(dt, r.receiver_n * dt.as_secs_f64(), self.weight) =>
            {
                self.phase = Placed
            }
            _ => {}
        }
        self.phase
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const STEP: Duration = Duration::from_millis(1);
    const HELD: AirborneReading = AirborneReading {
        jaw_n: [4., 4.],
        relative_z_m: 0.,
        relative_v_m_s: 0.,
        receiver_n: 0.,
    };
    const FREE: AirborneReading = AirborneReading {
        jaw_n: [0.; 2],
        relative_z_m: -0.003,
        relative_v_m_s: -0.1,
        receiver_n: 0.,
    };
    #[test]
    fn rejects_bad_geometry_and_observations() {
        for (reach, weight) in [(f64::NAN, 2.), (0., 2.), (0.05, f64::INFINITY), (0.05, -1.)] {
            assert!(AirborneCatch::new(STEP, reach, weight).is_none());
        }
        let mut c = AirborneCatch::new(Duration::ZERO, 0.05, 2.).unwrap();
        assert_eq!(c.observe(STEP, FREE), AirbornePhase::Holding);
        c.observe(STEP, HELD);
        for r in [
            AirborneReading {
                jaw_n: [-1., 0.],
                ..FREE
            },
            AirborneReading {
                relative_z_m: f64::NAN,
                ..FREE
            },
            AirborneReading {
                relative_v_m_s: f64::NAN,
                ..FREE
            },
            AirborneReading {
                receiver_n: f64::NAN,
                ..FREE
            },
            AirborneReading {
                receiver_n: 2.,
                ..FREE
            },
        ] {
            assert_eq!(c.observe(STEP, r), AirbornePhase::Holding);
        }
        assert_eq!(c.observe(Duration::ZERO, FREE), AirbornePhase::Holding);
        assert_eq!(c.observe(STEP, FREE), AirbornePhase::Closing);
        assert_eq!(
            c.observe(
                STEP,
                AirborneReading {
                    relative_z_m: -0.06,
                    ..FREE
                }
            ),
            AirbornePhase::Missed
        );
        assert_eq!(c.observe(STEP, HELD), AirbornePhase::Missed);
    }
    #[test]
    fn receiver_cannot_be_mistaken_for_a_regrasp() {
        let mut c = AirborneCatch::new(STEP, 0.09, 2.).unwrap();
        c.observe(STEP, HELD);
        c.observe(STEP, FREE);
        c.observe(STEP, FREE);
        let resting = AirborneReading {
            receiver_n: 2.,
            ..HELD
        };
        for _ in 0..19 {
            assert_eq!(c.observe(STEP, resting), AirbornePhase::Closing);
        }
        assert_eq!(c.observe(STEP, resting), AirbornePhase::Missed);
    }
    #[test]
    fn contact_and_support_require_continuous_evidence() {
        let mut c = AirborneCatch::new(STEP, 0.05, 2.).unwrap();
        c.observe(STEP, HELD);
        assert_eq!(c.observe(STEP, FREE), AirbornePhase::Sensed);
        assert_eq!(c.observe(STEP, FREE), AirbornePhase::Closing);
        for _ in 0..9 {
            c.observe(STEP, HELD);
        }
        c.observe(STEP, FREE);
        for _ in 0..9 {
            assert_eq!(c.observe(STEP, HELD), AirbornePhase::Closing);
        }
        assert_eq!(c.observe(STEP, HELD), AirbornePhase::Caught);
        let supported = AirborneReading {
            receiver_n: 2.,
            ..HELD
        };
        for _ in 0..19 {
            c.observe(STEP, supported);
        }
        c.observe(
            STEP,
            AirborneReading {
                jaw_n: [f64::NAN, 0.],
                ..supported
            },
        );
        for _ in 0..19 {
            assert_eq!(c.observe(STEP, supported), AirbornePhase::Caught);
        }
        assert_eq!(c.observe(STEP, supported), AirbornePhase::Placed);
    }
}
