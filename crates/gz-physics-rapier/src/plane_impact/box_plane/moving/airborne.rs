// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Split one public step at contact changes. The motor clock and the
//! published impulse stay attached to the whole step.
use super::*;

impl AnkleSupport {
    fn append(&mut self, earlier: Self) {
        self.duration_s += earlier.duration_s;
        self.motor_work_j += earlier.motor_work_j;
        self.friction_loss_j += earlier.friction_loss_j;
        self.slip_distance_m += earlier.slip_distance_m;
        self.normal_impulse_ns += earlier.normal_impulse_ns;
        for (j, pre) in self
            .tangential_impulse_ns
            .iter_mut()
            .zip(earlier.tangential_impulse_ns)
        {
            *j += pre;
        }
        for (j, pre) in self
            .corner_impulses_ns
            .iter_mut()
            .zip(earlier.corner_impulses_ns)
        {
            *j += pre;
        }
    }
}

impl Ankle {
    pub(super) fn propagate(
        &self,
        mut state: Links,
        duration: f64,
        command: Option<f64>,
    ) -> Result<(Links, f64, MovingAnkleStep, bool), PhysicsError> {
        let effort = command.unwrap_or(0.);
        let mut loaded = self.supporting(state);
        if !loaded && command.is_some() {
            // Powered free motion uses the same planar model as stance.
            self.stance(state, effort)?;
        }
        let mut report = MovingAnkleStep::default();
        let mut load = None;
        let mut lift = None;
        let mut flight = 0.;
        let mut angle = 0.;
        let mut elapsed = 0.;
        let mut incoming = None;
        loop {
            let remaining = duration - elapsed;
            let arrival = if loaded {
                let part = match self.supported_interval(state, remaining, effort, incoming) {
                    Ok(interval) => interval,
                    // A completed strike can be valid even when the next
                    // interval requires the general contact solver.
                    Err(_) if remaining == 0. && incoming.is_some() => {
                        loaded = false;
                        break;
                    }
                    Err(error) => return Err(error),
                };
                state = part.end;
                angle += part.sweep;
                elapsed = if part.report.duration_s == remaining {
                    duration
                } else {
                    elapsed + part.report.duration_s
                };
                let mut combined = part.report;
                if let Some(earlier) = load {
                    combined.append(earlier);
                }
                load = Some(combined);
                if part.released {
                    loaded = false;
                    incoming = None;
                    // A release at the right boundary belongs to the next
                    // command. That command may immediately restore load.
                    if elapsed == duration {
                        break;
                    }
                    if lift.replace(elapsed).is_some() {
                        return Err(unresolved());
                    }
                    continue;
                }
                if !part.returned {
                    break;
                }
                Arrival::Rocking
            } else {
                let departing = lift == Some(elapsed);
                let swing = Swing::new(self, state, remaining, effort, departing)?;
                let (end, turn, hit, t) = swing.advance(remaining)?;
                state = end;
                angle += turn;
                flight += t;
                elapsed = if t == remaining {
                    duration
                } else {
                    elapsed + t
                };
                let Some(i) = hit else {
                    break;
                };
                Arrival::Flight(i)
            };
            if report.strike.impact.is_some() {
                return Err(unresolved());
            }
            incoming = Some(state);
            (state, report) = self.strike(state, elapsed, arrival, self.mu)?;
            loaded = self.supporting(state);
            if !loaded {
                if elapsed == duration {
                    break;
                }
                if self.model[1].restitution == 0. {
                    return Err(unresolved());
                }
            }
        }
        report.support = load;
        report.liftoff_time_s = lift;
        report.airborne_duration_s = flight;
        report.motor_work_j = effort * angle;
        Ok((state, angle, report, loaded))
    }
}
