// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! One sagittal friction constraint shared by the loaded part of the sole.
//! Integrate each smooth mode separately, including the first moment of
//! friction needed to reconstruct the horizontal center of mass.
use super::*;

#[derive(Clone, Copy, Default)]
pub(super) struct Tangent {
    pub slip: f64,
    pub impulse: f64,
    pub displacement: f64,
    pub loss: f64,
    pub distance: f64,
}

impl Tangent {
    pub(super) fn add(self, rhs: Self, dt: f64) -> Self {
        Self {
            slip: self.slip + dt * rhs.slip,
            impulse: self.impulse + dt * rhs.impulse,
            displacement: self.displacement + dt * rhs.displacement,
            loss: self.loss + dt * rhs.loss,
            distance: self.distance + dt * rhs.distance,
        }
    }

    pub(super) fn converged(self, other: Self) -> bool {
        let values = |t: Self| [t.slip, t.impulse, t.displacement, t.loss, t.distance];
        values(self)
            .into_iter()
            .zip(values(other))
            .all(|(a, b)| (a - b).abs() <= ROTATION_TOL * (1. + b.abs()))
    }
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Mode {
    Auto,
    Grip,
    Slide(f64),
}

// For tangential force T the normal reaction and slip acceleration
// are N = normal + coupling*T and du/dt = acceleration + mobility*T.
pub(super) struct Law {
    pub normal: f64,
    pub coupling: f64,
    pub acceleration: f64,
    pub mobility: f64,
}

impl Law {
    pub(super) fn solve(
        &self,
        stance: &Stance,
        t: Tangent,
    ) -> Result<(Tangent, Mode), PhysicsError> {
        if !self.mobility.is_finite() || self.mobility <= 0. {
            return Err(unresolved());
        }
        let mu = stance.pair.mu;
        let hold = -self.acceleration / self.mobility;
        let limit = mu * (self.normal + self.coupling * hold);
        let mode = match stance.mode {
            Mode::Auto if t.slip != 0. => Mode::Slide(t.slip.signum()),
            Mode::Auto if hold.abs() <= limit * (1. + 64. * f64::EPSILON) => Mode::Grip,
            Mode::Auto => Mode::Slide(self.acceleration.signum()),
            fixed => fixed,
        };
        let (force, slip, distance) = if let Mode::Slide(direction) = mode {
            // Solve T = -direction * mu * N(T), including the effect
            // of friction on the load carried by the rocking edge.
            let k = direction * mu;
            let denominator = 1. + k * self.coupling;
            if denominator <= 64. * f64::EPSILON {
                return Err(unresolved());
            }
            let force = -k * self.normal / denominator;
            (
                force,
                self.acceleration + self.mobility * force,
                direction * t.slip,
            )
        } else {
            (hold, 0., 0.)
        };
        if !force.is_finite() || !slip.is_finite() {
            return Err(unresolved());
        }
        Ok((
            Tangent {
                slip,
                impulse: force,
                displacement: t.impulse / stance.pair.mass,
                loss: -force * t.slip,
                distance,
            },
            mode,
        ))
    }
}

impl Stance<'_> {
    // Find the first stop or exit from the static cone. The old sliding
    // solution can cross zero twice even when both sampled speeds agree
    // in sign. In that case bracket the minimum of directed slip first.
    fn switch_time(
        &self,
        y: Motion,
        edge: f64,
        trial: Segment,
        span: f64,
        right: bool,
    ) -> Result<Option<f64>, PhysicsError> {
        let auto = Self {
            mode: Mode::Auto,
            ..*self
        };
        let at = |t| self.smooth(y, edge, t, false);
        let crossed = |s: Segment| -> Result<bool, PhysicsError> {
            Ok(if let Mode::Slide(d) = self.mode {
                d * s.end.tangent.slip <= 0.
            } else {
                auto.evaluate(s.end, s.edge)?.1 != Mode::Grip
            })
        };
        let mut lo = 0.;
        let mut start = Segment {
            end: y,
            edge,
            hit: None,
            released: false,
        };
        for (mut hi, end) in [(0.5 * span, at(0.5 * span)?), (span, trial)] {
            let mut found = crossed(end)?;
            if !found && let Mode::Slide(d) = self.mode {
                let slope = |s: Segment| -> Result<f64, PhysicsError> {
                    Ok(d * self.rhs(s.end, s.edge)?.tangent.slip)
                };
                let a = slope(end)?;
                if right
                    && hi == span
                    && a < 0.
                    && d * end.end.tangent.slip <= SLIP_TOL_M_S.min(-a * RETURN_TIME_TOL_S)
                {
                    return Ok(Some(span));
                }
                if a > 0. && slope(start)? < 0. {
                    let (mut l, mut r) = (lo, hi);
                    for _ in 0..48 {
                        let t = (l + r) * 0.5;
                        if slope(at(t)?)? < 0. {
                            l = t;
                        } else {
                            r = t;
                        }
                    }
                    found = crossed(at(r)?)?;
                    if found {
                        hi = r;
                    }
                }
            }
            if !found {
                start = end;
                lo = hi;
                continue;
            }
            for _ in 0..48 {
                let t = 0.5 * (lo + hi);
                if crossed(at(t)?)? {
                    hi = t;
                } else {
                    lo = t;
                }
            }
            return Ok(Some(hi));
        }
        Ok(None)
    }

    // Using a fixed mode inside each RK trial avoids reversing friction at
    // an intermediate stage, which can introduce chatter or false sticking.
    pub(super) fn advance(
        &self,
        mut y: Motion,
        mut edge: f64,
        h: f64,
        right: bool,
    ) -> Result<Segment, PhysicsError> {
        if self.pair.mu == 0. {
            return self.smooth(y, edge, h, right);
        }
        let mut elapsed = 0.;
        for _ in 0..8 {
            let mode = self.evaluate(y, edge)?.1;
            let fixed = Self { mode, ..*self };
            let time = h - elapsed;
            let mut trial = fixed.smooth(y, edge, time, right)?;
            let span = trial.hit.unwrap_or(time);
            if span == 0. {
                trial.hit = Some(elapsed);
                return Ok(trial);
            }
            let switch = fixed.switch_time(y, edge, trial, span, right && trial.hit.is_none())?;
            if let Some(t) = &mut trial.hit {
                *t += elapsed;
            }
            let Some(t) = switch else {
                return Ok(trial);
            };
            let boundary = span - t <= 32. * f64::EPSILON * h;
            let mut event = if boundary {
                trial
            } else {
                fixed.smooth(y, edge, t, false)?
            };
            event.end.tangent.slip = 0.;
            // Arrest or reversal can change the pressure discontinuously.
            // Recheck both loads even at the public right endpoint.
            if event.edge == 0. {
                event.edge = self.lift(event.end)?;
            }
            if boundary {
                return Ok(event);
            }
            elapsed += t;
            y = event.end;
            edge = event.edge;
        }
        // A finer trial shortens the interval if multiple switches cluster.
        Err(unresolved())
    }
}
