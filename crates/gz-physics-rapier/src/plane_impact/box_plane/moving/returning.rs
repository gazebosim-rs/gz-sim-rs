// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A planted edge has zero normal speed but can carry a finite impulse
//! when the opposite edge touches down. The force integral stops at the
//! event and resumes from the outgoing state.
use super::*;

pub(in super::super) struct SupportedInterval {
    pub(in super::super) end: Links,
    pub(in super::super) sweep: f64,
    pub(in super::super) report: AnkleSupport,
    pub(in super::super) returned: bool,
    pub(in super::super) released: bool,
}

impl Stance<'_> {
    // Follow the smooth extension only as far as the earlier of two
    // events, return of the raised edge or loss of the last normal load.
    pub(super) fn edge_interval(
        &self,
        y: Motion,
        edge: f64,
        h: f64,
        right: bool,
    ) -> Result<Segment, PhysicsError> {
        let trial = self.rocking(y, edge, h, right)?;
        let span = trial.hit.unwrap_or(h);
        let normal = |z| self.rhs(z, edge).map(|d| d.load.sum());
        let at = |t| self.rk4(y, edge, t);
        let first = normal(y)?;
        let middle = normal(at(0.5 * span)?)?;
        let last = normal(trial.end)?;
        let noise = 64. * f64::EPSILON * self.pair.mass * -self.pair.model[1].acceleration.z;
        let boundary = right && trial.hit.is_none();
        let (mut lo, mut hi) = if middle <= 0. {
            (0., 0.5 * span)
        } else if last <= 0. || (boundary && last <= noise && last < middle) {
            (0.5 * span, span)
        } else {
            // A brief loss of load can hide between positive samples.
            // A parabola proposes a minimum. Only the actual constrained
            // force at that time can establish a release bracket.
            let curvature = first - 2. * middle + last;
            if curvature <= 0. {
                return Ok(trial);
            }
            let u = 0.5 + 0.25 * (first - last) / curvature;
            if !(0. ..1.).contains(&u) || normal(at(u * span)?)? >= 0. {
                return Ok(trial);
            }
            (0., u * span)
        };
        for _ in 0..52 {
            let t = 0.5 * (lo + hi);
            if normal(at(t)?)? > 0. {
                lo = t;
            } else {
                hi = t;
            }
        }
        let time = if lo == 0. || (first.abs() <= noise && hi <= RETURN_TIME_TOL_S) {
            0.
        } else if boundary && span - hi <= RETURN_TIME_TOL_S && last.abs() <= noise {
            span
        } else {
            hi
        };
        Ok(Segment {
            end: at(time)?,
            edge,
            hit: Some(time),
            released: true,
        })
    }

    // The raised edge has gap 2 L sin(|pitch|). Its first closing root
    // is zero pitch. Evaluate the smooth continuation on the original
    // edge to bracket that root, never publishing the continuation.
    fn rocking(&self, y: Motion, edge: f64, h: f64, right: bool) -> Result<Segment, PhysicsError> {
        let at = |t| self.rk4(y, edge, t);

        let mut lo = 0.;
        let mut end = y;
        for hi in [0.5 * h, h] {
            let start = end;
            end = at(hi)?;
            let gap = edge * end.angle.y;
            let rate = edge * end.rate.y;
            let mut upper = hi;
            // A reversal can hide two zero crossings between positive
            // endpoint gaps. Check the intervening pitch minimum first.
            if edge * start.rate.y < 0. && rate > 0. {
                let (mut a, mut b) = (lo, hi);
                for _ in 0..48 {
                    let t = 0.5 * (a + b);
                    if edge * at(t)?.rate.y < 0. {
                        a = t;
                    } else {
                        b = t;
                    }
                }
                if edge * at(b)?.angle.y < 0. {
                    upper = b;
                }
            }
            // Time tolerance belongs only to the public right endpoint.
            // A shallow approach can have a tiny gap well before touchdown.
            let at_end =
                right && hi == h && rate < 0. && gap <= ROTATION_TOL.min(-rate * RETURN_TIME_TOL_S);
            if upper < hi || gap < 0. || (gap == 0. && rate < 0.) || at_end {
                let mut hit = if upper == hi { end } else { at(upper)? };
                let mut t = upper;
                // Safeguarded Newton iteration on pitch. The pitch rate
                // is already part of the solution at each trial time.
                for iteration in 0..56 {
                    if t == hi && at_end && gap >= 0. {
                        break;
                    }
                    if edge * hit.rate.y < 0.
                        && hit.angle.y.abs() <= ROTATION_TOL
                        && hit.angle.y.abs() <= hit.rate.y.abs() * RETURN_TIME_TOL_S * 0.01
                    {
                        break;
                    }
                    if edge * hit.angle.y > 0. {
                        lo = t;
                    } else {
                        upper = t;
                    }
                    let next = t - hit.angle.y / hit.rate.y;
                    t = if iteration < 8 && lo < next && next < upper {
                        next
                    } else {
                        0.5 * (lo + upper)
                    };
                    hit = at(t)?;
                }
                if edge * hit.rate.y >= 0.
                    || hit.angle.y.abs() > ROTATION_TOL.min(RETURN_TIME_TOL_S * hit.rate.y.abs())
                {
                    return Err(unresolved());
                }
                hit.angle.y = 0.;
                return Ok(Segment {
                    end: hit,
                    edge,
                    hit: Some(t),
                    released: false,
                });
            }
            lo = hi;
        }
        Ok(Segment {
            end,
            edge,
            hit: None,
            released: false,
        })
    }
}
