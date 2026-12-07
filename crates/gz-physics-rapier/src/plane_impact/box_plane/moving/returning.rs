// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A planted edge has zero normal speed but can carry a finite impulse
//! when the opposite edge touches down. The force integral stops at the
//! event and resumes from the outgoing state.
use super::*;

pub(super) struct SupportedInterval {
    pub(super) end: Links,
    pub(super) sweep: f64,
    pub(super) report: AnkleSupport,
    pub(super) returned: bool,
}

impl Stance<'_> {
    // The raised edge has gap 2 L sin(|pitch|). Its first closing root
    // is zero pitch. Evaluate the smooth continuation on the original
    // edge to bracket that root, never publishing the continuation.
    pub(super) fn edge_interval(
        &self,
        y: Motion,
        edge: f64,
        h: f64,
        right: bool,
    ) -> Result<Segment, PhysicsError> {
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
                });
            }
            lo = hi;
        }
        Ok(Segment {
            end,
            edge,
            hit: None,
        })
    }
}

impl Ankle {
    pub(in super::super) fn support(
        &self,
        start: Links,
        dt: f64,
        effort: f64,
        incoming: Option<Links>,
        step: &mut MovingAnkleStep,
    ) -> Result<(Links, f64, AnkleSupport), PhysicsError> {
        let first = self.supported_interval(start, dt, effort, incoming)?;
        if !first.returned {
            return Ok((first.end, first.sweep, first.report));
        }
        if incoming.is_some() {
            return Err(unresolved());
        }
        let time = first.report.duration_s;
        let (after, strike) = self.strike(first.end, time, Arrival::Rocking, self.mu)?;
        let last = self.supported_interval(after, dt - time, effort, Some(first.end))?;
        if last.returned {
            return Err(unresolved());
        }
        let mut load = last.report;
        load.duration_s = dt;
        load.motor_work_j += first.report.motor_work_j;
        load.friction_loss_j += first.report.friction_loss_j;
        load.slip_distance_m += first.report.slip_distance_m;
        for (j, pre) in load
            .tangential_impulse_ns
            .iter_mut()
            .zip(first.report.tangential_impulse_ns)
        {
            *j += pre;
        }
        load.normal_impulse_ns += first.report.normal_impulse_ns;
        for (j, pre) in load
            .corner_impulses_ns
            .iter_mut()
            .zip(first.report.corner_impulses_ns)
        {
            *j += pre;
        }
        *step = strike;
        Ok((last.end, first.sweep + last.sweep, load))
    }
}
