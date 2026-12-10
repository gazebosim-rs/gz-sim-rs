// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Integrate only the remaining portion of the caller's interval.
use super::*;

pub(super) struct Interval {
    pub p: Path,
    pub last: Sample,
    pub grip_time: Option<f64>,
    pub return_time: Option<f64>,
    pub anchor_time: Option<f64>,
    pub anchored: bool,
    pub corner: Option<usize>,
}

#[derive(Clone, Copy)]
pub(super) enum Mode {
    Sliding,
    Seeking,
    Held(pin::Pin, Limit),
    Anchored,
}
impl Mode {
    pub(super) fn project(self, edge: &Edge<'_>, p: Path) -> Path {
        match self {
            Self::Anchored => Path {
                velocity: Vector::ZERO,
                rate: p.rate.with_z(0.),
                ..p
            },
            Self::Held(pin, _) => edge.constrain(p, pin),
            _ => p,
        }
    }

    fn finish(
        self,
        p: Path,
        last: Sample,
        grip_time: Option<f64>,
        anchor_time: Option<f64>,
    ) -> Interval {
        let corner = if let Self::Held(pin, _) = self {
            Some(pin.index)
        } else {
            None
        };
        Interval {
            p,
            last,
            grip_time,
            corner,
            anchor_time,
            return_time: None,
            anchored: matches!(self, Self::Anchored),
        }
    }
}

impl Edge<'_> {
    pub(super) fn gap(&self, p: Path) -> Result<f64, PhysicsError> {
        let q = self.links(p)[1].q;
        let gap = -2. * (q * self.center.with_z(0.)).z;
        if (q * Vector::Z).z <= 0. {
            return Err(unsupported());
        }
        Ok(gap)
    }

    pub(super) fn advance(
        &self,
        dt: f64,
        flat: Path,
        limit: Limit,
    ) -> Result<Interval, PhysicsError> {
        let mut p = self.initial(flat);
        let mut mode = if limit.allows_anchor() && self.fixed_edge(p) {
            Mode::Anchored
        } else if limit != Limit::Sliding {
            self.stationary(p)
                .map_or(Mode::Seeking, |pin| Mode::Held(pin, limit))
        } else {
            Mode::Sliding
        };
        let mut grip_time = None;
        let mut anchor_time = None;
        p = mode.project(self, p);
        let mut a = self.sample(p, mode)?;
        let mut gap = self.gap(p)?;
        if gap < 0. {
            return Err(unsupported());
        }
        if dt == 0. {
            return Ok(mode.finish(p, a, None, None));
        }
        if limit == Limit::Return
            && matches!(mode, Mode::Anchored)
            && gap == 0.
            && self.gap_rate(p) < 0.
        {
            let mut hit = mode.finish(p, a, None, None);
            hit.return_time = Some(0.);
            return Ok(hit);
        }
        let mut t = 0.;
        let mut h = dt;
        let radius = self.frame.half.length();
        let leg = &self.frame.pair.model[0];
        let reach = leg.corners[7].length()
            + self.frame.pair.arms[0].length()
            + self.frame.pair.arms[1].length()
            + radius;
        for _ in 0..16384 {
            if matches!(mode, Mode::Seeking)
                && let Some((index, part)) = self.arrest(p, a, dt - t)
            {
                // Include the last sliding impulse before imposing the
                // stationary constraint. No impact impulse is added.
                p = p.add(a.slope, part);
                t = (t + part).min(dt);
                mode = Mode::Held(self.pin(p, index), limit);
                p = mode.project(self, p);
                a = self.sample(p, mode)?;
                gap = self.gap(p)?;
                if gap <= 0. {
                    return Err(unsupported());
                }
                grip_time = Some(t);
                if t == dt {
                    return Ok(mode.finish(p, a, grip_time, anchor_time));
                }
                h = dt - t;
            }
            if let Mode::Held(pin, _) = mode
                && limit.allows_anchor()
                && let Some(part) = self.second_stop(p, a, dt - t)
            {
                // Keep the first endpoint fixed through the last sliding
                // segment. Its partner stops without an impact impulse.
                p = self.constrain(p.add(a.slope, part), pin);
                t = (t + part).min(dt);
                mode = Mode::Anchored;
                p = mode.project(self, p);
                a = self.sample(p, mode)?;
                gap = self.gap(p)?;
                if gap <= 0. {
                    return Err(unsupported());
                }
                anchor_time = Some(t);
                if t == dt {
                    return Ok(mode.finish(p, a, grip_time, anchor_time));
                }
                h = dt - t;
            }
            let rk = |p, a, h| integrate::rk(p, a, h, |x| self.sample(x, mode));
            let alpha = a.slope.rate.length();
            let bound = a.slope.velocity.length() + radius * (alpha + p.rate.z * p.rate.z);
            let speed = p.rate.length() + (alpha * a.clearance / reach).sqrt();
            h = h
                .min(dt - t)
                .min(0.001)
                .min(0.2 * a.min_speed / bound)
                .min(0.2 * a.clearance / (reach * speed));
            if dt - t - h <= 8. * f64::EPSILON * dt && h > 0. {
                h = dt - t;
            }
            if h <= 0. || t + h == t {
                return Err(unresolved());
            }
            let returning = limit == Limit::Return && matches!(mode, Mode::Anchored);
            let trial = || {
                let (coarse, _) = rk(p, a, h)?;
                let (mid, b) = rk(p, a, 0.5 * h)?;
                let (fine, c) = rk(mid, b, 0.5 * h)?;
                Ok((coarse, mid, b, fine, c))
            };
            let (coarse, mid, b, fine, c) = match trial() {
                Ok(cell) => cell,
                // A stage beyond the strike can already have lost grip
                // on the old edge. Retry from the last accepted state.
                Err(_) if returning && h > 1e-13 && self.gap_rate(p) < 0. => {
                    h *= 0.5;
                    continue;
                }
                Err(e) => return Err(e),
            };
            let error = fine.error(coarse);
            let fine = mode.project(self, fine);
            if error > 2e-12 {
                h *= 0.5;
                continue;
            }
            let half_gap = self.gap(mid)?;
            let end_gap = self.gap(fine)?;
            let reserve_dip = |b: Sample, c: Sample| {
                (matches!(mode, Mode::Anchored) && integrate::possible_dip(a.edge, b.edge, c.edge))
                    || (0..4).any(|i| integrate::possible_dip(a.sides[i], b.sides[i], c.sides[i]))
            };
            if matches!(mode, Mode::Anchored) {
                // Reintegrate a crossing in the first half as a whole
                // shorter cell so the bracket uses the accepted quadrature.
                if returning && half_gap <= 0. {
                    h *= 0.5;
                    continue;
                }
                // A right boundary can round to either side of the plane.
                // Require a closing velocity as well as a small time error.
                let boundary = h >= dt - t
                    && end_gap.abs() <= 1e-12 * self.frame.half.length()
                    && end_gap.abs() <= -self.gap_rate(fine) * 5e-14
                    && self.gap_rate(fine) < 0.;
                if boundary && !returning {
                    return Err(unsupported());
                }
                if returning && (end_gap <= 0. || boundary) {
                    let (part, state, middle, force) = if boundary {
                        (h, fine, b, c)
                    } else {
                        self.closure(p, a, h)?
                    };
                    if reserve_dip(middle, force) {
                        h *= 0.5;
                        continue;
                    }
                    let mut hit = mode.finish(state, force, grip_time, anchor_time);
                    hit.return_time = Some((t + part).min(dt));
                    return Ok(hit);
                }
            }
            if half_gap < 0. || end_gap < 0. {
                return Err(unsupported());
            }
            if reserve_dip(b, c) || (gap > 0. && integrate::possible_dip(gap, half_gap, end_gap)) {
                h *= 0.5;
                continue;
            }
            if h >= dt - t {
                if end_gap <= 0. {
                    return Err(unsupported());
                }
                return Ok(mode.finish(fine, c, grip_time, anchor_time));
            }
            t += h;
            p = fine;
            a = c;
            gap = end_gap;
            if error < 5e-14 {
                h *= 2.;
            }
        }
        Err(unresolved())
    }
}
