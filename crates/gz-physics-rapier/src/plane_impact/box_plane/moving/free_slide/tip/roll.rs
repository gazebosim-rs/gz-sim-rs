// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Integrate only the remaining portion of the caller's interval.
use super::*;

pub(super) struct Interval {
    pub p: Path,
    pub last: Sample,
    pub grip_time: Option<f64>,
    pub corner: Option<usize>,
}

#[derive(Clone, Copy)]
pub(super) enum Mode {
    Sliding,
    Seeking,
    Held(pin::Pin),
}
impl Mode {
    pub(super) fn project(self, edge: &Edge<'_>, p: Path) -> Path {
        match self {
            Self::Held(pin) => edge.constrain(p, pin),
            _ => p,
        }
    }

    fn finish(self, p: Path, last: Sample, grip_time: Option<f64>) -> Interval {
        let corner = if let Self::Held(pin) = self {
            Some(pin.index)
        } else {
            None
        };
        Interval {
            p,
            last,
            grip_time,
            corner,
        }
    }
}

impl Edge<'_> {
    fn gap(&self, p: Path) -> Result<f64, PhysicsError> {
        let q = self.links(p)[1].q;
        let gap = -2. * (q * self.center.with_z(0.)).z;
        if (q * Vector::Z).z <= 0. || gap < 0. {
            return Err(unsupported());
        }
        Ok(gap)
    }

    pub(super) fn advance(
        &self,
        dt: f64,
        flat: Path,
        allow_grip: bool,
    ) -> Result<Interval, PhysicsError> {
        let mut p = self.initial(flat);
        let mut mode = if allow_grip {
            self.stationary(p).map_or(Mode::Seeking, Mode::Held)
        } else {
            Mode::Sliding
        };
        let mut grip_time = None;
        p = mode.project(self, p);
        let mut a = self.sample(p, mode)?;
        let mut gap = self.gap(p)?;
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
                mode = Mode::Held(self.pin(p, index));
                p = mode.project(self, p);
                a = self.sample(p, mode)?;
                gap = self.gap(p)?;
                if gap <= 0. {
                    return Err(unsupported());
                }
                grip_time = Some(t);
                if t == dt {
                    return Ok(mode.finish(p, a, grip_time));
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
            let (coarse, _) = rk(p, a, h)?;
            let (mid, b) = rk(p, a, 0.5 * h)?;
            let (fine, c) = rk(mid, b, 0.5 * h)?;
            let error = fine.error(coarse);
            let fine = mode.project(self, fine);
            if error > 2e-12 {
                h *= 0.5;
                continue;
            }
            let half_gap = self.gap(mid)?;
            let end_gap = self.gap(fine)?;
            if (0..3).any(|i| integrate::possible_dip(a.sides[i], b.sides[i], c.sides[i]))
                || (gap > 0. && integrate::possible_dip(gap, half_gap, end_gap))
            {
                h *= 0.5;
                continue;
            }
            if h >= dt - t {
                if end_gap <= 0. {
                    return Err(unsupported());
                }
                return Ok(mode.finish(fine, c, grip_time));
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
