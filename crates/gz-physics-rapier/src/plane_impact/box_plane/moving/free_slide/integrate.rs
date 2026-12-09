// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Error-controlled integration of pitch, yaw, translation and reactions.
use super::*;

impl Path {
    pub(super) fn add(self, k: Self, dt: f64) -> Self {
        Self {
            travel: self.travel + dt * k.travel,
            velocity: self.velocity + dt * k.velocity,
            turn: self.turn + dt * k.turn,
            rate: self.rate + dt * k.rate,
            impulse: std::array::from_fn(|i| self.impulse[i] + dt * k.impulse[i]),
            hinge: self.hinge + dt * k.hinge,
            loss: self.loss + dt * k.loss,
            distance: self.distance + dt * k.distance,
        }
    }

    pub(super) fn error(self, other: Self) -> f64 {
        let delta = self.add(other, -1.);
        [
            delta.travel,
            delta.velocity,
            delta.turn,
            delta.rate,
            delta.hinge,
        ]
        .into_iter()
        .chain(delta.impulse)
        .map(|v| v.abs().max_element())
        .fold(delta.loss.abs().max(delta.distance.abs()), f64::max)
    }
}

// A side can unload and recover within one step. Fit the three samples
// in coordinates -1, 0, 1 and subdivide if an interior minimum is near
// zero. Check all four sides independently when the limiting side changes.
pub(super) fn possible_dip(left: f64, mid: f64, right: f64) -> bool {
    let curvature = 0.5 * (left + right) - mid;
    let slope = 0.5 * (right - left);
    curvature > 0. && slope.abs() < 2. * curvature && 4. * curvature * mid <= 1.25 * slope * slope
}

pub(super) fn rk(
    p: Path,
    a: Sample,
    h: f64,
    sample: impl Fn(Path) -> Result<Sample, PhysicsError>,
) -> Result<(Path, Sample), PhysicsError> {
    let a = a.slope;
    let b = sample(p.add(a, h * 0.5))?.slope;
    let c = sample(p.add(b, h * 0.5))?.slope;
    let d = sample(p.add(c, h))?.slope;
    let end = p
        .add(a, h / 6.)
        .add(b, h / 3.)
        .add(c, h / 3.)
        .add(d, h / 6.);
    Ok((end, sample(end)?))
}

impl Slide<'_> {
    fn rk(&self, p: Path, a: Sample, h: f64) -> Result<(Path, Sample), PhysicsError> {
        rk(p, a, h, |p| self.sample(p))
    }

    // Only the lower bracket is committed. Extrapolating the flat
    // equations past an edge is solely for locating that boundary.
    fn locate(&self, p: Path, a: Sample, mut hi: f64) -> Result<(Path, Sample, f64), PhysicsError> {
        let (mut lo, mut out) = (0., (p, a));
        for _ in 0..52 {
            let mid = (lo + hi) * 0.5;
            let trial = self.rk(p, a, mid)?;
            if trial.1.edge > 0. {
                lo = mid;
                out = trial;
            } else {
                hi = mid;
            }
        }
        Ok((out.0, out.1, lo))
    }

    pub(super) fn advance(
        &self,
        mut p: Path,
        duration: f64,
        allow_boundary: bool,
    ) -> Result<(Path, Sample, f64, bool), PhysicsError> {
        let mut a = self.sample(p)?;
        let tolerance = 1e-12 * self.pair.mass * (-self.pair.model[1].acceleration.z);
        if allow_boundary && a.edge.abs() <= tolerance {
            return Ok((p, a, 0., true));
        }
        if a.edge <= tolerance {
            return Err(unsupported());
        }
        let mut t = 0.;
        let mut h = duration;
        for _ in 0..16384 {
            // Bound the change of corner slip and shank height between
            // samples, even on a coarse public clock.
            let alpha = a.slope.rate.length();
            let leg = &self.pair.model[0];
            let reach = self.pair.arms[0].length() + leg.corners[7].length();
            let speed = p.rate.length() + (alpha * a.clearance / reach).sqrt();
            let accel =
                a.slope.velocity.length() + self.half.length() * (p.rate.z * p.rate.z + alpha);
            h = h
                .min(duration - t)
                .min(0.002)
                .min(0.2 * a.min_speed / accel)
                .min(0.2 * a.clearance / (reach * speed));
            if duration - t - h <= 8. * f64::EPSILON * duration && h > 0. {
                h = duration - t;
            }
            if h < 1e-14 || !h.is_finite() {
                return Err(unresolved());
            }
            let (coarse, _) = self.rk(p, a, h)?;
            let (mid, b) = self.rk(p, a, h * 0.5)?;
            let (fine, c) = self.rk(mid, b, h * 0.5)?;
            let error = fine.error(coarse);
            let dip = (0..4).any(|i| {
                b.sides[i] > 0.
                    && c.sides[i] > 0.
                    && possible_dip(a.sides[i], b.sides[i], c.sides[i])
            });
            if error > 2e-12 || dip {
                h *= 0.5;
                continue;
            }
            if b.edge <= 0. || c.edge <= 0. {
                let (x, k, elapsed) = if b.edge <= 0. {
                    (p, a, t)
                } else {
                    (mid, b, t + h * 0.5)
                };
                let (end, last, part) = self.locate(x, k, h * 0.5)?;
                return Ok((end, last, elapsed + part, true));
            }
            if h >= duration - t {
                return Ok((fine, c, duration, c.edge <= tolerance));
            }
            t += h;
            p = fine;
            a = c;
            if error < 5e-14 {
                h *= 2.;
            }
        }
        Err(unresolved())
    }
}

#[test]
fn a_brief_excursion_between_loaded_samples_requires_refinement() {
    // (x - 0.3)^2 - 0.01 is negative only between samples.
    assert!(possible_dip(1.68, 0.08, 0.48));
    assert!(!possible_dip(1.80, 0.20, 0.60));
    assert!(!possible_dip(0.0625, 0.5625, 2.0625));
}
