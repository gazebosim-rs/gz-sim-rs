// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent cone construction from maximal-coordinate unit impulses.
//! Parameterize sliding by the azimuth of the *outgoing* toe velocity.
use super::*;
use glam::{DMat2, DVec2};
use std::f64::consts::TAU;

pub(super) struct Cone {
    base: Reference,
    response: DMat2,
    normal_slope: DVec2,
    pub threshold: f64,
    arrest: DVec2,
}

impl Cone {
    pub fn new(c: Case) -> Result<Self> {
        let base = Reference::new(c)?;
        // Restricting the foot with an ideal pin cannot increase its normal compliance.
        if base.hit.effective_mass_kg < base.free.effective_mass_kg {
            return Err("pin increased compliance".into());
        }
        let x = Reference::with_tangent(c, DVec3::X)?;
        let y = Reference::with_tangent(c, DVec3::Y)?;
        let normal = base.hit.normal_impulse_ns;
        let normal_slope = DVec2::new(
            x.hit.normal_impulse_ns - normal,
            y.hit.normal_impulse_ns - normal,
        );
        let response = DMat2::from_cols(
            (x.slip - base.slip).truncate(),
            (y.slip - base.slip).truncate(),
        );
        let arrest = -(response.inverse() * base.slip.truncate());
        let threshold = arrest.length() / (normal + normal_slope.dot(arrest));
        if !threshold.is_finite() || threshold <= 0. {
            return Err("fixture lacks a positive stick threshold".into());
        }
        Ok(Self {
            base,
            response,
            normal_slope,
            threshold,
            arrest,
        })
    }

    fn slide(&self, mu: f64) -> Result<DVec2> {
        // At direction d, p = −μ j d and j = j0 + normal_slope · p.
        // Find where the resulting slip aligns with d. Cross-multiply
        // before searching to avoid dividing near a zero denominator.
        let evaluate = |angle: f64| {
            let d = DVec2::from_angle(angle);
            let den = 1. + mu * self.normal_slope.dot(d);
            let p = -mu * self.base.hit.normal_impulse_ns * d;
            let slip = self.base.slip.truncate() * den + self.response * p;
            (d.perp_dot(slip), den, d.dot(slip), p)
        };
        let mut lo = 0.;
        for i in 1..=128 {
            let upper = TAU * f64::from(i) / 128.;
            let mut hi = upper;
            let start = evaluate(lo).0;
            if start * evaluate(hi).0 <= 0. {
                for _ in 0..60 {
                    let mid = (lo + hi) * 0.5;
                    if start * evaluate(mid).0 <= 0. {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let (_, den, forward, p) = evaluate(hi);
                if den > 0. && forward > 0. {
                    return Ok(p / den);
                }
            }
            lo = upper;
        }
        Err("no admissible sliding direction".into())
    }

    pub fn jump(&self, mu: f64) -> Result<Reference> {
        let p = if mu == 0. {
            DVec2::ZERO
        } else if mu >= self.threshold {
            self.arrest
        } else {
            self.slide(mu)?
        };
        let r = Reference::with_tangent(self.base.c, p.extend(0.))?;
        if !r.loss().is_finite() || r.loss() < 0. {
            return Err("impact would create energy".into());
        }
        Ok(r)
    }
}

impl Reference {
    pub(super) fn loss(&self) -> f64 {
        let impulse = self.tangent.with_z(self.hit.normal_impulse_ns);
        let outgoing = self.slip.with_z(self.hit.outgoing_speed_m_s);
        -0.5 * impulse.dot(self.c.contact_velocity + outgoing)
    }
}
