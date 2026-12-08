// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Maximal-coordinate reaction under a horizontal trial force. Project
//! the pin and normal constraints first, then solve for the scalar force
//! that either prevents slip or lies on the signed Coulomb boundary.
use super::*;
use glam::{DVec2, DVec4};
use reference::{IF, IL, MF, ML};

pub(super) fn flat_threshold(torque: f64) -> f64 {
    let reaction = torque.abs() * ML * B / (IL + ML * B * B);
    reaction / ((MF + ML) * G)
}

#[derive(Clone, Copy)]
pub(super) struct Law {
    pub state: Planar,
    pub pin: DVec2,
    pub tangent: f64,
    pub direction: f64, // 0 means sticking
    pub slip: f64,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Totals {
    pub traction: f64,
    pub distance: f64,
    pub loss: f64,
}

#[derive(Clone, Copy)]
struct Flow {
    x: Planar,
    sums: Totals,
}
impl Flow {
    fn add(mut self, h: f64, d: Law) -> Self {
        self.x = self.x.plus(h, d.state);
        self.sums.traction += h * d.tangent;
        self.sums.distance += h * d.direction * d.slip;
        if d.direction != 0. {
            self.sums.loss -= h * d.tangent * d.slip;
        }
        self
    }
}
impl Planar {
    // A flat sole uses the same tangent row at both ends. When one end
    // lifts, r is the moment arm of the opposite, planted end.
    fn arm(self, lift: Option<usize>) -> DVec2 {
        self.corners()[1 - lift.unwrap_or(0)] - self.f.truncate()
    }
    pub fn slip(self, lift: Option<usize>) -> f64 {
        self.vf.x + self.arm(lift).y * self.vf.z
    }
    pub(super) fn law(
        self,
        torque: Option<f64>,
        mu: f64,
        lift: Option<usize>,
        mode: Option<f64>,
    ) -> Law {
        let r = self.arm(lift);
        let tangent = |v: DVec3| v.x + r.y * v.z;
        let slip = tangent(self.vf);
        let (mut state, pin) = match torque {
            Some(t) => (self.solve(t, lift), DVec2::ZERO),
            None => self.constrain(self.vf, self.vl, DVec4::ZERO, lift),
        };
        let unit = DVec3::new(1. / MF, 0., r.y / IF);
        let (response, dp) = self.constrain(unit, DVec3::ZERO, DVec4::ZERO, lift);
        let u = tangent(state.vf)
            - if torque.is_some() {
                r.x * self.vf.z.powi(2)
            } else {
                0.
            };
        let grip = -u / tangent(response.vf);
        let n = state.impulse.element_sum();
        let dn = response.impulse.element_sum();
        let direction = mode.unwrap_or_else(|| {
            if torque.is_some() && slip.abs() > 1e-10 {
                slip.signum()
            } else if grip.abs() <= mu * (n + grip * dn) {
                0.
            } else {
                u.signum()
            }
        });
        let tangent = if direction == 0. {
            grip
        } else {
            -direction * mu * n / (1. + direction * mu * dn)
        };
        state.vf += tangent * response.vf;
        state.vl += tangent * response.vl;
        state.impulse += tangent * response.impulse;
        Law {
            state,
            pin: pin + tangent * dp,
            tangent,
            direction,
            slip,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Jump {
    pub lift: Option<usize>,
    pub time: f64,
    pub law: Law,
    pub before: Planar,
    pub after: Planar,
}

pub(super) struct Reference {
    pub state: Planar,
    pub sums: Totals,
    pub work: f64,
    pub lift: Option<usize>,
    pub released_at: Option<f64>,
    mu: f64,
}
impl Reference {
    pub fn new(mu: f64) -> Self {
        Self {
            state: Planar::rest(),
            sums: Totals::default(),
            work: 0.,
            lift: None,
            released_at: None,
            mu,
        }
    }
    pub fn end(&self, torque: f64) -> Law {
        self.state.law(Some(torque), self.mu, self.lift, None)
    }
    pub fn advance(
        &mut self,
        start: f64,
        dt: f64,
        torque: f64,
        max_step: f64,
    ) -> Result<Option<Jump>> {
        self.released_at = None;
        let angle = self.state.f.z - self.state.l.z;
        self.state.impulse = DVec2::ZERO;
        let mut y = Flow {
            x: self.state,
            sums: Totals::default(),
        };
        let mut hit = None;
        let mut t = 0.;
        let mut transitions = 0;
        while dt - t > 1e-15 {
            if self.lift.is_none() {
                let load = y.x.law(Some(torque), self.mu, None, None).state.impulse;
                self.lift = (0..2).find(|&i| load[i] < -1e-9);
            }
            let mut h = max_step.min(dt - t);
            let initial = y.x.law(Some(torque), self.mu, self.lift, None);
            if initial.state.impulse.element_sum() <= 0. {
                self.released_at = Some(start + t);
                break;
            }
            let direction = initial.direction;
            let step = |h: f64| {
                let rhs = |z: Flow| z.x.law(Some(torque), self.mu, self.lift, Some(direction));
                let a = initial;
                let b = rhs(y.add(h / 2., a));
                let c = rhs(y.add(h / 2., b));
                let d = rhs(y.add(h, c));
                y.add(h / 6., a)
                    .add(h / 3., b)
                    .add(h / 3., c)
                    .add(h / 6., d)
            };
            let crossed = |z: Flow| {
                let ends = z.x.corners();
                let land = self.lift.is_some_and(|i| ends[i].y <= ends[1 - i].y);
                let stop = direction * z.x.slip(self.lift) < 0.;
                let release = self.lift.is_some()
                    && z.x
                        .law(Some(torque), self.mu, self.lift, Some(direction))
                        .state
                        .impulse
                        .element_sum()
                        <= 0.;
                (land, stop, release)
            };
            let mut next = step(h);
            if crossed(next) != (false, false, false) {
                transitions += 1;
                if transitions > 4 {
                    return Err("unresolved reference contact transition".into());
                }
                let mut lo = 0.;
                for _ in 0..44 {
                    let mid = 0.5 * (lo + h);
                    if crossed(step(mid)) == (false, false, false) {
                        lo = mid;
                    } else {
                        h = mid;
                    }
                }
                next = step(h);
                if crossed(next).2 {
                    self.released_at = Some(start + t + h);
                    y = next;
                    break;
                }
                if crossed(next).0 {
                    let before = next.x;
                    let law = before.law(None, self.mu, None, None);
                    if law.state.impulse.min_element() <= 0. || hit.is_some() {
                        return Err("invalid full sole return".into());
                    }
                    next.x.vf = law.state.vf;
                    next.x.vl = law.state.vl;
                    hit = Some(Jump {
                        lift: None,
                        time: start + t + h,
                        law,
                        before,
                        after: next.x,
                    });
                    self.lift = None;
                }
            }
            t += h;
            y = next;
        }
        self.work += torque * (y.x.f.z - y.x.l.z - angle);
        self.sums = y.sums;
        self.state = y.x;
        Ok(hit)
    }
}
