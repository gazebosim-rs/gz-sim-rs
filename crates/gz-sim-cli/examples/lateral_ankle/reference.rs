// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Symmetry suppresses relative pitch. Project the assembly's lateral
//! translation, height and roll onto one normal and (when stuck) one
//! tangent row. Flight and a second impact are outside this experiment.
use super::*;
use glam::{DMat2, DVec2};

pub(super) const MF: f64 = 2.;
pub(super) const ML: f64 = 6.;
pub(super) const M: f64 = MF + ML;
pub(super) const W: f64 = FOOT[1];
pub(super) const H: f64 = HZ + ML / M * (A + B);
pub(super) const IF: f64 = MF * (W * W + HZ * HZ) / 3.;
pub(super) const IL: f64 = ML * (LEG[1] * LEG[1] + LZ * LZ) / 3.;
pub(super) const I: f64 = IF + IL + MF * ML / M * (A + B) * (A + B);
pub(super) const LIMIT: f64 = W / H;

#[derive(Clone, Copy, Default)]
pub(super) struct State {
    /// Lateral COM position, vertical COM position, right-hand roll.
    pub q: DVec3,
    pub v: DVec3,
    /// Integrals over this tick only, excluding the discrete jump.
    /// Negative-y normal, positive-y normal, then signed traction.
    pub loads: DVec3,
    pub distance: f64,
    pub loss: f64,
}
impl State {
    pub fn energy(self) -> f64 {
        M * (0.5 * self.v.truncate().length_squared() + G * self.q.y) + 0.5 * I * self.v.z.powi(2)
    }
    fn add(self, rhs: Self, h: f64) -> Self {
        Self {
            q: self.q + h * rhs.q,
            v: self.v + h * rhs.v,
            loads: self.loads + h * rhs.loads,
            distance: self.distance + h * rhs.distance,
            loss: self.loss + h * rhs.loss,
        }
    }
    fn arm(self, side: f64) -> DVec2 {
        let (s, c) = self.q.z.sin_cos();
        DVec2::new(side * W * c + H * s, side * W * s - H * c)
    }
    pub fn slip(self, side: f64) -> f64 {
        self.v.x - self.arm(side).y * self.v.z
    }
    // J M^-1 J' maps (tangent, normal) force to contact acceleration.
    fn response(self, side: f64) -> DMat2 {
        let lever = self.arm(side).perp();
        DMat2::IDENTITY / M + DMat2::from_cols(lever * lever.x, lever * lever.y) / I
    }
    pub(super) fn derivative(self, side: f64, slide: f64) -> Self {
        let r = self.arm(side);
        let w = self.response(side);
        let b = G * DVec2::Y + self.v.z.powi(2) * r;
        let f = if slide == 0. {
            w.inverse() * b
        } else {
            let normal = b.y / (w.y_axis.y - slide * w.x_axis.y);
            DVec2::new(-slide * normal, normal)
        };
        let u = if slide == 0. { 0. } else { self.slip(side) };
        Self {
            q: self.v,
            v: DVec3::new(f.x / M, f.y / M - G, r.perp_dot(f) / I),
            loads: split(f.y, side, f.x),
            distance: slide.signum() * u,
            loss: -f.x * u,
        }
    }
    fn rk4(self, side: f64, slide: f64, h: f64) -> Self {
        let a = self.derivative(side, slide);
        let b = self.add(a, h / 2.).derivative(side, slide);
        let c = self.add(b, h / 2.).derivative(side, slide);
        let d = self.add(c, h).derivative(side, slide);
        self.add(a, h / 6.)
            .add(b, h / 3.)
            .add(c, h / 3.)
            .add(d, h / 6.)
    }
    fn strike(self, time: f64, side: f64, mu: f64) -> Result<Jump> {
        let r = self.arm(side);
        let incoming = self.v.truncate() + self.v.z * r.perp();
        let j = self.response(side).inverse() * (-incoming);
        let after = Self {
            v: self.v + DVec3::new(j.x / M, j.y / M, r.perp_dot(j) / I),
            ..self
        };
        let separating = after.v.y + after.v.z * after.arm(-side).x;
        if j.y <= 0. || j.x.abs() > mu * j.y || separating <= 0. {
            return Err("single sticking edge is infeasible".into());
        }
        Ok(Jump {
            time,
            side,
            j,
            before: self,
            after,
        })
    }
    pub fn gaps(self) -> [f64; 4] {
        let a = self.q.y + self.arm(-1.).y;
        let b = self.q.y + self.arm(1.).y;
        [a, a, b, b]
    }
    pub fn point(self, side: f64) -> f64 {
        self.q.x + self.arm(side).x
    }
}
pub(super) fn split(normal: f64, ratio: f64, tangent: f64) -> DVec3 {
    DVec3::new(
        0.5 * (1. - ratio) * normal,
        0.5 * (1. + ratio) * normal,
        tangent,
    )
}
#[derive(Clone, Copy)]
pub(super) struct Jump {
    pub time: f64,
    pub side: f64,
    pub j: DVec2,
    pub before: State,
    pub after: State,
}

pub(super) struct Reference {
    pub state: State,
    pub stop: Option<(f64, f64)>,
    pub distance: f64,
    pub forces: DVec3,
    pub side: f64,
    pub loss: f64,
    slide: f64,
}
impl Reference {
    pub fn new(c: Case) -> Self {
        Self {
            state: State {
                q: DVec3::Y * H,
                v: DVec3::X * c.speed,
                ..Default::default()
            },
            stop: None,
            distance: 0.,
            loss: 0.,
            forces: DVec3::ZERO,
            side: c.speed.signum(),
            slide: c.speed.signum() * c.mu,
        }
    }
    // While both sides stay down the weight acts through the COM.
    // A lateral friction force must be balanced by a pressure shift μH.
    // The stop tick integrates the moving and resting fractions separately.
    fn flat(&mut self, c: Case, t: f64, dt: f64) {
        let stop = c.speed.abs() / (c.mu * G);
        let (speed, a) = (c.speed.abs(), c.mu * G);
        let active = (stop - (t - dt)).clamp(0., dt);
        let tau = t.min(stop);
        let position = tau * (speed - 0.5 * a * tau);
        let sign = c.speed.signum();
        let u = (speed - a * t).max(0.);
        let moving = split(M * G, sign * c.mu / LIMIT, -sign * M * a);
        let resting = split(M * G, 0., 0.);
        let moving_now = t < stop;
        if !moving_now {
            self.stop = Some((stop, speed * speed / (2. * a)));
        }
        self.forces = if moving_now { moving } else { resting };
        let distance = position - self.distance;
        let loss = M * a * distance;
        self.state = State {
            q: DVec3::new(sign * position, H, 0.),
            v: DVec3::X * (sign * u),
            loads: active * moving + (dt - active) * resting,
            distance,
            loss,
        };
        self.distance = position;
        self.loss += loss;
    }
    pub fn advance(&mut self, c: Case, ns: u64, max_step: f64) -> Result<Option<Jump>> {
        let dt = c.step() as f64 * 1e-9;
        if c.mu <= LIMIT {
            self.flat(c, ns as f64 * 1e-9, dt);
            return Ok(None);
        }
        let start = (ns - c.step()) as f64 * 1e-9;
        let mut s = State {
            q: self.state.q,
            v: self.state.v,
            ..Default::default()
        };
        let mut hit = None;
        let mut t = 0.;
        while dt - t > 1e-15 {
            let mut h = (dt - t).min(max_step);
            let (side, slide) = (self.side, self.slide);
            let at = |a| s.rk4(side, slide, a);
            let crossed = |x: State| {
                if slide != 0. {
                    slide * x.slip(side) <= 0.
                } else {
                    side * x.q.z >= 0.
                }
            };
            let mut next = at(h);
            if crossed(next) {
                let mut lo = 0.;
                for _ in 0..40 {
                    let mid = (lo + h) * 0.5;
                    if crossed(at(mid)) {
                        h = mid;
                    } else {
                        lo = mid;
                    }
                }
                next = at(h);
                let event = start + t + h;
                if slide != 0. {
                    self.stop = Some((event, self.distance + next.distance));
                    self.slide = 0.;
                } else {
                    if hit.is_some() {
                        return Err("second reference strike in one interval".into());
                    }
                    self.side = -side;
                    let j = next.strike(event, self.side, c.mu)?;
                    next = j.after;
                    hit = Some(j);
                }
            }
            t += h;
            s = next;
        }
        self.forces = s.derivative(self.side, self.slide).loads;
        self.state = s;
        self.distance += s.distance;
        self.loss += s.loss;
        Ok(hit)
    }
}
