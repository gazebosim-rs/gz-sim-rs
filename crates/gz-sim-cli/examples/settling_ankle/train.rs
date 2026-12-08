// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! After grip, only the roll angle is free. Use angular speed as the
//! quadrature variable to avoid the singularity at the turning point.
use super::*;
use glam::DVec2;
use reference::{I, Jump, split};

pub(super) const K: f64 = I + M * (W * W + H * H);
// Conservation of angular momentum about the newly planted edge.
pub(super) const RATIO: f64 = 1. - 2. * M * W * W / K;
const WEIGHT: f64 = M * G;

// Energy fixes the rise y at speed u. The positive horizontal distance
// from COM to pivot is sqrt(W² - 2Hy - y²). Gravitational torque then
// gives dt/du. Split each half-arc into two Gauss-Legendre panels.
fn time_from_apex(speed: f64, u: f64) -> f64 {
    let half = 0.25 * u;
    let mut sum = 0.;
    for (x, w) in [
        (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
        (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
        (0.525_532_409_916_329, 0.313_706_645_877_887_3),
        (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    ] {
        for v in [
            half * (1. - x),
            half * (1. + x),
            half * (3. - x),
            half * (3. + x),
        ] {
            let y = K * (speed * speed - v * v) / (2. * WEIGHT);
            sum += w / (W * W - y * (2. * H + y)).sqrt();
        }
    }
    sum * half * K / WEIGHT
}
fn swing_time(speed: f64) -> f64 {
    2. * time_from_apex(speed, speed)
}

#[derive(Clone, Copy)]
struct Swing {
    origin: f64,
    start: f64,
    side: f64,
    speed: f64,
}
impl Swing {
    fn new(j: Jump) -> Self {
        Self {
            origin: j.after.q.x,
            start: j.time,
            side: j.side,
            speed: j.after.v.z.abs(),
        }
    }
    fn at(self, t: f64) -> State {
        let target = t - self.start - 0.5 * swing_time(self.speed);
        let mut lo = -self.speed;
        let mut hi = self.speed;
        for _ in 0..48 {
            let mid = (lo + hi) * 0.5;
            if time_from_apex(self.speed, mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let omega = self.side * (lo + hi) * 0.5;
        let y = K * (self.speed.powi(2) - omega.powi(2)) / (2. * WEIGHT);
        let a = (W * W - y * (2. * H + y)).sqrt();
        let z = H + y;
        let angle = (self.side * (H * a - W * z)).atan2(W * a + H * z);
        State {
            q: DVec3::new(self.origin + self.side * (W - a), z, angle),
            v: DVec3::new(-omega * z, -self.side * a * omega, omega),
            ..Default::default()
        }
    }
    fn next(self) -> Jump {
        let speed = self.speed;
        let omega = self.side * speed;
        let before = State {
            q: DVec3::new(self.origin, H, 0.),
            v: DVec3::new(-H * omega, -W * speed, omega),
            ..Default::default()
        };
        let after = State {
            v: RATIO * DVec3::new(-H * omega, W * speed, omega),
            ..before
        };
        Jump {
            time: self.start + swing_time(speed),
            side: -self.side,
            j: DVec2::new(M * H * omega * (1. - RATIO), M * W * speed * (1. + RATIO)),
            before,
            after,
        }
    }
    // Impulses on successive edges form two geometric progressions.
    fn tail(self, c: Case, ns: u64, limit: f64) -> Tail {
        let j = self.next();
        let normal = j.j.y / (1. - RATIO);
        let first = j.j.y / (1. - RATIO * RATIO);
        let forces = split(first, j.side, 0.) + split(first * RATIO, -j.side, 0.);
        Tail {
            tick_end_ns: ns,
            duration_s: limit - self.start,
            normal_impulse_ns: normal,
            corner_impulses_ns: measure::corners(forces),
            tangential_impulse_ns: (c.lateral() * (j.j.x / (1. + RATIO))).into(),
            energy_loss_j: 0.5 * K * self.speed.powi(2),
        }
    }
}

#[derive(Default)]
pub(super) struct Events {
    pub jumps: Vec<Jump>,
    pub settled: Option<f64>,
}
impl Events {
    pub fn tail(&self, c: Case, ns: u64, explicit: usize) -> Result<Option<Tail>> {
        if let Some(t) = self.settled {
            if explicit == 0 || explicit >= self.jumps.len() {
                return Err("missing explicit return or unresolved tail".into());
            }
            Ok(Some(Swing::new(self.jumps[explicit - 1]).tail(c, ns, t)))
        } else if self.jumps.len() != explicit {
            Err("missing or extra explicit return".into())
        } else {
            Ok(None)
        }
    }
}
pub(super) struct Oracle {
    pub model: Reference,
    swing: Option<Swing>,
    resting: bool,
}
impl Oracle {
    pub fn new(c: Case, offset: f64) -> Self {
        let mut model = Reference::new(c);
        model.state.q.x = offset;
        Self {
            model,
            swing: None,
            resting: false,
        }
    }
    pub fn advance(&mut self, c: Case, ns: u64) -> Result<Events> {
        let mut out = Events::default();
        let r = &mut self.model;
        let end = ns as f64 * 1e-9;
        let mut t = (ns - c.step()) as f64 * 1e-9;
        r.state.loads = DVec3::ZERO;
        r.state.distance = 0.;
        r.state.loss = 0.;
        if self.swing.is_none() && !self.resting {
            // Only the very first strike requires integration through the
            // sliding phase. Reuse the previous projected RK4 reference.
            let Some(j) = r.advance(c, ns, 20e-6)? else {
                return Ok(out);
            };
            r.state = j.after;
            t = j.time;
            out.jumps.push(j);
            self.swing = Some(Swing::new(j));
        }
        let mut loads = r.state.loads;
        while let Some(swing) = self.swing {
            let j = swing.next();
            let hit = j.time <= end;
            let next = if hit { j.before } else { swing.at(end) };
            let dt = j.time.min(end) - t;
            // Integrate each edge's smooth force by the change of COM momentum.
            let change = M * (next.v - r.state.v);
            loads += split(change.y + WEIGHT * dt, swing.side, change.x);
            if !hit {
                r.state.q = next.q;
                r.state.v = next.v;
                r.side = swing.side;
                r.forces = next.derivative(swing.side, 0.).loads;
                break;
            }
            t = j.time;
            r.state.q = j.after.q;
            r.state.v = j.after.v;
            self.swing = Some(Swing::new(j));
            out.jumps.push(j);
            // The remaining time is at most K*2*s/(Mg*a_min*(1-R)).
            // At this speed it is below 3e-15 s for this fixture.
            if swing.speed < 1e-15 {
                self.resting = true;
                self.swing = None;
                out.settled = Some(t);
            }
        }
        if self.resting {
            r.state.v = DVec3::ZERO;
            r.forces = split(WEIGHT, 0., 0.);
            loads += r.forces * (end - t);
        }
        r.state.loads = loads;
        Ok(out)
    }
}
