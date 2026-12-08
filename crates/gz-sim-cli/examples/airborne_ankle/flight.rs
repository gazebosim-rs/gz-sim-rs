// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Keep both link COMs and both pitches independent. In flight the
//! pin is the only constraint. Its two force components follow from
//! equality of the two material-point accelerations at the ankle.
use super::*;
use glam::{DMat2, DVec2};
use reference::{IF, IL, MF, ML};
use traction::{Jump, Totals};

impl Planar {
    fn free(self, torque: f64) -> Self {
        let rf = A * DVec2::new(self.f.z.sin(), self.f.z.cos());
        let rl = -B * DVec2::new(self.l.z.sin(), self.l.z.cos());
        let f = -rf.perp();
        let l = -rl.perp();
        let outer = |a: DVec2| DMat2::from_cols(a * a.x, a * a.y);
        let m = DMat2::IDENTITY * (MF.recip() + ML.recip()) + outer(f) / IF + outer(l) / IL;
        let rhs = self.vf.z.powi(2) * rf - self.vl.z.powi(2) * rl - torque * (f / IF + l / IL);
        let pin = m.inverse() * rhs;
        Self {
            f: self.vf,
            l: self.vl,
            vf: DVec3::new(pin.x / MF, pin.y / MF - G, (torque + f.dot(pin)) / IF),
            vl: DVec3::new(-pin.x / ML, -pin.y / ML - G, (-torque - l.dot(pin)) / IL),
            impulse: DVec2::ZERO,
        }
    }
    fn fly(self, h: f64, torque: f64) -> Self {
        let a = self.free(torque);
        let b = self.plus(h / 2., a).free(torque);
        let c = self.plus(h / 2., b).free(torque);
        let d = self.plus(h, c).free(torque);
        self.plus(h / 6., a)
            .plus(h / 3., b)
            .plus(h / 3., c)
            .plus(h / 6., d)
    }
    pub fn com(self) -> DVec3 {
        let x = (MF * self.f + ML * self.l) / (MF + ML);
        DVec3::new(x.x, 0., x.y)
    }
    pub fn gaps(self) -> [f64; 4] {
        let [heel, toe] = self.corners();
        [heel.y, toe.y, heel.y, toe.y]
    }
}

#[derive(Default)]
pub(super) struct Interval {
    pub liftoff: Option<f64>,
    pub air: f64,
    pub jump: Option<Jump>,
    pub support_work: f64,
    pub supported: bool,
}
pub(super) struct Model {
    pub exact: Reference,
    pub airborne: bool,
    pub work: f64,
}
impl Model {
    pub fn new(mu: f64) -> Self {
        Self {
            exact: Reference::new(mu),
            airborne: false,
            work: 0.,
        }
    }
    pub fn advance(&mut self, c: Case, ns: u64, max_step: f64) -> Result<Interval> {
        let dt = c.step() as f64 * 1e-9;
        let start = (ns - c.step()) as f64 * 1e-9;
        let torque = c.effort(ns);
        let x = &mut self.exact;
        let mut interval = Interval::default();
        let angle = x.state.f.z - x.state.l.z;
        let supported_work = x.work;
        let mut t = 0.;
        if self.airborne {
            x.sums = Totals::default();
            x.state.impulse = DVec2::ZERO;
        } else {
            interval.supported = true;
            interval.jump = x.advance(start, dt, torque, max_step)?;
            interval.liftoff = x.released_at;
            self.airborne = interval.liftoff.is_some();
            t = interval.liftoff.map_or(dt, |s| s - start);
        }
        // The launch and landing in these fixtures are separated by
        // several public ticks. Do not use a near-zero gap alone to infer
        // touchdown when the separating edge starts on the floor.
        while dt - t > 1e-15 {
            let s = x.state;
            let mut h = (dt - t).min(max_step);
            let next = s.fly(h, torque);
            let contact = next
                .corners()
                .into_iter()
                .position(|p| p.y <= 0. && next.vf.y - (p.x - next.f.x) * next.vf.z < 0.);
            let Some(i) = contact else {
                x.state = next;
                interval.air += h;
                t += h;
                continue;
            };
            let mut lo = 0.;
            for _ in 0..44 {
                let mid = (h + lo) * 0.5;
                if s.fly(mid, torque).corners()[i].y > 0. {
                    lo = mid;
                } else {
                    h = mid;
                }
            }
            interval.air += h;
            t += h;
            let before = s.fly(h, torque);
            let lift = Some(1 - i);
            let law = before.law(None, c.mu, lift, None);
            if law.state.impulse[i] <= 0. || interval.supported {
                return Err("unexpected reference edge strike".into());
            }
            let after = Planar {
                vf: law.state.vf,
                vl: law.state.vl,
                ..before
            };
            interval.jump = Some(Jump {
                time: start + t,
                law,
                before,
                after,
                lift,
            });
            interval.supported = true;
            self.airborne = false;
            x.state = after;
            x.lift = lift;
            if x.advance(start + t, dt - t, torque, max_step)?.is_some() || x.released_at.is_some()
            {
                return Err("unexpected second contact transition".into());
            }
            break;
        }
        self.work += torque * (x.state.f.z - x.state.l.z - angle);
        interval.support_work = x.work - supported_work;
        Ok(interval)
    }
}
