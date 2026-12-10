// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Use the previous flat Lagrangian until the first edge. Switch to edge
//! coordinates at that instant, preserving all velocities and integrals.
use super::*;
pub(super) use edge::Edge as State;
#[path = "../returning_ankle/jump.rs"]
pub(super) mod jump;
pub(super) struct Interval {
    pub initial_shank_velocity: DVec3,
    pub end: State,
    pub duration: f64,
    pub edge: bool,
    pub event: Option<f64>,
    pub capture: Option<f64>,
    pub anchor: Option<f64>,
    pub rebound: Option<jump::Strike>,
}
impl State {
    fn from_com(x: flat::State) -> Self {
        Self {
            q: x.q,
            v: x.v,
            ground: x.ground,
            angular: x.angular,
            loss: x.loss,
            slip: x.slip,
            ..Default::default()
        }
    }
    pub fn initial(c: Case) -> Self {
        Self::from_com(flat::State::initial(c))
    }
    pub fn flat(self) -> flat::State {
        flat::State {
            q: self.q,
            v: self.v,
            ..Default::default()
        }
    }
    pub fn end_forces(self, c: Case) -> Result<[DVec3; 4]> {
        if self.side == 0. {
            self.flat().end_forces(c)
        } else {
            Ok(self.rates(c)?.ground)
        }
    }
    pub fn advance(self, c: Case, h: f64) -> Result<Interval> {
        if !h.is_finite() || h <= 0. {
            return Err("invalid reference step".into());
        }
        let duration = c.step() as f64 * 1e-9;
        let mut t = 0.;
        let mut event = None;
        let mut capture = None;
        let mut anchor = None;
        let mut rebound = None;
        let mut x = Self {
            ground: [DVec3::ZERO; 4],
            angular: DVec3::ZERO,
            loss: 0.,
            slip: 0.,
            ..self
        };
        let initial_shank_velocity = self.bodies(c)[1].1;
        if self.side == 0. {
            let flat = self.flat();
            // The transition belongs to [0, dt). Direct entry from a
            // previously truncated slide is the same left-endpoint case.
            let f = if flat.margin(c).abs() < 1e-12 {
                flat::Interval {
                    initial_shank_velocity,
                    end: flat,
                    edge: true,
                    duration: 0.,
                }
            } else {
                flat.advance(c, h)?
            };
            if !f.edge || f.duration >= duration {
                return Ok(Interval {
                    initial_shank_velocity: f.initial_shank_velocity,
                    end: Self::from_com(f.end),
                    duration,
                    edge: false,
                    event,
                    capture,
                    anchor,
                    rebound,
                });
            }
            t = f.duration;
            event = Some(t);
            x = Self::from_flat(c, f.end);
            for ((p, v, _, w), (a, u, _, b)) in x.bodies(c).into_iter().zip(f.end.bodies(c)) {
                check("position at handoff", p.distance(a), 1e-12)?;
                check("velocity at handoff", v.distance(u), 1e-12)?;
                check("spin at handoff", w.distance(b), 1e-12)?;
            }
        }
        loop {
            let mut dt = h.min(duration - t);
            if ANCHOR && x.grip.is_some() {
                // Once the first corner is pinned, the other travels on
                // a circle of radius 2*HX. Resolve its stop from yaw alone.
                let speed = 2. * HX * x.v.w.abs();
                if speed < 5e-13 {
                    x.anchored = true;
                    x.grip = None;
                    x.v.x = 0.;
                    x.v.y = 0.;
                    x.v.w = 0.;
                    anchor = (t > 0.).then_some(t);
                    x.rates(c)?;
                } else {
                    dt = dt.min(speed / 150.);
                }
            } else if CAPTURE && !x.anchored && x.grip.is_none() {
                // As speed tends to zero its direction can change rapidly.
                // Integrate on successively shorter intervals without
                // crossing the singularity in the kinetic friction law.
                let (i, v) = x.slowest();
                if v.length() < 5e-13 {
                    x.grip = Some(i);
                    x.v.x -= v.x;
                    x.v.y -= v.y;
                    capture = (t > 0.).then_some(t);
                    x.rates(c)?;
                } else {
                    // 500 m/s² is a conservative acceleration scale for
                    // these fixtures. Check against smaller steps in tests.
                    dt = dt.min(v.length() / 500.);
                }
            }
            if duration - t <= 1e-16 {
                break;
            }
            if t + dt == t {
                return Err("reference clock stalled".into());
            }
            let next = x.rk(c, dt)?;
            if x.grip.is_some() && x.v.w * next.v.w <= 0. {
                return Err("reference reached double grip".into());
            }
            if RETURN && x.anchored && x.side * next.rate > 0. && x.side * next.roll >= 0. {
                if rebound.is_some() {
                    return Err("multiple returns in one interval".into());
                }
                let (mut lo, mut hi) = (0., dt);
                for _ in 0..42 {
                    let mid = 0.5 * (lo + hi);
                    if x.rk(c, mid)?.roll * x.side >= 0. {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let mut hit = x.rk(c, hi)?;
                hit.roll = 0.;
                t += hi;
                let (post, receipt) = jump::project(c, hit, t)?;
                x = post;
                rebound = Some(receipt);
                continue;
            }
            x = next;
            if x.side * x.roll > 1e-12 {
                return Err("reference returned to the sole".into());
            }
            t += dt;
        }
        x.rates(c)?;
        Ok(Interval {
            initial_shank_velocity,
            end: x,
            duration,
            edge: event.is_some(),
            event,
            capture,
            anchor,
            rebound,
        })
    }
}
impl Interval {
    pub fn strike_impulse(&self) -> DVec3 {
        self.rebound.map_or(DVec3::ZERO, |a| {
            DVec3::from(a.tangential_impulse_ns).with_z(a.normal_impulse_ns)
        })
    }
    pub fn verify_grip(&self, corner: Option<usize>, capture: Option<f64>) -> Result<()> {
        if corner != self.end.grip || capture.is_some() != self.capture.is_some() {
            return Err("wrong gripping corner or event".into());
        }
        if let (Some(t), Some(expected)) = (capture, self.capture) {
            if t <= self.event.unwrap_or(0.) || t > self.duration {
                return Err("grip outside sliding interval".into());
            }
            check("grip time", t - expected, 1e-10)?;
        }
        Ok(())
    }
    pub fn anchored(&self) -> bool {
        self.end.anchored
    }
    pub fn fixed(&self, i: usize) -> bool {
        self.end.grip == Some(i) || (self.anchored() && self.end.corners().contains(&i))
    }
    pub fn verify_anchor(&self, anchored: bool, anchor: Option<f64>) -> Result<()> {
        if anchored != self.anchored() || anchor.is_some() != self.anchor.is_some() {
            return Err("wrong stationary edge or event".into());
        }
        if let (Some(t), Some(r)) = (anchor, self.anchor) {
            if t <= self.capture.unwrap_or(0.) || t > self.duration {
                return Err("second stop outside interval".into());
            }
            check("anchor time", t - r, 1e-10)?;
        }
        Ok(())
    }
    pub fn verify(&self, c: Case, h: &TippingAnkleStep) -> Result<Option<f64>> {
        let corners = (self.end.side != 0.).then(|| self.end.corners());
        if h.edge_corners != corners || h.slide.reached_edge != self.event.is_some() {
            return Err("wrong end contacts or transition flag".into());
        }
        if let (Some(t), Some(expected)) = (h.edge_time_s, self.event) {
            if !(0. ..self.duration).contains(&t) {
                return Err("transition outside interval".into());
            }
            check("edge time", t - expected, 1e-10)?;
        } else if h.edge_time_s != self.event {
            return Err("missing or unexpected transition".into());
        }
        if let Some(edge) = corners {
            let a = h.slide.support;
            for i in 0..4 {
                if edge.contains(&i) {
                    if a.corner_forces_n[i] <= 0. {
                        return Err("lost an endpoint".into());
                    }
                } else if a.corner_forces_n[i] != 0.
                    || h.slide.corner_tractions_n[i] != [0.; 3]
                    || (self.event.is_none()
                        && self.rebound.is_none()
                        && (a.corner_impulses_ns[i] != 0.
                            || h.slide.corner_tangential_impulses_ns[i] != [0.; 3]))
                {
                    return Err("stale load on raised corner".into());
                }
            }
            let (p, _, q, _) = self.end.bodies(c)[0];
            check(
                "load center on edge",
                (q.conjugate() * (DVec3::from(a.center_of_pressure_m) - p)).y - self.end.side * W,
                1e-9,
            )?;
        }
        Ok(h.edge_time_s)
    }
}
