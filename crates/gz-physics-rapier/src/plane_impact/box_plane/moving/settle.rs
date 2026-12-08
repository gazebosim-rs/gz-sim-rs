// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Finite accumulation time of an infinite sequence of sticking side returns.
//! Every complete excursion ends at the same flat pose. At that pose angular
//! momentum about the new pivot gives the next speed as rho times the old.
use super::*;

struct Rocker {
    width: f64,
    height: f64,
    gravity: f64,
    // Moment about the loaded edge divided by total mass.
    k: f64,
    decrement: f64,
}

impl Rocker {
    // Sum the durations of every other arc, starting with speed v.
    // Using speed fraction s as the integration variable removes the
    // turning point singularity. The height gain is delta*(1-s²).
    // Integrate (1-a*z-b*z²)^(-1/2) on 0<=s<=1, z=1-s², term by term.
    // Each power z^n scales by rho^(4n+2) on the next same-side arc.
    fn time(&self, v: f64) -> f64 {
        let delta = self.k * v * v / (2. * self.gravity);
        let a = 2. * self.height * delta / self.width.powi(2);
        let b = (delta / self.width).powi(2);
        let (mut prev, mut c, mut moment) = (0., 1., 1.);
        let mut sum = 0.;
        for n in 0..=4 {
            sum += c * moment / (-((4. * f64::from(n) + 2.) * (-self.decrement).ln_1p()).exp_m1());
            let j = f64::from(n);
            (prev, c) = (c, (a * (j + 0.5) * c + b * j * prev) / (j + 1.));
            moment *= (2. * j + 2.) / (2. * j + 3.);
        }
        2. * self.k * v * sum / (self.gravity * self.width)
    }
}

impl Ankle {
    pub(in super::super) fn settle(
        &self,
        state: Links,
        remaining: f64,
    ) -> Option<(AnkleTail, AnkleSupport)> {
        let stance = self.lateral_stance(state, 0.).ok()?;
        let roll = stance.roll?;
        let [leg, foot] = &self.model;
        let (m, g, w, h) = (self.mass, -foot.acceleration.z, stance.half.x, roll.height);
        let axis = state[1].q * Vector::X;
        let along = Vector::Z.cross(axis);
        let rate = -state[1].w.dot(axis);
        let (e, v) = (rate.signum(), rate.abs());
        let i = roll.inertia / m;
        let k = i + w * w + h * h;
        let decrement = 2. * w * w / k;
        let rho = 1. - decrement;
        let delta = k * v * v / (2. * g);
        // c_n <= r^n where r² = a*r+b. The omitted relative time is
        // bounded by r^5/(1-r), below 1.01e-20 on this domain.
        let r = delta * (h.hypot(w) + h) / (w * w);
        if h < w
            || !(0. ..1.).contains(&rho)
            || rho == 0.
            || v == 0.
            || r > 1e-4
            || 2. * delta > h
            || (state[1].v.dot(along) - rate * foot.corners[7].z).abs() > SLIP_TOL_M_S
            || (state[1].v.z - w * v).abs() > SLIP_TOL_M_S
        {
            return None;
        }
        // At height z the compression is Mg*(i+z²-z*k*omega²/g)/k.
        // With k*omega²/g <= h and h>=w, |T|/N is maximized by the
        // zero-speed flat limit, also the required impact friction ratio.
        if self.mu < w * h / (i + h * h) {
            return None;
        }
        // sin(tilt) <= 2 delta / w for this small arc. Bound the worst
        // change of the lowest shank corner around the pivot.
        let half = leg.corners[7];
        let z = state[0].x.z - leg.floor;
        if z - half.z <= leg.tolerance + (w + half.y + z + half.z) * 2. * delta / w {
            return None;
        }
        let arc = Rocker {
            width: w,
            height: h,
            gravity: g,
            k,
            decrement,
        };
        let times = [arc.time(v), arc.time(rho * v)];
        let duration = times[0] + times[1];
        if !duration.is_finite() || duration > remaining {
            return None;
        }
        let mut impact = [0.; 4];
        let mut smooth = [0.; 4];
        let rest = 0.25 * m * g * (remaining - duration);
        for (p, time) in times.into_iter().enumerate() {
            let speed = if p == 0 { v } else { rho * v };
            let side = usize::from((p == 0) == (e > 0.));
            let normal = m * (g * time - 2. * w * speed / (decrement * (1. + rho)));
            if normal < 0. {
                return None;
            }
            for j in 0..2 {
                smooth[2 * side + j] = 0.5 * normal + rest;
                impact[2 * (1 - side) + j] = 0.5 * m * w * speed / decrement;
            }
        }
        let scale = m * h * rate / (1. + rho);
        let tail = AnkleTail {
            duration_s: duration,
            normal_impulse_ns: impact.iter().sum(),
            corner_impulses_ns: impact,
            tangential_impulse_ns: (along * (scale * decrement)).into(),
            energy_loss_j: 0.5 * m * k * v * v,
        };
        let support = AnkleSupport {
            duration_s: remaining,
            corner_impulses_ns: smooth,
            normal_impulse_ns: smooth.iter().sum(),
            tangential_impulse_ns: (along * (-2. * scale)).into(),
            corner_forces_n: [0.25 * m * g; 4],
            center_of_pressure_m: state[1].x.with_z(foot.floor).into(),
            sticking: true,
            ..Default::default()
        };
        Some((tail, support))
    }
}
