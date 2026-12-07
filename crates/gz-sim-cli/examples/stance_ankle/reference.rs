// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sagittal maximal coordinates: each link has (x, z, pitch). Enforce
//! equal pin acceleration and zero normal acceleration at each loaded end.
use super::*;
use glam::{DMat4, DVec2, DVec4};

pub(super) const MF: f64 = 2.;
pub(super) const ML: f64 = 6.;
pub(super) const IF: f64 = MF * (HX * HX + HZ * HZ) / 3.;
pub(super) const IL: f64 = ML * (LX * LX + LZ * LZ) / 3.;
const INV_F: DVec3 = DVec3::new(1. / MF, 1. / MF, 1. / IF);
const INV_L: DVec3 = DVec3::new(1. / ML, 1. / ML, 1. / IL);

// Initially the foot stays flat, but the leg can accelerate. Its horizontal
// pin reaction adds a moment at the foot. The first end unloads when the
// resulting moment equals the weight times the half length.
pub(super) fn threshold() -> f64 {
    let reaction_per_torque = B / (B * B + IL * (1. / MF + 1. / ML));
    (MF + ML) * G * HX / (1. + A * reaction_per_torque)
}

#[derive(Clone, Copy, Default)]
pub(super) struct Planar {
    pub f: DVec3,
    pub l: DVec3,
    pub vf: DVec3,
    pub vl: DVec3,
    pub impulse: DVec2,
}
fn rotate(q: f64, x: f64, z: f64) -> DVec2 {
    let (s, c) = q.sin_cos();
    DVec2::new(c * x + s * z, c * z - s * x)
}
impl Planar {
    pub fn rest() -> Self {
        Self {
            f: DVec3::new(0., HZ, 0.),
            l: DVec3::new(0., HZ + A + B, 0.),
            ..Self::default()
        }
    }
    pub fn energy(self) -> f64 {
        let e = |q: DVec3, v: DVec3, m: f64, i: f64| {
            m * (0.5 * v.truncate().length_squared() + G * q.y) + 0.5 * i * v.z * v.z
        };
        e(self.f, self.vf, MF, IF) + e(self.l, self.vl, ML, IL)
    }
    pub fn corners(self) -> [DVec2; 2] {
        [-HX, HX].map(|x| self.f.truncate() + rotate(self.f.z, x, -HZ))
    }
    pub(super) fn plus(self, h: f64, k: Self) -> Self {
        Self {
            f: self.f + h * k.f,
            l: self.l + h * k.l,
            vf: self.vf + h * k.vf,
            vl: self.vl + h * k.vl,
            impulse: self.impulse + h * k.impulse,
        }
    }

    // J M^-1 J^T λ = -J M^-1 F - Jdot v. Rows are horizontal
    // and vertical pin coincidence, then heel and toe. Drop a
    // separating contact by setting its normal force to zero.
    pub(super) fn solve(self, torque: f64, released: Option<usize>) -> Self {
        let rf = rotate(self.f.z, 0., A);
        let rl = rotate(self.l.z, 0., -B);
        let [heel, toe] = [-HX, HX].map(|x| rotate(self.f.z, x, -HZ));
        let spin = self.vf.z.powi(2);
        let pin = spin * rf - self.vl.z.powi(2) * rl;
        let rhs = DVec4::new(pin.x, pin.y, spin * heel.y, spin * toe.y);
        let af = DVec3::new(0., -G, torque / IF);
        let al = DVec3::new(0., -G, -torque / IL);
        self.constrain(af, al, rhs, released).0
    }
    // With zero bias and incoming velocities this same projection solves
    // the plastic jump. The pin multipliers are returned separately.
    pub(super) fn constrain(
        self,
        mut af: DVec3,
        mut al: DVec3,
        mut rhs: DVec4,
        released: Option<usize>,
    ) -> (Self, DVec2) {
        let rf = rotate(self.f.z, 0., A);
        let rl = rotate(self.l.z, 0., -B);
        let [heel, toe] = [-HX, HX].map(|x| rotate(self.f.z, x, -HZ));
        let arm = |p: DVec2| DVec3::new(0., 1., -p.x);
        let lateral = |p: DVec2| DVec3::new(1., 0., p.y);
        let mut jf = [lateral(rf), arm(rf), arm(heel), arm(toe)];
        let jl = [-lateral(rl), -arm(rl), DVec3::ZERO, DVec3::ZERO];
        if let Some(i) = released {
            jf[i + 2] = DVec3::ZERO;
            rhs[i + 2] = 0.;
        }
        let mut columns = [[0.; 4]; 4];
        for i in 0..4 {
            rhs[i] -= jf[i].dot(af) + jl[i].dot(al);
            for j in 0..4 {
                columns[i][j] = (INV_F * jf[i]).dot(jf[j]) + (INV_L * jl[i]).dot(jl[j]);
            }
        }
        if let Some(i) = released {
            columns[i + 2][i + 2] = 1.;
        }
        let lambda = DMat4::from_cols_array_2d(&columns).inverse() * rhs;
        for i in 0..4 {
            af += INV_F * jf[i] * lambda[i];
            al += INV_L * jl[i] * lambda[i];
        }
        (
            Self {
                f: self.vf,
                l: self.vl,
                vf: af,
                vl: al,
                impulse: DVec2::new(lambda.z, lambda.w),
            },
            DVec2::new(lambda.x, lambda.y),
        )
    }
    fn rhs(self, torque: f64) -> Self {
        let [a, b] = self.corners();
        if a.y - b.y > 1e-12 {
            return self.solve(torque, Some(0));
        }
        if b.y - a.y > 1e-12 {
            return self.solve(torque, Some(1));
        }
        let flat = self.solve(torque, None);
        if flat.impulse.x < -1e-10 {
            self.solve(torque, Some(0))
        } else if flat.impulse.y < -1e-10 {
            self.solve(torque, Some(1))
        } else {
            flat
        }
    }
    pub fn forces(self, torque: f64) -> DVec2 {
        self.rhs(torque).impulse
    }
    // Integrate reaction alongside state so the impulse comparison is
    // independent of both endpoint force and the backend's quadrature.
    pub fn advance(&mut self, dt: f64, torque: f64, max_step: f64) {
        let n = (dt / max_step).ceil().max(1.) as u32;
        let h = dt / f64::from(n);
        self.impulse = DVec2::ZERO;
        for _ in 0..n {
            let a = self.rhs(torque);
            let b = self.plus(h / 2., a).rhs(torque);
            let c = self.plus(h / 2., b).rhs(torque);
            let d = self.plus(h, c).rhs(torque);
            *self = self
                .plus(h / 6., a)
                .plus(h / 3., b)
                .plus(h / 3., c)
                .plus(h / 6., d);
        }
    }
}
