// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Frictionless contact selection and trajectory integration.
use super::*;
use glam::DVec2;
impl Planar {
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
