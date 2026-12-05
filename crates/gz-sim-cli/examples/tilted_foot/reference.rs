// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Pose, contact time and normal speed are prescribed at impact. Integrate back
//! to construct the initial state, and forward from the analytical jump for the
//! reference. Neither operation uses the native solver's geometry or integrator.
use super::*;
use glam::DVec4;

#[derive(Clone, Copy)]
struct Rotation {
    // Quaternion from principal axes to world, and spin in principal axes.
    q: DVec4,
    w: DVec3,
}

impl Rotation {
    fn derivative(self, i: DVec3) -> Self {
        // q' = q (ω,0)/2 and Euler's I ω' = (Iω) × ω.
        let v = self.q.truncate();
        Self {
            q: (self.q.w * self.w + v.cross(self.w)).extend(-v.dot(self.w)) * 0.5,
            w: (i * self.w).cross(self.w) / i,
        }
    }
    fn add(self, k: Self, h: f64) -> Self {
        Self {
            q: self.q + h * k.q,
            w: self.w + h * k.w,
        }
    }
}

pub(super) fn flight(c: Case, pose: DQuat, omega: DVec3, t: f64, limit: f64) -> (DQuat, DVec3) {
    if t == 0. || omega == DVec3::ZERO {
        return (pose, omega);
    }
    let axis = c.inertial_frame();
    let q = pose * axis;
    let mut state = Rotation {
        q: DVec4::from_array(q.to_array()),
        w: q.inverse() * omega,
    };
    let i = c.moments();
    let n = (t.abs() / limit).ceil() as u32;
    let h = t / f64::from(n);
    for _ in 0..n {
        let a = state.derivative(i);
        let b = state.add(a, h * 0.5).derivative(i);
        let d = state.add(b, h * 0.5).derivative(i);
        let e = state.add(d, h).derivative(i);
        state.q += (a.q + 2. * (b.q + d.q) + e.q) * (h / 6.);
        state.w += (a.w + 2. * (b.w + d.w) + e.w) * (h / 6.);
    }
    let q = DQuat::from_array(state.q.normalize().to_array());
    (q * axis.inverse(), q * state.w)
}

impl Case {
    pub(super) fn moments(self) -> DVec3 {
        if self.authored {
            // A weighted foot with a principal frame rotated inside its shell.
            return DVec3::new(0.0055, 0.009, 0.011);
        }
        let [x, y, z] = (self.half * self.half).to_array();
        DVec3::new(y + z, x + z, x + y) * (self.mass / 3.)
    }
    pub(super) fn inertial_frame(self) -> DQuat {
        if self.authored {
            DQuat::from_rotation_z(0.31) * DQuat::from_rotation_y(-0.19)
        } else {
            DQuat::IDENTITY
        }
    }
}

pub(super) struct Reference {
    pub(super) c: Case,
    pose: DQuat,
    center: DVec3,
    incoming: DVec3,
    delta_spin: DVec3,
    pub(super) corner: DVec3,
    pub(super) impact: Impact,
}

impl Reference {
    pub(super) fn new(c: Case) -> Result<Self> {
        let pose = DQuat::from_rotation_z(c.yaw)
            * DQuat::from_rotation_y(c.pitch)
            * DQuat::from_rotation_x(c.roll);
        // The sign of each local projection chooses the minimizing vertex.
        let up = pose.inverse() * DVec3::Z;
        if up.abs().min_element() < 1e-8 {
            return Err("manufactured contact is not a unique corner".into());
        }
        let corner = -up.signum() * c.half;
        let r = pose * corner;
        let center = -DVec3::Z * r.z;
        let incoming = DVec3::new(0.85, 0.08, -c.speed - c.spin.cross(r).z);
        let arm = r.cross(DVec3::Z);
        let frame = pose * c.inertial_frame();
        let axes = glam::DMat3::from_quat(frame);
        let inertia = axes * glam::DMat3::from_diagonal(c.moments()) * axes.transpose();
        let compliance = inertia.inverse() * arm;
        let mass = (c.mass.recip() + arm.dot(compliance)).recip();
        let j = mass * (1. + c.e) * c.speed;
        let impact = Impact {
            time_s: c.hit_ns as f64 * 1e-9,
            point_m: (center + r).to_array(),
            effective_mass_kg: mass,
            normal_impulse_ns: j,
            angular_impulse_nms: (arm * j).to_array(),
            incoming_speed_m_s: -c.speed,
            outgoing_speed_m_s: c.speed * c.e,
        };
        Ok(Self {
            c,
            pose,
            center,
            incoming,
            delta_spin: compliance * j,
            corner,
            impact,
        })
    }

    pub(super) fn state(&self, ns: u64) -> BodyState {
        let t = (ns as f64 - self.c.hit_ns as f64) * 1e-9;
        let after = ns != 0 && ns >= self.c.hit_ns;
        let mut v = self.incoming;
        let mut w = self.c.spin;
        if after {
            v.z += self.impact.normal_impulse_ns / self.c.mass;
            w += self.delta_spin;
        }
        let (q, w) = flight(self.c, self.pose, w, t, 0.000025);
        BodyState {
            position: (self.center + t * v - DVec3::Z * (0.5 * G * t * t)).to_array(),
            velocity: (v - DVec3::Z * (G * t)).to_array(),
            orientation: q.to_array(),
            angular_velocity: w.to_array(),
        }
    }

    pub(super) fn lands(&self, ns: u64) -> bool {
        ns > 0
            && self.c.hit_ns <= ns
            && (ns == self.c.step_ns() || self.c.hit_ns > ns - self.c.step_ns())
    }
    pub(super) fn sample(&self, ns: u64) -> Sample {
        let j = if self.lands(ns) {
            self.impact.normal_impulse_ns
        } else {
            0.
        };
        Sample::new(self.state(ns), self.corner, j)
    }
}
