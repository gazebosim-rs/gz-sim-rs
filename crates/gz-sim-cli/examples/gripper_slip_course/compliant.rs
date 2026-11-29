// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent, symmetry-reduced CPU reference for the two identical jaws in this course.
//! Directly integrates the Kelvin–Voigt force at the beginning of short time steps.
//! No GPU geometry, contact Jacobian, normal impulse solver or shader arithmetic is reused.
use super::{ParallelGripperLane, Sample};
use gz_physics_gpu::FinitePad;

pub struct Reference {
    q: [f64; 3], // carriage height, left jaw x, sphere height
    v: [f64; 3],
    pad: FinitePad,
}
impl Reference {
    pub fn new(l: &ParallelGripperLane, pad: FinitePad) -> Self {
        assert_eq!(l.position[1], -l.position[2]);
        assert_eq!(l.ball[0], 0.);
        assert_eq!(l.half_size[0], l.half_size[1]);
        assert_eq!(l.mass[1], l.mass[2]);
        Self {
            q: [l.position[0], l.position[1], l.ball[1]],
            v: [0.; 3],
            pad,
        }
    }

    pub fn step(&mut self, l: &ParallelGripperLane, substeps: u32) -> Sample {
        let h = 0.001 / f64::from(substeps);
        let carriage = l.mass.iter().sum::<f64>();
        let floor = l.ground + l.radius;
        let [mut normal, mut floor_impulse, mut upward] = [0.; 3];
        for _ in 0..substeps {
            let [height, jaw, ball] = self.q;
            let [vc, vj, vb] = self.v;
            let [width, half_height] = l.half_size[0];
            // Closest point on the left pad. This course never embeds the
            // sphere center in a pad or passes through its far face.
            let dx = -jaw - width;
            let dz = ball - height - (ball - height).clamp(-half_height, half_height);
            let distance = dx.hypot(dz);
            let [nx, nz] = [dx / distance, dz / distance];
            let compression = l.radius - distance;
            let closing = nx * vj - nz * (vb - vc);
            let pn = if compression >= 0. {
                h * (self.pad.stiffness_n_m * compression + self.pad.damping_ns_m * closing).max(0.)
            } else {
                0.
            };
            normal += pn;
            let drive = |i: usize, q: f64, v: f64, weight: f64| {
                (l.stiffness[i] * (l.target[i] - q) - l.damping[i] * v + weight)
                    .clamp(-l.force_limit[i], l.force_limit[i])
                    - weight
            };
            let [mut vc, mut vj, mut vb] = [
                vc + (h * drive(0, height, vc, carriage * l.gravity) - 2. * nz * pn) / carriage,
                vj + (h * drive(1, jaw, vj, 0.) - nx * pn) / l.mass[1],
                vb - h * l.gravity + 2. * nz * pn / l.ball_mass,
            ];
            // A single symmetric tangential impulse per jaw, bounded by the actual normal force.
            // Resolve friction and ground support together while the payload is on the table.
            let mobility = nz * nz / l.mass[1] + 2. * nx * nx * (1. / l.ball_mass + 1. / carriage);
            let mut pt = 0.;
            let mut pg = 0.;
            for _ in 0..8 {
                let vt = nz * vj + nx * (vb - vc);
                let bound = pn * l.friction[0];
                let next = (pt - vt / mobility).clamp(-bound, bound);
                let d = next - pt;
                pt = next;
                vc -= 2. * nx * d / carriage;
                vj += nz * d / l.mass[1];
                vb += 2. * nx * d / l.ball_mass;
                if ball + h * vb <= floor || pg > 0. {
                    let next = (pg - l.ball_mass * vb).max(0.);
                    vb += (next - pg) / l.ball_mass;
                    pg = next;
                }
            }
            upward += 2. * (nz * pn + nx * pt);
            floor_impulse += pg;
            self.v = [vc, vj, vb];
            self.q = [height + h * vc, jaw + h * vj, (ball + h * vb).max(floor)];
            // Stop position and inward/outward speed separately.
            for i in 0..2 {
                if self.q[i] <= l.lower[i] {
                    self.q[i] = l.lower[i];
                    self.v[i] = self.v[i].max(0.);
                }
                if self.q[i] >= l.upper[i] {
                    self.q[i] = l.upper[i];
                    self.v[i] = self.v[i].min(0.);
                }
            }
        }
        Sample {
            pad_z_m: self.q[0],
            jaw_x_m: [self.q[1], -self.q[1]],
            ball_m: [0., self.q[2]],
            normal_ns: [normal, normal, floor_impulse],
            upward_pad_ns: upward,
        }
    }
}

/// Compare public observations only. The first 150 ms include the initial jaw closure,
/// before the lift starts. All normal forces below are impulses averaged over one tick.
pub fn comparison(
    gpu: &[Sample],
    direct: &[Sample],
    pad: FinitePad,
    case: super::Case,
) -> serde_json::Value {
    use serde_json::json;
    let force = |s: &Sample| 500. * (s.normal_ns[0] + s.normal_ns[1]);
    let peak = |rows: &[Sample]| rows[1..=150].iter().map(force).fold(0., f64::max);
    let path = gpu
        .iter()
        .zip(direct)
        .map(|(a, b)| (a.ball_m[0] - b.ball_m[0]).hypot(a.ball_m[1] - b.ball_m[1]))
        .fold(0., f64::max);
    let mut result = json!({
        "max_sphere_path_difference_m":path,
        "first_squeeze_peak_n_gpu_cpu":[peak(gpu),peak(direct)]
    });
    if case.name.starts_with("static-") {
        // The equal jaw drive and pad springs carry the same equilibrium force.
        let expected = case.jaw_n * pad.stiffness_n_m / (1100. + pad.stiffness_n_m);
        let sample = gpu[gpu.len() - 1];
        let width = 0.006;
        let radius = 0.022;
        let depths = [
            sample.jaw_x_m[0] - sample.ball_m[0] + width + radius,
            sample.ball_m[0] - sample.jaw_x_m[1] + width + radius,
        ];
        result["equilibrium"] = json!({"analytic_force_n":expected,
            "gpu_force_n": [1000.*sample.normal_ns[0], 1000.*sample.normal_ns[1]],
            "analytic_depth_m":expected/pad.stiffness_n_m, "gpu_depth_m":depths});
    }
    result
}
