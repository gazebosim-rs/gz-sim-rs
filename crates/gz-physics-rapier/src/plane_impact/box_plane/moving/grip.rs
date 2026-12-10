// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A horizontal rigid edge has only five independent contact velocities.
//! Both ends have the same velocity along the edge.
use super::*;
use rapier3d_f64::na::{SMatrix, SVector};

impl Pair {
    pub(super) fn grip(&self, rhs: [f64; 2]) -> Option<[(Vector, bool); 2]> {
        let axis = (self.r[1] - self.r[0]).with_z(0.).normalize();
        let side = axis.cross(Vector::Z);
        // Two normal rows, two across-edge rows and one along-edge row.
        // Represent the shared row by the average of the two endpoints.
        let z = Vector::ZERO;
        let rows = [
            [Vector::Z, z],
            [z, Vector::Z],
            [side, z],
            [z, side],
            [0.5 * axis; 2],
        ];
        let mul = |p: [Vector; 2]| {
            let [a, b] = p;
            [
                self.diag[0] * a + self.cross[0] * b,
                self.diag[1] * b + self.cross[1] * a,
            ]
        };
        let projected = rows.map(mul);
        let w = SMatrix::<f64, 5, 5>::from_fn(|i, k| {
            rows[i][0].dot(projected[k][0]) + rows[i][1].dot(projected[k][1])
        });
        let [a, b] = self.before;
        let target = SVector::<f64, 5>::from([
            rhs[0],
            rhs[1],
            -a.dot(side),
            -b.dot(side),
            -0.5 * (a + b).dot(axis),
        ]);
        let factor = w.cholesky()?;
        let p = factor.solve(&target);
        let slack = 128. * f64::EPSILON;
        if let Some((forces, _)) = static_pair(p, axis, side, self.mu) {
            return Some(forces.map(|f| (f, true)));
        }

        // When just one end slips, its slip can only be perpendicular to
        // the edge. Release that row and solve for its signed speed at the
        // Coulomb limit. The other end carries the entire axial impulse.
        let mut mixed = None;
        for i in 0..2 {
            let k = 1 - i;
            let response = factor.solve(&SVector::<f64, 5>::ith(i + 2, 1.));
            for sign in [-1., 1.] {
                let limit = sign * self.mu;
                let speed = -(p[i + 2] + limit * p[i]) / (response[i + 2] + limit * response[i]);
                let j = p + speed * response;
                if speed * sign > 0.
                    && j[i] > 0.
                    && j[k] > 0.
                    && j[k + 2].hypot(j[4]) <= (1. + slack) * self.mu * j[k]
                {
                    let mut result = [(Vector::ZERO, false); 2];
                    result[i] = (j[i] * (Vector::Z - limit * side), false);
                    result[k] = (j[k] * Vector::Z + j[k + 2] * side + j[4] * axis, true);
                    // Never choose between multiple admissible mixed modes
                    // by the order in which the endpoints were visited.
                    if mixed.replace(result).is_some() {
                        return None;
                    }
                }
            }
        }
        mixed
    }

    // For sliding at both ends the impulse directions lie on two circles.
    // Unknowns are the two normal impulses and the two slip azimuths.
    // Match restitution and make the transverse slip vanish at each end.
    pub(super) fn slide(&self, rhs: [f64; 2], mut n: [f64; 2]) -> Option<[(Vector, bool); 2]> {
        // A zero predictor at one end has no azimuth. Seed it from
        // the other end so a yaw of the fixture rotates the search too.
        let [left, right] = [0, 1].map(|i| {
            (self.before[i] + n[i] * self.diag[i].z_axis + n[1 - i] * self.cross[i].z_axis)
                .with_z(0.)
                .try_normalize()
        });
        let mut dir = [left.or(right)?, right.or(left)?];
        let scale = self.before[0].length().max(self.before[1].length());
        for _ in 0..24 {
            let perp = dir.map(|v| Vector::Z.cross(v));
            let rays = dir.map(|v| Vector::Z - self.mu * v);
            let j = [n[0] * rays[0], n[1] * rays[1]];
            let out: [Vector; 2] = std::array::from_fn(|i| {
                self.before[i].with_z(-rhs[i]) + self.diag[i] * j[i] + self.cross[i] * j[1 - i]
            });
            let error = SVector::<f64, 4>::from([
                out[0].z,
                out[1].z,
                perp[0].dot(out[0]),
                perp[1].dot(out[1]),
            ]);
            if error.norm() <= 2e-14 * scale {
                return (0..2)
                    .all(|i| n[i] > 0. && out[i].dot(dir[i]) > 0.)
                    .then(|| j.map(|p| (p, false)));
            }
            let jac = SMatrix::<f64, 4, 4>::from_fn(|row, col| {
                let i = row % 2;
                let k = col % 2;
                let block = if i == k { self.diag[i] } else { self.cross[i] };
                let change = if col < 2 {
                    rays[k]
                } else {
                    -self.mu * n[k] * perp[k]
                };
                let v = block * change;
                if row < 2 {
                    v.z
                } else {
                    perp[i].dot(v) - if row == col { dir[i].dot(out[i]) } else { 0. }
                }
            });
            let delta = jac.lu().solve(&error)?;
            for i in 0..2 {
                n[i] -= delta[i];
                let (s, c) = delta[i + 2].sin_cos();
                dir[i] = c * dir[i] - s * perp[i];
            }
        }
        None
    }
}

// With both ends fixed the along-edge row is shared. Select the
// minimum-norm split inside both friction disks. Return the transverse
// reserves and the shared axial reserve for sustained contact checks.
pub(in super::super) fn static_pair(
    p: SVector<f64, 5>,
    axis: Vector,
    side: Vector,
    mu: f64,
) -> Option<([Vector; 2], [f64; 3])> {
    let slack = 128. * f64::EPSILON;
    if !p.iter().all(|x| x.is_finite()) || !axis.is_finite() || !side.is_finite() {
        return None;
    }
    let capacity = |i: usize| {
        let radius = mu * p[i];
        let across = p[i + 2].abs();
        if !radius.is_finite() || p[i] <= 0. || across > (1. + slack) * radius {
            return None;
        }
        let margin = (radius - across).max(0.);
        // Scale extreme radii before squaring to avoid overflow or underflow.
        let square = margin * (radius + across);
        let span = if margin == 0. {
            0.
        } else if square.is_normal() {
            square.sqrt()
        } else {
            radius * ((margin / radius) * (1. + across / radius)).sqrt()
        };
        Some((span, margin))
    };
    let (left, a) = capacity(0)?;
    let (right, b) = capacity(1)?;
    if !(left + right).is_finite() || p[4].abs() > (1. + slack) * (left + right) {
        return None;
    }
    // Assign the smaller share directly. Computing it as the difference
    // of two large loads can exceed a lightly loaded endpoint's limit.
    let half = 0.5 * p[4];
    let along = if half.abs() <= left.min(right) {
        [half, p[4] - half]
    } else if left < right {
        let fixed = left.copysign(p[4]);
        [fixed, p[4] - fixed]
    } else {
        let fixed = right.copysign(p[4]);
        [p[4] - fixed, fixed]
    };
    let forces = std::array::from_fn(|i| Vector::Z * p[i] + side * p[i + 2] + axis * along[i]);
    if (0..2)
        .any(|i| !forces[i].is_finite() || p[i + 2].hypot(along[i]) > (1. + slack) * (mu * p[i]))
    {
        return None;
    }
    Some((forces, [a, b, (left + right - p[4].abs()).max(0.)]))
}
