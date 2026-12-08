// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Newton–Euler balance in the instantaneous foot frame. The four
//! sliding directions are known before solving for their normal loads.
use super::*;

#[derive(Clone, Copy)]
struct Response {
    acceleration: Vector,
    angular: Vector,
    residual: Vector,
    hinge: Vector,
}

struct Balance {
    // Hinge to shank COM and foot COM to shank COM, respectively.
    r: Vector,
    d: Vector,
    bias: Vector,
    leg_spin: Vector,
    foot_spin: Vector,
    leg: Matrix,
    foot: Matrix,
    fraction: f64,
    reduced: f64,
    mass: f64,
    weight: f64,
}

impl Balance {
    // Given a ground wrench, eliminate translation and solve the two
    // unconstrained angular equations. The other three equations enforce
    // zero vertical, roll and pitch acceleration of the foot.
    fn response(
        &self,
        ground: Vector,
        moment: Vector,
        bias: f64,
    ) -> Result<Response, PhysicsError> {
        let y = Vector::Y;
        let z = Vector::Z;
        let s = self.fraction * ground + (self.reduced * bias) * self.bias;
        let spin = bias * (self.leg_spin + self.foot_spin);
        let pitch = self.leg * y;
        let yaw = (self.leg + self.foot) * z;
        let u = y.cross(self.r);
        let v = z.cross(self.d);
        let a = pitch.y + self.reduced * u.length_squared();
        let b = pitch.z + self.reduced * u.dot(v);
        let c = yaw.z + self.reduced * v.length_squared();
        let det = a * c - b * b;
        if det <= 64. * f64::EPSILON * a * c {
            return Err(unresolved());
        }
        let rhs_y = -bias * self.leg_spin.y - u.dot(s);
        let rhs_z = moment.z - spin.z - v.dot(s);
        let alpha = (c * rhs_y - b * rhs_z) / det;
        let beta = (a * rhs_z - b * rhs_y) / det;
        let relative = bias * self.bias + u * alpha + v * beta;
        let force = self.fraction * ground + self.reduced * relative;
        let torque = spin + alpha * pitch + beta * yaw + self.d.cross(force) - moment;
        Ok(Response {
            hinge: -force,
            acceleration: (ground / self.mass - self.fraction * relative).with_z(0.),
            angular: Vector::new(0., alpha, beta),
            residual: Vector::new(
                bias * self.weight + self.mass * self.fraction * relative.z - ground.z,
                torque.x,
                torque.y,
            ),
        })
    }
}

// Write the four normal loads in terms of their sum, the two signed
// differences and a diagonal transfer. The last one vanishes for the
// minimum-norm split at fixed pressure. When a corner unloads, solve
// for the transfer too, because it changes friction and angular motion.
fn normals(cols: [Vector; 4], rhs: Vector) -> Result<[f64; 4], PhysicsError> {
    let [a, b, c, d] = cols;
    let mat = Matrix::from_cols(a + b + c + d, b + d - a - c, c + d - a - b);
    let scale = mat.x_axis.length() * mat.y_axis.length() * mat.z_axis.length();
    if mat.determinant().abs() <= 1e-12 * scale {
        return Err(unresolved());
    }
    let inv = mat.inverse();
    let split = |p: Vector| {
        [
            p.x - p.y - p.z,
            p.x + p.y - p.z,
            p.x - p.y + p.z,
            p.x + p.y + p.z,
        ]
    };
    let base = split(inv * rhs);
    let i = (0..4).min_by(|&i, &j| base[i].total_cmp(&base[j])).unwrap();
    if base[i] >= 0. {
        return Ok(base);
    }
    let diag = [1., -1., -1., 1.];
    let change = split(inv * (b + c - a - d));
    let slope: [f64; 4] = std::array::from_fn(|i| change[i] + diag[i]);
    if slope[i] * diag[i] <= 1e-12 {
        return Err(unresolved());
    }
    let delta = -base[i] / slope[i];
    Ok(std::array::from_fn(|k| {
        if k == i {
            0.
        } else {
            base[k] + delta * slope[k]
        }
    }))
}

impl Slide<'_> {
    pub(super) fn sample(&self, p: Path) -> Result<Sample, PhysicsError> {
        let pair = self.pair;
        let (yaw, q) = self.frames(p);
        let [leg, foot] = &pair.model;
        let r = q * pair.arms[0];
        let d = r - pair.arms[1];
        let omega = p.rate.z * Vector::Z;
        let pitch = p.rate.y * Vector::Y;
        let inertia = tensor(leg, q);
        let sole = tensor(foot, Rotation::IDENTITY);
        // Convective acceleration of the link separation and Euler
        // gyroscopic terms include transport by the rotating hinge axis.
        let balance = Balance {
            r,
            d,
            bias: omega.cross(omega.cross(d) + 2. * pitch.cross(r)) + pitch.cross(pitch.cross(r)),
            leg_spin: inertia * omega.cross(pitch) + p.rate.cross(inertia * p.rate),
            foot_spin: omega.cross(sole * omega),
            leg: inertia,
            foot: sole,
            fraction: pair.fraction,
            reduced: pair.reduced,
            mass: pair.mass,
            weight: -pair.mass * foot.acceleration.z,
        };
        let v = yaw.inverse() * p.velocity;
        let zero = balance.response(Vector::ZERO, Vector::ZERO, 1.)?;
        let mut cols = [Vector::ZERO; 4];
        let mut friction = [Vector::ZERO; 4];
        let mut speed = [0.; 4];
        for i in 0..4 {
            let corner = foot.corners[i];
            let slip = v + omega.cross(corner);
            speed[i] = slip.length();
            if speed[i] <= 1e-10 {
                return Err(unsupported());
            }
            let f = Vector::Z - pair.mu * (slip / speed[i]);
            friction[i] = f;
            cols[i] = balance.response(f, corner.cross(f), 0.)?.residual;
        }
        let n = normals(cols, -zero.residual)?;
        let mut ground = Vector::ZERO;
        let mut moment = Vector::ZERO;
        let mut travel = 0.;
        let impulse = std::array::from_fn(|i| {
            let f = n[i] * friction[i];
            ground += f;
            moment += foot.corners[i].cross(f);
            travel += n[i] * speed[i];
            yaw * f
        });
        let result = balance.response(ground, moment, 1.)?;
        let sides = [n[0] + n[1], n[2] + n[3], n[0] + n[2], n[1] + n[3]];
        let edge = sides.into_iter().fold(f64::INFINITY, f64::min);
        let clearance = leg
            .corners
            .iter()
            .map(|&c| self.half.z + d.z + (q * c).z)
            .fold(f64::INFINITY, f64::min);
        if !ground.is_finite()
            || ground.z <= 0.
            || (edge >= 0. && n.iter().any(|&w| w < 0.))
            || !result.angular.is_finite()
            || !result.acceleration.is_finite()
            || !travel.is_finite()
            || clearance <= leg.tolerance
        {
            return Err(unresolved());
        }
        Ok(Sample {
            edge,
            sides,
            clearance,
            min_speed: speed.into_iter().fold(f64::INFINITY, f64::min),
            slope: Path {
                travel: p.velocity,
                velocity: yaw * result.acceleration,
                turn: p.rate,
                rate: result.angular,
                impulse,
                hinge: yaw * result.hinge,
                loss: pair.mu * travel,
                distance: travel / ground.z,
            },
        })
    }
}

#[test]
fn tilted_foot_inertia_changes_the_pressure_moment_but_cannot_drive_a_free_pin() {
    // A hinge at the shank COM, with the foot spinning about an axis
    // that is not principal. Only the sole must cancel this pitch torque.
    let q = Matrix::from_quat(Rotation::from_rotation_y(0.4));
    let foot = q * Matrix::from_diagonal(Vector::new(0.03, 0.02, 0.01)) * q.transpose();
    let omega = 3. * Vector::Z;
    let gyro = omega.cross(foot * omega);
    let balance = Balance {
        r: Vector::ZERO,
        d: 0.2 * Vector::Z,
        bias: Vector::ZERO,
        leg_spin: Vector::ZERO,
        foot_spin: gyro,
        leg: Matrix::IDENTITY,
        foot,
        fraction: 0.75,
        reduced: 1.5,
        mass: 8.,
        weight: 78.48,
    };
    let res = balance
        .response(78.48 * Vector::Z, Vector::ZERO, 1.)
        .unwrap();
    assert_eq!(res.angular, Vector::ZERO);
    assert!(gyro.y.abs() > 0.01);
    assert_eq!(res.residual.z, gyro.y);
}
