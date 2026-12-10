// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sliding about a lateral edge. Generalized velocities are the edge
//! midpoint velocity in XY, relative pitch rate, yaw rate and roll rate.
//! Two extra virtual velocities (vertical and transverse rotation) expose
//! the two constraint forces without differentiating a contact constraint.
use super::*;
use glam::DVec4;
type Twist = [DVec3; 4];
fn dot(a: Twist, b: Twist) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x.dot(y)).sum()
}
pub(super) fn inertia(m: f64, h: [f64; 3], q: DQuat, w: DVec3) -> DVec3 {
    let size = DVec3::from(h);
    let i = m / 3. * (DVec3::splat(size.length_squared()) - size * size);
    q * (i * (q.conjugate() * w))
}
#[derive(Default, Clone, Copy)]
pub(super) struct Edge {
    // XY is the projected assembly COM while flat and the midpoint of
    // the loaded edge once tipping. Pitch and yaw use the same coordinates.
    pub q: DVec4,
    pub v: DVec4,
    pub roll: f64,
    pub rate: f64,
    pub side: f64,
    pub grip: Option<usize>,
    pub anchored: bool,
    pub ground: [DVec3; 4],
    pub angular: DVec3,
    pub loss: f64,
    pub slip: f64,
}
impl Edge {
    pub fn from_flat(c: Case, x: flat::State) -> Self {
        let f = x.rates(c).ground;
        let side = if f[0].z + f[1].z < f[2].z + f[3].z {
            1.
        } else {
            -1.
        };
        let (p, v, q, w) = x.bodies(c)[0];
        let r = q * DVec3::new(0., side * W, -HZ);
        let a = p + r;
        let u = v + w.cross(r);
        Self {
            q: DVec4::new(a.x, a.y, x.q.z, x.q.w),
            v: DVec4::new(u.x, u.y, x.v.z, x.v.w),
            side,
            ground: x.ground,
            angular: x.angular,
            loss: x.loss,
            slip: x.slip,
            ..Default::default()
        }
    }
    fn point(self) -> DVec3 {
        DVec3::new(self.q.x, self.q.y, 0.)
    }
    fn speed(self) -> DVec3 {
        DVec3::new(self.v.x, self.v.y, 0.)
    }
    fn x(self) -> DVec3 {
        DQuat::from_rotation_z(self.q.w) * DVec3::X
    }
    pub fn corners(self) -> [usize; 2] {
        if self.side > 0. { [2, 3] } else { [0, 1] }
    }
    pub fn slowest(self) -> (usize, DVec3) {
        let u = self.v.w * HX * DVec3::Z.cross(self.x());
        let a = self.speed() - u;
        let b = self.speed() + u;
        let [i, j] = self.corners();
        if a.length_squared() <= b.length_squared() {
            (i, a)
        } else {
            (j, b)
        }
    }
    pub fn bodies(self, c: Case) -> [(DVec3, DVec3, DQuat, DVec3); 2] {
        if self.side == 0. {
            return self.flat().bodies(c);
        }
        let q = DQuat::from_rotation_z(self.q.w) * DQuat::from_rotation_x(self.roll);
        let leg = q * DQuat::from_rotation_y(self.q.z);
        let w = DVec3::Z * self.v.w + self.x() * self.rate;
        let spin = w + self.v.z * (q * DVec3::Y);
        let r = q * DVec3::new(0., -self.side * W, HZ);
        let pin = r + c.foot_arm() * (q * DVec3::Z);
        let link = c.leg_arm() * (leg * DVec3::Z);
        [
            (self.point() + r, self.speed() + w.cross(r), q, w),
            (
                self.point() + pin + link,
                self.speed() + w.cross(pin) + spin.cross(link),
                leg,
                spin,
            ),
        ]
    }
    pub fn rates(self, c: Case) -> Result<Self> {
        let [(p, _, q, w), (l, _, leg, spin)] = self.bodies(c);
        let (x, y, z) = (self.x(), q * DVec3::Y, DVec3::Z);
        let r = p - self.point();
        let link = c.leg_arm() * (leg * z);
        let pin = l - self.point() - link;
        let alpha = self.v.w * self.rate * z.cross(x);
        let beta = alpha + self.v.z * w.cross(y);
        let bias = |a: DVec3, b: DVec3, d: DVec3| a.cross(d) + b.cross(b.cross(d));
        let foot_i = |v| inertia(MF, FOOT, q, v);
        let leg_i = |v| inertia(ML, LEG, leg, v);
        let residual = [
            MF * (G * z + bias(alpha, w, r)),
            foot_i(alpha) + w.cross(foot_i(w)),
            ML * (G * z + bias(alpha, w, pin) + bias(beta, spin, link)),
            leg_i(beta) + spin.cross(leg_i(spin)),
        ];
        let zero = DVec3::ZERO;
        let translation = |u| [u, zero, u, zero];
        let rotation = |a: DVec3| [a.cross(r), a, a.cross(pin + link), a];
        let axes = [
            translation(DVec3::X),
            translation(DVec3::Y),
            [zero, zero, y.cross(link), y],
            rotation(z),
            rotation(x),
            translation(z),
            rotation(z.cross(x)),
        ];
        let mass = axes.map(|[v, a, u, b]| [MF * v, foot_i(a), ML * u, leg_i(b)]);
        let endpoints = [-HX * x, HX * x];
        let mut slip = endpoints.map(|a| self.speed() + w.cross(a));
        let mut friction = [z; 2];
        let grip = self.grip.map(|i| i % 2);
        let minimum_speed = if CAPTURE { 1e-15 } else { 1e-8 };
        for j in 0..2 {
            if self.anchored || grip == Some(j) {
                slip[j] = zero;
            } else if !slip[j].is_finite() || slip[j].length() < minimum_speed {
                return Err("reference left kinetic sliding".into());
            } else {
                friction[j] -= c.mu * slip[j].normalize();
            }
        }
        let mut system = [[0.; 8]; 7];
        for (row, axis) in system.iter_mut().zip(axes) {
            for j in 0..5 {
                row[j] = dot(axis, mass[j]);
            }
            for j in 0..2 {
                let virtual_velocity = axis[0] + axis[1].cross(endpoints[j] - r);
                row[5 + j] = -virtual_velocity.dot(friction[j]);
            }
            row[7] = -dot(axis, residual);
        }
        let mut static_force = [zero; 2];
        let [ax, ay, ap, aw, ar, n0, n1] = if self.anchored {
            // The midpoint and yaw are now fixed. Two accelerations remain
            // (pitch, roll), leaving five independent components of force.
            let across = z.cross(x);
            for (row, axis) in system.iter_mut().zip(axes) {
                let [u, v] = endpoints.map(|d| axis[0] + axis[1].cross(d - r));
                *row = [
                    row[2],
                    row[4],
                    row[5],
                    row[6],
                    -u.dot(x),
                    -u.dot(across),
                    -v.dot(across),
                    row[7],
                ];
            }
            let [ap, ar, n0, n1, total, a, b] = linear::solve(system)?;
            let along = split(c.mu, [n0, n1], [a, b], total)?;
            static_force = [x * along[0] + across * a, x * along[1] + across * b];
            [0., 0., ap, 0., ar, n0, n1]
        } else if let Some(j) = grip {
            // Two extra unknowns for the stationary endpoint's tangential
            // reaction, with two equations for zero horizontal acceleration.
            let mut full = [[0.; 10]; 9];
            let d = endpoints[j];
            for (i, axis) in axes.into_iter().enumerate() {
                full[i][..7].copy_from_slice(&system[i][..7]);
                full[i][9] = system[i][7];
                let u = axis[0] + axis[1].cross(d - r);
                full[i][7] = -u.x;
                full[i][8] = -u.y;
            }
            // p = midpoint + Rz(yaw) * d_local, independent of roll.
            for k in 0..2 {
                full[7 + k][k] = 1.;
                full[7 + k][3] = z.cross(d)[k];
                full[7 + k][9] = self.v.w.powi(2) * d[k];
            }
            let [ax, ay, ap, aw, ar, n0, n1, fx, fy] = linear::solve(full)?;
            static_force[j] = DVec3::new(fx, fy, 0.);
            if static_force[j].length() > c.mu * [n0, n1][j] + 1e-10 {
                return Err("reference lost static grip".into());
            }
            [ax, ay, ap, aw, ar, n0, n1]
        } else {
            linear::solve(system)?
        };
        if [n0, n1].into_iter().any(|n| !n.is_finite() || n <= 0.) {
            return Err("reference lost an endpoint".into());
        }
        let mut ground = [zero; 4];
        let mut angular = G * z.cross(MF * p + ML * l);
        for (j, i) in self.corners().into_iter().enumerate() {
            ground[i] = [n0, n1][j] * friction[j];
            ground[i] += static_force[j];
            angular += (self.point() + endpoints[j]).cross(ground[i]);
        }
        let weighted = n0 * slip[0].length() + n1 * slip[1].length();
        Ok(Self {
            q: self.v,
            v: DVec4::new(ax, ay, ap, aw),
            roll: self.rate,
            rate: ar,
            ground,
            angular,
            loss: c.mu * weighted,
            slip: weighted / (n0 + n1),
            ..Default::default()
        })
    }
    fn add(self, d: Self, t: f64) -> Self {
        Self {
            q: self.q + t * d.q,
            v: self.v + t * d.v,
            roll: self.roll + t * d.roll,
            rate: self.rate + t * d.rate,
            ground: std::array::from_fn(|i| self.ground[i] + t * d.ground[i]),
            angular: self.angular + t * d.angular,
            loss: self.loss + t * d.loss,
            slip: self.slip + t * d.slip,
            ..self
        }
    }
    pub fn rk(self, c: Case, h: f64) -> Result<Self> {
        let rates = |x: Self| {
            if self.grip.is_some() && self.v.w * x.v.w <= 0. {
                return Err("reference reached double grip".into());
            }
            x.rates(c)
        };
        let a = self.rates(c)?;
        let b = rates(self.add(a, h / 2.))?;
        let d = rates(self.add(b, h / 2.))?;
        let e = rates(self.add(d, h))?;
        Ok(self
            .add(a, h / 6.)
            .add(b, h / 3.)
            .add(d, h / 3.)
            .add(e, h / 6.))
    }
}

// Only the sum along the edge affects the wrench. Among all admissible
// splits the minimum squared force is closest to the equal split.
pub(super) fn split(mu: f64, normal: [f64; 2], across: [f64; 2], total: f64) -> Result<[f64; 2]> {
    let mut capacity = [0.; 2];
    for j in 0..2 {
        let radius = normal[j] * mu;
        if across[j].abs() > radius + 1e-11 {
            return Err("transverse force exceeds cone".into());
        }
        capacity[j] = (radius * radius - across[j].powi(2)).max(0.).sqrt();
    }
    let [a, b] = capacity;
    let lo = (-a).max(total - b);
    let hi = a.min(total + b);
    if lo > hi + 1e-11 {
        return Err("insufficient combined grip".into());
    }
    let left = (0.5 * total).max(lo).min(hi);
    Ok([left, total - left])
}
