// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Lagrange equations in horizontal COM coordinates, pitch and yaw.
//! Recover the three missing reactions from vertical momentum and the two
//! transverse components of angular momentum about the moving COM.
use super::*;
use glam::{DMat4, DVec2, DVec4};
const L: f64 = ML / M;
const MR: f64 = MF * L;
const IX: f64 = ML * (LEG[1] * LEG[1] + LZ * LZ) / 3.;
const IY: f64 = ML * (LX * LX + LZ * LZ) / 3.;
const IZ: f64 = ML * (LX * LX + LEG[1] * LEG[1]) / 3.;
const IFZ: f64 = MF * (HX * HX + W * W) / 3.;

#[derive(Clone, Copy, Default)]
pub(super) struct State {
    pub q: DVec4,
    pub v: DVec4,
    pub ground: [DVec3; 4],
    pub angular: DVec3,
    pub loss: f64,
    pub slip: f64,
}
impl State {
    pub fn initial(c: Case) -> Self {
        let v = c.rotation() * c.local;
        Self {
            q: DVec4::new(0., 0., 0., c.yaw),
            v: DVec4::new(v.x, v.y, 0., 0.),
            ..Self::default()
        }
    }
    pub fn yaw(self) -> DQuat {
        DQuat::from_rotation_z(self.q.w)
    }
    pub fn pitch(self) -> DQuat {
        self.yaw() * DQuat::from_rotation_y(self.q.z)
    }
    pub fn bodies(self, c: Case) -> [(DVec3, DVec3, DQuat, DVec3); 2] {
        let (s, t) = self.q.z.sin_cos();
        let (a, b) = (c.foot_arm(), c.leg_arm());
        let z = DVec3::Z;
        let yaw = self.yaw();
        let r = yaw * DVec3::new(b * s, 0., a + b * t);
        let u = yaw * DVec3::new(b * t * self.v.z, b * s * self.v.w, -b * s * self.v.z);
        let foot = DVec3::new(self.q.x, self.q.y, HZ) - L * r.with_z(0.);
        let v = DVec3::new(self.v.x, self.v.y, 0.) - L * u.with_z(0.);
        let w = self.v.w * z;
        [
            (foot, v, yaw, w),
            (
                foot + r,
                v + u,
                self.pitch(),
                w + self.v.z * (yaw * DVec3::Y),
            ),
        ]
    }
    fn add(self, d: Self, h: f64) -> Self {
        Self {
            q: self.q + h * d.q,
            v: self.v + h * d.v,
            ground: std::array::from_fn(|i| self.ground[i] + h * d.ground[i]),
            angular: self.angular + h * d.angular,
            loss: self.loss + h * d.loss,
            slip: self.slip + h * d.slip,
        }
    }
    pub fn rates(self, c: Case) -> Self {
        let (s, t) = self.q.z.sin_cos();
        let (a, b) = (c.foot_arm(), c.leg_arm());
        let (p, w) = (self.v.z, self.v.w);
        let (d, k) = (b * s, b * t);
        let z = HZ + L * (a + k);
        // T = 1/2 (M |Vxy|² + P pitch_rate² + Y yaw_rate²).
        let polar = IY + MR * k * k + ML * d * d;
        let yaw = IFZ + IX * s * s + IZ * t * t + MR * d * d;
        let dp = 2. * (ML - MR) * d * k;
        let dy = 2. * ((IX - IZ) * s * t + MR * d * k);
        // In the yawed basis H = (E yaw_rate, F pitch_rate, Y yaw_rate).
        let e = (IZ - IX) * s * t - MR * (a + k) * d;
        let f = IY + MR * b * (a * t + b);
        let de = (IZ - IX) * (t * t - s * s) - MR * ((a + k) * k - d * d);
        let df = -MR * a * d;
        let rot = self.yaw();
        let (origin, velocity, _, _) = self.bodies(c)[0];
        let foot = rot.conjugate() * velocity;
        let arms = SOLE.map(|r| DVec2::new(r[0], r[1]));
        let velocities = arms.map(|r| foot.truncate() + w * r.perp());
        let friction = velocities.map(|v| -c.mu * v.normalize());
        // The two angular accelerations are affine in the contact forces.
        let ap = (ML * G * d + 0.5 * (dy * w * w - dp * p * p)) / polar;
        let aw = -dy * p * w / yaw;
        let rhs = DVec3::new(
            M * G - ML * (k * p * p + d * ap),
            e * aw + (de - f) * p * w,
            f * ap + df * p * p + e * w * w,
        );
        let pitch = friction.map(|u| -L * k * u.x / polar);
        let spin: [f64; 4] =
            std::array::from_fn(|i| (arms[i] - L * d * DVec2::X).perp_dot(friction[i]) / yaw);
        let columns: [DVec3; 4] = std::array::from_fn(|i| {
            let r = arms[i];
            DVec3::new(
                1. + ML * d * pitch[i],
                r.y + z * friction[i].y - e * spin[i],
                L * d - r.x - z * friction[i].x - f * pitch[i],
            )
        });
        // The unconstrained minimum is orthogonal to the self-equilibrated
        // diagonal transfer. If negative, remove the lightest vertex.
        let solve = |row: DVec4| {
            let [a, b, c, d] = std::array::from_fn(|i| columns[i].extend(row[i]));
            DMat4::from_cols(a, b, c, d).inverse() * rhs.extend(0.)
        };
        let mut n = solve(DVec4::new(1., -1., -1., 1.));
        if n.min_element() < 0. {
            let i = (0..4).min_by(|&i, &j| n[i].total_cmp(&n[j])).unwrap();
            n = solve(DVec4::AXES[i]);
        }
        let mut v = DVec4::new(0., 0., ap, aw);
        let mut power = 0.;
        let ground = std::array::from_fn(|i| {
            let u = rot * friction[i].extend(0.);
            v += n[i] * DVec4::new(u.x / M, u.y / M, pitch[i], spin[i]);
            power += n[i] * velocities[i].length();
            n[i] * u.with_z(1.)
        });
        let mut angular = M * G * DVec3::new(-self.q.y, self.q.x, 0.);
        for (r, j) in SOLE.into_iter().zip(ground) {
            angular += (origin + rot * DVec3::from(r)).cross(j);
        }
        Self {
            q: self.v,
            v,
            ground,
            angular,
            loss: c.mu * power,
            slip: power / n.element_sum(),
        }
    }
    pub fn rk(self, c: Case, h: f64) -> Self {
        let a = self.rates(c);
        let b = self.add(a, h / 2.).rates(c);
        let d = self.add(b, h / 2.).rates(c);
        let e = self.add(d, h).rates(c);
        self.add(a, h / 6.)
            .add(b, h / 3.)
            .add(d, h / 3.)
            .add(e, h / 6.)
    }
    pub fn end_forces(self, c: Case) -> Result<[DVec3; 4]> {
        Ok(self.rates(c).ground)
    }
    pub fn margin(self, c: Case) -> f64 {
        let [a, b, c, d] = self.rates(c).ground.map(|f| f.z);
        (a + b).min(c + d).min(a + c).min(b + d)
    }
}

pub(super) struct Interval {
    pub initial_shank_velocity: DVec3,
    pub end: State,
    pub duration: f64,
    pub edge: bool,
}
impl State {
    pub fn advance(self, c: Case, substep: f64) -> Result<Interval> {
        let mut x = Self {
            q: self.q,
            v: self.v,
            ..Default::default()
        };
        let dt = c.step() as f64 * 1e-9;
        let mut t = 0.;
        if x.margin(c) <= 0. {
            return Err("reference starts outside flat sliding support".into());
        }
        while dt - t > 1e-16 {
            let mut h = substep.min(dt - t);
            let mut y = x.rk(c, h);
            // Resolve slope changes in the corner forces locally.
            let active = |s: State| s.rates(c).ground.map(|f| f.z > 1e-10);
            let initial = active(x);
            while h > 1e-8 && active(y) != initial {
                h *= 0.5;
                y = x.rk(c, h);
            }
            let margin = y.margin(c);
            if !margin.is_finite() {
                return Err("undefined slip or singular reference".into());
            }
            if margin <= 0. {
                let (mut lo, mut hi) = (0., h);
                for _ in 0..40 {
                    let mid = (lo + hi) * 0.5;
                    if x.rk(c, mid).margin(c) > 0. {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                return Ok(Interval {
                    initial_shank_velocity: self.bodies(c)[1].1,
                    end: x.rk(c, hi),
                    duration: t + hi,
                    edge: true,
                });
            }
            t += h;
            x = y;
        }
        Ok(Interval {
            initial_shank_velocity: self.bodies(c)[1].1,
            end: x,
            duration: dt,
            edge: false,
        })
    }
}
