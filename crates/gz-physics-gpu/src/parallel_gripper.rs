// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A three-slider gripper with two finite parallel box pads and a free solid sphere.
use crate::arithmetic::{Condition, Scalar};
use crate::{GpuError, ResidentBatch, STEP, kernel};
use bytemuck::{Pod, Zeroable};

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct ParallelGripperLane {
    /// Common fingertip center height, left center X and right center X; SI units.
    pub position: [f64; 3],
    pub speed: [f64; 3],
    /// Mass of carriage alone and each independently sliding finger.
    pub mass: [f64; 3],
    pub half_size: [[f64; 2]; 2],
    pub ball: [f64; 2],
    pub velocity: [f64; 2],
    pub angle: f64,
    pub spin: f64,
    pub radius: f64,
    pub ball_mass: f64,
    pub gravity: f64,
    pub ground: f64,
    pub target: [f64; 3],
    pub stiffness: [f64; 3],
    pub damping: [f64; 3],
    pub force_limit: [f64; 3],
    /// Combined Coulomb coefficients of left pad, right pad and table against sphere.
    pub friction: [f64; 3],
    pub normal_impulse: [f64; 3],
    pub tangent_impulse: [f64; 3],
    /// Vertical components of left and right pad impulses on the sphere, N s.
    pub support_impulse: [f64; 2],
    pub lower: [f64; 3],
    pub upper: [f64; 3],
}
pub(crate) const WIDTH: usize = 52;
const _: () = assert!(size_of::<ParallelGripperLane>() == 8 * WIDTH);
/// Unilateral Kelvin–Voigt normal law for each pad, combined with native Coulomb friction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinitePad {
    /// Normal stiffness per pad in newtons per metre.
    pub stiffness_n_m: f64,
    /// Normal viscous damping per pad in newton seconds per metre.
    pub damping_ns_m: f64,
}
impl FinitePad {
    fn coefficients(self, h: f64) -> Result<[f64; 2], GpuError> {
        let s = self.damping_ns_m + 0.5 * h * self.stiffness_n_m;
        let values = [self.stiffness_n_m / s, (h * s).recip()];
        if self.stiffness_n_m > 0.
            && self.damping_ns_m >= 0.
            && values.iter().all(|v| v.is_normal())
        {
            Ok(values)
        } else {
            Err(GpuError::InvalidPadMaterial)
        }
    }
}
pub type ParallelGripperBatch = ResidentBatch<ParallelGripperLane>;
impl ParallelGripperLane {
    pub(crate) fn accepts_target(&self, target: [f64; 3]) -> bool {
        (0..3).all(|i| (self.lower[i]..=self.upper[i]).contains(&target[i]))
    }
    /// Preserve the bit pattern used for observation and replay, including signed zero.
    pub(crate) fn update_target(&mut self, target: [f64; 3]) -> bool {
        let changed = bytemuck::bytes_of(&self.target) != bytemuck::bytes_of(&target);
        self.target = target;
        changed
    }
    pub(super) fn mechanism_valid(self) -> bool {
        let finite = bytemuck::cast_ref::<_, [f64; WIDTH]>(&self)
            .iter()
            .all(|x| x.is_finite());
        finite
            && self
                .mass
                .iter()
                .chain(self.half_size.iter().flatten())
                .chain([&self.ball_mass])
                .all(|&x| x > 0. && x.recip().is_finite())
            && (self.mass.iter().sum::<f64>() * self.gravity).is_finite()
            && self.gravity >= 0.
            && self.friction.iter().all(|x| (0. ..=1.).contains(x))
            && (0..3).all(|i| {
                self.lower[i] < self.upper[i]
                    && (self.lower[i]..=self.upper[i]).contains(&self.position[i])
                    && (self.lower[i]..=self.upper[i]).contains(&self.target[i])
                    && self.stiffness[i] >= 0.
                    && self.damping[i] >= 0.
                    && self.force_limit[i] > 0.
            })
            && self.lower[0] - self.half_size[0][1].max(self.half_size[1][1]) > self.ground
            && self.upper[1] + self.half_size[0][0] < self.lower[2] - self.half_size[1][0]
            && self.normal_impulse == [0.; 3]
            && self.tangent_impulse == [0.; 3]
            && self.support_impulse == [0.; 2]
    }
    pub fn valid(self) -> bool {
        self.mechanism_valid()
            && self.radius > 0.
            && self.radius.recip().is_finite()
            && (2.5 / (self.ball_mass * self.radius * self.radius)).is_normal()
            && self.ball[1] - self.ground >= self.radius - 1e-14
            && (0..2).all(|i| {
                let gap = box_gap(
                    [
                        self.ball[0] - self.position[i + 1],
                        self.ball[1] - self.position[0],
                    ],
                    self.half_size[i],
                    self.radius,
                    0.,
                    1.,
                )
                .0;
                gap.is_finite() && gap >= -1e-14
            })
    }
}
impl ParallelGripperBatch {
    pub fn new(adapter: &str, lanes: Vec<ParallelGripperLane>) -> Result<Self, GpuError> {
        Self::with_centered_grip(adapter, lanes, false)
    }

    /// Center the position update on the solved contact velocity during sustained opposed-pad contact.
    pub fn with_centered_grip(
        adapter: &str,
        lanes: Vec<ParallelGripperLane>,
        centered: bool,
    ) -> Result<Self, GpuError> {
        Self::new_profile(
            adapter,
            lanes,
            ParallelGripperLane::valid,
            if centered {
                module::<true>
            } else {
                module::<false>
            },
            None,
        )
    }
    /// Both finite pads share material parameters. Table and slider stops stay rigid.
    pub fn with_finite_pads(
        adapter: &str,
        lanes: Vec<ParallelGripperLane>,
        pad: FinitePad,
    ) -> Result<Self, GpuError> {
        let h = STEP.as_secs_f64() / 4.;
        let [bias, gamma] = pad.coefficients(h)?;
        Self::new_profile(
            adapter,
            lanes,
            ParallelGripperLane::valid,
            || {
                kernel::build::<WIDTH, 20>(&[h, 0., 1., 0.5, bias, gamma], |v, c| {
                    advance_with_pads(v, c, false, true)
                })
            },
            None,
        )
    }

    pub fn set_targets(&mut self, index: usize, target: [f64; 3]) -> Result<(), GpuError> {
        let l = self
            .committed
            .get_mut(index)
            .ok_or(GpuError::InvalidArmTarget(index))?;
        if !l.accepts_target(target) {
            return Err(GpuError::InvalidArmTarget(index));
        }
        self.upload_needed |= l.update_target(target);
        Ok(())
    }
    /// Install displacements from each initial slider pose in physical row order.
    /// A malformed action leaves all previously accepted targets intact.
    pub fn set_displacements(&mut self, actions: &[[f64; 3]]) -> Result<(), GpuError> {
        if actions.len() != self.committed.len() {
            return Err(GpuError::GripperActionCount {
                expected: self.committed.len(),
                actual: actions.len(),
            });
        }
        let absolute = |lane: &ParallelGripperLane, delta: &[f64; 3]| {
            std::array::from_fn(|j| lane.position[j] + delta[j])
        };
        for (index, (lane, delta)) in self.initial.iter().zip(actions).enumerate() {
            if !lane.accepts_target(absolute(lane, delta)) {
                return Err(GpuError::InvalidArmTarget(index));
            }
        }
        for ((current, initial), delta) in self.committed.iter_mut().zip(&self.initial).zip(actions)
        {
            self.upload_needed |= current.update_target(absolute(initial, delta));
        }
        Ok(())
    }
}
fn module<const CENTERED: bool>() -> naga::Module {
    kernel::build::<WIDTH, 20>(
        &[STEP.as_secs_f64() / 4., 0., 1., 0.5, 1e-9, 1e-4],
        |v, c| advance(v, c, CENTERED),
    )
}
/// Signed distance and outward normal from a finite axis-aligned rectangle to the ball.
pub(crate) fn box_gap<T: Scalar>(p: [T; 2], half: [T; 2], radius: T, z: T, one: T) -> (T, [T; 2]) {
    let s = p.map(|x| x.at_least(z).select(one, z - one));
    let a = [s[0] * p[0] - half[0], s[1] * p[1] - half[1]];
    let d = a.map(|x| x.maximum(z));
    let len = (d[0] * d[0] + d[1] * d[1]).root();
    let outside = len.greater(z);
    let div = outside.select(len, one);
    let xface = a[0].at_least(a[1]);
    let n = [
        outside.select(d[0] * s[0] / div, xface.select(s[0], z)),
        outside.select(d[1] * s[1] / div, xface.select(z, s[1])),
    ];
    (len + a[0].maximum(a[1]).minimum(z) - radius, n)
}
pub(crate) type Row<T, const D: usize> = [T; D];
fn dot<T: Scalar, const D: usize>(a: Row<T, D>, b: Row<T, D>) -> T {
    (1..D).fold(a[0] * b[0], |sum, i| sum + a[i] * b[i])
}
pub(crate) struct Contacts<T, const D: usize, const C: usize> {
    rows: [[Row<T, D>; 2]; C],
    mob: [[Row<T, D>; 2]; C],
    gaps: [T; C],
    k: [[T; 3]; C],
    regularization: Option<[[T; 2]; C]>,
}
impl<T: Scalar, const D: usize, const C: usize> Contacts<T, D, C> {
    pub(crate) fn new(rows: [[Row<T, D>; 2]; C], inv: Row<T, D>, gaps: [T; C]) -> Self {
        let mob = rows.map(|pair| pair.map(|r| std::array::from_fn(|j| r[j] * inv[j])));
        let k = std::array::from_fn(|i| {
            [
                dot(rows[i][0], mob[i][0]),
                dot(rows[i][0], mob[i][1]),
                dot(rows[i][1], mob[i][1]),
            ]
        });
        Self {
            rows,
            mob,
            gaps,
            k,
            regularization: None,
        }
    }
    /// Block Coulomb contacts and unilateral slider limits share the same velocity iteration.
    pub(crate) fn project<const POSITION: bool>(
        &self,
        mut speed: Row<T, D>,
        mu: [T; C],
        z: T,
        one: T,
        mut stops: impl FnMut(&mut Row<T, D>),
    ) -> (Row<T, D>, [[T; 2]; C]) {
        let mut impulses = [[z; 2]; C];
        for _ in 0..8 {
            stops(&mut speed);
            for (i, imp) in impulses.iter_mut().enumerate() {
                let [pn, pt] = *imp;
                let [nn, nt, tt] = self.k[i];
                let vn = dot(self.rows[i][0], speed) - nn * pn - nt * pt
                    + if POSITION { self.gaps[i] } else { z };
                let new = if POSITION {
                    [(z - vn).maximum(z) / nn, z]
                } else {
                    let vt = dot(self.rows[i][1], speed) - nt * pn - tt * pt;
                    if let Some(reg) = &self.regularization {
                        let [bias, gamma] = reg[i];
                        crate::planar_tool::impact(
                            [vn + bias, vt],
                            [nn + gamma, nt, tt],
                            mu[i],
                            z,
                            one,
                        )
                    } else {
                        crate::planar_tool::impact([vn, vt], self.k[i], mu[i], z, one)
                    }
                };
                let [qn, qt] = new.map(|p| self.gaps[i].at_most(z).select(p, z));
                for (j, w) in speed.iter_mut().enumerate() {
                    *w = *w + self.mob[i][0][j] * (qn - pn) + self.mob[i][1][j] * (qt - pt);
                }
                *imp = [qn, qt];
            }
        }
        (speed, impulses)
    }
}
pub(crate) fn bounded<const POSITION: bool, T: Scalar>(free: T, [lo, hi]: [T; 2], z: T) -> T {
    lo.at_most(z).select(
        free.maximum(if POSITION { z - lo } else { z }),
        hi.at_most(z)
            .select(free.minimum(if POSITION { hi } else { z }), free),
    )
}
fn fixed_stops<const POSITION: bool, T: Scalar>(
    limits: [[T; 2]; 3],
    z: T,
) -> impl FnMut(&mut Row<T, 6>) {
    let mut applied = [z; 3];
    move |speed| {
        for i in 0..3 {
            let free = speed[i] - applied[i];
            speed[i] = bounded::<POSITION, T>(free, limits[i], z);
            applied[i] = speed[i] - free;
        }
    }
}
pub(crate) fn tick<T: Scalar>(v: [T; WIDTH], constants: &[T]) -> [(usize, T); 20] {
    advance(v, constants, false)
}

// At the beginning of the native substep, both inner flat faces must already touch
// the sphere with negligible normal relative speed. Summed public impulses cannot
// identify a contact that opened and reimpacted inside the previous millisecond.
fn settled_faces<T: Scalar>(v: &[T; WIDTH], z: T, gap_tol: T, speed_tol: T) -> T::Condition {
    let abs = |x: T| x.maximum(z - x);
    let height = abs(v[14] - v[0]);
    (v[13] - v[1] - v[9] - v[19])
        .at_most(gap_tol)
        .and((v[2] - v[13] - v[11] - v[19]).at_most(gap_tol))
        .and((v[13] - v[1]).at_least(v[9]))
        .and((v[2] - v[13]).at_least(v[11]))
        .and(height.at_most(v[10].minimum(v[12])))
        .and(abs(v[15] - v[4]).at_most(speed_tol))
        .and(abs(v[15] - v[5]).at_most(speed_tol))
}

fn advance<T: Scalar>(v: [T; WIDTH], constants: &[T], centered: bool) -> [(usize, T); 20] {
    advance_with_pads(v, constants, centered, false)
}

fn advance_with_pads<T: Scalar>(
    mut v: [T; WIDTH],
    constants: &[T],
    centered: bool,
    finite: bool,
) -> [(usize, T); 20] {
    let [dt, z, one, half, ..] = *constants else {
        unreachable!()
    };
    let total = v[6] + v[7] + v[8];
    let inv = [
        one / total,
        one / v[7],
        one / v[8],
        one / v[20],
        one / v[20],
        (one + one + half) / (v[20] * v[19] * v[19]),
    ];
    let mut normal = [z; 3];
    let mut tangent = [z; 3];
    let mut support = [z; 2];
    for _ in 0..4 {
        let settled = centered.then(|| settled_faces(&v, z, constants[4], constants[5]));
        for i in 0..3 {
            let weight = if i == 0 { total * v[21] } else { z };
            let force = (v[26 + i] * (v[23 + i] - v[i]) - v[29 + i] * v[3 + i] + weight)
                .maximum(z - v[32 + i])
                .minimum(v[32 + i])
                - weight;
            let dv = dt * inv[i] * force;
            v[i] = v[i] + dt * (v[3 + i] + half * dv);
            v[3 + i] = v[3 + i] + dv;
        }
        v[13] = v[13] + dt * v[15];
        v[14] = v[14] + dt * (v[16] - half * dt * v[21]);
        v[16] = v[16] - dt * v[21];
        v[17] = v[17] + dt * v[18];
        let pad = std::array::from_fn::<_, 2, _>(|i| {
            box_gap(
                [v[13] - v[i + 1], v[14] - v[0]],
                [v[9 + 2 * i], v[10 + 2 * i]],
                v[19],
                z,
                one,
            )
        });
        let normals = [pad[0].1, pad[1].1, [z, one]];
        let gaps = [pad[0].0, pad[1].0, v[14] - v[19] - v[22]];
        let rows = std::array::from_fn(|i| {
            let [x, h] = normals[i];
            let row = |x: T, h: T, rotation: T| {
                [
                    if i < 2 { z - h } else { z },
                    if i == 0 { z - x } else { z },
                    if i == 1 { z - x } else { z },
                    x,
                    h,
                    rotation,
                ]
            };
            [row(x, h, z), row(h, z - x, v[19])]
        });
        let mut contacts = Contacts::new(rows, inv, gaps);
        let free = [v[3], v[4], v[5], v[15], v[16], v[18]];
        if finite {
            // Backward normal force at the trapezoidal endpoint:
            // lambda = max(0, -h * (k * gap_end + c * vn_end)).
            // gap_end = gap_free + h/2 * (vn_end - vn_free) in the predicted contact frame.
            let reg = |i: usize| {
                [
                    constants[4] * (gaps[i] - half * dt * dot(rows[i][0], free)),
                    constants[5],
                ]
            };
            contacts.regularization = Some([reg(0), reg(1), [z, z]]);
        }
        let limits = std::array::from_fn(|i| [v[i] - v[46 + i], v[49 + i] - v[i]]);
        let mu = [v[35], v[36], v[37]];
        let (speeds, imp) =
            contacts.project::<false>(free, mu, z, one, fixed_stops::<false, T>(limits, z));
        if let Some(settled) = settled {
            // Free prediction already includes half of the motor and gravity velocity increments.
            // In sustained opposed face contact, include half of the balancing contact increment too.
            let hdt = half * dt;
            let carriage = v[0] + hdt * (speeds[0] - v[3]);
            let ball = v[14] + hdt * (speeds[4] - v[16]);
            let dz = ball - carriage;
            let face_height = v[10].minimum(v[12]);
            let eligible = settled
                .and(imp[0][0].minimum(imp[1][0]).greater(z))
                .and(imp[2][0].at_most(z))
                .and(normals[0][0].at_least(one))
                .and(normals[1][0].at_most(z - one))
                .and(dz.at_least(z - face_height))
                .and(dz.at_most(face_height))
                .and(ball.greater(v[19] + v[22]))
                .and(carriage.greater(v[46]))
                .and(carriage.less(v[49]));
            v[0] = eligible.select(carriage, v[0]);
            v[14] = eligible.select(ball, v[14]);
            v[17] = v[17] + eligible.select(hdt * (speeds[5] - v[18]), z);
        }
        [v[3], v[4], v[5], v[15], v[16], v[18]] = speeds;
        if finite {
            for (j, i) in [0, 1, 2, 13, 14, 17].into_iter().enumerate() {
                v[i] = v[i] + half * dt * (speeds[j] - free[j]);
            }
            for i in 0..3 {
                v[i] = v[i].maximum(v[46 + i]).minimum(v[49 + i]);
            }
            v[14] = v[14].maximum(v[19] + v[22]);
        } else {
            let (dx, _) =
                contacts.project::<true>([z; 6], mu, z, one, fixed_stops::<true, T>(limits, z));
            for (i, d) in [0, 1, 2, 13, 14].into_iter().zip(dx) {
                v[i] = v[i] + d;
            }
        }
        for i in 0..3 {
            normal[i] = normal[i] + imp[i][0];
            tangent[i] = tangent[i] + imp[i][1];
            if i < 2 {
                support[i] = support[i] + normals[i][1] * imp[i][0] - normals[i][0] * imp[i][1];
            }
        }
    }
    [
        (0, v[0]),
        (1, v[1]),
        (2, v[2]),
        (3, v[3]),
        (4, v[4]),
        (5, v[5]),
        (13, v[13]),
        (14, v[14]),
        (15, v[15]),
        (16, v[16]),
        (17, v[17]),
        (18, v[18]),
        (38, normal[0]),
        (39, normal[1]),
        (40, normal[2]),
        (41, tangent[0]),
        (42, tangent[1]),
        (43, tangent[2]),
        (44, support[0]),
        (45, support[1]),
    ]
}

#[cfg(test)]
#[path = "../tests/private/parallel_gripper.rs"]
mod tests;
