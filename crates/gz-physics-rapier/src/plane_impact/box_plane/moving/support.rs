// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Sustained contact in the sagittal or lateral plane.
//! Integrate horizontal momentum separately and eliminate height
//! by the active floor constraint. No position or velocity stabilization.
use super::*;
#[path = "lateral.rs"]
mod lateral;
#[path = "returning.rs"]
mod returning;
#[path = "settle.rs"]
mod settle;
#[path = "traction.rs"]
mod traction;
use rapier3d_f64::na::Vector2;
pub(super) use returning::SupportedInterval;
use traction::{Mode, Tangent};
type Pair = Vector2<f64>;

// The arrival must converge in time as well as angle. In particular,
// a small pitch alone does not imply imminent contact at low speed.
const RETURN_TIME_TOL_S: f64 = 2e-13;
const SLIP_TOL_M_S: f64 = 1e-12;

/// Continuous reaction on the sole, excluding the impact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AnkleSupport {
    /// Total supported duration, excluding any intervening free flight.
    pub duration_s: f64,
    /// Integral of the total normal force over the supported part of the step.
    pub normal_impulse_ns: f64,
    /// Integrated loads, in local bottom-face order (--, +-, -+, ++).
    pub corner_impulses_ns: [f64; 4],
    /// Instantaneous end loads in the same order, including unloaded corners.
    pub corner_forces_n: [f64; 4],
    /// World center of the end loads on the plane. Zero if airborne at the end.
    pub center_of_pressure_m: [f64; 3],
    /// Signed work of the applied ankle torque over this interval.
    pub motor_work_j: f64,
    /// World friction impulse accumulated outside the instantaneous strike.
    pub tangential_impulse_ns: [f64; 3],
    /// World friction force at the end of the step.
    pub tangential_force_n: [f64; 3],
    /// World slip velocity of the loaded point at the end of the step.
    pub slip_velocity_m_s: [f64; 3],
    /// Static friction holds at the end. Always false for a frictionless pair.
    pub sticking: bool,
    /// Energy dissipated by sliding during sustained support, in joules.
    pub friction_loss_j: f64,
    /// Integrated absolute slip. Zero when friction is disabled.
    pub slip_distance_m: f64,
}

#[derive(Clone, Copy)]
struct Motion {
    tangent: Tangent,
    angle: Pair,
    rate: Pair,
    load: Pair, // Integrated opposing edge loads (derivative is force).
}

impl Motion {
    fn add(self, rhs: Self, dt: f64) -> Self {
        Self {
            tangent: self.tangent.add(rhs.tangent, dt),
            angle: self.angle + dt * rhs.angle,
            rate: self.rate + dt * rhs.rate,
            load: self.load + dt * rhs.load,
        }
    }
}

#[derive(Clone, Copy)]
struct Segment {
    end: Motion,
    edge: f64,
    // Time relative to the beginning of this segment, including its right boundary.
    hit: Option<f64>,
    released: bool,
}

#[derive(Clone, Copy)]
pub(super) struct Stance<'a> {
    roll: Option<lateral::Roll>,
    mode: Mode,
    pair: &'a Ankle,
    inertia: Pair,
    half: Vector,
    torque: f64,
}

impl Stance<'_> {
    // Account for horizontal COM work separately via the friction impulse.
    fn energy(&self, links: Links) -> f64 {
        let [leg, foot] = links;
        let horizontal = (foot.v - leg.v).with_z(0.);
        let mut energy = 0.5 * self.pair.reduced * horizontal.length_squared();
        for (i, state) in links.into_iter().enumerate() {
            let m = &self.pair.model[i];
            energy += 0.5 * self.inertia[i] * state.w.length_squared()
                + m.mass * (0.5 * state.v.z.powi(2) - m.acceleration.z * (state.x.z - m.floor));
        }
        energy
    }

    fn contact(&self, edge: f64, pitch: f64) -> Vector {
        Rotation::from_rotation_y(pitch) * Vector::new(edge * self.half.x, 0., -self.half.z)
    }

    // edge = 0 for a flat sole, -1 for the heel, +1 for the toe.
    fn rhs(&self, y: Motion, edge: f64) -> Result<Motion, PhysicsError> {
        Ok(self.evaluate(y, edge)?.0)
    }

    fn evaluate(&self, y: Motion, edge: f64) -> Result<(Motion, Mode), PhysicsError> {
        if let Some(roll) = self.roll {
            return self.lateral_rhs(y, edge, roll);
        }
        let [leg, foot] = &self.pair.model;
        let (ms, mf, reduced) = (leg.mass, foot.mass, self.pair.reduced);
        let g = -foot.acceleration.z;
        let s = Rotation::from_rotation_y(y.angle.x);
        let f = Rotation::from_rotation_y(y.angle.y);
        let b = s * self.pair.arms[0];
        let a = f * self.pair.arms[1];
        let r = self.contact(edge, y.angle.y);
        let c = a + r;
        let (ws2, wf2) = (y.rate.x.powi(2), y.rate.y.powi(2));
        // Bias accelerations of relative horizontal position, shank height
        // and foot height. Include gravity in the two vertical residuals.
        let dx = b.x * ws2 - a.x * wf2;
        let zs = g - b.z * ws2 + c.z * wf2;
        let zf = g + r.z * wf2;
        // M = I + reduced Jx'Jx + ms Js'Js + mf Jf'Jf
        // Jx = [-bz, az], Js = [-bx, cx], Jf = [0, rx].
        let m00 = self.inertia.x + reduced * b.z * b.z + ms * b.x * b.x;
        let p = -self.torque + reduced * b.z * dx + ms * b.x * zs;
        // A unit horizontal force acts through the sagittal contact Jacobian j.
        let fraction = self.pair.fraction;
        let j = Pair::new(-fraction * b.z, fraction * a.z + r.z);
        let (free, response) = if edge == 0. {
            (Pair::new(p / m00, 0.), Pair::new(j.x / m00, 0.))
        } else {
            let m01 = -reduced * b.z * a.z - ms * b.x * c.x;
            let m11 = self.inertia.y + reduced * a.z * a.z + ms * c.x * c.x + mf * r.x * r.x;
            let q = self.torque - reduced * a.z * dx - ms * c.x * zs - mf * r.x * zf;
            let schur = m11 - m01 * m01 / m00;
            if schur <= 64. * f64::EPSILON * m11 {
                return Err(unresolved());
            }
            let solve = |x, y| {
                let af = (y - m01 * x / m00) / schur;
                Pair::new((x - m01 * af) / m00, af)
            };
            (solve(p, q), solve(j.x, j.y))
        };
        let (tangent, mode) = if self.pair.mu > 0. {
            let vertical = Pair::new(-ms * b.x, ms * c.x + mf * r.x);
            let law = traction::Law {
                normal: ms * zs + mf * zf + vertical.dot(&free),
                coupling: vertical.dot(&response),
                acceleration: fraction * dx - r.x * wf2 + j.dot(&free),
                mobility: self.pair.mass.recip() + j.dot(&response),
            };
            law.solve(self, y.tangent)?
        } else {
            (Tangent::default(), Mode::Auto)
        };
        let force = tangent.impulse;
        let acc = free + response * force;
        // H is the hinge force on the foot. The flat-foot moment balance
        // determines where the normal force must act to prevent rotation.
        let hx = reduced * (dx - b.z * acc.x + a.z * acc.y) - fraction * force;
        let hz = -ms * (zs - b.x * acc.x + c.x * acc.y);
        let normal = mf * (zf + r.x * acc.y) - hz;
        let difference = if edge == 0. {
            (self.torque + a.x * hz - a.z * hx + r.z * force) / self.half.x
        } else {
            edge * normal
        };
        if !normal.is_finite()
            || !difference.is_finite()
            || y.angle.y.abs() >= std::f64::consts::FRAC_PI_2
        {
            return Err(unresolved());
        }
        // Reject a lower leg that would also contact the floor.
        let height = b.z - c.z;
        if leg
            .corners
            .iter()
            .any(|&p| height + (s * p).z <= leg.tolerance)
        {
            return Err(unresolved());
        }
        Ok((
            Motion {
                tangent,
                angle: y.rate,
                rate: acc,
                load: 0.5 * Pair::new(normal - difference, normal + difference),
            },
            mode,
        ))
    }

    fn rk4(&self, y: Motion, edge: f64, h: f64) -> Result<Motion, PhysicsError> {
        let a = self.rhs(y, edge)?;
        let b = self.rhs(y.add(a, h / 2.), edge)?;
        let c = self.rhs(y.add(b, h / 2.), edge)?;
        let d = self.rhs(y.add(c, h), edge)?;
        Ok(y.add(a, h / 6.)
            .add(b, h / 3.)
            .add(c, h / 3.)
            .add(d, h / 6.))
    }

    fn lift(&self, y: Motion) -> Result<f64, PhysicsError> {
        let load = self.rhs(y, 0.)?.load;
        let tol = 64. * f64::EPSILON * load.amax();
        Ok(if load.x < -tol && load.x <= load.y {
            1.
        } else if load.y < -tol {
            -1.
        } else {
            0.
        })
    }

    fn smooth(
        &self,
        mut y: Motion,
        mut edge: f64,
        h: f64,
        right: bool,
    ) -> Result<Segment, PhysicsError> {
        let mut left = h;
        if edge == 0. {
            let mid = self.rk4(y, 0., h * 0.5)?;
            edge = self.lift(mid)?;
            let (mut lo, mut hi) = if edge != 0. {
                (0., h * 0.5)
            } else {
                let flat = self.rk4(y, 0., h)?;
                edge = self.lift(flat)?;
                if edge == 0. {
                    return Ok(Segment {
                        end: flat,
                        edge: 0.,
                        hit: None,
                        released: false,
                    });
                }
                (h * 0.5, h)
            };
            // The required center of pressure crossed the boundary within
            // this interval. Integrate up to loss of load before releasing.
            for _ in 0..48 {
                let mid = (lo + hi) * 0.5;
                if self.lift(self.rk4(y, 0., mid)?)? == 0. {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            y = self.rk4(y, 0., lo)?;
            left -= lo;
        }
        let mut segment = self.edge_interval(y, edge, left, right)?;
        if let Some(t) = &mut segment.hit {
            *t += h - left;
        }
        Ok(segment)
    }

    fn integrate(&self, initial: Motion, edge: f64, dt: f64) -> Result<Segment, PhysicsError> {
        // A changed motor command can unload the last edge immediately.
        // The departing free trajectory still has to clear every corner.
        let n = self.rhs(initial, edge)?.load.sum();
        let weight = self.pair.mass * -self.pair.model[1].acceleration.z;
        let noise = 64. * f64::EPSILON * weight;
        if n < -noise || (n <= noise && dt == 0.) {
            return Ok(Segment {
                end: initial,
                edge,
                hit: Some(0.),
                released: true,
            });
        }
        // A return on the public right boundary still needs a new end
        // reaction, but there is no time left for another motion or hit.
        if dt == 0. {
            return Ok(Segment {
                end: initial,
                edge,
                hit: None,
                released: false,
            });
        }
        if self.roll.is_some() && edge == 0. && initial.tangent.slip != 0. {
            return self.flat_slide(initial, dt);
        }
        // At equilibrium both angular derivatives vanish. The loads are
        // constant even with uniform horizontal translation.
        if initial.rate == Pair::zeros() && initial.tangent.slip == 0. {
            let derivative = self.rhs(initial, edge)?;
            if derivative.rate == Pair::zeros() && n > 0. {
                return Ok(Segment {
                    end: initial.add(derivative, dt),
                    edge,
                    hit: None,
                    released: false,
                });
            }
        }
        let mut previous: Option<Segment> = None;
        // If a return lies in the first cell on both grids, both trials
        // integrate the same single RK step up to that root. Resolve the
        // traversed interval itself before accepting apparent convergence.
        let mut horizon = dt;
        'refine: for level in 0..=16 {
            let n = 1 << level;
            let h = horizon / f64::from(n);
            let mut run = Segment {
                end: initial,
                edge,
                hit: None,
                released: false,
            };
            for i in 0..n {
                // A coarse trial can continue the old constraint beyond
                // a valid return and lose compression in that extension.
                // Shorten the trial before concluding the physical path fails.
                let Ok(next) = self.advance(run.end, run.edge, h, i + 1 == n && horizon == dt)
                else {
                    previous = None;
                    continue 'refine;
                };
                run = next;
                if let Some(t) = &mut run.hit {
                    *t = (f64::from(i) * h + *t).min(dt);
                    break;
                }
            }
            if let Some(t) = run.hit
                && t > 0.
                && t <= h
            {
                horizon = (1.5 * t).min(dt);
            } else if run.hit.is_none() && horizon < dt {
                horizon = dt;
                previous = None;
                continue;
            }
            let y = run.end;
            if let Some(old) = previous
                && run.hit.is_none_or(|t| t == 0. || t > h)
                && run.edge == old.edge
                && run.released == old.released
                && match (old.hit, run.hit) {
                    (None, None) => true,
                    (Some(a), Some(b)) => (a - b).abs() <= RETURN_TIME_TOL_S,
                    _ => false,
                }
                && old.end.tangent.converged(y.tangent)
                && (old.end.angle - y.angle).amax() <= ROTATION_TOL
                && (old.end.rate - y.rate).amax() <= ROTATION_TOL * (1. + y.rate.amax())
                && (old.end.load - y.load).amax()
                    // Near release the reaction is the difference of two
                    // nearly equal forces. Bound cancellation on the scale
                    // of the weight impulse over this interval.
                    <= (ROTATION_TOL * y.load.amax()).max(noise * run.hit.unwrap_or(dt))
            {
                return Ok(run);
            }
            previous = Some(run);
        }
        Err(unresolved())
    }
}

impl Ankle {
    pub(super) fn supporting(&self, [_, foot]: Links) -> bool {
        let m = &self.model[1];
        m.restitution == 0.
            && m.acceleration.z < 0.
            && m.corners[..4].iter().any(|&r| {
                m.gap(foot, r) <= m.tolerance
                    && (foot.v + foot.w.cross(foot.q * r)).z.abs() <= 1e-12
            })
    }

    pub(super) fn stance(&self, start: Links, effort: f64) -> Result<Stance<'_>, PhysicsError> {
        let [leg, foot] = start;
        let m = &self.model[1];
        let half = m.corners[7];
        let axis = foot.q * Vector::Y;
        let hinge = leg.q * self.axis;
        let sign = hinge.dot(axis).signum();
        let inertia = self
            .model
            .each_ref()
            .map(|b| tensor(b, Rotation::IDENTITY).y_axis);
        if m.restitution != 0.
            || m.acceleration.z >= 0.
            || axis.z.abs() > 1e-12
            || (hinge - sign * axis).length() > 1e-12
            || (leg.q * Vector::Y - axis).length() > 1e-12
            || self.arms.iter().any(|a| a.y.abs() > 1e-12)
            || start.iter().any(|s| s.w.cross(axis).length() > 1e-12)
            || inertia
                .iter()
                .any(|i| i.cross(Vector::Y).length() > 1e-12 * i.y)
            || (self.mu > 0. && foot.v.dot(axis).abs() > SLIP_TOL_M_S)
            || m.acceleration.with_z(0.) != Vector::ZERO
        {
            return Err(unsupported());
        }
        Ok(Stance {
            roll: None,
            mode: Mode::Auto,
            pair: self,
            inertia: Pair::new(inertia[0].y, inertia[1].y),
            half,
            torque: sign * effort,
        })
    }

    pub(super) fn supported_interval(
        &self,
        start: Links,
        dt: f64,
        effort: f64,
        incoming: Option<Links>,
    ) -> Result<SupportedInterval, PhysicsError> {
        let stance = match self
            .stance(start, effort)
            .or_else(|_| self.lateral_stance(start, effort))
        {
            Ok(stance) => stance,
            // With the shank COM at the hinge its reaction has zero
            // moment. Flat translation then needs no locking torque.
            Err(_) if effort == 0. && self.arms[0].length() <= 1e-12 => {
                let (end, slide) = self.translate_sole(start, dt)?;
                return Ok(SupportedInterval {
                    end,
                    sweep: 0.,
                    report: slide.support,
                    returned: false,
                    released: false,
                });
            }
            Err(error) => return Err(error),
        };
        let lateral = stance.roll.is_some();
        let [leg, foot] = start;
        let m = &self.model[1];
        let half = stance.half;
        let axis = if lateral {
            -(foot.q * Vector::X)
        } else {
            foot.q * Vector::Y
        };
        let sign = (leg.q * self.axis).dot(axis).signum();
        let along = axis.cross(Vector::Z);
        let pitch = |s: State| (s.q * Vector::Z).dot(along).atan2((s.q * Vector::Z).z);
        let mut initial = Motion {
            tangent: Tangent::default(),
            angle: Pair::new(pitch(leg), pitch(foot)),
            rate: Pair::new(leg.w.dot(axis), foot.w.dot(axis)),
            load: Pair::zeros(),
        };
        // At an exact left-boundary return, using the rate sign alone
        // would select the arriving edge instead of the stationary one.
        let at_boundary =
            initial.angle.y.abs() <= ROTATION_TOL.min(RETURN_TIME_TOL_S * initial.rate.y.abs());
        if at_boundary
            && foot.v.z < 0.
            && initial.rate.y.abs() > 1e-12
            && (foot.v.z + half.x * initial.rate.y.abs()).abs() <= 1e-12
        {
            return Ok(SupportedInterval {
                end: start,
                sweep: 0.,
                report: AnkleSupport::default(),
                returned: true,
                released: false,
            });
        }
        // Horizontal velocity is identical along a transverse contact edge.
        if self.mu > 0. {
            let r = stance.contact(initial.angle.y.signum(), initial.angle.y);
            let slip = foot.v.dot(along) + r.z * initial.rate.y;
            if slip.abs() > SLIP_TOL_M_S {
                initial.tangent.slip = slip;
            }
        }
        let edge = if initial.angle.y.abs() > ROTATION_TOL
            || (!at_boundary && initial.rate.y.abs() > 1e-12)
        {
            initial.angle.y.signum()
        } else if initial.rate.y.abs() > 1e-12 {
            initial.rate.y.signum()
        } else {
            initial.angle.y = 0.;
            initial.rate.y = 0.;
            if !lateral
                && self.mu == 0.
                && let Some([s, f]) = incoming
            {
                // No normal impulse does work under a virtual shank pitch
                // with the foot flat. Preserve that generalized momentum
                // directly. Subtracting nearly cancelling corner torques
                // would seed an unstable upright pendulum with false spin.
                let b = Rotation::from_rotation_y(initial.angle.x) * self.arms[0];
                let ms = self.model[0].mass;
                let i = stance.inertia.x;
                let p = i * s.w.dot(axis)
                    - self.reduced * b.z * (f.v - s.v).dot(along)
                    - ms * b.x * s.v.z;
                initial.rate.x = p / (i + self.reduced * b.z * b.z + ms * b.x * b.x);
            }
            stance.lift(initial)?
        };
        if lateral {
            initial.angle.x = initial.angle.y;
            initial.rate.x = initial.rate.y;
        }
        let r0 = stance.contact(edge, initial.angle.y);
        if (foot.x.z + r0.z - m.floor).abs() > m.tolerance
            || (foot.v.z - r0.x * initial.rate.y).abs() > 1e-12
        {
            return Err(unresolved());
        }
        let Segment {
            end: mut y,
            edge,
            hit,
            released,
        } = stance.integrate(initial, edge, dt)?;
        if lateral {
            // The powered flight solver uses pitch coordinates only.
            if released {
                return Err(unsupported());
            }
            y.angle.x = y.angle.y;
        }
        let dt = hit.unwrap_or(dt);
        let turn = y.angle - initial.angle;
        let sweep = sign * (turn.y - turn.x);
        let compressive = |v: Pair| {
            if !v.sum().is_finite() || v.min() < -128. * f64::EPSILON * v.amax() {
                return Err(unresolved());
            }
            Ok(v.map(|n| n.max(0.)))
        };
        let (derivative, mode) = stance.evaluate(y, edge)?;
        let loads = if released {
            Pair::zeros()
        } else {
            compressive(derivative.load)?
        };
        let impulses = compressive(y.load)?;
        let split = |v: Pair| {
            if lateral {
                [v.x / 2., v.x / 2., v.y / 2., v.y / 2.]
            } else {
                [v.x / 2., v.y / 2., v.x / 2., v.y / 2.]
            }
        };
        let x = if released {
            0.
        } else {
            half.x * (loads.y - loads.x) / loads.sum()
        };
        let r = stance.contact(edge, y.angle.y);
        // Reconstruct both bodies from the constrained coordinates and the
        // horizontal momentum including the smooth ground impulse.
        let mut end = start;
        for i in 0..2 {
            end[i].q = (Rotation::from_scaled_axis(axis * turn[i]) * start[i].q).normalize();
            end[i].w = axis * y.rate[i];
        }
        let [b, a] = std::array::from_fn(|i| end[i].q * self.arms[i]);
        let d = a - b;
        let dv = end[1].w.cross(a) - end[0].w.cross(b);
        let [s, f] = if self.mu == 0. {
            incoming.unwrap_or(start)
        } else {
            start
        };
        let v = f.v + self.fraction * (s.v - f.v);
        let t = y.tangent;
        end[1].v =
            (v + self.fraction * dv + along * (t.impulse / self.mass)).with_z(r.x * y.rate.y);
        end[1].x =
            (foot.x + dt * v + self.fraction * (d - (foot.x - leg.x)) + along * t.displacement)
                .with_z(m.floor - r.z);
        end[0].v = end[1].v - dv;
        end[0].x = end[1].x - d;
        let center = end[1].x + along * if edge == 0. { x } else { r.x };
        let mut report = AnkleSupport {
            duration_s: dt,
            normal_impulse_ns: impulses.sum(),
            corner_impulses_ns: split(impulses),
            corner_forces_n: split(loads),
            center_of_pressure_m: center.with_z(m.floor).into(),
            motor_work_j: effort * sweep,
            tangential_impulse_ns: (along * t.impulse).into(),
            tangential_force_n: (along * derivative.tangent.impulse).into(),
            slip_velocity_m_s: (end[1].v + along * (r.z * y.rate.y)).with_z(0.).into(),
            sticking: mode == Mode::Grip,
            friction_loss_j: t.loss.max(0.),
            slip_distance_m: t.distance.max(0.),
        };
        if released {
            report.center_of_pressure_m = [0.; 3];
            report.slip_velocity_m_s = [0.; 3];
            report.tangential_force_n = [0.; 3];
            report.sticking = false;
        }
        let before = stance.energy(start);
        let after = stance.energy(end);
        let horizontal_work = t.impulse * (v.dot(along) + 0.5 * t.impulse / self.mass);
        let err = after - before - report.motor_work_j + horizontal_work + t.loss;
        if !err.is_finite()
            || t.loss < -ROTATION_TOL
            || t.distance < -ROTATION_TOL
            || err.abs()
                > 1e-10 * (before.abs() + after.abs() + report.motor_work_j.abs() + t.loss.abs())
            || !center.is_finite()
            || sweep.abs() >= std::f64::consts::PI
            || end
                .iter()
                .any(|s| !s.x.is_finite() || !s.v.is_finite() || !s.w.is_finite())
        {
            return Err(unresolved());
        }
        Ok(SupportedInterval {
            end,
            sweep,
            report,
            returned: hit.is_some() && !released,
            released,
        })
    }
}
