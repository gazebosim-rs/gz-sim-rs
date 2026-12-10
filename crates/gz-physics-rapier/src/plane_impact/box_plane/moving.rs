// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Floating shank and foot. Eliminate translation at the system center of
//! mass, leaving three shank angular velocities and one relative ankle rate.
use super::*;
mod airborne;
mod coulomb;
mod departure;
mod diagonal;
mod free_slide;
pub use free_slide::{
    AnchoredAnkleStep, FreeAnkleSlide, GrippingAnkleStep, ReturningAnkleStep, RockingAnkleSequence,
    TippingAnkleStep,
};
mod edge;
pub use diagonal::BrakedAnkleStep;
mod sequence;
mod support;
pub use edge::EdgeContact;
pub use sequence::{AnkleTail, MovingAnkleSequence};
pub use support::AnkleSupport;

type Links = [State; 2];

/// Impulse at the instant of contact and load over the complete public step.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct MovingAnkleStep {
    /// Jump on the child foot. For an edge or face the point and velocities are at
    /// the center of normal impulse, with the full moment about the foot COM.
    pub strike: HingedBoxStep,
    /// Time to loss of the last loaded edge in [0, dt). A release exactly
    /// at dt belongs to the next step if its command permits takeoff.
    pub liftoff_time_s: Option<f64>,
    /// Total time without ground support during this step.
    pub airborne_duration_s: f64,
    /// Motor work over both supported and airborne portions of the step.
    pub motor_work_j: f64,
    /// Sustained contact forces, separate from the instantaneous strike.
    /// Includes both supported intervals on a rocking return.
    pub support: Option<AnkleSupport>,
    /// Simultaneous contacts in increasing local box coordinate along the
    /// edge. Includes both endpoints even when one carries zero impulse.
    pub edge: Option<[EdgeContact; 2]>,
    /// Four simultaneous contacts in local vertex order (X bit first,
    /// then Y and Z). On the bottom face these are --, +-, -+, ++ in XY.
    /// The normal split minimizes squared corner impulses for the same
    /// resultant. A zero impulse alone does not imply faster separation.
    pub sole: Option<[EdgeContact; 4]>,
    /// World friction impulse on the foot (N·s), perpendicular to +Z.
    pub tangential_impulse_ns: [f64; 3],
    /// World tangential velocity at the reported point immediately before impact.
    pub incoming_tangent_m_s: [f64; 3],
    /// World tangential velocity at the reported point immediately after impact.
    pub outgoing_tangent_m_s: [f64; 3],
    /// Friction arrested slip at impact. This does not imply sustained support.
    /// False during flight, on pause and for a frictionless contact.
    pub sticking: bool,
    /// World force exerted on the foot by the shank, averaged over the
    /// whole interval including both smooth motion and any impact, in N.
    /// The shank receives the opposite force. A pause reports zero.
    pub mean_hinge_force_n: [f64; 3],
}

#[derive(Clone, Copy)]
enum Arrival {
    Flight(usize),
    Rocking,
}

struct Jump {
    r: Vector,
    ground: Vector,
    moment: Vector,
    effective_mass_kg: f64,
    dw: Vector,
    du: f64,
    sticking: bool,
    edge: Option<edge::Patch<2>>,
    sole: Option<edge::Patch<4>>,
}

struct Ankle {
    model: [BoxModel; 2],
    // Local vectors from the common ankle to each mass center.
    arms: [Vector; 2],
    axis: Vector,
    mass: f64,
    fraction: f64,
    reduced: f64,
    mu: f64,
}

fn tensor(m: &BoxModel, q: Rotation) -> Matrix {
    let basis = Matrix::from_quat(q * m.axes);
    basis * Matrix::from_diagonal(m.inverse.recip()) * basis.transpose()
}

// Block factorization of the 4x4 rotational mass matrix at a given pose.
// K is the locked inertia about the common COM, b couples absolute and
// relative rotation, and S is the free-base hinge inertia.
struct Metric {
    inverse: Matrix,
    coupling: Vector,
    schur: f64,
    axis: Vector,
    foot: Matrix,
    arm: Vector,
    separation: Vector,
}

impl Metric {
    fn solve(&self, angular: Vector, hinge: f64) -> (Vector, f64) {
        let locked = self.inverse * angular;
        let relative = (hinge - self.coupling.dot(locked)) / self.schur;
        (locked - self.inverse * (relative * self.coupling), relative)
    }

    fn motion(&self, w: Vector, rate: f64) -> (Vector, Vector) {
        let relative = rate * self.axis;
        (
            w + relative,
            w.cross(self.separation) + relative.cross(self.arm),
        )
    }
}

impl Ankle {
    fn new(
        model: [BoxModel; 2],
        start: Links,
        frames: [Pose; 2],
        mu: f64,
    ) -> Result<Self, PhysicsError> {
        let [leg, foot] = start;
        let arms = frames.map(|f| -f.translation);
        let axis = (frames[0].rotation * Vector::X).normalize();
        let a = leg.q * axis;
        let d = foot.q * arms[1] - leg.q * arms[0];
        let dv = foot.w.cross(foot.q * arms[1]) - leg.w.cross(leg.q * arms[0]);
        if (a - foot.q * (frames[1].rotation * Vector::X)).length() > 1e-11
            || (foot.w - leg.w).cross(a).length() > 1e-11 * (1. + foot.w.length() + leg.w.length())
            || (foot.x - leg.x - d).length() > 1e-11 * (1. + d.length())
            || (foot.v - leg.v - dv).length() > 1e-11 * (1. + dv.length())
        {
            return Err(PhysicsError::InvalidJoint);
        }
        if model[0]
            .corners
            .iter()
            .any(|&r| model[0].gap(leg, r) <= model[0].tolerance)
        {
            return Err(unresolved());
        }
        let mass = model[0].mass + model[1].mass;
        let fraction = model[0].mass / mass;
        let reduced = fraction * model[1].mass;
        Ok(Self {
            model,
            arms,
            axis,
            mass,
            fraction,
            reduced,
            mu,
        })
    }

    fn metric(&self, q: Rotation, foot_q: Rotation) -> Result<Metric, PhysicsError> {
        let axis = q * self.axis;
        let foot = tensor(&self.model[1], foot_q);
        let arm = foot_q * self.arms[1];
        let d = arm - q * self.arms[0];
        let lever = axis.cross(arm);
        let shift = Matrix::from_cols(d * d.x, d * d.y, d * d.z);
        let k = tensor(&self.model[0], q)
            + foot
            + (Matrix::IDENTITY * d.length_squared() - shift) * self.reduced;
        let coupling = foot * axis + self.reduced * d.cross(lever);
        let c = axis.dot(foot * axis) + self.reduced * lever.length_squared();
        let inverse = k.inverse();
        let schur = c - coupling.dot(inverse * coupling);
        if !schur.is_finite() || schur <= 64. * f64::EPSILON * c {
            return Err(unresolved());
        }
        Ok(Metric {
            inverse,
            coupling,
            schur,
            axis,
            foot,
            arm,
            separation: d,
        })
    }

    fn corner_jump(
        &self,
        m: &Metric,
        foot: State,
        r: Vector,
        mu: f64,
    ) -> Result<Jump, PhysicsError> {
        let before = foot.v + foot.w.cross(r);
        let e = self.model[1].restitution;
        let arm = self.fraction * m.separation + r;
        let lever = m.axis.cross(self.fraction * m.arm + r);
        let response = |j: Vector| m.solve(arm.cross(j), lever.dot(j));
        let (dw, du) = response(Vector::Z);
        let effective_mass_kg =
            (self.mass.recip() + arm.cross(Vector::Z).dot(dw) + lever.z * du).recip();
        let j0 = -(1. + e) * before.z * effective_mass_kg;
        if !j0.is_finite() || j0 <= 0. {
            return Err(unresolved());
        }
        // Retain the scalar normal solve and its rounding for zero friction.
        let (ground, sticking, dw, du) = if mu == 0. {
            (j0 * Vector::Z, false, j0 * dw, j0 * du)
        } else {
            let column = |j: Vector| {
                let (w, u) = response(j);
                j / self.mass + w.cross(arm) + u * lever
            };
            let w = Matrix::from_cols(column(Vector::X), column(Vector::Y), column(Vector::Z));
            let (j, stick) = coulomb::solve(w, before, e, mu)?;
            let (w, u) = response(j);
            (j, stick, w, u)
        };
        Ok(Jump {
            r,
            ground,
            moment: r.cross(ground),
            effective_mass_kg,
            dw,
            du,
            sticking,
            edge: None,
            sole: None,
        })
    }

    fn strike(
        &self,
        state: Links,
        time_s: f64,
        arrival: Arrival,
        mu: f64,
    ) -> Result<(Links, MovingAnkleStep), PhysicsError> {
        let [leg, foot] = state;
        let m = self.metric(leg.q, foot.q)?;
        let model = &self.model[1];
        let footprint = match arrival {
            Arrival::Flight(i) => model.footprint(foot, i)?,
            // The planar integrator has located a flat sole with one
            // stationary edge and one closing edge. Both enter the solve.
            Arrival::Rocking => {
                if model.corners[..4]
                    .iter()
                    .any(|&r| model.gap(foot, r).abs() > model.tolerance)
                {
                    return Err(unresolved());
                }
                edge::Footprint::Face(std::array::from_fn(|i| foot.q * model.corners[i]))
            }
        };
        let Jump {
            r,
            ground,
            moment,
            effective_mass_kg,
            dw,
            du,
            sticking,
            edge,
            sole,
        } = match footprint {
            edge::Footprint::Corner(r) => self.corner_jump(&m, foot, r, mu)?,
            edge::Footprint::Edge(r) => self.edge_jump(&m, foot, r, mu)?,
            edge::Footprint::Face(r) => self.sole_jump(&m, foot, r, mu, arrival)?,
        };
        let before = foot.v + foot.w.cross(r);
        let (foot_dw, dv) = m.motion(dw, du);
        let mut after = state;
        after[0].w += dw;
        after[1].w += foot_dw;
        after[0].v += ground / self.mass - (self.model[1].mass / self.mass) * dv;
        after[1].v += ground / self.mass + self.fraction * dv;
        // Use the shank's change of momentum directly, avoiding subtraction
        // of two large translational velocities in a moving world frame.
        let reaction = self.reduced * dv - self.fraction * ground;
        let couple = m.foot * foot_dw - moment + m.arm.cross(reaction);
        if !couple.is_finite()
            || !reaction.is_finite()
            || after.iter().any(|s| !s.v.is_finite() || !s.w.is_finite())
        {
            return Err(PhysicsError::InvalidValue);
        }
        let out = after[1].v + after[1].w.cross(r);
        let edge = edge
            .map(|s| s.report(after[1], model.floor, time_s))
            .transpose()?;
        let sole = sole
            .map(|s| s.report(after[1], model.floor, time_s))
            .transpose()?;
        if edge.is_none() && sole.is_none() && mu > 0. {
            coulomb::check(before, out, ground, model.restitution, sticking)?;
        }
        let rate = (foot.w - leg.w).dot(m.axis);
        let impact = BoxPlaneImpact {
            time_s,
            point_m: (foot.x + r).with_z(self.model[1].floor).to_array(),
            effective_mass_kg,
            normal_impulse_ns: ground.z,
            angular_impulse_nms: moment.to_array(),
            incoming_speed_m_s: before.z,
            outgoing_speed_m_s: out.z,
        };
        Ok((
            after,
            MovingAnkleStep {
                edge,
                sole,
                strike: HingedBoxStep {
                    impact: Some(impact),
                    hinge_impulse_ns: reaction.to_array(),
                    hinge_angular_impulse_nms: couple.to_array(),
                    incoming_rate_rad_s: rate,
                    outgoing_rate_rad_s: rate + du,
                },
                tangential_impulse_ns: ground.with_z(0.).to_array(),
                incoming_tangent_m_s: before.with_z(0.).to_array(),
                outgoing_tangent_m_s: out.with_z(0.).to_array(),
                sticking,
                ..MovingAnkleStep::default()
            },
        ))
    }
}

// Orientation, relative angle and its conjugate momentum. Total angular
// momentum about the ballistic COM is fixed between impacts.
#[derive(Clone, Copy)]
struct Phase {
    q: Rotation,
    angle: f64,
    p: f64,
}
impl Phase {
    fn add(self, rhs: Self, h: f64) -> Self {
        Self {
            q: self.q + rhs.q * h,
            angle: self.angle + h * rhs.angle,
            p: self.p + h * rhs.p,
        }
    }
}

pub(super) struct Swing<'a> {
    pair: &'a Ankle,
    start: Links,
    angular: Vector,
    initial: Phase,
    curvature: [f64; 2],
    speed: f64,
    effort: f64,
    departure: Option<departure::Opening>,
    departing: bool,
}

impl<'a> Swing<'a> {
    fn new(
        pair: &'a Ankle,
        start: Links,
        dt: f64,
        effort: f64,
        departing: bool,
    ) -> Result<Self, PhysicsError> {
        let [s, f] = start;
        let [ms, mf] = &pair.model;
        let ps = pair.reduced * (f.v - s.v);
        let ls = tensor(ms, s.q) * s.w;
        let lf = tensor(mf, f.q) * f.w;
        let angular = ls + lf + (f.x - s.x).cross(ps);
        let p = (s.q * pair.axis).dot(lf + (f.q * pair.arms[1]).cross(ps));
        let initial = Phase {
            q: s.q,
            angle: 0.,
            p,
        };
        // Twice the internal kinetic energy bounds each link's spin.
        let energy = s.w.dot(ls) + f.w.dot(lf) + (f.v - s.v).dot(ps);
        // With a motor, d sqrt(2K)/dt <= |tau| sqrt(inv_s + inv_f)
        // by Cauchy-Schwarz applied to the two angular velocities.
        let drive = effort.abs() * (ms.inverse.max_element() + mf.inverse.max_element()).sqrt();
        let energy = if effort == 0. {
            energy
        } else {
            (energy.sqrt() + dt * drive).powi(2)
        };
        let [ws, wf] = pair
            .model
            .each_ref()
            .map(|m| (energy * m.inverse.max_element()).sqrt());
        let speed = ws + wf;
        if !speed.is_finite() || speed * dt >= std::f64::consts::PI {
            return Err(PhysicsError::InvalidValue);
        }
        // In the mass metric, the constrained acceleration is a projection
        // of the free gyroscopic acceleration onto an affine space. Bound
        // its tangent and normal parts separately. Setting base and hinge
        // accelerations to zero gives a feasible normal-bias bound.
        let [rs, rf] = pair.arms.map(|v| v.length());
        let bias = ws * ws * rs + (wf * wf + ws * wf) * rf;
        let gyro = |m: &BoxModel, w: f64| {
            energy * w * w * m.inverse.max_element() / m.inverse.min_element()
        };
        let norm = (pair.reduced * bias * bias
            + (ws * wf).powi(2) / mf.inverse.min_element()
            + gyro(ms, ws)
            + gyro(mf, wf))
        .sqrt()
            + drive;
        let curvature = std::array::from_fn(|i| {
            let m = &pair.model[i];
            let radius = m.corners[0].length();
            m.acceleration.z.abs()
                + norm * (m.mass.recip() + radius * radius * m.inverse.max_element()).sqrt()
                + radius * [ws, wf][i].powi(2)
        });
        Ok(Self {
            pair,
            start,
            angular,
            initial,
            curvature,
            speed,
            effort,
            departing,
            departure: if departing || pair.stance(start, effort).is_ok() {
                Some(departure::Opening::new(pair, start, energy, effort)?)
            } else {
                None
            },
        })
    }

    fn pose(&self, phase: Phase) -> (Rotation, Rotation) {
        let q = phase.q.normalize();
        let relative = Rotation::from_scaled_axis(self.pair.axis * phase.angle);
        (
            q,
            (q * relative * self.start[0].q.inverse() * self.start[1].q).normalize(),
        )
    }

    fn rhs(&self, y: Phase) -> Result<Phase, PhysicsError> {
        let (q, f) = self.pose(y);
        let m = self.pair.metric(q, f)?;
        let (w, u) = m.solve(self.angular, y.p);
        let (wf, dv) = m.motion(w, u);
        let linear = self.pair.reduced * dv;
        // p = a · (I_f w_f + r_f × m_f v_f,rel). The unknown pivot
        // force cancels and the bearing couple has no component along a.
        let dp = w.cross(m.axis).dot(m.foot * wf + m.arm.cross(linear))
            + m.axis.dot(wf.cross(m.arm).cross(linear));
        let spin = Rotation::from_xyzw(w.x, w.y, w.z, 0.);
        Ok(Phase {
            q: (spin * q) * 0.5,
            angle: u,
            p: dp + self.effort,
        })
    }

    fn integrate(&self, t: f64) -> Result<Phase, PhysicsError> {
        if self.speed == 0. {
            return Ok(self.initial);
        }
        let mut previous: Option<Phase> = None;
        for level in 0..=12 {
            let n = 1 << level;
            let h = t / f64::from(n);
            if h * self.speed > 0.1 {
                continue;
            }
            let mut y = self.initial;
            for _ in 0..n {
                let a = self.rhs(y)?;
                let b = self.rhs(y.add(a, h / 2.))?;
                let c = self.rhs(y.add(b, h / 2.))?;
                let d = self.rhs(y.add(c, h))?;
                y = y
                    .add(a, h / 6.)
                    .add(b, h / 3.)
                    .add(c, h / 3.)
                    .add(d, h / 6.);
                y.q = y.q.normalize();
            }
            if let Some(old) = previous
                && (y.q - old.q).length() <= ROTATION_TOL
                && (y.angle - old.angle).abs() <= ROTATION_TOL
                && (y.p - old.p).abs()
                    <= ROTATION_TOL * (y.p.abs() + self.angular.length() + f64::MIN_POSITIVE)
            {
                return Ok(y);
            }
            previous = Some(y);
        }
        Err(unresolved())
    }

    pub(super) fn at(&self, t: f64) -> Result<(Links, f64), PhysicsError> {
        if t == 0. {
            return Ok((self.start, 0.));
        }
        let y = self.integrate(t)?;
        let (q, f) = self.pose(y);
        let m = self.pair.metric(q, f)?;
        let (w, u) = m.solve(self.angular, y.p);
        let (wf, dv) = m.motion(w, u);
        let [leg, foot] = self.start;
        let a = self.pair.model[0].acceleration;
        let fraction = self.pair.model[1].mass / self.pair.mass;
        let v = leg.v + fraction * (foot.v - leg.v);
        let x = leg.x + fraction * (foot.x - leg.x) + t * (v + 0.5 * t * a);
        let v = v + t * a;
        let links = [
            State {
                x: x - fraction * m.separation,
                v: v - fraction * dv,
                q,
                w,
            },
            State {
                x: x + self.pair.fraction * m.separation,
                v: v + self.pair.fraction * dv,
                q: f,
                w: wf,
            },
        ];
        if links
            .iter()
            .any(|s| !s.x.is_finite() || !s.v.is_finite() || !s.w.is_finite())
        {
            return Err(PhysicsError::InvalidValue);
        }
        Ok((links, y.angle))
    }

    fn advance(&self, dt: f64) -> Result<(Links, f64, Option<usize>, f64), PhysicsError> {
        let path = |i: usize| Flight {
            model: &self.pair.model[i],
            start: self.start[i],
            path: Trajectory::Linked(self, i),
            curvature: self.curvature[i],
        };
        let trial = self.at(dt)?;
        let hit = path(1).first((0., self.start[1]), (dt, trial.0[1]), 40, &mut 512)?;
        let t = hit.map_or(dt, |h| h.0);
        let (end, angle) = if t == dt { trial } else { self.at(t)? };
        if path(0)
            .first((0., self.start[0]), (t, end[0]), 40, &mut 512)?
            .is_some()
        {
            return Err(unresolved());
        }
        Ok((end, angle, hit.map(|h| h.1), t))
    }
}

impl RapierBackend {
    /// Advance two centered boxes in uniform gravity with one free revolute.
    /// The parent shank must remain above the fixed horizontal plane.
    /// One corner, a complete edge or a flat face may strike. All touching
    /// vertices must be closing on arrival from flight. A plastic landing
    /// can continue in planar support under downward gravity. One constant
    /// ankle torque acts throughout the planar step, including flight.
    /// The solver accepts one complete liftoff and one strike per step. The planted edge can also
    /// transmit an impulse when the opposite edge returns. Sustained
    /// friction uses the same Coulomb coefficient for sagittal motion or
    /// pure lateral sliding and roll of aligned, centered links without drive.
    /// A flat sole can also translate diagonally without a brake when
    /// the shank center is at the hinge and the links do not rotate.
    /// Lateral liftoff and combined roll and pitch are unsupported.
    /// The support and strike report grip separately.
    /// At impact friction either arrests tangential motion or acts opposite
    /// the outgoing slip at the Coulomb limit. Energy-gaining jumps are refused.
    /// Reports both the impact and the interval mean hinge force. No projection
    /// or partial step is published if another contact needs the full solver.
    pub fn step_moving_ankle_plane(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<MovingAnkleStep, PhysicsError> {
        self.advance_ankle(joint, plane, dt, None)
    }

    /// Integrate multiple strikes and releases under one constant command.
    /// The same contact restrictions as [Self::step_moving_ankle_plane] apply.
    /// At most 512 explicit impacts may occur. A converging series of sticking
    /// side returns is summed only if its limit lies within this step.
    /// Any unresolved event leaves both bodies and pending inputs unchanged.
    pub fn step_moving_ankle_sequence(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<MovingAnkleSequence, PhysicsError> {
        let mut events = MovingAnkleSequence::default();
        let report = self.advance_ankle(joint, plane, dt, Some(&mut events))?;
        events.mean_hinge_force_n = report.mean_hinge_force_n;
        Ok(events)
    }

    fn ankle_pair(
        &self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
    ) -> Result<(Ankle, Links, [BodyId; 2]), PhysicsError> {
        let (Some(parent), child, a, b) = self.plane_hinge(joint)? else {
            return Err(unsupported());
        };
        self.validate_contact_interval(dt, 1, 1)?;
        if self.bodies.len() != 3
            || self.world.narrow_phase.contact_pairs().next().is_some()
            || !self.pending_wrenches.is_empty()
        {
            return Err(unsupported());
        }
        // Quaternion chord error contributes at most twice its magnitude
        // in radians. The foot rotates through the relative angle as well.
        // Use the same allowance when accepting the next step's input.
        let reach = 2. * a.translation.length() + 3. * b.translation.length();
        let (leg, s) = BoxModel::with_reach(self.plane_link(parent, plane, true)?, reach, 2.)?;
        let contact = self.plane_link(child, plane, true)?;
        let mu = contact.mu;
        let (foot, f) = BoxModel::with_reach(contact, reach, 3.)?;
        if leg.acceleration != foot.acceleration {
            return Err(unsupported());
        }
        let pair = Ankle::new([leg, foot], [s, f], [a, b], mu)?;
        Ok((pair, [s, f], [parent, child]))
    }

    fn write_links(&mut self, ids: [BodyId; 2], end: Links) {
        for (id, state) in ids.into_iter().zip(end) {
            let rb = &mut self.world.bodies[self.bodies[&id].0];
            rb.set_position(Pose::from_parts(state.x, state.q), true);
            rb.set_linvel(state.v, true);
            rb.set_angvel(state.w, true);
        }
    }

    fn advance_ankle(
        &mut self,
        joint: JointId,
        plane: BodyId,
        dt: Duration,
        mut events: Option<&mut MovingAnkleSequence>,
    ) -> Result<MovingAnkleStep, PhysicsError> {
        if dt.is_zero() {
            return Ok(MovingAnkleStep::default());
        }
        let (pair, [s, f], ids) = self.ankle_pair(joint, plane, dt)?;
        let duration = dt.as_secs_f64();
        let effort = self.pending_joint_effort(joint);
        let (end, angle, mut report, support) =
            pair.propagate([s, f], duration, effort, events.as_deref_mut())?;
        // Subtract the two linear momentum balances to eliminate common
        // gravity. Include smooth joint loads during both parts of the swing.
        let impulse = report.strike.impact.map_or(0., |h| h.normal_impulse_ns)
            + report.support.map_or(0., |h| h.normal_impulse_ns);
        let relative_change = (end[1].v - end[0].v) - (f.v - s.v);
        let smooth = report
            .support
            .map_or(Vector::ZERO, |h| h.tangential_impulse_ns.into());
        let ground = if let Some(log) = events {
            let total = log.finish(report);
            if !log.impact_loss_j.is_finite()
                || !log.motor_work_j.is_finite()
                || log.corner_impulses_ns.iter().any(|x| !x.is_finite())
            {
                return Err(PhysicsError::InvalidValue);
            }
            total
        } else {
            (Vector::from(report.tangential_impulse_ns) + smooth).with_z(impulse)
        };
        let impulse = ground.z;
        let mean = (pair.reduced * relative_change - pair.fraction * ground) / duration;
        if !mean.is_finite() || angle.abs() >= std::f64::consts::PI {
            return Err(PhysicsError::InvalidValue);
        }
        self.write_links(ids, end);
        self.publish_plane_hinge(joint, angle);
        self.finish_plane_step(ids[1], plane, dt, impulse, support);
        report.mean_hinge_force_n = mean.to_array();
        Ok(report)
    }
}

#[cfg(test)]
#[path = "moving_tests.rs"]
mod tests;
