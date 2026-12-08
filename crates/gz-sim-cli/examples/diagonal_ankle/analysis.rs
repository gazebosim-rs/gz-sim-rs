// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Constant deceleration until rest. Compute every sample from the initial
//! condition. Corner loads minimize squared force at the required pressure
//! center. The wrench alone cannot determine four independent normal forces.
use super::*;
const WEIGHT: f64 = M * G;
pub(super) struct Sliding {
    pub stop: f64,
    pub offset: DVec3,
    pub forces: [f64; 4],
    direction: DVec3,
    speed: f64,
}
pub(super) struct Prediction {
    pub distance: f64,
    pub position: DVec3,
    pub velocity: DVec3,
    pub pin: DVec3,
    pub brake: f64,
    forces: [f64; 4],
    impulses: [f64; 4],
    center: DVec3,
    traction: DVec3,
    tangent_impulse: DVec3,
    stuck: bool,
    slip: f64,
    loss: f64,
}
impl Sliding {
    pub fn new(c: Case) -> Result<Self> {
        if c.mu <= 0.
            || c.mu > c.threshold() + 1e-14
            || !c.mu.is_finite()
            || !c.local.is_finite()
            || c.local.length() == 0.
        {
            return Err("expected a moving, flat slide with positive friction".into());
        }
        let speed = c.local.length();
        let u = c.local / speed;
        let offset = c.height() * c.mu * u - HZ * DVec3::Z;
        // a and b are fractions of the weight on the +x and +y edges.
        // Only the ++ corner fraction p remains free. Minimize the norm
        // of [1-a-b+p, a-p, b-p, p] over its nonnegative interval.
        let a = (0.5 + 0.5 * offset.x / HX).clamp(0., 1.);
        let b = (0.5 + 0.5 * offset.y / W).clamp(0., 1.);
        let hi = a.min(b);
        let lo = (a + b - 1.).clamp(0., hi);
        let p = (0.5 * (a + b) - 0.25).clamp(lo, hi);
        let forces = [1. - a - b + p, a - p, b - p, p].map(|f| WEIGHT * f.max(0.));
        Ok(Self {
            speed,
            stop: speed / (c.mu * G),
            offset,
            forces,
            direction: c.rotation() * u,
        })
    }
    pub fn at(&self, c: Case, ns: u64) -> Prediction {
        let t = ns as f64 * 1e-9;
        let dt = if ns == 0 { 0. } else { c.step() as f64 * 1e-9 };
        let before = (t - dt).min(self.stop);
        let now = t.min(self.stop);
        let active = now - before;
        let stuck = t >= self.stop - 1e-15;
        let a = c.mu * G;
        let travel = |s: f64| s * (self.speed - 0.5 * a * s);
        let distance = travel(now);
        let position = self.direction * distance;
        let slip = distance - travel(before);
        let traction = -WEIGHT * c.mu * self.direction;
        let pin = if ns == 0 {
            DVec3::ZERO
        } else {
            ML * (a * (active / dt) * self.direction - G * DVec3::Z)
        };
        let brake = c.leg_arm() * pin.dot(c.rotation() * DVec3::X);
        Prediction {
            distance,
            position,
            pin,
            brake,
            slip,
            loss: c.mu * WEIGHT * slip,
            velocity: self.direction * (self.speed - a * now).max(0.),
            forces: if stuck { [WEIGHT / 4.; 4] } else { self.forces },
            impulses: self
                .forces
                .map(|f| active * f + (dt - active) * WEIGHT / 4.),
            center: if stuck {
                position
            } else {
                position + c.rotation() * self.offset.with_z(0.)
            },
            traction: if stuck { DVec3::ZERO } else { traction },
            tangent_impulse: active * traction,
            stuck,
        }
    }
}

#[derive(Default, Serialize)]
pub(super) struct Errors {
    max_position_m: f64,
    max_velocity_m_s: f64,
    max_energy_j: f64,
    max_corner_force_n: f64,
    max_corner_impulse_ns: f64,
    max_center_of_pressure_m: f64,
    max_tangential_force_n: f64,
    max_tangential_impulse_ns: f64,
    max_hinge_force_n: f64,
    max_brake_torque_nm: f64,
    max_momentum_error_ns: f64,
    max_angular_momentum_error_nms: f64,
}
fn peak(target: &mut f64, name: &str, error: f64, tol: f64) -> Result<()> {
    check(name, error, tol)?;
    *target = target.max(error.abs());
    Ok(())
}
impl Errors {
    pub fn motion(
        &mut self,
        c: Case,
        s: Observation,
        r: &Prediction,
        slip: f64,
        loss: f64,
    ) -> Result<DVec3> {
        let mut kinetic = 0.;
        for (b, z, m) in [(s.foot, HZ, MF), (s.leg, c.leg_z(), ML)] {
            let p = DVec3::from(b.position);
            let v = DVec3::from(b.velocity);
            peak(
                &mut self.max_position_m,
                "body position",
                p.distance(r.position + z * DVec3::Z),
                1e-10,
            )?;
            peak(
                &mut self.max_velocity_m_s,
                "body velocity",
                v.distance(r.velocity),
                1e-10,
            )?;
            let q = c.rotation().conjugate() * DQuat::from_array(b.orientation);
            check("rotation norm", q.length_squared() - 1., 1e-12)?;
            check("tilt or yaw change", q.xyz().length(), 1e-11)?;
            check(
                "unexpected rotation",
                DVec3::from(b.angular_velocity).length(),
                1e-11,
            )?;
            kinetic += 0.5 * m * v.length_squared();
        }
        check("ankle deflection", s.joint.position, 1e-11)?;
        check("ankle speed", s.joint.velocity, 1e-11)?;
        check("total travel", slip - r.distance, 1e-10)?;
        peak(
            &mut self.max_energy_j,
            "energy",
            kinetic + loss - 0.5 * M * c.local.length_squared(),
            1e-10,
        )?;
        Ok((MF * DVec3::from(s.foot.position) + ML * DVec3::from(s.leg.position)) / M)
    }

    pub fn load(
        &mut self,
        c: Case,
        h: StepReport,
        prev: Observation,
        s: Observation,
        r: &Prediction,
    ) -> Result<Load> {
        let a = h.support;
        let dt = c.step() as f64 * 1e-9;
        if a.sticking != r.stuck
            || a.motor_work_j != 0.
            || a.friction_loss_j < 0.
            || a.slip_distance_m < 0.
        {
            return Err("wrong grip, commanded work or negative dissipation".into());
        }
        check("support duration", a.duration_s - dt, 1e-12)?;
        check("normal impulse", a.normal_impulse_ns - WEIGHT * dt, 1e-10)?;
        check(
            "published normal impulse",
            s.normal - a.normal_impulse_ns,
            1e-10,
        )?;
        check(
            "slip velocity",
            r.velocity.distance(a.slip_velocity_m_s.into()),
            1e-10,
        )?;
        check("slip distance", a.slip_distance_m - r.slip, 1e-10)?;
        check("dissipation", a.friction_loss_j - r.loss, 1e-10)?;
        let pin = DVec3::from(h.pin);
        let j = DVec3::from(a.tangential_impulse_ns);
        peak(
            &mut self.max_hinge_force_n,
            "pin force",
            pin.distance(r.pin),
            1e-9,
        )?;
        peak(
            &mut self.max_brake_torque_nm,
            "pitch brake",
            h.brake - r.brake,
            1e-10,
        )?;
        peak(
            &mut self.max_tangential_impulse_ns,
            "tangent impulse",
            j.distance(r.tangent_impulse),
            1e-10,
        )?;
        peak(
            &mut self.max_tangential_force_n,
            "friction",
            r.traction.distance(a.tangential_force_n.into()),
            1e-9,
        )?;
        peak(
            &mut self.max_center_of_pressure_m,
            "load center",
            r.center.distance(a.center_of_pressure_m.into()),
            1e-10,
        )?;
        let mut moment = DVec3::ZERO;
        for (i, corner) in SOLE.iter().enumerate() {
            if a.corner_forces_n[i] < -1e-12 || a.corner_impulses_ns[i] < -1e-12 {
                return Err("tensile reaction".into());
            }
            peak(
                &mut self.max_corner_force_n,
                "corner force",
                a.corner_forces_n[i] - r.forces[i],
                1e-9,
            )?;
            peak(
                &mut self.max_corner_impulse_ns,
                "corner impulse",
                a.corner_impulses_ns[i] - r.impulses[i],
                1e-10,
            )?;
            moment += a.corner_impulses_ns[i] * DVec3::from(*corner).cross(DVec3::Z);
        }
        // About the COM the normal first moments must cancel the ground
        // traction lever arm. Independently balance the foot's pitch impulse.
        let local = c.rotation().conjugate() * j;
        let assembly = moment - c.height() * DVec3::Z.cross(local);
        let foot = moment.y - HZ * local.x
            + dt * (c.foot_arm() * pin.dot(c.rotation() * DVec3::X) + h.brake);
        peak(
            &mut self.max_angular_momentum_error_nms,
            "assembly moment",
            assembly.length(),
            1e-10,
        )?;
        peak(
            &mut self.max_angular_momentum_error_nms,
            "foot pitch",
            foot,
            1e-10,
        )?;
        let change = |x: BodyState, y: BodyState| {
            DVec3::from(x.velocity) - DVec3::from(y.velocity) + dt * G * DVec3::Z
        };
        let leg = ML * change(s.leg, prev.leg) + dt * pin;
        let body = MF * change(s.foot, prev.foot) - dt * pin - j - s.normal * DVec3::Z;
        peak(
            &mut self.max_momentum_error_ns,
            "shank momentum",
            leg.length(),
            1e-10,
        )?;
        peak(
            &mut self.max_momentum_error_ns,
            "foot momentum",
            body.length(),
            1e-10,
        )?;
        Ok(Load {
            normal: a.into(),
            tangential_impulse_ns: a.tangential_impulse_ns,
            tangential_force_n: a.tangential_force_n,
            slip_velocity_m_s: a.slip_velocity_m_s,
            sticking: a.sticking,
            slip_distance_m: a.slip_distance_m,
            friction_loss_j: a.friction_loss_j,
            expected_corner_forces_n: r.forces,
            expected_corner_impulses_ns: r.impulses,
            expected_center_of_pressure_m: r.center.into(),
            expected_tangential_impulse_ns: r.tangent_impulse.into(),
            expected_tangential_force_n: r.traction.into(),
            expected_slip_velocity_m_s: r.velocity.into(),
            expected_sticking: r.stuck,
        })
    }
}
