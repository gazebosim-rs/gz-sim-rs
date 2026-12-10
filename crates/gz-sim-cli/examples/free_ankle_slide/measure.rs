// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use oracle::Interval;

#[derive(Serialize)]
pub(super) struct Contact {
    #[serde(flatten)]
    pub load: Load,
    pub corner_tractions_n: [[f64; 3]; 4],
    pub expected_corner_tractions_n: [[f64; 3]; 4],
    pub corner_tangential_impulses_ns: [[f64; 3]; 4],
    pub expected_corner_tangential_impulses_ns: [[f64; 3]; 4],
    pub expected_mean_hinge_force_n: [f64; 3],
}
#[derive(Default, Serialize)]
pub(super) struct Errors {
    max_position_m: f64,
    max_velocity_m_s: f64,
    max_rotation_rad: f64,
    max_spin_rad_s: f64,
    max_corner_force_n: f64,
    max_corner_impulse_ns: f64,
    max_traction_n: f64,
    max_tangential_impulse_ns: f64,
    max_cop_m: f64,
    max_hinge_force_n: f64,
    max_momentum_error_ns: f64,
    max_angular_momentum_error_nms: f64,
    max_energy_error_j: f64,
    max_duration_error_s: f64,
}
fn peak(max: &mut f64, name: &str, error: f64, tol: f64) -> Result<()> {
    check(name, error, tol)?;
    *max = max.max(error.abs());
    Ok(())
}
fn vec(x: [f64; 3]) -> DVec3 {
    x.into()
}
// Independent world-frame momenta and energy from measured link states.
fn conserved(s: Observation) -> (f64, DVec3) {
    let mut energy = 0.;
    let mut angular = DVec3::ZERO;
    for (b, m, half) in [(s.foot, MF, FOOT), (s.leg, ML, LEG)] {
        let size = vec(half);
        let diagonal = m / 3. * (DVec3::splat(size.length_squared()) - size * size);
        let q = DQuat::from_array(b.orientation);
        let p = vec(b.position);
        let v = vec(b.velocity);
        let w = vec(b.angular_velocity);
        let spin = q * (diagonal * (q.conjugate() * w));
        angular += p.cross(m * v) + spin;
        energy += m * (0.5 * v.length_squared() + G * p.z) + 0.5 * w.dot(spin);
    }
    (energy, angular)
}
pub(super) fn energy(s: Observation) -> f64 {
    conserved(s).0
}

impl Errors {
    pub fn motion(&mut self, c: Case, s: Observation, r: State, expected: f64) -> Result<()> {
        for (b, (p, v, q, w)) in [s.foot, s.leg].into_iter().zip(r.bodies(c)) {
            let delta = q.conjugate() * DQuat::from_array(b.orientation);
            check("unit quaternion", delta.length_squared() - 1., 1e-11)?;
            peak(
                &mut self.max_position_m,
                "position",
                p.distance(vec(b.position)),
                1e-9,
            )?;
            peak(
                &mut self.max_velocity_m_s,
                "velocity",
                v.distance(vec(b.velocity)),
                1e-8,
            )?;
            peak(
                &mut self.max_rotation_rad,
                "angle",
                2. * delta.xyz().length().atan2(delta.w.abs()),
                1e-9,
            )?;
            peak(
                &mut self.max_spin_rad_s,
                "spin",
                w.distance(vec(b.angular_velocity)),
                1e-8,
            )?;
        }
        check("relative pitch", s.joint.position + r.q.z, 1e-9)?;
        check("relative pitch rate", s.joint.velocity + r.v.z, 1e-8)?;
        peak(
            &mut self.max_energy_error_j,
            "mechanical energy",
            energy(s) - expected,
            1e-8,
        )
    }
    pub fn load(
        &mut self,
        c: Case,
        h: &FreeAnkleSlide,
        old: Observation,
        s: Observation,
        e: &Interval,
    ) -> Result<Contact> {
        let a = h.support;
        let dt = a.duration_s;
        if h.reached_edge != e.edge
            || dt <= 0.
            || dt > c.step() as f64 * 1e-9 + 1e-14
            || a.sticking != e.anchored()
            || a.motor_work_j != 0.
            || (if e.end.slip == 0. {
                a.friction_loss_j != 0. || a.slip_distance_m != 0.
            } else {
                a.friction_loss_j <= 0. || a.slip_distance_m <= 0.
            })
        {
            return Err("invalid release, work or slip".into());
        }
        peak(
            &mut self.max_duration_error_s,
            "interval",
            dt - e.duration,
            1e-10,
        )?;
        let j = e.end.ground;
        let f = e.end.end_forces(c)?;
        let normal = f.map(|x| x.z);
        let weights = normal.iter().sum::<f64>();
        let mut center = DVec3::ZERO;
        let mut traction = DVec3::ZERO;
        let mut impulse = DVec3::ZERO;
        let (p, v, q, w) = e.end.bodies(c)[0];
        let measured = DQuat::from_array(s.foot.orientation);
        for i in 0..4 {
            let n = a.corner_forces_n[i];
            let k = a.corner_impulses_ns[i];
            let t = vec(h.corner_tractions_n[i]);
            let u = vec(h.corner_tangential_impulses_ns[i]);
            let corner = vec(SOLE[i]);
            let velocity =
                vec(s.foot.velocity) + vec(s.foot.angular_velocity).cross(measured * corner);
            if n < -1e-10 || k < -1e-12 || t.z != 0. || u.z != 0. || u.length() > c.mu * k + 1e-10 {
                return Err("invalid corner load, direction or slip".into());
            }
            if e.fixed(i) {
                check("gripping velocity", velocity.length(), 1e-10)?;
                if n <= 0. || t.length() > c.mu * n + 1e-10 {
                    return Err("infeasible static traction".into());
                }
            } else if !e.anchored() || n > 0. {
                if velocity.length() < 1e-8 {
                    return Err("unexpected stationary corner".into());
                }
                check(
                    "Coulomb direction",
                    (t + c.mu * n * velocity.normalize()).length(),
                    1e-8,
                )?;
            }
            peak(
                &mut self.max_corner_force_n,
                "normal force",
                n - normal[i],
                1e-7,
            )?;
            peak(
                &mut self.max_corner_impulse_ns,
                "normal impulse",
                k - j[i].z,
                1e-9,
            )?;
            peak(
                &mut self.max_traction_n,
                "traction",
                t.distance(f[i].with_z(0.)),
                1e-7,
            )?;
            peak(
                &mut self.max_tangential_impulse_ns,
                "traction integral",
                u.distance(j[i].with_z(0.)),
                1e-9,
            )?;
            center += normal[i] * (p + q * corner);
            traction += t;
            impulse += u.with_z(k);
        }
        center /= weights;
        let velocity = v + w.cross(center - p);
        peak(
            &mut self.max_cop_m,
            "pressure center",
            center.distance(vec(a.center_of_pressure_m)),
            1e-9,
        )?;
        check(
            "pressure-center velocity",
            velocity.distance(vec(a.slip_velocity_m_s)),
            1e-8,
        )?;
        let total = impulse + e.strike_impulse();
        check("reaction", s.normal - total.z, 1e-10)?;
        check(
            "sum of normal impulses",
            a.normal_impulse_ns - impulse.z,
            1e-10,
        )?;
        check(
            "sum of tangential impulses",
            vec(a.tangential_impulse_ns).distance(impulse.with_z(0.)),
            1e-10,
        )?;
        check(
            "sum of friction forces",
            vec(a.tangential_force_n).distance(traction),
            1e-9,
        )?;
        check("slip distance", a.slip_distance_m - e.end.slip, 1e-9)?;
        check("friction loss", a.friction_loss_j - e.end.loss, 1e-9)?;
        let dv = |b: BodyState, a: BodyState| vec(b.velocity) - vec(a.velocity) + dt * G * DVec3::Z;
        let foot = MF * dv(s.foot, old.foot);
        let shank = ML * dv(s.leg, old.leg);
        let hinge =
            -ML * ((e.end.bodies(c)[1].1 - e.initial_shank_velocity) / e.duration + G * DVec3::Z);
        check(
            "shank impulse",
            (shank + dt * vec(h.mean_hinge_force_n)).length(),
            1e-10,
        )?;
        peak(
            &mut self.max_hinge_force_n,
            "hinge force",
            hinge.distance(vec(h.mean_hinge_force_n)),
            1e-7,
        )?;
        peak(
            &mut self.max_momentum_error_ns,
            "linear momentum",
            (foot + shank - total).length(),
            1e-9,
        )?;
        peak(
            &mut self.max_angular_momentum_error_nms,
            "angular momentum",
            (conserved(s).1 - conserved(old).1 - e.end.angular).length(),
            1e-9,
        )?;
        let tangents = |x: DVec3| x.with_z(0.).to_array();
        Ok(Contact {
            load: Load {
                normal: a.into(),
                tangential_impulse_ns: a.tangential_impulse_ns,
                tangential_force_n: a.tangential_force_n,
                slip_velocity_m_s: a.slip_velocity_m_s,
                sticking: a.sticking,
                slip_distance_m: a.slip_distance_m,
                friction_loss_j: a.friction_loss_j,
                expected_corner_forces_n: normal,
                expected_corner_impulses_ns: j.map(|x| x.z),
                expected_center_of_pressure_m: center.into(),
                expected_tangential_impulse_ns: tangents(j.into_iter().sum()),
                expected_tangential_force_n: tangents(f.into_iter().sum()),
                expected_slip_velocity_m_s: velocity.into(),
                expected_sticking: e.anchored(),
            },
            corner_tractions_n: h.corner_tractions_n,
            expected_corner_tractions_n: f.map(tangents),
            corner_tangential_impulses_ns: h.corner_tangential_impulses_ns,
            expected_corner_tangential_impulses_ns: j.map(tangents),
            expected_mean_hinge_force_n: hinge.into(),
        })
    }
}
