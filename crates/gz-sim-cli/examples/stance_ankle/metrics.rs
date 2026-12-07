// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
fn peak(field: &mut f64, name: &str, error: f64, limit: f64) -> Result<()> {
    check(name, error, limit)?;
    *field = field.max(error.abs());
    Ok(())
}
pub(super) fn strike(
    c: Case,
    ns: u64,
    h: MovingAnkleStep,
) -> Result<Option<(Impact, [Impact; 4])>> {
    if h.sticking || h.tangential_impulse_ns != [0.; 3] {
        return Err("unexpected friction on the sole".into());
    }
    let (hit, sole) = match (c.lands(ns), h.strike.impact, h.sole, h.edge) {
        (true, Some(hit), Some(sole), None) => (hit, sole),
        (false, None, None, None) if h.strike == Default::default() => return Ok(None),
        _ => return Err("missing or repeated landing".into()),
    };
    for end in sole {
        if end.sticking || end.tangential_impulse_ns != [0.; 3] {
            return Err("unexpected friction at a corner".into());
        }
        let mass = end.impact.effective_mass_kg;
        if !mass.is_finite() || mass <= 0. {
            return Err("invalid effective mass at a corner".into());
        }
    }
    let start = ns - c.step();
    let total = Impact::new(hit, start);
    let points = sole.map(|p| Impact::new(p.impact, start));
    for (i, p) in points.iter().chain([&total]).enumerate() {
        let center = i == 4;
        let expected = if center {
            DVec3::ZERO
        } else {
            DVec3::from(SOLE[i]).with_z(0.)
        };
        check(
            "landing point (m)",
            DVec3::from(p.point_m).distance(expected),
            1e-10,
        )?;
        check("landing time (s)", p.time_s - c.hit as f64 * 1e-9, 1e-11)?;
        check(
            "moment about foot (N m s)",
            DVec3::from(p.angular_impulse_nms)
                .distance(expected.cross(p.normal_impulse_ns * DVec3::Z)),
            1e-10,
        )?;
        check(
            "landing impulse (N s)",
            p.normal_impulse_ns - if center { 8. * SPEED } else { 2. * SPEED },
            1e-9,
        )?;
        check("incoming speed (m/s)", p.incoming_speed_m_s + SPEED, 1e-10)?;
        check("outgoing speed (m/s)", p.outgoing_speed_m_s, 1e-10)?;
    }
    check(
        "aggregate effective mass (kg)",
        total.effective_mass_kg - 8.,
        1e-9,
    )?;
    check(
        "pin impact (N s)",
        DVec3::from(h.strike.hinge_impulse_ns).distance(-6. * SPEED * DVec3::Z),
        1e-9,
    )?;
    Ok(Some((total, points)))
}

#[derive(Default, Serialize)]
pub(super) struct Errors {
    max_position_m: f64,
    max_orientation_rad: f64,
    max_velocity_m_s: f64,
    max_spin_rad_s: f64,
    max_anchor_gap_m: f64,
    max_center_of_pressure_m: f64,
    max_corner_force_n: f64,
    max_corner_impulse_ns: f64,
    max_momentum_error_ns: f64,
    max_mean_hinge_force_n: f64,
    max_work_error_j: f64,
    max_energy_error_j: f64,
}
impl Errors {
    pub fn observe(
        &mut self,
        c: Case,
        ns: u64,
        x: Planar,
        s: Observation,
        work: f64,
    ) -> Result<()> {
        let mut actual = Planar::default();
        for (b, q, v, pose, rate) in [
            (s.foot, x.f, x.vf, &mut actual.f, &mut actual.vf),
            (s.leg, x.l, x.vl, &mut actual.l, &mut actual.vl),
        ] {
            let p = DVec3::from(b.position);
            let u = DVec3::from(b.velocity);
            let w = DVec3::from(b.angular_velocity);
            let rot = DQuat::from_array(b.orientation);
            check("orientation norm", rot.length_squared() - 1., 1e-10)?;
            let delta = rot * DQuat::from_rotation_y(-q.z);
            peak(
                &mut self.max_position_m,
                "link position (m)",
                p.distance(DVec3::new(q.x, 0., q.y)),
                1e-9,
            )?;
            peak(
                &mut self.max_orientation_rad,
                "link rotation (rad)",
                2. * delta.xyz().length().atan2(delta.w.abs()),
                1e-9,
            )?;
            peak(
                &mut self.max_velocity_m_s,
                "link velocity (m/s)",
                u.distance(DVec3::new(v.x, 0., v.y)),
                1e-8,
            )?;
            peak(
                &mut self.max_spin_rad_s,
                "link spin (rad/s)",
                w.distance(DVec3::Y * v.z),
                1e-8,
            )?;
            *pose = DVec3::new(p.x, p.z, 0.);
            *rate = DVec3::new(u.x, u.z, w.y);
        }
        check(
            "joint angle (rad)",
            s.joint.position - (x.f.z - x.l.z),
            1e-9,
        )?;
        check(
            "joint rate (rad/s)",
            s.joint.velocity - (x.vf.z - x.vl.z),
            1e-8,
        )?;
        let pin = |b: BodyState, d: f64| {
            DVec3::from(b.position) + DQuat::from_array(b.orientation) * (d * DVec3::Z)
        };
        peak(
            &mut self.max_anchor_gap_m,
            "pin gap (m)",
            pin(s.foot, A).distance(pin(s.leg, -B)),
            1e-10,
        )?;
        let expected = Planar::rest().energy() + if ns < c.hit { 4. * SPEED * SPEED } else { work };
        peak(
            &mut self.max_energy_error_j,
            "mechanical energy (J)",
            actual.energy() - expected,
            1e-9,
        )?;
        peak(
            &mut self.max_work_error_j,
            "motor work (J)",
            work - c.effort(ns) * (x.f.z - x.l.z),
            1e-9,
        )
    }

    pub fn support(
        &mut self,
        landed: bool,
        h: Option<&Support>,
        dt: f64,
        x: Planar,
        torque: f64,
    ) -> Result<()> {
        let load = match (landed, h) {
            (false, None) => return Ok(()),
            (true, Some(a)) => a,
            _ => return Err("support time inconsistent with landing".into()),
        };
        check("supported duration (s)", load.duration_s - dt, 1e-11)?;
        check(
            "sum of corner impulses (N s)",
            load.normal_impulse_ns - load.corner_impulses_ns.iter().sum::<f64>(),
            1e-10,
        )?;
        let forces = x.forces(torque);
        let [heel, toe] = x.corners();
        let cop = (forces.x * heel.x + forces.y * toe.x) / (forces.x + forces.y);
        peak(
            &mut self.max_center_of_pressure_m,
            "load center (m)",
            DVec3::from(load.center_of_pressure_m).distance(DVec3::X * cop),
            1e-9,
        )?;
        for i in 0..4 {
            let (f, j) = (load.corner_forces_n[i], load.corner_impulses_ns[i]);
            if f < -1e-10 || j < -1e-12 {
                return Err("tensile ground reaction".into());
            }
            peak(
                &mut self.max_corner_force_n,
                "corner force (N)",
                f - 0.5 * forces[i % 2],
                1e-8,
            )?;
            peak(
                &mut self.max_corner_impulse_ns,
                "corner impulse (N s)",
                j - 0.5 * x.impulse[i % 2],
                1e-8,
            )?;
        }
        Ok(())
    }

    pub fn balance(
        &mut self,
        c: Case,
        ns: u64,
        old: Observation,
        s: Observation,
        h: MovingAnkleStep,
    ) -> Result<()> {
        let dt = c.step() as f64 * 1e-9;
        let strike = h.strike.impact.map_or(0., |i| i.normal_impulse_ns);
        let support = h.support.map_or(0., |a| a.normal_impulse_ns);
        check(
            "combined public reaction (N s)",
            s.normal - strike - support,
            1e-9,
        )?;
        let change = |a: BodyState, b: BodyState| {
            DVec3::from(b.velocity) - DVec3::from(a.velocity) + G * dt * DVec3::Z
        };
        let foot = 2. * change(old.foot, s.foot);
        let leg = 6. * change(old.leg, s.leg);
        peak(
            &mut self.max_momentum_error_ns,
            "momentum (N s)",
            (foot + leg - s.normal * DVec3::Z).length(),
            1e-8,
        )?;
        peak(
            &mut self.max_mean_hinge_force_n,
            "mean pin force (N)",
            (leg / dt + DVec3::from(h.mean_hinge_force_n)).length(),
            1e-9,
        )?;
        check(
            "work per step (J)",
            h.support.map_or(0., |a| a.motor_work_j)
                - c.effort(ns) * (s.joint.position - old.joint.position),
            1e-9,
        )
    }
}
