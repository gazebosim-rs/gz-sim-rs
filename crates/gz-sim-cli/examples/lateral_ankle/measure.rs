// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use reference::{I, Jump};
fn peak(max: &mut f64, name: &str, error: f64, limit: f64) -> Result<()> {
    check(name, error, limit)?;
    *max = max.max(error.abs());
    Ok(())
}
fn vec(v: [f64; 3]) -> DVec3 {
    v.into()
}
pub(super) fn corners(n: DVec3) -> [f64; 4] {
    [0.5 * n.x, 0.5 * n.x, 0.5 * n.y, 0.5 * n.y]
}
#[derive(Serialize)]
pub(super) struct Load {
    #[serde(flatten)]
    pub normal: Support,
    pub tangential_impulse_ns: [f64; 3],
    pub tangential_force_n: [f64; 3],
    pub slip_velocity_m_s: [f64; 3],
    pub sticking: bool,
    pub slip_distance_m: f64,
    pub friction_loss_j: f64,
    pub expected_corner_forces_n: [f64; 4],
    pub expected_corner_impulses_ns: [f64; 4],
    pub expected_center_of_pressure_m: [f64; 3],
    pub expected_tangential_impulse_ns: [f64; 3],
    pub expected_tangential_force_n: [f64; 3],
    pub expected_slip_velocity_m_s: [f64; 3],
    pub expected_sticking: bool,
}
#[derive(Default, Serialize)]
pub(super) struct Errors {
    max_position_m: f64,
    max_orientation_rad: f64,
    max_velocity_m_s: f64,
    max_spin_rad_s: f64,
    max_energy_error_j: f64,
    max_mean_hinge_force_n: f64,
    max_momentum_error_ns: f64,
    max_corner_force_n: f64,
    max_corner_impulse_ns: f64,
    max_center_of_pressure_m: f64,
    max_traction_n: f64,
    max_traction_impulse_ns: f64,
    max_slip_velocity_m_s: f64,
}
impl Errors {
    pub fn pose(&mut self, c: Case, s: Observation, x: State, energy: f64) -> Result<DVec3> {
        let com = c.world(x.q.x, x.q.y);
        let q = c.orientation(x);
        let omega = x.v.z * c.roll_axis();
        let mut actual = 0.;
        for (b, height, mass, inertia) in [(s.foot, HZ, MF, IF), (s.leg, HZ + A + B, ML, IL)] {
            let r = q * (DVec3::Z * (height - H));
            let p = vec(b.position);
            let v = vec(b.velocity);
            let w = vec(b.angular_velocity);
            let delta = q.conjugate() * DQuat::from_array(b.orientation);
            check("rotation norm", delta.length_squared() - 1., 1e-10)?;
            peak(
                &mut self.max_position_m,
                "position (m)",
                p.distance(com + r),
                1e-9,
            )?;
            peak(
                &mut self.max_orientation_rad,
                "orientation (rad)",
                2. * delta.xyz().length().atan2(delta.w.abs()),
                1e-9,
            )?;
            peak(
                &mut self.max_velocity_m_s,
                "velocity (m/s)",
                v.distance(c.world(x.v.x, x.v.y) + omega.cross(r)),
                1e-8,
            )?;
            peak(
                &mut self.max_spin_rad_s,
                "spin (rad/s)",
                w.distance(omega),
                1e-8,
            )?;
            actual +=
                mass * (0.5 * v.length_squared() + G * p.z) + 0.5 * inertia * w.length_squared();
        }
        check("relative ankle angle (rad)", s.joint.position, 1e-10)?;
        check("relative ankle rate (rad/s)", s.joint.velocity, 1e-9)?;
        peak(
            &mut self.max_energy_error_j,
            "mechanical energy (J)",
            actual - energy,
            1e-9,
        )?;
        Ok((MF * vec(s.foot.position) + ML * vec(s.leg.position)) / M)
    }
    pub fn momentum(
        &mut self,
        c: Case,
        h: MovingAnkleStep,
        prev: Observation,
        s: Observation,
    ) -> Result<()> {
        let a = h.support.ok_or("missing smooth forces")?;
        if h.liftoff_time_s.is_some()
            || h.airborne_duration_s != 0.
            || h.motor_work_j != 0.
            || a.motor_work_j != 0.
        {
            return Err("unexpected release or work".into());
        }
        let strike = h.strike.impact.map_or(0., |p| p.normal_impulse_ns);
        check(
            "combined normal reaction (N s)",
            s.normal - a.normal_impulse_ns - strike,
            1e-9,
        )?;
        let ground =
            s.normal * DVec3::Z + vec(h.tangential_impulse_ns) + vec(a.tangential_impulse_ns);
        self.balance(c, ground, h.mean_hinge_force_n, prev, s)
    }
    pub fn balance(
        &mut self,
        c: Case,
        ground: DVec3,
        pin: [f64; 3],
        prev: Observation,
        s: Observation,
    ) -> Result<()> {
        let dt = c.step() as f64 * 1e-9;
        let change =
            |b: BodyState, old: BodyState| vec(b.velocity) - vec(old.velocity) + dt * G * DVec3::Z;
        let foot = MF * change(s.foot, prev.foot);
        let leg = ML * change(s.leg, prev.leg);
        peak(
            &mut self.max_momentum_error_ns,
            "assembly impulse (N s)",
            (foot + leg - ground).length(),
            1e-9,
        )?;
        peak(
            &mut self.max_mean_hinge_force_n,
            "pin force (N)",
            (leg / dt + vec(pin)).length(),
            1e-8,
        )
    }
    pub fn load(&mut self, c: Case, a: AnkleSupport, r: &Reference) -> Result<Load> {
        let x = r.state;
        let f = r.forces;
        let n = f.x + f.y;
        let forces = corners(f);
        let impulses = corners(x.loads);
        let cop = c.world((f.x * x.point(-1.) + f.y * x.point(1.)) / n, 0.);
        let force = c.lateral() * f.z;
        let traction = c.lateral() * x.loads.z;
        let slip = c.lateral() * x.slip(r.side);
        let stuck = r.stop.is_some();
        if a.sticking != stuck || a.slip_distance_m < 0. || a.friction_loss_j < 0. {
            return Err("invalid grip or dissipation".into());
        }
        check(
            "support time (s)",
            a.duration_s - c.step() as f64 * 1e-9,
            1e-12,
        )?;
        check(
            "normal integral (N s)",
            a.normal_impulse_ns - a.corner_impulses_ns.iter().sum::<f64>(),
            1e-10,
        )?;
        check("slip distance (m)", a.slip_distance_m - x.distance, 1e-10)?;
        check("friction loss (J)", a.friction_loss_j - x.loss, 1e-9)?;
        peak(
            &mut self.max_center_of_pressure_m,
            "load center (m)",
            cop.distance(vec(a.center_of_pressure_m)),
            1e-9,
        )?;
        peak(
            &mut self.max_traction_n,
            "friction (N)",
            force.distance(vec(a.tangential_force_n)),
            1e-8,
        )?;
        peak(
            &mut self.max_traction_impulse_ns,
            "friction impulse (N s)",
            traction.distance(vec(a.tangential_impulse_ns)),
            1e-9,
        )?;
        peak(
            &mut self.max_slip_velocity_m_s,
            "signed slip (m/s)",
            slip.distance(vec(a.slip_velocity_m_s)),
            1e-9,
        )?;
        for i in 0..4 {
            if a.corner_forces_n[i] < -1e-10 || a.corner_impulses_ns[i] < -1e-12 {
                return Err("tensile contact".into());
            }
            peak(
                &mut self.max_corner_force_n,
                "corner force (N)",
                a.corner_forces_n[i] - forces[i],
                1e-8,
            )?;
            peak(
                &mut self.max_corner_impulse_ns,
                "corner impulse (N s)",
                a.corner_impulses_ns[i] - impulses[i],
                1e-9,
            )?;
        }
        if force.length() > c.mu * n + 1e-9 {
            return Err("reference friction outside cone".into());
        }
        Ok(Load {
            normal: a.into(),
            tangential_impulse_ns: a.tangential_impulse_ns,
            tangential_force_n: a.tangential_force_n,
            slip_velocity_m_s: a.slip_velocity_m_s,
            sticking: a.sticking,
            slip_distance_m: a.slip_distance_m,
            friction_loss_j: a.friction_loss_j,
            expected_corner_forces_n: forces,
            expected_corner_impulses_ns: impulses,
            expected_center_of_pressure_m: cop.into(),
            expected_tangential_impulse_ns: traction.into(),
            expected_tangential_force_n: force.into(),
            expected_slip_velocity_m_s: slip.into(),
            expected_sticking: stuck,
        })
    }
}

#[derive(Serialize)]
pub(super) struct Landing {
    pub tick_end_ns: u64,
    pub resolved_impact: Impact,
    pub sole: [Impact; 4],
    pub expected_time_s: f64,
    pub expected_normal_impulse_ns: f64,
    pub expected_corner_impulses_ns: [f64; 4],
    pub tangential_impulse_ns: [f64; 3],
    pub expected_tangential_impulse_ns: [f64; 3],
    pub hinge_impulse_ns: [f64; 3],
    pub hinge_angular_impulse_nms: [f64; 3],
    pub energy_loss_j: f64,
    pub expected_loss_j: f64,
}
pub(super) fn impact(
    c: Case,
    ns: u64,
    h: MovingAnkleStep,
    expected: Option<Jump>,
) -> Result<Option<Landing>> {
    let (j, p, ends) = match (expected, h.strike.impact, h.sole, h.edge) {
        (None, None, None, None)
            if h.strike == Default::default()
                && h.tangential_impulse_ns == [0.; 3]
                && h.incoming_tangent_m_s == [0.; 3]
                && h.outgoing_tangent_m_s == [0.; 3]
                && !h.sticking =>
        {
            return Ok(None);
        }
        (Some(j), Some(p), Some(ends), None) if h.sticking => (j, p, ends),
        _ => return Err("missing or unexpected edge return".into()),
    };
    let start = ns - c.step();
    let total = Impact::new(p, start);
    let sole = ends.map(|e| Impact::new(e.impact, start));
    let loads = corners(reference::split(j.j.y, j.side, j.j.x));
    let tangent = c.lateral() * j.j.x;
    let mut loss = 0.;
    let mut sum = DVec3::ZERO;
    // The first edge has already stopped sliding. When the sole is flat
    // both rows have its zero tangential speed, even as their vertical
    // speeds differ. Only the returning row carries the jump.
    let stuck = |before, after| -> Result<()> {
        check("incoming lateral speed (m/s)", vec(before).length(), 1e-9)?;
        check("outgoing lateral speed (m/s)", vec(after).length(), 1e-9)
    };
    stuck(h.incoming_tangent_m_s, h.outgoing_tangent_m_s)?;
    check(
        "incoming pitch rate (rad/s)",
        h.strike.incoming_rate_rad_s,
        1e-9,
    )?;
    check(
        "outgoing pitch rate (rad/s)",
        h.strike.outgoing_rate_rad_s,
        1e-9,
    )?;
    for (i, point) in sole.iter().chain([&total]).enumerate() {
        let (x, y, n, t) = if i < 4 {
            let b = ends[i];
            stuck(b.incoming_tangent_m_s, b.outgoing_tangent_m_s)?;
            if b.sticking != (loads[i] > 0.) {
                return Err("incorrect corner grip at impact".into());
            }
            let ft = vec(b.tangential_impulse_ns);
            if !ft.is_finite() || ft.z != 0. || ft.length() > c.mu * loads[i] + 1e-9 {
                return Err("invalid corner friction".into());
            }
            sum += ft;
            loss -= 0.5
                * (point.normal_impulse_ns * (point.incoming_speed_m_s + point.outgoing_speed_m_s)
                    + ft.dot(vec(b.incoming_tangent_m_s) + vec(b.outgoing_tangent_m_s)));
            (SOLE[i][0], SOLE[i][1], loads[i], ft)
        } else {
            (0., j.side * W, j.j.y, vec(h.tangential_impulse_ns))
        };
        if !point.effective_mass_kg.is_finite() || point.effective_mass_kg <= 0. {
            return Err("invalid contact mass".into());
        }
        let arm = c.rotation() * DVec3::new(x, y, -HZ);
        let world = c.world(j.before.q.x, HZ) + arm;
        check("impact point (m)", world.distance(vec(point.point_m)), 1e-9)?;
        check("impact time (s)", point.time_s - j.time, 1e-10)?;
        check("normal impulse (N s)", point.normal_impulse_ns - n, 1e-9)?;
        check(
            "incoming normal speed (m/s)",
            point.incoming_speed_m_s - (j.before.v.y + y * j.before.v.z),
            1e-9,
        )?;
        check(
            "outgoing normal speed (m/s)",
            point.outgoing_speed_m_s - (j.after.v.y + y * j.after.v.z),
            1e-9,
        )?;
        check(
            "ground moment (N m s)",
            vec(point.angular_impulse_nms).distance(arm.cross(n * DVec3::Z + t)),
            1e-9,
        )?;
    }
    check("summed traction (N s)", sum.distance(tangent), 1e-9)?;
    check(
        "impact friction (N s)",
        vec(h.tangential_impulse_ns).distance(tangent),
        1e-9,
    )?;
    check(
        "normal effective mass (kg)",
        total.effective_mass_kg - (1. / M + W * W / I).recip(),
        1e-8,
    )?;
    let dv = j.after.v - j.before.v;
    let pin = -ML * c.world(dv.x - (HZ + A + B - H) * dv.z, dv.y);
    let couple =
        IF * dv.z * c.roll_axis() - vec(total.angular_impulse_nms) - (A * DVec3::Z).cross(pin);
    check(
        "pin impulse (N s)",
        pin.distance(vec(h.strike.hinge_impulse_ns)),
        1e-9,
    )?;
    check(
        "pin couple (N m s)",
        couple.distance(vec(h.strike.hinge_angular_impulse_nms)),
        1e-9,
    )?;
    let expected_loss_j = j.before.energy() - j.after.energy();
    check("impact loss (J)", loss - expected_loss_j, 1e-9)?;
    Ok(Some(Landing {
        tick_end_ns: ns,
        resolved_impact: total,
        sole,
        expected_time_s: j.time,
        expected_normal_impulse_ns: j.j.y,
        expected_corner_impulses_ns: loads,
        tangential_impulse_ns: h.tangential_impulse_ns,
        expected_tangential_impulse_ns: tangent.into(),
        hinge_impulse_ns: h.strike.hinge_impulse_ns,
        hinge_angular_impulse_nms: h.strike.hinge_angular_impulse_nms,
        energy_loss_j: loss,
        expected_loss_j,
    }))
}
