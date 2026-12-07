// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use traction::{Jump, Law, Totals};

#[derive(Serialize)]
pub(super) struct Traction {
    #[serde(flatten)]
    pub normal: Support,
    pub tangential_impulse_ns: [f64; 3],
    pub tangential_force_n: [f64; 3],
    pub slip_velocity_m_s: [f64; 3],
    pub expected_slip_velocity_m_s: [f64; 3],
    pub sticking: bool,
    pub expected_sticking: bool,
    pub friction_loss_j: f64,
    pub slip_distance_m: f64,
    pub expected_tangential_impulse_ns: [f64; 3],
    pub expected_tangential_force_n: [f64; 3],
    pub expected_friction_loss_j: f64,
    pub expected_slip_distance_m: f64,
}
fn along(x: f64) -> [f64; 3] {
    [x, 0., 0.]
}
fn horizontal(name: &str, v: [f64; 3], expected: f64, tolerance: f64) -> Result<()> {
    check(
        name,
        DVec3::from(v).distance(expected * DVec3::X),
        tolerance,
    )
}
pub(super) fn smooth(mu: f64, a: AnkleSupport, law: Law, sums: Totals) -> Result<Traction> {
    if a.sticking != (law.direction == 0.) || a.slip_distance_m < 0. || a.friction_loss_j < 0. {
        return Err("invalid friction state or negative dissipation".into());
    }
    horizontal("contact slip (m/s)", a.slip_velocity_m_s, law.slip, 1e-9)?;
    horizontal("traction (N)", a.tangential_force_n, law.tangent, 1e-8)?;
    horizontal(
        "smooth traction impulse (N s)",
        a.tangential_impulse_ns,
        sums.traction,
        1e-9,
    )?;
    check(
        "slip distance (m)",
        a.slip_distance_m - sums.distance,
        1e-10,
    )?;
    check("friction loss (J)", a.friction_loss_j - sums.loss, 1e-9)?;
    let limit = mu * a.corner_forces_n.iter().sum::<f64>();
    let force = a.tangential_force_n[0];
    if a.sticking {
        check(
            "stuck contact velocity (m/s)",
            a.slip_velocity_m_s[0],
            1e-10,
        )?;
        check(
            "force beyond static limit (N)",
            (force.abs() - limit).max(0.),
            1e-8,
        )?;
    } else {
        check(
            "sliding Coulomb force (N)",
            force + law.direction * limit,
            1e-8,
        )?;
    }
    Ok(Traction {
        normal: a.into(),
        tangential_impulse_ns: a.tangential_impulse_ns,
        tangential_force_n: a.tangential_force_n,
        slip_velocity_m_s: a.slip_velocity_m_s,
        sticking: a.sticking,
        expected_sticking: law.direction == 0.,
        expected_slip_velocity_m_s: along(law.slip),
        friction_loss_j: a.friction_loss_j,
        slip_distance_m: a.slip_distance_m,
        expected_tangential_impulse_ns: along(sums.traction),
        expected_tangential_force_n: along(law.tangent),
        expected_friction_loss_j: sums.loss,
        expected_slip_distance_m: sums.distance,
    })
}

#[derive(Serialize)]
pub(super) struct Landing {
    pub tick_end_ns: u64,
    pub resolved_impact: Impact,
    pub sole: [Impact; 4],
    pub tangential_impulse_ns: [f64; 3],
    pub incoming_tangent_m_s: [f64; 3],
    pub outgoing_tangent_m_s: [f64; 3],
    pub sticking: bool,
    pub expected_sticking: bool,
    pub expected_time_s: f64,
    pub expected_corner_impulses_ns: [f64; 4],
    pub expected_tangential_impulse_ns: [f64; 3],
    pub energy_loss_j: f64,
    pub expected_loss_j: f64,
    pub hinge_impulse_ns: [f64; 3],
    pub expected_hinge_impulse_ns: [f64; 3],
}
pub(super) fn jump(
    c: Case,
    ns: u64,
    h: MovingAnkleStep,
    expected: Option<Jump>,
) -> Result<Option<Landing>> {
    let (e, hit, ends) = match (expected, h.strike.impact, h.sole, h.edge) {
        (None, None, None, None)
            if h.strike == Default::default()
                && h.tangential_impulse_ns == [0.; 3]
                && h.incoming_tangent_m_s == [0.; 3]
                && h.outgoing_tangent_m_s == [0.; 3]
                && !h.sticking =>
        {
            return Ok(None);
        }
        (Some(e), Some(hit), Some(ends), None) => (e, hit, ends),
        _ => return Err("missing, extra or incomplete return".into()),
    };
    let start = ns - c.step();
    let total = Impact::new(hit, start);
    let sole = ends.map(|p| Impact::new(p.impact, start));
    let expected_corner_impulses_ns = std::array::from_fn(|i| e.law.state.impulse[i % 2] / 2.);
    let j = e.law.state.impulse.element_sum();
    let center = HX * (e.law.state.impulse.y - e.law.state.impulse.x) / j;
    let mut loss = 0.;
    let mut tangent_sum = DVec3::ZERO;
    // A sticking traction split is not unique. Check the resultant,
    // each Coulomb disk and all four measured moments and velocities.
    for (i, p) in sole.iter().chain([&total]).enumerate() {
        let (x, y, load, t, before, after, stick) = if i < 4 {
            let b = ends[i];
            tangent_sum += DVec3::from(b.tangential_impulse_ns);
            (
                SOLE[i][0],
                SOLE[i][1],
                expected_corner_impulses_ns[i],
                b.tangential_impulse_ns,
                b.incoming_tangent_m_s,
                b.outgoing_tangent_m_s,
                b.sticking,
            )
        } else {
            (
                center,
                0.,
                j,
                h.tangential_impulse_ns,
                h.incoming_tangent_m_s,
                h.outgoing_tangent_m_s,
                h.sticking,
            )
        };
        if !p.effective_mass_kg.is_finite()
            || p.effective_mass_kg <= 0.
            || stick != (e.law.direction == 0.)
        {
            return Err("invalid return mass or grip mode".into());
        }
        let tangent = DVec3::from(t);
        if !tangent.is_finite() || tangent.z != 0. || tangent.length() > c.mu * load + 1e-9 {
            return Err("return friction outside Coulomb disk".into());
        }
        if !stick {
            horizontal(
                "sliding impulse (N s)",
                t,
                -e.law.direction * c.mu * load,
                1e-9,
            )?;
        }
        horizontal("incoming slip (m/s)", before, e.before.slip(None), 1e-9)?;
        horizontal("outgoing slip (m/s)", after, e.after.slip(None), 1e-9)?;
        check("return time (s)", p.time_s - e.time, 1e-10)?;
        check("return impulse (N s)", p.normal_impulse_ns - load, 1e-9)?;
        check(
            "pressure point (m)",
            DVec3::from(p.point_m).distance(DVec3::new(e.before.f.x + x, y, 0.)),
            1e-9,
        )?;
        let moment = DVec3::new(x, y, -HZ).cross(tangent + load * DVec3::Z);
        check(
            "ground angular impulse (N m s)",
            DVec3::from(p.angular_impulse_nms).distance(moment),
            1e-9,
        )?;
        check(
            "closing speed (m/s)",
            p.incoming_speed_m_s - (e.before.vf.y - x * e.before.vf.z),
            1e-9,
        )?;
        check("plastic release speed (m/s)", p.outgoing_speed_m_s, 1e-9)?;
        if i < 4 {
            loss -= 0.5
                * (p.normal_impulse_ns * (p.incoming_speed_m_s + p.outgoing_speed_m_s)
                    + tangent.dot(DVec3::from(before) + DVec3::from(after)));
        }
    }
    check(
        "sum of corner tractions (N s)",
        tangent_sum.distance(h.tangential_impulse_ns.into()),
        1e-9,
    )?;
    horizontal(
        "return traction (N s)",
        h.tangential_impulse_ns,
        e.law.tangent,
        1e-9,
    )?;
    let pin = DVec3::new(e.law.pin.x, 0., e.law.pin.y);
    check(
        "hinge impulse (N s)",
        pin.distance(h.strike.hinge_impulse_ns.into()),
        1e-9,
    )?;
    check(
        "hinge couple (N m s)",
        DVec3::from(h.strike.hinge_angular_impulse_nms).length(),
        1e-9,
    )?;
    check(
        "incoming rate (rad/s)",
        h.strike.incoming_rate_rad_s - (e.before.vf.z - e.before.vl.z),
        1e-8,
    )?;
    check(
        "outgoing rate (rad/s)",
        h.strike.outgoing_rate_rad_s - (e.after.vf.z - e.after.vl.z),
        1e-8,
    )?;
    let expected_loss_j = e.before.energy() - e.after.energy();
    check("return loss (J)", loss - expected_loss_j, 1e-9)?;
    Ok(Some(Landing {
        tick_end_ns: ns,
        resolved_impact: total,
        sole,
        expected_time_s: e.time,
        expected_corner_impulses_ns,
        energy_loss_j: loss,
        expected_loss_j,
        hinge_impulse_ns: h.strike.hinge_impulse_ns,
        expected_hinge_impulse_ns: pin.into(),
        tangential_impulse_ns: h.tangential_impulse_ns,
        expected_tangential_impulse_ns: along(e.law.tangent),
        incoming_tangent_m_s: h.incoming_tangent_m_s,
        outgoing_tangent_m_s: h.outgoing_tangent_m_s,
        sticking: h.sticking,
        expected_sticking: e.law.direction == 0.,
    }))
}
