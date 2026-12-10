// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Plastic landing on the opposite edge. Independently project the incoming
//! motion onto the two motions allowed by the next pivot, then reconstruct
//! the ground wrench from the change in whole-system momentum.
use super::*;
use edge::inertia;
#[derive(Clone, Copy, Serialize)]
pub(crate) struct Strike {
    pub time_s: f64,
    pub point_m: [f64; 3],
    pub normal_impulse_ns: f64,
    pub tangential_impulse_ns: [f64; 3],
    pub corner_impulses_ns: [f64; 4],
    pub corner_tangential_impulses_ns: [[f64; 3]; 4],
    pub incoming_normal_m_s: [f64; 4],
    pub outgoing_normal_m_s: [f64; 4],
    pub hinge_impulse_ns: [f64; 3],
    pub hinge_angular_impulse_nms: [f64; 3],
    pub incoming_rate_rad_s: f64,
    pub outgoing_rate_rad_s: f64,
    pub energy_loss_j: f64,
}
#[derive(Default)]
struct Momentum {
    linear: DVec3,
    angular: DVec3,
    hinge: f64,
    kinetic: f64,
}
fn momentum(c: Case, s: State, mid: DVec3, axis: DVec3) -> Momentum {
    let mut total = Momentum::default();
    for (i, (p, v, q, w)) in s.bodies(c).into_iter().enumerate() {
        let (mass, h) = [(MF, FOOT), (ML, LEG)][i];
        let spin = inertia(mass, h, q, w);
        total.linear += mass * v;
        total.angular += spin + (p - mid).cross(mass * v);
        total.kinetic += 0.5 * (mass * v.length_squared() + w.dot(spin));
        if i == 1 {
            let link = c.leg_arm() * (q * DVec3::Z);
            total.hinge = axis.dot(spin + link.cross(mass * v));
        }
    }
    total
}
pub(crate) fn project(c: Case, old: State, time_s: f64) -> Result<(State, Strike)> {
    let [(p, v, q, w), (_, leg_v, leg_q, leg_w)] = old.bodies(c);
    let (x, y) = (q * DVec3::X, q * DVec3::Y);
    let mut next = old;
    next.side = -old.side;
    let mid = p + q * DVec3::new(0., W * next.side, -HZ);
    next.q.x = mid.x;
    next.q.y = mid.y;
    // The impulse has zero moment about the new edge. An ideal joint
    // transmits no couple along its axis. Both projected momenta survive.
    let before = momentum(c, old, mid, y);
    let col = |r, u| {
        let mut unit = next;
        unit.rate = r;
        unit.v.z = u;
        let a = momentum(c, unit, mid, y);
        [x.dot(a.angular), a.hinge]
    };
    let [a, d] = col(1., 0.);
    let [b, e] = col(0., 1.);
    let [roll, pitch] = linear::solve([[a, b, x.dot(before.angular)], [d, e, before.hinge]])?;
    next.rate = roll;
    next.v.z = pitch;
    let after = momentum(c, next, mid, y);
    let force = after.linear - before.linear;
    let torque = after.angular - before.angular;
    let split = |net: f64, diff: f64| [0.5 * (net - diff), 0.5 * (net + diff)];
    let n = split(force.z, -torque.dot(y) / HX);
    let t = split(force.dot(y), torque.z / HX);
    if n.iter().any(|v| *v <= 0.) || next.side * roll >= 0. {
        return Err("reference requires lift onto the new edge".into());
    }
    let along = edge::split(c.mu, n, t, force.dot(x))?;
    let mut impulse = [DVec3::ZERO; 4];
    for (j, i) in next.corners().into_iter().enumerate() {
        impulse[i] = n[j] * DVec3::Z + t[j] * y + along[j] * x;
        next.angular += (p + q * DVec3::from(SOLE[i])).cross(impulse[i]);
    }
    let [(_, u, _, spin), (_, leg_u, _, leg_spin)] = next.bodies(c);
    let hinge = ML * (leg_v - leg_u);
    let arm = leg_q * DVec3::Z * c.leg_arm();
    let couple = inertia(ML, LEG, leg_q, leg_w - leg_spin) + arm.cross(hinge);
    let incoming = SOLE.map(|r| (v + w.cross(q * DVec3::from(r))).z);
    let outgoing = SOLE.map(|r| (u + spin.cross(q * DVec3::from(r))).z);
    let loss = before.kinetic - after.kinetic;
    check(
        "plastic work",
        loss + 0.5 * force.z * incoming[next.corners()[0]],
        1e-11,
    )?;
    Ok((
        next,
        Strike {
            time_s,
            point_m: (mid + HX * x * (n[1] - n[0]) / force.z).to_array(),
            normal_impulse_ns: force.z,
            tangential_impulse_ns: force.with_z(0.).to_array(),
            corner_impulses_ns: impulse.map(|f| f.z),
            corner_tangential_impulses_ns: impulse.map(|f| f.with_z(0.).to_array()),
            incoming_normal_m_s: incoming,
            outgoing_normal_m_s: outgoing,
            hinge_impulse_ns: hinge.to_array(),
            hinge_angular_impulse_nms: couple.to_array(),
            incoming_rate_rad_s: -old.v.z,
            outgoing_rate_rad_s: -pitch,
            energy_loss_j: loss,
        },
    ))
}

#[derive(Default, Serialize)]
pub(crate) struct Pair {
    pub impact: Option<Strike>,
    pub expected_impact: Option<Strike>,
}
impl Strike {
    fn verify(self, c: Case, r: &Interval, h: MovingAnkleStep) -> Result<Self> {
        let s = h.strike;
        let a = s.impact.ok_or("missing return")?;
        let sole = h.sole.ok_or("return requires four corner records")?;
        if h.support.is_some()
            || h.edge.is_some()
            || h.liftoff_time_s.is_some()
            || h.airborne_duration_s != 0.
            || h.motor_work_j != 0.
            || h.mean_hinge_force_n != [0.; 3]
            || !h.sticking
            || !(a.time_s >= 0. && r.anchor.is_none_or(|v| a.time_s > v) && a.time_s <= r.duration)
        {
            return Err("invalid instantaneous return".into());
        }
        let q = DQuat::from_rotation_z(r.end.q.w);
        let center = DVec3::new(r.end.q.x, r.end.q.y, 0.) + q * DVec3::new(0., -r.end.side * W, HZ);
        let mut moment = DVec3::ZERO;
        let distance = |u: [f64; 3], v: [f64; 3]| DVec3::from(u).distance(v.into());
        for (i, contact) in sole.iter().enumerate() {
            let b = contact.impact;
            let loaded = self.corner_impulses_ns[i] > 0.;
            let t = DVec3::from(contact.tangential_impulse_ns);
            let n = b.normal_impulse_ns;
            if loaded != contact.sticking
                || b.time_s != a.time_s
                || n < 0.
                || t.z != 0.
                || t.length() > c.mu * n + 1e-11
                || (!loaded && (n != 0. || t != DVec3::ZERO))
                || !b.effective_mass_kg.is_finite()
                || b.effective_mass_kg <= 0.
            {
                return Err("invalid corner impact".into());
            }
            let arm = q * DVec3::from(SOLE[i]);
            let m = arm.cross(t.with_z(n));
            moment += m;
            check(
                "landing point",
                (center + arm).distance(b.point_m.into()),
                1e-9,
            )?;
            check(
                "landing moment",
                m.distance(b.angular_impulse_nms.into()),
                1e-10,
            )?;
            check("normal strike", n - self.corner_impulses_ns[i], 1e-9)?;
            check(
                "tangent strike",
                t.distance(self.corner_tangential_impulses_ns[i].into()),
                1e-9,
            )?;
            check(
                "before return",
                b.incoming_speed_m_s - self.incoming_normal_m_s[i],
                1e-9,
            )?;
            check(
                "after return",
                b.outgoing_speed_m_s - self.outgoing_normal_m_s[i],
                1e-9,
            )?;
            for v in [contact.incoming_tangent_m_s, contact.outgoing_tangent_m_s] {
                check("corner slip", DVec3::from(v).length(), 1e-10)?;
            }
        }
        if !a.effective_mass_kg.is_finite()
            || a.effective_mass_kg <= 0.
            || h.tangential_impulse_ns[2] != 0.
        {
            return Err("invalid aggregate impact".into());
        }
        check("return time", a.time_s - self.time_s, 1e-10)?;
        check("return center", distance(a.point_m, self.point_m), 1e-9)?;
        check(
            "return moment",
            moment.distance(a.angular_impulse_nms.into()),
            1e-10,
        )?;
        check(
            "normal impulse",
            a.normal_impulse_ns - self.normal_impulse_ns,
            1e-9,
        )?;
        check(
            "traction impulse",
            distance(h.tangential_impulse_ns, self.tangential_impulse_ns),
            1e-9,
        )?;
        check(
            "incoming speed",
            a.incoming_speed_m_s - self.incoming_normal_m_s[r.end.corners()[0]],
            1e-9,
        )?;
        check("outgoing speed", a.outgoing_speed_m_s, 1e-10)?;
        for v in [h.incoming_tangent_m_s, h.outgoing_tangent_m_s] {
            check("return slip", DVec3::from(v).length(), 1e-10)?;
        }
        check(
            "hinge impulse",
            distance(s.hinge_impulse_ns, self.hinge_impulse_ns),
            1e-9,
        )?;
        check(
            "hinge couple",
            distance(s.hinge_angular_impulse_nms, self.hinge_angular_impulse_nms),
            1e-9,
        )?;
        check(
            "incoming rate",
            s.incoming_rate_rad_s - self.incoming_rate_rad_s,
            1e-9,
        )?;
        check(
            "outgoing rate",
            s.outgoing_rate_rad_s - self.outgoing_rate_rad_s,
            1e-9,
        )?;
        let loss = -0.5 * a.normal_impulse_ns * a.incoming_speed_m_s;
        check("impact work", loss - self.energy_loss_j, 1e-10)?;
        Ok(Self {
            time_s: a.time_s,
            point_m: a.point_m,
            normal_impulse_ns: a.normal_impulse_ns,
            tangential_impulse_ns: h.tangential_impulse_ns,
            corner_impulses_ns: sole.map(|v| v.impact.normal_impulse_ns),
            corner_tangential_impulses_ns: sole.map(|v| v.tangential_impulse_ns),
            incoming_normal_m_s: sole.map(|v| v.impact.incoming_speed_m_s),
            outgoing_normal_m_s: sole.map(|v| v.impact.outgoing_speed_m_s),
            hinge_impulse_ns: s.hinge_impulse_ns,
            hinge_angular_impulse_nms: s.hinge_angular_impulse_nms,
            incoming_rate_rad_s: s.incoming_rate_rad_s,
            outgoing_rate_rad_s: s.outgoing_rate_rad_s,
            energy_loss_j: loss,
        })
    }
}
pub(crate) fn compare(c: Case, r: &Interval, h: Option<MovingAnkleStep>) -> Result<Pair> {
    let impact = match (r.rebound, h) {
        (Some(expected), Some(actual)) => Some(expected.verify(c, r, actual)?),
        (None, None) => None,
        _ => return Err("missing or unexpected sole strike".into()),
    };
    Ok(Pair {
        impact,
        expected_impact: r.rebound,
    })
}
