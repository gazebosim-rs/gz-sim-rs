// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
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
