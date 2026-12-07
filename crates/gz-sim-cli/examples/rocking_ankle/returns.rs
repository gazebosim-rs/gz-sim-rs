// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Independent maximal-coordinate solution in the sagittal plane.
use super::*;
use glam::{DMat2, DVec2, DVec4};
use reference::{IF, IL, MF, ML};

pub(super) struct Reference {
    pub state: Planar,
    pub work: f64,
    lifted: Option<usize>,
}
#[derive(Clone, Copy)]
pub(super) struct Jump {
    pub(super) time: f64,
    before: Planar,
    after: Planar,
    pin: DVec2,
    pub(super) impulse: DVec2,
}
impl Planar {
    // Continue on the planted edge until the raised edge closes. Switching
    // constraints inside an RK stage would smear the impulse into the load.
    fn on_edge(self, torque: f64, raised: usize, h: f64) -> Self {
        let rhs = |s: Self| s.solve(torque, Some(raised));
        let a = rhs(self);
        let b = rhs(self.plus(h / 2., a));
        let c = rhs(self.plus(h / 2., b));
        let d = rhs(self.plus(h, c));
        self.plus(h / 6., a)
            .plus(h / 3., b)
            .plus(h / 3., c)
            .plus(h / 6., d)
    }
    // M(v+ - v-) = J' p and J v+ = 0. Both pin rows and both end
    // velocities close. Left/right symmetry halves each end impulse.
    fn jump(self, time: f64) -> Jump {
        let (solution, pin) = self.constrain(self.vf, self.vl, DVec4::ZERO, None);
        let after = Self {
            vf: solution.vf,
            vl: solution.vl,
            ..self
        };
        Jump {
            time,
            before: self,
            after,
            pin,
            impulse: solution.impulse,
        }
    }
    // At the return the sole is horizontal. Apply a unit normal impulse
    // at the load center, projecting *only* the two bilateral pin rows.
    fn effective_mass(self, x: f64) -> f64 {
        let f = DVec2::new(A, 0.);
        let l = B * DVec2::new(-self.l.z.cos(), self.l.z.sin());
        let pin = DMat2::IDENTITY * (1. / MF + 1. / ML)
            + DMat2::from_cols(f * f.x, f * f.y) / IF
            + DMat2::from_cols(l * l.x, l * l.y) / IL;
        let bias = DVec2::Y / MF - x * f / IF;
        (1. / MF + x * x / IF - bias.dot(pin.inverse() * bias)).recip()
    }
}

impl Reference {
    pub fn new() -> Self {
        Self {
            state: Planar::rest(),
            work: 0.,
            lifted: None,
        }
    }
    pub fn advance(&mut self, c: Case, ns: u64, max_step: f64) -> Result<Option<Jump>> {
        let dt = c.step() as f64 * 1e-9;
        let torque = c.effort(ns);
        let mut s = self.state;
        let angle = s.f.z - s.l.z;
        s.impulse = DVec2::ZERO;
        let mut impact = None;
        if self.lifted.is_none() {
            let loads = s.solve(torque, None).impulse;
            self.lifted = (0..2).find(|&i| loads[i] < -1e-9);
        }
        if let Some(i) = self.lifted {
            // Compare corner heights to cancel common vertical integration drift.
            let gap = |x: Planar| {
                let ends = x.corners();
                ends[i].y - ends[1 - i].y
            };
            let n = (dt / max_step).ceil() as u32;
            let h = dt / f64::from(n);
            for k in 0..n {
                let next = s.on_edge(torque, i, h);
                if gap(next) > 0. {
                    s = next;
                    continue;
                }
                let (mut lo, mut hi) = (0., h);
                for _ in 0..42 {
                    let mid = (lo + hi) / 2.;
                    if gap(s.on_edge(torque, i, mid)) > 0. {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let t = f64::from(k) * h + hi;
                let jump = s
                    .on_edge(torque, i, hi)
                    .jump((ns - c.step()) as f64 * 1e-9 + t);
                if jump.impulse.min_element() <= 0. {
                    return Err("bilateral return would require a tensile load".into());
                }
                s = jump.after;
                let before = s.impulse;
                s.advance(dt - t, torque, max_step);
                s.impulse += before;
                self.lifted = None;
                impact = Some(jump);
                break;
            }
        } else {
            s.advance(dt, torque, max_step);
        }
        self.work += torque * (s.f.z - s.l.z - angle);
        self.state = s;
        Ok(impact)
    }
}
#[derive(Serialize)]
pub(super) struct Landing {
    pub tick_end_ns: u64,
    pub resolved_impact: Impact,
    pub sole: [Impact; 4],
    pub expected_time_s: f64,
    pub expected_corner_impulses_ns: [f64; 4],
    pub energy_loss_j: f64,
    pub expected_loss_j: f64,
    hinge_impulse_ns: [f64; 3],
    expected_hinge_impulse_ns: [f64; 3],
}
pub(super) fn compare(
    c: Case,
    ns: u64,
    h: MovingAnkleStep,
    expected: Option<Jump>,
) -> Result<Option<Landing>> {
    if h.sticking || h.tangential_impulse_ns != [0.; 3] {
        return Err("unexpected friction".into());
    }
    let (e, hit, ends) = match (expected, h.strike.impact, h.sole, h.edge) {
        (None, None, None, None) if h.strike == Default::default() => return Ok(None),
        (Some(e), Some(hit), Some(ends), None) => (e, hit, ends),
        _ => return Err("missing, extra or incomplete return".into()),
    };
    let start = ns - c.step();
    let total = Impact::new(hit, start);
    let sole = ends.map(|p| Impact::new(p.impact, start));
    let expected_corner_impulses_ns = std::array::from_fn(|i| e.impulse[i % 2] / 2.);
    let j = e.impulse.element_sum();
    let center = HX * (e.impulse.y - e.impulse.x) / j;
    let mut loss = 0.;
    for (i, p) in sole.iter().chain([&total]).enumerate() {
        let (x, y, load) = if i < 4 {
            if ends[i].sticking || ends[i].tangential_impulse_ns != [0.; 3] {
                return Err("friction at a corner".into());
            }
            loss -= 0.5 * p.normal_impulse_ns * (p.incoming_speed_m_s + p.outgoing_speed_m_s);
            (SOLE[i][0], SOLE[i][1], expected_corner_impulses_ns[i])
        } else {
            (center, 0., j)
        };
        if !p.effective_mass_kg.is_finite() || p.effective_mass_kg <= 0. {
            return Err("invalid contact mass".into());
        }
        check("return time (s)", p.time_s - e.time, 1e-10)?;
        check("return impulse (N s)", p.normal_impulse_ns - load, 1e-9)?;
        check(
            "pressure point (m)",
            DVec3::from(p.point_m).distance(DVec3::new(e.before.f.x + x, y, 0.)),
            1e-9,
        )?;
        check(
            "ground angular impulse (N m s)",
            DVec3::from(p.angular_impulse_nms).distance(load * DVec3::new(y, -x, 0.)),
            1e-9,
        )?;
        check(
            "closing speed (m/s)",
            p.incoming_speed_m_s - (e.before.vf.y - x * e.before.vf.z),
            1e-9,
        )?;
        check("plastic release speed (m/s)", p.outgoing_speed_m_s, 1e-9)?;
    }
    check(
        "mass at load center (kg)",
        total.effective_mass_kg - e.before.effective_mass(center),
        1e-8,
    )?;
    let pin = DVec3::new(e.pin.x, 0., e.pin.y);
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
    check("jump loss (J)", loss - expected_loss_j, 1e-9)?;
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
    }))
}
