// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Validate the three disjoint parts of each measured load: sustained
//! support, resolved impacts and the infinite remainder.
use super::*;

#[derive(Serialize)]
pub(super) struct Tail {
    pub tick_end_ns: u64,
    pub duration_s: f64,
    pub normal_impulse_ns: f64,
    pub corner_impulses_ns: [f64; 4],
    pub tangential_impulse_ns: [f64; 3],
    pub energy_loss_j: f64,
}
#[derive(Default, Serialize)]
pub(super) struct Settlement {
    pub settled_time_s: Option<f64>,
    pub expected_settled_time_s: Option<f64>,
    pub tail: Option<Tail>,
    pub expected_tail: Option<Tail>,
}
impl Settlement {
    pub fn require_rest(&self, c: Case) -> Result<()> {
        if self.settled_time_s.is_some() != (c.mu > LIMIT) {
            return Err("incorrect settlement count".into());
        }
        Ok(())
    }
    pub fn validate(
        &mut self,
        c: Case,
        ns: u64,
        h: &MovingAnkleSequence,
        events: &train::Events,
        returns: &mut Vec<Landing>,
    ) -> Result<f64> {
        let start = (ns - c.step()) as f64 * 1e-9;
        let dt = c.step() as f64 * 1e-9;
        let a = h.support.ok_or("missing support")?;
        if !h.liftoff_times_s.is_empty()
            || h.airborne_duration_s != 0.
            || h.motor_work_j != 0.
            || a.motor_work_j != 0.
            || h.impact_losses_j.len() != h.impacts.len()
        {
            return Err("unexpected flight, work or loss count".into());
        }
        let expected = events.tail(c, ns, h.impacts.len())?;
        let mut normal = 0.;
        let mut corners = a.corner_impulses_ns;
        let mut tangent = DVec3::from(a.tangential_impulse_ns);
        let mut loss = 0.;
        let mut last = 0.;
        for (i, &strike) in h.impacts.iter().enumerate() {
            let time = strike.strike.impact.ok_or("missing strike")?.time_s;
            if time <= last
                || time > dt
                || strike.support.is_some()
                || strike.liftoff_time_s.is_some()
                || strike.airborne_duration_s != 0.
                || strike.motor_work_j != 0.
                || strike.mean_hinge_force_n != [0.; 3]
                || h.impact_losses_j[i] < 0.
            {
                return Err("invalid event interval or load".into());
            }
            last = time;
            let item =
                measure::impact(c, ns, strike, Some(events.jumps[i]))?.ok_or("empty return")?;
            check(
                "explicit jump loss (J)",
                h.impact_losses_j[i] - item.energy_loss_j,
                1e-10,
            )?;
            loss += h.impact_losses_j[i];
            normal += item.resolved_impact.normal_impulse_ns;
            tangent += DVec3::from(item.tangential_impulse_ns);
            for (total, p) in corners.iter_mut().zip(item.sole) {
                *total += p.normal_impulse_ns;
            }
            returns.push(item);
        }
        match (h.tail, h.settled_time_s, expected, events.settled) {
            (Some(t), Some(done), Some(e), Some(limit))
                if self.tail.is_none() && done > last && done <= dt =>
            {
                check("rest time (s)", start + done - limit, 1e-9)?;
                check("tail span (s)", t.duration_s - (done - last), 1e-12)?;
                check("tail duration (s)", t.duration_s - e.duration_s, 1e-9)?;
                check(
                    "tail normal (N s)",
                    t.normal_impulse_ns - e.normal_impulse_ns,
                    1e-9,
                )?;
                check(
                    "tail friction (N s)",
                    DVec3::from(t.tangential_impulse_ns).distance(e.tangential_impulse_ns.into()),
                    1e-9,
                )?;
                check("tail energy (J)", t.energy_loss_j - e.energy_loss_j, 1e-11)?;
                for (i, n) in corners.iter_mut().enumerate() {
                    check(
                        "tail corner (N s)",
                        t.corner_impulses_ns[i] - e.corner_impulses_ns[i],
                        1e-9,
                    )?;
                    *n += t.corner_impulses_ns[i];
                }
                normal += t.normal_impulse_ns;
                tangent += DVec3::from(t.tangential_impulse_ns);
                loss += t.energy_loss_j;
                self.settled_time_s = Some(start + done);
                self.expected_settled_time_s = Some(limit);
                self.tail = Some(Tail {
                    tick_end_ns: ns,
                    duration_s: t.duration_s,
                    normal_impulse_ns: t.normal_impulse_ns,
                    corner_impulses_ns: t.corner_impulses_ns,
                    tangential_impulse_ns: t.tangential_impulse_ns,
                    energy_loss_j: t.energy_loss_j,
                });
                self.expected_tail = Some(e);
            }
            (None, None, None, None) => {}
            _ => return Err("missing, repeated or unexpected settlement".into()),
        }
        check("summed impact loss (J)", h.impact_loss_j - loss, 1e-10)?;
        for (x, y) in h.corner_impulses_ns.into_iter().zip(corners) {
            check("whole corner impulse (N s)", x - y, 1e-9)?;
        }
        let expected = tangent + (normal + a.normal_impulse_ns) * DVec3::Z;
        check(
            "whole reaction (N s)",
            expected.distance(h.total_ground_impulse_ns.into()),
            1e-9,
        )?;
        Ok(normal)
    }
}
