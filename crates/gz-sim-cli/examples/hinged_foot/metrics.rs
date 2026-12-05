// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    DVec3::from(a).distance(b.into())
}

impl Impact {
    fn verify(&self, h: BoxPlaneImpact, start: u64) -> Result<Impact> {
        let time_s = start as f64 * 1e-9 + h.time_s;
        check("impact time (s)", time_s - self.time_s, 1e-11)?;
        for (name, err) in [
            ("contact point (m)", distance(h.point_m, self.point_m)),
            (
                "effective mass (kg)",
                h.effective_mass_kg - self.effective_mass_kg,
            ),
            (
                "ground impulse (N s)",
                h.normal_impulse_ns - self.normal_impulse_ns,
            ),
            (
                "angular impulse (N m s)",
                distance(h.angular_impulse_nms, self.angular_impulse_nms),
            ),
            (
                "incoming speed (m/s)",
                h.incoming_speed_m_s - self.incoming_speed_m_s,
            ),
            (
                "outgoing speed (m/s)",
                h.outgoing_speed_m_s - self.outgoing_speed_m_s,
            ),
        ] {
            check(name, err, 1e-9)?;
        }
        Ok(Self {
            time_s,
            point_m: h.point_m,
            effective_mass_kg: h.effective_mass_kg,
            normal_impulse_ns: h.normal_impulse_ns,
            angular_impulse_nms: h.angular_impulse_nms,
            incoming_speed_m_s: h.incoming_speed_m_s,
            outgoing_speed_m_s: h.outgoing_speed_m_s,
        })
    }
}

impl Reference {
    pub(super) fn free_event(
        &self,
        start: u64,
        hit: Option<BoxPlaneImpact>,
    ) -> Result<Option<Impact>> {
        match (start == self.c.hit_ns, hit) {
            (true, Some(h)) => Ok(Some(self.free.verify(h, start)?)),
            (false, None) => Ok(None),
            _ => Err("missing or additional free strike".into()),
        }
    }
    pub(super) fn event(&self, end: u64, h: HingedBoxStep) -> Result<Option<Strike>> {
        let step = self.c.step_ns();
        let ground = match (self.lands(end), h.impact) {
            (true, Some(i)) if (0.0..=step as f64 * 1e-9).contains(&i.time_s) => i,
            (false, None) if h == HingedBoxStep::default() => return Ok(None),
            _ => return Err(format!("missing or extra ankle reaction at {end} ns: {h:?}").into()),
        };
        let s = self.strike;
        let impact = s.impact.verify(ground, end - step)?;
        for (name, error) in [
            (
                "bearing impulse (N s)",
                distance(h.hinge_impulse_ns, s.hinge_impulse_ns),
            ),
            (
                "bearing couple (N m s)",
                distance(h.hinge_angular_impulse_nms, s.hinge_angular_impulse_nms),
            ),
            (
                "incoming rate (rad/s)",
                h.incoming_rate_rad_s - s.incoming_rate_rad_s,
            ),
            (
                "outgoing rate (rad/s)",
                h.outgoing_rate_rad_s - s.outgoing_rate_rad_s,
            ),
        ] {
            check(name, error, 1e-9)?;
        }
        Ok(Some(Strike {
            impact,
            hinge_impulse_ns: h.hinge_impulse_ns,
            hinge_angular_impulse_nms: h.hinge_angular_impulse_nms,
            incoming_rate_rad_s: h.incoming_rate_rad_s,
            outgoing_rate_rad_s: h.outgoing_rate_rad_s,
        }))
    }
}

#[derive(Default, Serialize)]
pub(super) struct Summary {
    max_position_error_m: f64,
    max_corner_error_m: f64,
    max_velocity_error_m_s: f64,
    max_orientation_error_rad: f64,
    max_spin_error_rad_s: f64,
    max_normal_impulse_error_ns: f64,
    max_anchor_drift_m: f64,
    max_anchor_speed_m_s: f64,
    max_joint_error_rad: f64,
    max_joint_rate_error_rad_s: f64,
    first_impulse_tick_end_ns: Option<u64>,
    total_normal_impulse_ns: f64,
}
impl Summary {
    pub(super) fn record(&mut self, r: &Reference, ns: u64, s: Sample, x: Sample) -> Result<()> {
        let q = DQuat::from_array(s.orientation_xyzw);
        check("orientation norm", q.length_squared() - 1., 1e-9)?;
        let dq = q * DQuat::from_array(x.orientation_xyzw).inverse();
        let leg = q * PIVOT;
        let anchor = DVec3::from(s.position_m) + leg;
        let speed = DVec3::from(s.velocity_m_s) + DVec3::from(s.angular_velocity_rad_s).cross(leg);
        let (Some(angle), Some(rate), Some(a), Some(v)) =
            (s.angle_rad, s.rate_rad_s, x.angle_rad, x.rate_rad_s)
        else {
            return Err("missing hinge coordinates".into());
        };
        if s.normal_impulse_ns < 0. {
            return Err("negative upward ground reaction".into());
        }
        if s.normal_impulse_ns > 0. {
            self.first_impulse_tick_end_ns.get_or_insert(ns);
        }
        self.total_normal_impulse_ns += s.normal_impulse_ns;
        for (peak, err) in [
            (
                &mut self.max_position_error_m,
                distance(s.position_m, x.position_m),
            ),
            (
                &mut self.max_corner_error_m,
                distance(s.corner_m, x.corner_m),
            ),
            (
                &mut self.max_velocity_error_m_s,
                distance(s.velocity_m_s, x.velocity_m_s),
            ),
            (
                &mut self.max_orientation_error_rad,
                2. * dq.xyz().length().atan2(dq.w.abs()),
            ),
            (
                &mut self.max_spin_error_rad_s,
                distance(s.angular_velocity_rad_s, x.angular_velocity_rad_s),
            ),
            (
                &mut self.max_normal_impulse_error_ns,
                (s.normal_impulse_ns - x.normal_impulse_ns).abs(),
            ),
            (&mut self.max_anchor_drift_m, anchor.distance(r.anchor)),
            (&mut self.max_anchor_speed_m_s, speed.length()),
            (&mut self.max_joint_error_rad, (angle - a).abs()),
            (&mut self.max_joint_rate_error_rad_s, (rate - v).abs()),
        ] {
            if !err.is_finite() {
                return Err("nonfinite hinged trajectory".into());
            }
            *peak = peak.max(err);
        }
        Ok(())
    }
    pub(super) fn verify(&self, r: &Reference) -> Result<()> {
        check(
            "total ground impulse (N s)",
            self.total_normal_impulse_ns - r.strike.impact.normal_impulse_ns,
            1e-9,
        )?;
        for (name, err) in [
            ("center (m)", self.max_position_error_m),
            ("corner (m)", self.max_corner_error_m),
            ("velocity (m/s)", self.max_velocity_error_m_s),
            ("orientation (rad)", self.max_orientation_error_rad),
            ("spin (rad/s)", self.max_spin_error_rad_s),
            ("ground impulse (N s)", self.max_normal_impulse_error_ns),
            ("anchor drift (m)", self.max_anchor_drift_m),
            ("anchor speed (m/s)", self.max_anchor_speed_m_s),
            ("joint angle (rad)", self.max_joint_error_rad),
            ("joint rate (rad/s)", self.max_joint_rate_error_rad_s),
        ] {
            check(name, err, 1e-9)?;
        }
        Ok(())
    }
}
