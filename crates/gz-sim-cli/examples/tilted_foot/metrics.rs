// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_physics_multifidelity::BoxPlaneImpact;

pub(super) fn check(metric: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{metric} error {error} exceeds {limit}").into());
    }
    Ok(())
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    DVec3::from(a).distance(DVec3::from(b))
}

impl Reference {
    pub(super) fn event(
        &self,
        end: u64,
        receipt: Option<BoxPlaneImpact>,
    ) -> Result<Option<Impact>> {
        let step = self.c.step_ns();
        let h = match (self.lands(end), receipt) {
            (false, None) => return Ok(None),
            (true, Some(hit)) if (0.0..=step as f64 * 1e-9).contains(&hit.time_s) => hit,
            _ => {
                return Err(format!("missing or extraneous impact at tick ending {end} ns").into());
            }
        };
        // Only the event solver reports a sub-tick time. Convert it to an
        // absolute clock without assigning a time to an ordinary tick impulse.
        let time_s = (end - step) as f64 * 1e-9 + h.time_s;
        let a = self.impact;
        for (name, err, tol) in [
            ("impact time (s)", time_s - a.time_s, 1e-12),
            ("point (m)", distance(h.point_m, a.point_m), 1e-10),
            (
                "effective mass (kg)",
                h.effective_mass_kg - a.effective_mass_kg,
                1e-10,
            ),
            (
                "normal impulse (N s)",
                h.normal_impulse_ns - a.normal_impulse_ns,
                1e-10,
            ),
            (
                "angular impulse (N m s)",
                distance(h.angular_impulse_nms, a.angular_impulse_nms),
                1e-10,
            ),
            (
                "incoming speed (m/s)",
                h.incoming_speed_m_s - a.incoming_speed_m_s,
                1e-10,
            ),
            (
                "outgoing speed (m/s)",
                h.outgoing_speed_m_s - a.outgoing_speed_m_s,
                1e-10,
            ),
        ] {
            check(name, err, tol)?;
        }
        Ok(Some(Impact {
            time_s,
            point_m: h.point_m,
            effective_mass_kg: h.effective_mass_kg,
            normal_impulse_ns: h.normal_impulse_ns,
            angular_impulse_nms: h.angular_impulse_nms,
            incoming_speed_m_s: h.incoming_speed_m_s,
            outgoing_speed_m_s: h.outgoing_speed_m_s,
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
    pub(super) total_normal_impulse_ns: f64,
    first_impulse_tick_end_ns: Option<u64>,
}
impl Summary {
    pub(super) fn record(&mut self, end: u64, s: Sample, r: Sample) -> Result<()> {
        let q = DQuat::from_array(s.orientation_xyzw);
        check("orientation norm", q.length_squared() - 1., 1e-10)?;
        let dq = q * DQuat::from_array(r.orientation_xyzw).inverse();
        if s.normal_impulse_ns < 0. {
            return Err("negative contact impulse".into());
        }
        if s.normal_impulse_ns > 0. {
            self.first_impulse_tick_end_ns.get_or_insert(end);
        }
        self.total_normal_impulse_ns += s.normal_impulse_ns;
        for (peak, error) in [
            (
                &mut self.max_position_error_m,
                distance(s.position_m, r.position_m),
            ),
            (
                &mut self.max_corner_error_m,
                distance(s.corner_m, r.corner_m),
            ),
            (
                &mut self.max_velocity_error_m_s,
                distance(s.velocity_m_s, r.velocity_m_s),
            ),
            (
                &mut self.max_orientation_error_rad,
                2. * dq.xyz().length().atan2(dq.w.abs()),
            ),
            (
                &mut self.max_spin_error_rad_s,
                distance(s.angular_velocity_rad_s, r.angular_velocity_rad_s),
            ),
            (
                &mut self.max_normal_impulse_error_ns,
                (s.normal_impulse_ns - r.normal_impulse_ns).abs(),
            ),
        ] {
            if !error.is_finite() {
                return Err("nonfinite tilted foot sample".into());
            }
            *peak = peak.max(error);
        }
        Ok(())
    }
    pub(super) fn verify(&self) -> Result<()> {
        for (name, err, tol) in [
            ("center (m)", self.max_position_error_m, 1e-10),
            ("corner (m)", self.max_corner_error_m, 1e-10),
            ("velocity (m/s)", self.max_velocity_error_m_s, 1e-10),
            ("orientation (rad)", self.max_orientation_error_rad, 1e-10),
            ("spin (rad/s)", self.max_spin_error_rad_s, 1e-9),
            (
                "interval impulse (N s)",
                self.max_normal_impulse_error_ns,
                1e-10,
            ),
        ] {
            check(name, err, tol)?;
        }
        Ok(())
    }
}
