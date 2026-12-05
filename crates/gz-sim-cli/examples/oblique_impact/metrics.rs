// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn check(name: &str, error: f64, tolerance: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > tolerance {
        return Err(format!("{name} error {error} exceeds {tolerance}").into());
    }
    Ok(())
}

#[derive(Default, Serialize, Debug)]
pub(super) struct Summary {
    max_position_error_m: f64,
    max_velocity_error_m_s: f64,
    max_spin_error_rad_s: f64,
    max_orientation_error_rad: f64,
    max_slip_error_m_s: f64,
    max_normal_impulse_error_ns: f64,
    max_tangential_impulse_error_ns: f64,
    max_energy_error_j: f64,
    max_cone_excess_ns: f64,
    first_rolling_tick_end_ns: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    first_impact_ns: Option<f64>,
}

impl Summary {
    pub(super) fn clock(&mut self, c: Case, end: u64, hit: Option<f64>) -> Result<()> {
        let step = c.step_us * 1000;
        let lands = end > 0 && c.impact_ns <= end && (end == step || c.impact_ns > end - step);
        match (lands, hit) {
            (false, None) => Ok(()),
            (true, Some(t)) if (0.0..=step as f64 * 1e-9).contains(&t) => {
                let measured = (end - step) as f64 + t * 1e9;
                check("impact time (ns)", measured - c.impact_ns as f64, 0.001)?;
                self.first_impact_ns = Some(measured);
                Ok(())
            }
            _ => Err(format!("missing or unexpected impact at endpoint {end} ns").into()),
        }
    }
    pub(super) fn record(&mut self, c: Case, time_ns: u64, s: Sample, r: Sample) -> Result<()> {
        let q = DQuat::from_array(s.orientation_xyzw);
        check("orientation norm", q.length_squared() - 1., 1e-9)?;
        let dq = q * DQuat::from_array(r.orientation_xyzw).inverse();
        let distance = |a: [f64; 3], b: [f64; 3]| DVec3::from(a).distance(DVec3::from(b));
        let tangent = DVec3::from(s.tangential_impulse_ns);
        if s.normal_impulse_ns < 0. {
            return Err("negative normal reaction".into());
        }
        for (peak, error) in [
            (
                &mut self.max_position_error_m,
                distance(s.position_m, r.position_m),
            ),
            (
                &mut self.max_velocity_error_m_s,
                distance(s.velocity_m_s, r.velocity_m_s),
            ),
            (
                &mut self.max_spin_error_rad_s,
                distance(s.angular_velocity_rad_s, r.angular_velocity_rad_s),
            ),
            (
                &mut self.max_orientation_error_rad,
                2. * dq.xyz().length().atan2(dq.w.abs()),
            ),
            (
                &mut self.max_slip_error_m_s,
                distance(s.slip_m_s, r.slip_m_s),
            ),
            (
                &mut self.max_normal_impulse_error_ns,
                (s.normal_impulse_ns - r.normal_impulse_ns).abs(),
            ),
            (
                &mut self.max_tangential_impulse_error_ns,
                tangent.distance(r.tangential_impulse_ns.into()),
            ),
            (
                &mut self.max_energy_error_j,
                (s.energy_j - r.energy_j).abs(),
            ),
            (
                &mut self.max_cone_excess_ns,
                tangent.length() - c.friction * s.normal_impulse_ns,
            ),
        ] {
            if !error.is_finite() {
                return Err("nonfinite trajectory error".into());
            }
            *peak = peak.max(error);
        }
        if c.restitution == 0.
            && s.normal_impulse_ns > 0.
            && DVec3::from(s.slip_m_s).length() < 1e-10
        {
            self.first_rolling_tick_end_ns.get_or_insert(time_ns);
        }
        Ok(())
    }
    pub(super) fn verify(&self, r: &Reference) -> Result<()> {
        for (metric, error, tolerance) in [
            ("position (m)", self.max_position_error_m, 1e-10),
            ("velocity (m/s)", self.max_velocity_error_m_s, 1e-10),
            ("spin (rad/s)", self.max_spin_error_rad_s, 1e-9),
            ("orientation (rad)", self.max_orientation_error_rad, 1e-8),
            ("slip (m/s)", self.max_slip_error_m_s, 1e-10),
            (
                "normal impulse (N s)",
                self.max_normal_impulse_error_ns,
                1e-10,
            ),
            (
                "tangential impulse (N s)",
                self.max_tangential_impulse_error_ns,
                1e-10,
            ),
            ("energy (J)", self.max_energy_error_j, 1e-9),
            ("friction cone (N s)", self.max_cone_excess_ns, 1e-10),
        ] {
            check(metric, error, tolerance)?;
        }
        let step = r.c.step_us * 1000;
        // The manufactured clocks are separated by at least one nanosecond.
        let expected = r
            .rolling_ns()
            .map(|t| ((t - 0.001) / step as f64).ceil().max(1.) as u64 * step)
            .filter(|t| *t <= END_NS);
        if expected != self.first_rolling_tick_end_ns {
            return Err(format!(
                "wrong rolling interval {:?} vs {expected:?}",
                self.first_rolling_tick_end_ns
            )
            .into());
        }
        Ok(())
    }
}
