// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(crate) fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    DVec3::from(a).distance(b.into())
}

impl Impact {
    pub(crate) fn verify(&self, h: BoxPlaneImpact, start: u64) -> Result<Impact> {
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
    pub fn event(&self, end: u64, h: HingedBoxStep) -> Result<Option<Landing>> {
        let step = self.c.step_ns();
        let dt = step as f64 * 1e-9;
        let hit = match (self.c.lands(end), h.impact) {
            (true, Some(i)) if (0.0..=dt).contains(&i.time_s) => i,
            (false, None) if h == HingedBoxStep::default() => return Ok(None),
            _ => return Err(format!("missing or extra strike at {end} ns: {h:?}").into()),
        };
        let resolved_impact = self.hit.verify(hit, end - step)?;
        let impulse = DVec3::from(h.hinge_impulse_ns);
        let couple = DVec3::from(h.hinge_angular_impulse_nms);
        check("bearing impulse (N s)", impulse.distance(self.hinge), 1e-9)?;
        check("pure couple (N m s)", couple.distance(self.couple), 1e-9)?;
        check(
            "incoming rate (rad/s)",
            h.incoming_rate_rad_s - self.c.rate,
            1e-8,
        )?;
        check(
            "outgoing rate (rad/s)",
            h.outgoing_rate_rad_s - self.outgoing_rate,
            1e-8,
        )?;
        Ok(Some(Landing {
            resolved_impact,
            hinge_impulse_ns: h.hinge_impulse_ns,
            hinge_angular_impulse_nms: h.hinge_angular_impulse_nms,
            incoming_rate_rad_s: h.incoming_rate_rad_s,
            outgoing_rate_rad_s: h.outgoing_rate_rad_s,
            average_ground_force_n: hit.normal_impulse_ns / dt,
            impact_equivalent_force_n: (impulse / dt).into(),
            impact_equivalent_couple_nm: (couple / dt).into(),
        }))
    }
}

#[derive(Default, Serialize)]
pub(crate) struct Errors {
    pub(crate) max_mean_force_error_n: f64,
    max_anchor_gap_m: f64,
    max_anchor_speed_error_m_s: f64,
    max_axis_error: f64,
    max_joint_angle_error_rad: f64,
    max_joint_rate_error_rad_s: f64,
    max_center_error_m: f64,
    max_linear_momentum_error_ns: f64,
    max_angular_momentum_error_nms: f64,
    max_energy_error_j: f64,
    // Only ticks ending exactly at impact permit per-link jumps to be
    // read directly. Later, the moving pin transfers additional momentum.
    foot_linear_jump_error_ns: Option<f64>,
    foot_angular_jump_error_nms: Option<f64>,
    shank_linear_jump_error_ns: Option<f64>,
    shank_angular_jump_error_nms: Option<f64>,
}
impl Errors {
    pub fn observe(
        &mut self,
        r: &Reference,
        ns: u64,
        a: State,
        b: State,
        j: gz_physics::JointState,
    ) -> Result<()> {
        let c = r.c;
        let (f, s) = (r.foot, r.shank);
        let (u, v) = (f.at_hit, s.at_hit);
        let mf = f.mass;
        let ms = s.mass;
        let mass = mf + ms;
        let center = |a: State, b: State| (mf * a.x + ms * b.x) / mass;
        let linear = |a: State, b: State| mf * a.v + ms * b.v;
        let angular = |a: State, b: State| {
            let x = center(a, b);
            f.spin_momentum(a)
                + s.spin_momentum(b)
                + (a.x - x).cross(mf * a.v)
                + (b.x - x).cross(ms * b.v)
        };
        let energy = |l: Link, z: State| {
            0.5 * (l.mass * z.v.length_squared() + l.spin_momentum(z).dot(z.w))
                - l.mass * G.dot(z.x)
        };
        let t = (ns as f64 - c.hit_ns as f64) * 1e-9;
        if ns <= c.hit_ns {
            for (l, state) in [(f, a), (s, b)] {
                let known = l.drift(t);
                check("incoming position (m)", state.x.distance(known.x), 1e-10)?;
                check(
                    "incoming rotation",
                    (state.q * known.q.inverse()).xyz().length(),
                    1e-10,
                )?;
                if ns == 0 || ns < c.hit_ns {
                    check("incoming velocity (m/s)", state.v.distance(known.v), 1e-10)?;
                    check("incoming spin (rad/s)", state.w.distance(known.w), 1e-10)?;
                }
            }
        }
        let impulse = if ns > 0 && ns >= c.hit_ns {
            r.hit.normal_impulse_ns
        } else {
            0.
        };
        let tangent = if impulse > 0. { r.tangent } else { DVec3::ZERO };
        let ground = impulse * DVec3::Z + tangent;
        let x0 = center(u, v);
        let p0 = linear(u, v) + ground;
        let l0 = angular(u, v) + (DVec3::from(r.hit.point_m) - x0).cross(ground);
        let loss = -0.5 * impulse * (1. - E) * r.hit.incoming_speed_m_s
            - 0.5 * tangent.dot(c.contact_velocity + r.slip);
        let ra = a.q * f.pivot;
        let rb = b.q * s.pivot;
        let axis = b.q * c.axis;
        let relative = b.q.inverse() * a.q * u.q.inverse();
        let angle = 2. * relative.xyz().dot(c.axis).atan2(relative.w);
        for (peak, name, err) in [
            (
                &mut self.max_anchor_gap_m,
                "anchor gap (m)",
                (a.x + ra).distance(b.x + rb),
            ),
            (
                &mut self.max_anchor_speed_error_m_s,
                "pivot speed (m/s)",
                (a.v + a.w.cross(ra)).distance(b.v + b.w.cross(rb)),
            ),
            (
                &mut self.max_axis_error,
                "axis",
                (a.q * (u.q.inverse() * c.axis)).distance(axis),
            ),
            (
                &mut self.max_joint_angle_error_rad,
                "joint angle (rad)",
                (angle - j.position).abs(),
            ),
            (
                &mut self.max_joint_rate_error_rad_s,
                "joint rate (rad/s)",
                (a.w - b.w).distance(axis * j.velocity),
            ),
            (
                &mut self.max_center_error_m,
                "center (m)",
                center(a, b).distance(x0 + t * p0 / mass + 0.5 * t * t * G),
            ),
            (
                &mut self.max_linear_momentum_error_ns,
                "momentum (N s)",
                linear(a, b).distance(p0 + t * mass * G),
            ),
            (
                &mut self.max_angular_momentum_error_nms,
                "angular momentum (N m s)",
                angular(a, b).distance(l0),
            ),
            (
                &mut self.max_energy_error_j,
                "energy (J)",
                (energy(f, a) + energy(s, b) - energy(f, u) - energy(s, v) + loss).abs(),
            ),
        ] {
            check(name, err, 1e-9)?;
            *peak = peak.max(err);
        }
        if ns > 0 && ns == c.hit_ns {
            let moment = DVec3::from(r.hit.angular_impulse_nms);
            let toe = a.v + a.w.cross(DVec3::from(r.hit.point_m) - u.x);
            check(
                "outgoing slip on foot (m/s)",
                toe.truncate().distance(r.slip.truncate()),
                1e-9,
            )?;
            let toe_speed = toe.z;
            check(
                "rebound measured on foot (m/s)",
                toe_speed - r.hit.outgoing_speed_m_s,
                1e-9,
            )?;
            for (field, name, delta) in [
                (
                    &mut self.foot_linear_jump_error_ns,
                    "foot impulse",
                    mf * (a.v - u.v) - r.hinge - ground,
                ),
                (
                    &mut self.foot_angular_jump_error_nms,
                    "foot angular impulse",
                    f.spin_momentum(a) - f.spin_momentum(u) - ra.cross(r.hinge) - r.couple - moment,
                ),
                (
                    &mut self.shank_linear_jump_error_ns,
                    "shank impulse",
                    ms * (b.v - v.v) + r.hinge,
                ),
                (
                    &mut self.shank_angular_jump_error_nms,
                    "shank angular impulse",
                    s.spin_momentum(b) - s.spin_momentum(v) + rb.cross(r.hinge) + r.couple,
                ),
            ] {
                check(name, delta.length(), 1e-9)?;
                *field = Some(delta.length());
            }
        }
        Ok(())
    }
}
