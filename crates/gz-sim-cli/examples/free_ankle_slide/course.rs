// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Shared flat and tipping geometry, comparison controls and recording.
use super::*;
#[derive(Debug, Clone, Copy)]
pub(super) struct Case {
    pub(super) name: &'static str,
    pub(super) step_us: u64,
    pub(super) local: DVec3,
    pub(super) yaw: f64,
    pub(super) mu: f64,
    pub(super) at_com: bool,
    pub(super) edge: bool,
}
impl Case {
    pub(super) fn friction(self) -> f64 {
        self.mu
    }
    pub(super) fn effort(self, _: u64) -> f64 {
        0.
    }
    pub(super) fn step(self) -> u64 {
        1000 * self.step_us
    }
    pub(super) fn rotation(self) -> DQuat {
        DQuat::from_rotation_z(self.yaw)
    }
    pub(super) fn foot_arm(self) -> f64 {
        if self.at_com { B } else { A }
    }
    pub(super) fn leg_arm(self) -> f64 {
        if self.at_com { 0. } else { B }
    }
    pub(super) fn leg_z(self) -> f64 {
        HZ + self.foot_arm() + self.leg_arm()
    }
}
impl Scene {
    pub(super) fn new(c: Case) -> Result<Self> {
        let rot = c.rotation();
        let v = (rot * c.local).to_array();
        if !c.at_com {
            Self::with_motion(c, HZ, c.leg_z(), v, rot)
        } else {
            Self::with_anchor(c, HZ, c.leg_z(), v, rot, c.leg_z())
        }
    }
}
pub(super) fn check(name: &str, error: f64, limit: f64) -> Result<()> {
    if !error.is_finite() || error.abs() > limit {
        return Err(format!("{name} error {error} exceeds {limit}").into());
    }
    Ok(())
}
#[derive(Serialize)]
pub(super) struct AnchorTimes {
    pub(super) anchor_time_s: Option<f64>,
    pub(super) expected_anchor_time_s: Option<f64>,
}
#[derive(Serialize)]
pub(super) struct GripTimes {
    pub(super) grip_time_s: Option<f64>,
    pub(super) expected_grip_time_s: Option<f64>,
}
#[derive(Serialize)]
pub(super) struct ReturnTimes {
    pub(super) impact_time_s: Option<f64>,
    pub(super) expected_impact_time_s: Option<f64>,
}
#[derive(Serialize)]
pub(super) struct Trial {
    #[serde(flatten)]
    pub(super) rebound: Option<ReturnTimes>,
    #[serde(flatten)]
    pub(super) anchor: Option<AnchorTimes>,
    #[serde(flatten)]
    pub(super) grip: Option<GripTimes>,
    pub(super) case: &'static str,
    pub(super) step_us: u64,
    pub(super) duration_ns: u64,
    pub(super) edge_time_s: Option<f64>,
    pub(super) expected_edge_time_s: Option<f64>,
    pub(super) braked: bool,
    pub(super) speed_m_s: f64,
    pub(super) velocity_m_s: [f64; 3],
    pub(super) local_velocity_m_s: [f64; 3],
    pub(super) yaw_rad: f64,
    pub(super) friction: f64,
    pub(super) initial_com_height_m: f64,
    pub(super) foot_mass_kg: f64,
    pub(super) shank_mass_kg: f64,
    pub(super) foot_half_extents_m: [f64; 3],
    pub(super) shank_half_extents_m: [f64; 3],
    pub(super) foot_anchor_local_m: [f64; 3],
    pub(super) shank_anchor_local_m: [f64; 3],
    pub(super) sole_local_m: [[f64; 3]; 4],
    gravity_m_s2: f64,
    pub(super) restitution: f64,
    pub(super) axis: [f64; 3],
    pub(super) errors: Errors,
    pub(super) samples: Vec<Tick>,
}
pub(super) fn straight(c: Case, ns: u64, s: Observation) -> Result<()> {
    if c.at_com && ns == c.step() {
        // With the pin exactly at the leg COM the older straight
        // translation solution also applies.
        let mut old = Scene::new(c)?;
        let q = old.advance(c, ns)?;
        if let Some(hit) = q.strike.impact {
            return Err(format!("unexpected impact at {} s", Impact::new(hit, 0).time_s).into());
        }
        let original = old.read()?;
        check(
            "straight translation",
            DVec3::from(original.foot.position).distance(s.foot.position.into()),
            1e-10,
        )?;
        check("straight normal load", original.normal - s.normal, 1e-10)?;
    }
    Ok(())
}
pub(super) fn record(
    c: Case,
    p: &Player,
    errors: Errors,
    edge: Option<(f64, f64)>,
    samples: Vec<Tick>,
) -> Result<Trial> {
    if edge.is_some() != c.edge {
        return Err("wrong edge classification".into());
    }
    Ok(Trial {
        rebound: None,
        anchor: None,
        grip: None,
        case: c.name,
        step_us: c.step_us,
        duration_ns: p.sim.elapsed().as_nanos() as u64,
        edge_time_s: edge.map(|x| x.0),
        expected_edge_time_s: edge.map(|x| x.1),
        braked: false,
        speed_m_s: c.local.length(),
        velocity_m_s: (c.rotation() * c.local).into(),
        local_velocity_m_s: c.local.into(),
        yaw_rad: c.yaw,
        friction: c.mu,
        initial_com_height_m: (MF * HZ + ML * c.leg_z()) / M,
        foot_mass_kg: MF,
        shank_mass_kg: ML,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., c.foot_arm()],
        shank_anchor_local_m: [0., 0., -c.leg_arm()],
        sole_local_m: SOLE,
        gravity_m_s2: G,
        restitution: 0.,
        axis: (c.rotation() * DVec3::Y).into(),
        errors,
        samples,
    })
}
#[derive(Serialize)]
struct Report {
    plane_z_m: f64,
    trials: Vec<Trial>,
}
pub(super) fn write_report(out: &mut dyn Write, cases: impl Iterator<Item = Case>) -> Result<()> {
    let trials = cases
        .map(|c| trial(c).map_err(|e| format!("{c:?}: {e}")))
        .collect::<std::result::Result<Vec<_>, _>>()?;
    serde_json::to_writer(
        &mut *out,
        &Report {
            plane_z_m: 0.,
            trials,
        },
    )?;
    writeln!(out)?;
    out.flush()?;
    Ok(())
}
