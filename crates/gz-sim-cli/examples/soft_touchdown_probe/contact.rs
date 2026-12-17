// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[derive(Serialize, Clone)]
#[cfg_attr(test, derive(Default))]
pub(super) struct Observation {
    pub tick_ms: usize,
    pub foot_positions_m: [[f64; 3]; 2],
    pub orientation_xyzw: [[f64; 4]; 2],
    pub foot_com_velocities_m_s: [[f64; 3]; 2],
    pub foot_angular_velocities_rad_s: [[f64; 3]; 2],
    pub vertical_ground_impulses_ns: [f64; 2],
    pub com_m: [f64; 3],
    pub com_velocity_m_s: [f64; 3],
    pub lowest_sole_z_m: [f64; 2],
    pub target_x_m: Option<f64>,
    pub horizontal_correction_m: Option<f64>,
    pub soft_height_adjustment_m: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub planted_transfer: Option<gz_sim_scene::joint_posture::footsteps::PlantedTransfer>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub recontact_cushion: Option<crate::recontact_sample::RecontactSample>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub support_points: Option<Vec<recontact::Witness>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ground_reactions: Option<Vec<vectors::ContactImpulse>>,
}
impl Observation {
    pub fn read(sim: &Simulation, robot: &Robot, s: &Sample) -> Result<Self> {
        let be = sim.world().resource::<PhysicsBackend>();
        let [left, right] = robot.feet.map(|id| be.state(id));
        let feet = [
            left.ok_or("missing left foot")?,
            right.ok_or("missing right foot")?,
        ];
        let ctl = sim
            .world()
            .resource::<JointPostures>()
            .get(robot.id)
            .ok_or("missing gait")?;
        Ok(Self {
            tick_ms: s.tick,
            foot_positions_m: s.foot_centers_m,
            orientation_xyzw: feet.map(|f| f.orientation),
            foot_com_velocities_m_s: feet.map(|f| f.velocity),
            foot_angular_velocities_rad_s: feet.map(|f| f.angular_velocity),
            vertical_ground_impulses_ns: s.floor_impulse_ns,
            com_m: s.com_m,
            com_velocity_m_s: s.velocity_m_s,
            lowest_sole_z_m: std::array::from_fn(|i| {
                s.toe_clearance_m[i].min(s.heel_clearance_m[i])
            }),
            target_x_m: ctl.foothold_decision().map(|d| d.chosen_x_m),
            horizontal_correction_m: ctl.touchdown_tracking().map(|d| d.correction_m),
            soft_height_adjustment_m: ctl.soft_touchdown().map(|d| d.height_adjustment_m),
            planted_transfer: ctl.planted_transfer().copied(),
            recontact_cushion: crate::recontact_sample::RecontactSample::observe(ctl),
            support_points: None,
            ground_reactions: None,
        })
    }
}

pub(super) fn flight(rows: &[Observation], side: usize) -> Result<(usize, usize)> {
    let flight = rows
        .split(|r| r.vertical_ground_impulses_ns[side] > LOADED_NS)
        .filter(|a| !a.is_empty())
        .max_by_key(|a| a.len())
        .ok_or("no unloaded swing")?;
    let start = flight[0].tick_ms;
    let end = start + flight.len();
    if start == rows[0].tick_ms || flight.len() < 400 || end > rows[rows.len() - 1].tick_ms {
        return Err("no full liftoff and landing".into());
    }
    Ok((start, end))
}

#[derive(Serialize)]
pub(super) struct Window {
    start_ms: usize,
    end_ms_inclusive: usize,
    pub impulses_ns: [f64; 2],
    peak_1ms_impulses_ns: [f64; 2],
    peak_20ms_impulses_ns: Option<[f64; 2]>,
    loaded_ms: [usize; 2],
    swing_fraction_of_ground_impulse: f64,
    both_loaded_ms: usize,
    neither_loaded_ms: usize,
    foot_displacement_m: [[f64; 3]; 2],
    final_foot_position_m: [[f64; 3]; 2],
    final_foot_com_velocity_m_s: [[f64; 3]; 2],
}
impl Window {
    pub fn measure(rows: &[Observation], index: usize, count: usize, swing: usize) -> Result<Self> {
        let window = rows
            .get(index..index.checked_add(count).ok_or("invalid window")?)
            .ok_or("incomplete impulse window")?;
        let last = window.last().ok_or("empty impulse window")?;
        let before = rows
            .get(index.checked_sub(1).ok_or("missing start of interval")?)
            .ok_or("missing start pose")?;
        let mut impulses_ns = [0.; 2];
        let mut peak = [0.0_f64; 2];
        let mut loaded_ms = [0; 2];
        let mut neither = 0;
        let mut both = 0;
        for (k, r) in window.iter().enumerate() {
            if r.tick_ms != before.tick_ms + k + 1 {
                return Err("skipped native millisecond".into());
            }
            let loads = r.vertical_ground_impulses_ns;
            if !loads.iter().all(|j| j.is_finite() && *j >= 0.) {
                return Err("invalid vertical reaction".into());
            }
            for i in 0..2 {
                impulses_ns[i] += loads[i];
                peak[i] = peak[i].max(loads[i]);
                loaded_ms[i] += usize::from(loads[i] > LOADED_NS);
            }
            both += usize::from(loads.iter().all(|j| *j > LOADED_NS));
            neither += usize::from(loads.iter().all(|j| *j <= LOADED_NS));
        }
        let total = impulses_ns.iter().sum::<f64>();
        if total <= 0. {
            return Err("no support in measurement window".into());
        }
        Ok(Self {
            start_ms: window[0].tick_ms,
            end_ms_inclusive: last.tick_ms,
            impulses_ns,
            peak_1ms_impulses_ns: peak,
            peak_20ms_impulses_ns: window
                .windows(20)
                .map(|range| {
                    std::array::from_fn(|i| {
                        range
                            .iter()
                            .map(|r| r.vertical_ground_impulses_ns[i])
                            .sum::<f64>()
                    })
                })
                .reduce(|a: [f64; 2], b| [a[0].max(b[0]), a[1].max(b[1])]),
            loaded_ms,
            swing_fraction_of_ground_impulse: impulses_ns[swing] / total,
            both_loaded_ms: both,
            neither_loaded_ms: neither,
            foot_displacement_m: std::array::from_fn(|i| {
                (DVec3::from(last.foot_positions_m[i]) - DVec3::from(before.foot_positions_m[i]))
                    .to_array()
            }),
            final_foot_position_m: last.foot_positions_m,
            final_foot_com_velocity_m_s: last.foot_com_velocities_m_s,
        })
    }
}

#[cfg(test)]
#[path = "contact_tests.rs"]
mod tests;
