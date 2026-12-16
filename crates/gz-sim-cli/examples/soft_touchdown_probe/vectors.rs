// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Ground impulses on the two feet in world coordinates, integrated over native substeps.
use super::*;
use serde_json::{Value, json};

pub(super) use crate::ground_reactions::ContactImpulse;

pub(super) fn enable(sim: &mut Simulation) -> Result<()> {
    sim.world_mut()
        .resource_mut::<PhysicsBackend>()
        .downcast_mut::<MultiFidelityBackend>()
        .ok_or("missing local physics")?
        .set_record_foot_reactions(true)?;
    Ok(())
}

pub(super) fn read(
    sim: &Simulation,
    robot: &Robot,
    loads: [f64; 2],
) -> Result<Vec<ContactImpulse>> {
    let reactions = sim
        .world()
        .resource::<PhysicsBackend>()
        .downcast_ref::<MultiFidelityBackend>()
        .and_then(|native| native.foot_reactions())
        .ok_or("missing foot reaction observations")?;
    crate::ground_reactions::read(reactions, robot, loads)
}

fn integrate(rows: &[Observation], at: usize, width: usize, mass: f64) -> Result<Value> {
    let mut normal = [DVec3::ZERO; 2];
    let mut friction = [DVec3::ZERO; 2];
    for row in &rows[at..at + width] {
        for j in row
            .ground_reactions
            .as_ref()
            .ok_or("incomplete ground reaction trace")?
        {
            normal[j.foot] += DVec3::from(j.normal_ns);
            friction[j.foot] += DVec3::from(j.friction_ns);
        }
    }
    let full = normal[0] + normal[1] + friction[0] + friction[1];
    let last = &rows[at + width - 1];
    let delta_p =
        mass * (DVec3::from(last.com_velocity_m_s) - DVec3::from(rows[at - 1].com_velocity_m_s));
    let gravity = -9.81 * mass * 0.001 * width as f64 * DVec3::Z;
    let momentum_support = delta_p - gravity;
    Ok(json!({
        "start_ms":rows[at].tick_ms, "end_ms":last.tick_ms,
        "left_right_normal_ns":normal.map(|v|v.to_array()),
        "left_right_friction_ns":friction.map(|v|v.to_array()),
        "ground_ns":full.to_array(), "body_momentum_change_ns":delta_p.to_array(),
        "gravity_ns":gravity.to_array(), "motion_inferred_ground_ns":momentum_support.to_array(),
        "ground_minus_motion_ns":(full-momentum_support).to_array(),
    }))
}

pub(super) fn report(
    rows: &[Observation],
    landing: usize,
    mass: f64,
    slip_m: &[f64],
    response: &Value,
) -> Result<Value> {
    let mut report = serde_json::Map::new();
    for (key, width) in [("peak_1ms", 1), ("peak_20ms", 20)] {
        let start = response[key]["start_ms"]
            .as_u64()
            .ok_or("missing normal peak timestamp")? as usize;
        report.insert(
            key.into(),
            integrate(rows, start - rows[0].tick_ms, width, mass)?,
        );
    }
    // Select the largest loaded tangential travel in a complete 20 ms window.
    // Use the same impulse-weighted end-of-tick witnesses as integrated_loaded_slip_m.
    let mut largest = f64::NEG_INFINITY;
    let mut start = 0;
    for (i, w) in slip_m.windows(20).enumerate() {
        let slip = w.iter().sum::<f64>();
        if slip > largest {
            start = i;
            largest = slip;
        }
    }
    let mut sliding = integrate(rows, landing + start, 20, mass)?;
    sliding["landing_foot_loaded_slip_m"] = json!(largest);
    report.insert("most_loaded_sliding_20ms".into(), sliding);
    Ok(report.into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normal_peaks_and_later_loaded_sliding_use_their_own_windows() {
        let rows: Vec<_> = (0..=45)
            .map(|i| Observation {
                tick_ms: 100 + i,
                ground_reactions: Some(vec![ContactImpulse {
                    foot: 1,
                    deck: 2,
                    normal_ns: [0., 0., i as f64],
                    friction_ns: [-(i as f64), 0., 0.],
                }]),
                ..Default::default()
            })
            .collect();
        let mut slip = vec![0.; 45];
        slip[25..45].fill(0.001);
        let normal_peaks = json!({"peak_1ms":{"start_ms":103}, "peak_20ms":{"start_ms":107}});
        let result = report(&rows, 1, 1., &slip, &normal_peaks).unwrap();
        for (name, start, end, total) in [
            ("peak_1ms", 103, 103, 3.),
            ("peak_20ms", 107, 126, 330.),
            ("most_loaded_sliding_20ms", 126, 145, 710.),
        ] {
            assert_eq!(result[name]["start_ms"], start);
            assert_eq!(result[name]["end_ms"], end);
            assert_eq!(result[name]["left_right_friction_ns"][1][0], -total);
        }
    }

    #[test]
    fn both_feet_and_signed_friction_enter_the_three_axis_balance_once() {
        let mut rows = [Observation::default(), Observation::default()];
        rows[1].tick_ms = 1;
        rows[1].ground_reactions = Some(vec![
            ContactImpulse {
                foot: 0,
                deck: 1,
                normal_ns: [0.1, 0., 0.7],
                friction_ns: [-0.2, 0.1, 0.03],
            },
            ContactImpulse {
                foot: 1,
                deck: 2,
                normal_ns: [0., 0.2, 0.3],
                friction_ns: [0., -0.1, -0.01],
            },
        ]);
        rows[1].com_velocity_m_s = [-0.1, 0.2, 1.02 - 0.00981];
        let v = integrate(&rows, 1, 1, 1.).unwrap();
        for n in v["ground_minus_motion_ns"].as_array().unwrap() {
            assert!(n.as_f64().unwrap().abs() < 1e-14);
        }
        assert_eq!(v["left_right_friction_ns"][0], json!([-0.2, 0.1, 0.03]));
        rows[1].ground_reactions = None;
        assert!(integrate(&rows, 1, 1, 1.).is_err());
    }
}
