// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A supported tread changes height after planning, while the right foot is airborne.
use super::*;
use gz_sim_scene::joint_posture::footsteps::TouchdownSurface;
use serde_json::json;

pub(super) const EDIT_MS: usize = 1200;

pub(super) fn edit(sim: &mut Simulation, change: TreadChange) -> Result<()> {
    if change == TreadChange::Steady {
        return Ok(());
    }
    let world = sim.world_mut();
    let id = world
        .query::<(&Name, &EntityId)>()
        .iter(world)
        .find(|(n, _)| n.0 == "default::tile1")
        .ok_or("missing movable tread")?
        .1
        .get();
    let mut state = gz_sim_scene::model_state(sim, id)?;
    state.translation[2] += change.delta_m();
    gz_sim_scene::set_model_state(sim, id, state)?;
    Ok(())
}

/// Verify that the edited tread was measured while the foot was still airborne.
pub(super) fn first_reading(
    trace: &[Frame],
    change: TreadChange,
) -> Result<(usize, TouchdownSurface)> {
    let (t, reading) = trace
        .iter()
        .enumerate()
        .find_map(|(tick, f)| f.surface.map(|reading| (tick, reading)))
        .ok_or("missing live surface reading")?;
    let apex = (3400 * CYCLE).div_ceil(7000);
    if t != apex + 1 || reading.actuator_tick != apex as u64 {
        return Err("unexpected actuator tick for the airborne terrain measurement".into());
    }
    let planned = trace[EDIT_MS].foothold.ok_or("missing original foothold")?;
    let delta = reading.measured_z_m - reading.planned_z_m;
    if planned.step_index != 0
        || planned.swing_foot != 1
        || reading.step_index != planned.step_index
        || reading.queried_x_m != planned.chosen_x_m
        || reading.planned_z_m != planned.support_z_m
        || trace[EDIT_MS].robot.loaded[1]
        || trace[apex].robot.loaded[1]
        || !delta.is_finite()
        || (delta - change.delta_m()).abs() > 1e-10
    {
        return Err("surface reading does not match the airborne tread change".into());
    }
    Ok((t, reading))
}

pub(super) fn compare(path: &Path, change: TreadChange, benchmark: bool) -> Result<()> {
    let (stored, a) = run(
        path,
        Course::Changing {
            change,
            refresh: false,
        },
        benchmark,
    )?;
    let (updated, b) = run(
        path,
        Course::Changing {
            change,
            refresh: true,
        },
        benchmark,
    )?;
    let (t, reading) = first_reading(&b, change)?;
    if a[EDIT_MS].robot.loaded[1] || a.iter().any(|f| f.surface.is_some()) {
        return Err("held walk did not retain its airborne terrain plan".into());
    }
    for (a, b) in a.iter().zip(&b).take(if change == TreadChange::Steady {
        a.len()
    } else {
        t
    }) {
        a.robot.verify_repeat(&b.robot)?;
    }
    let impact = |report: &Report, trace: &[Frame]| -> Result<_> {
        let (ms, x) = report.touchdown(0).ok_or("missing first touchdown")?;
        let frame = &trace[ms];
        let target = frame.foothold.ok_or("missing chosen target")?;
        Ok(
            json!({"tick_ms":ms,"x_m":x,"target_error_m":x-target.chosen_x_m,
            "upward_impulse_ns":frame.robot.floor_impulse_ns[1],
            "incoming_foot_com_velocity_m_s":trace[ms-1].foot_com_velocity_m_s[1]}),
        )
    };
    let result = json!({"change":change,"edited_after_ms":EDIT_MS,"delta_m":change.delta_m(),
        "first_surface_measurement":reading,"matched_through_ms":if change==TreadChange::Steady {a.len()-1} else {t-1},
        "held_first_touchdown":impact(&stored,&a)?,"refreshed_first_touchdown":impact(&updated,&b)?});
    serde_json::to_writer_pretty(File::create(path.join("comparison.json"))?, &result)?;
    println!("{}", serde_json::to_string_pretty(&result)?);
    Ok(())
}
