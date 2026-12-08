// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Keep the two command changes fixed while coarsening the observation
//! clock until the edge landing and the flat return occupy one interval.
use super::*;
use gz_physics_multifidelity::MovingAnkleSequence;

#[derive(Serialize)]
pub(super) struct Strike {
    #[serde(flatten)]
    pub(super) hit: Impact,
    pub(super) tick_end_ns: u64,
    tangential_impulse_ns: [f64; 3],
    energy_loss_j: f64,
    expected_time_s: f64,
    expected_normal_impulse_ns: f64,
}
#[derive(Serialize)]
pub(super) struct SampleStep {
    #[serde(flatten)]
    pub(super) frame: Frame,
    pub(super) airborne_duration_s: f64,
    liftoff_times_s: Vec<f64>,
    cumulative_loss_j: f64,
    total_ground_impulse_ns: [f64; 3],
    corner_impulses_ns: [f64; 4],
}
#[derive(Serialize)]
pub(super) struct Run {
    case: &'static str,
    step_us: u64,
    duration_ns: u64,
    gravity_m_s2: f64,
    friction: f64,
    foot_mass_kg: f64,
    shank_mass_kg: f64,
    foot_half_extents_m: [f64; 3],
    shank_half_extents_m: [f64; 3],
    foot_anchor_local_m: [f64; 3],
    shank_anchor_local_m: [f64; 3],
    sole_local_m: [[f64; 3]; 4],
    pub(super) impacts: Vec<Strike>,
    pub(super) samples: Vec<SampleStep>,
}

fn compare_interval(
    seq: &MovingAnkleSequence,
    start: u64,
    end: u64,
    fine: &Trial,
    obs: Observation,
) -> Result<()> {
    let index = |t| (t / (fine.step_us * 1000)) as usize;
    let rows = &fine.samples[index(start) + 1..=index(end)];
    let dt = (end - start) as f64 * 1e-9;
    let mut pin = DVec3::ZERO;
    let mut corners = [0.; 4];
    let mut air = 0.;
    for row in rows {
        let f = &row.frame;
        pin += DVec3::from(f.mean_hinge_force_n) * (fine.step_us as f64 * 1e-6);
        air += row.expected_airborne_duration_s;
        if let Some(s) = &f.support {
            for (n, j) in corners.iter_mut().zip(s.normal.corner_impulses_ns) {
                *n += j;
            }
        }
    }
    for h in &fine.landings {
        if h.hit.tick_end_ns > start && h.hit.tick_end_ns <= end {
            for (n, j) in corners.iter_mut().zip(h.hit.expected_corner_impulses_ns) {
                *n += j;
            }
        }
    }
    for (n, j) in corners.into_iter().zip(seq.corner_impulses_ns) {
        check("interval corner impulse", n - j, 1e-9)?;
    }
    check(
        "published floor impulse",
        obs.normal - seq.total_ground_impulse_ns[2],
        1e-10,
    )?;
    check(
        "interval ankle impulse",
        (pin - dt * DVec3::from(seq.mean_hinge_force_n)).length(),
        1e-9,
    )?;
    check("free time", air - seq.airborne_duration_s, 1e-10)?;
    let expected = &fine.samples[index(end)];
    check(
        "center of mass",
        com(obs).distance(expected.expected_com_m.into()),
        1e-9,
    )?;
    for (body, target) in [
        (obs.foot, &expected.frame.foot),
        (obs.leg, &expected.frame.shank),
    ] {
        let actual = DQuat::from_array(body.orientation);
        let expected = DQuat::from_array(target.orientation_xyzw);
        check(
            "orientation",
            (actual - expected * actual.dot(expected).signum()).length(),
            1e-10,
        )?;
        check(
            "position",
            DVec3::from(body.position).distance(target.position_m.into()),
            1e-9,
        )?;
        check(
            "velocity",
            DVec3::from(body.velocity).distance(target.velocity_m_s.into()),
            1e-9,
        )?;
        check(
            "angular velocity",
            DVec3::from(body.angular_velocity).distance(target.angular_velocity_rad_s.into()),
            1e-8,
        )?;
    }
    Ok(())
}

pub(super) fn run(c: Case, fine: &Trial, step_us: u64) -> Result<Run> {
    if step_us == 0
        || !step_us.is_multiple_of(fine.step_us)
        || c.drive != Drive::Command
        || c.name != fine.case
    {
        return Err("clock or command does not match reference".into());
    }
    let mut scene = Scene::new(c)?;
    let mut impacts = Vec::new();
    let mut samples = Vec::new();
    let mut start = 0;
    let mut loss = 0.;
    let mut work = 0.;
    let mut end = 0;
    loop {
        // c.step() belongs to the reference clock. Read the command at
        // the left boundary even when the observation step is shortened.
        let torque = if end == 0 {
            0.
        } else {
            c.effort(start + c.step())
        };
        if torque != 0. {
            scene.world.add_joint_effort(scene.joint, torque)?;
        }
        let seq = scene.world.step_moving_ankle_sequence(
            scene.joint,
            scene.plane,
            Duration::from_nanos(end - start),
        )?;
        let obs = scene.read()?;
        if end > 0 {
            compare_interval(&seq, start, end, fine, obs)?;
        }
        if seq.impacts.len() != seq.impact_losses_j.len() || seq.tail.is_some() {
            return Err("unexpected powered strike series".into());
        }
        let mut strike = 0.;
        for (h, &energy) in seq.impacts.iter().zip(&seq.impact_losses_j) {
            let reference = fine.landings.get(impacts.len()).ok_or("extra strike")?;
            let hit = Impact::new(h.strike.impact.ok_or("missing jump")?, start);
            check(
                "strike time",
                hit.time_s - reference.hit.expected_time_s,
                1e-10,
            )?;
            check(
                "normal impulse",
                hit.normal_impulse_ns - reference.expected_normal_impulse_ns,
                1e-9,
            )?;
            check(
                "strike traction",
                DVec3::from(h.tangential_impulse_ns)
                    .distance(reference.hit.expected_tangential_impulse_ns.into()),
                1e-9,
            )?;
            check("impact loss", energy - reference.hit.expected_loss_j, 1e-9)?;
            strike += hit.normal_impulse_ns;
            impacts.push(Strike {
                hit,
                tick_end_ns: end,
                tangential_impulse_ns: h.tangential_impulse_ns,
                energy_loss_j: energy,
                expected_time_s: reference.hit.expected_time_s,
                expected_normal_impulse_ns: reference.expected_normal_impulse_ns,
            });
        }
        loss += seq.impact_loss_j + seq.support.map_or(0., |s| s.friction_loss_j);
        work += seq.motor_work_j;
        let expected = &fine.samples[(end / c.step()) as usize];
        check("loss", loss - expected.cumulative_loss_j, 1e-9)?;
        check("work", work - expected.frame.cumulative_work_j, 1e-9)?;
        let mut frame = Frame::new(
            end,
            obs,
            MovingAnkleStep::default(),
            seq.support.map(Support::from),
            torque,
            work,
        );
        frame.strike_impulse_ns = strike;
        frame.mean_hinge_force_n = seq.mean_hinge_force_n;
        samples.push(SampleStep {
            frame,
            airborne_duration_s: seq.airborne_duration_s,
            liftoff_times_s: seq
                .liftoff_times_s
                .into_iter()
                .map(|t| t + start as f64 * 1e-9)
                .collect(),
            cumulative_loss_j: loss,
            total_ground_impulse_ns: seq.total_ground_impulse_ns,
            corner_impulses_ns: seq.corner_impulses_ns,
        });
        if end == c.duration() {
            break;
        }
        start = end;
        let boundary = if start < 30 * MS {
            30 * MS
        } else if start < 42 * MS {
            42 * MS
        } else {
            c.duration()
        };
        end = (start + step_us * 1000).min(boundary);
    }
    if impacts.len() != 2
        || !samples
            .iter()
            .flat_map(|s| s.liftoff_times_s.iter().copied())
            .eq([30_000_000_f64 * 1e-9])
    {
        return Err("missing commanded release or return".into());
    }
    Ok(Run {
        case: c.name,
        step_us,
        duration_ns: c.duration(),
        gravity_m_s2: G,
        friction: c.mu,
        foot_mass_kg: 2.,
        shank_mass_kg: 6.,
        foot_half_extents_m: FOOT,
        shank_half_extents_m: LEG,
        foot_anchor_local_m: [0., 0., A],
        shank_anchor_local_m: [0., 0., -B],
        sole_local_m: SOLE,
        impacts,
        samples,
    })
}

pub(super) fn write(out: &mut dyn Write) -> Result<()> {
    #[derive(Serialize)]
    struct Comparison {
        trials: Vec<Run>,
    }
    let mut trials = Vec::new();
    for c in grid(250).into_iter().take(2) {
        let fine = trial(c)?;
        for step_us in [2000, 10000, 58000] {
            trials
                .push(run(c, &fine, step_us).map_err(|e| format!("{} {step_us} us: {e}", c.name))?);
        }
    }
    serde_json::to_writer(&mut *out, &Comparison { trials })?;
    writeln!(out)?;
    out.flush()?;
    Ok(())
}
