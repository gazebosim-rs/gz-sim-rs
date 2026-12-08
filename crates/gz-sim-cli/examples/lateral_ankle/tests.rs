// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[path = "../rocking_ankle/replay/tests.rs"]
mod replay;

#[test]
fn flat_braking_matches_stop_distance_and_the_partial_impulse_on_the_stop_tick() -> Result<()> {
    for step_us in [2000, 1000, 500, 250] {
        for c in grid(step_us).into_iter().filter(|c| c.mu <= LIMIT) {
            let t = trial(c)?;
            let stop = c.speed.abs() / (c.mu * G);
            let i = (t.first_stuck_tick_ns / c.step()) as usize;
            let before = &t.samples[i - 1].frame;
            let after = &t.samples[i].frame;
            assert!(before.time_ns as f64 * 1e-9 < stop && stop < after.time_ns as f64 * 1e-9);
            assert!(!before.support.as_ref().unwrap().sticking);
            let load = after.support.as_ref().unwrap();
            let moving = stop - before.time_ns as f64 * 1e-9;
            assert!(load.sticking);
            assert!(
                (load.tangential_impulse_ns[1] + c.speed.signum() * M * c.mu * G * moving).abs()
                    < 1e-10
            );
            assert!(load.tangential_force_n[1].abs() < 1e-10);
            assert!(
                load.normal
                    .corner_forces_n
                    .iter()
                    .all(|f| (*f - M * G / 4.).abs() < 1e-10)
            );
            assert!(load.normal.corner_impulses_ns[0] != load.normal.corner_impulses_ns[3]);
            let distance = c.speed * c.speed / (2. * c.mu * G);
            for s in &t.samples[i..] {
                assert!((s.com_m[1] - c.speed.signum() * distance).abs() < 1e-10);
                assert!((s.cumulative_loss_j - 0.5 * M * c.speed.powi(2)).abs() < 1e-10);
                assert!(s.frame.gaps_m.iter().all(|z| z.abs() < 1e-10));
            }
        }
    }
    Ok(())
}

#[test]
fn a_zero_trailing_load_alone_does_not_mean_tipping() -> Result<()> {
    for delta in [-1e-5, 0., 1e-5] {
        let c = Case {
            mu: LIMIT + delta,
            ..grid(2000)[1]
        };
        let mut scene = Scene::new(c)?;
        let h = scene.advance(c, c.step())?;
        let a = h.support.unwrap();
        let s = scene.read()?;
        let q = DQuat::from_array(s.foot.orientation);
        let gap = s.foot.position[2] + (q * DVec3::from(SOLE[0])).z;
        if delta < 0. {
            assert!(a.corner_forces_n[0] > 0.);
        } else {
            assert!(a.corner_forces_n[0].abs() < 1e-10);
        }
        if delta > 0. {
            assert!(gap > 1e-11 && s.foot.angular_velocity[0] < 0.);
        } else {
            assert!(gap.abs() < 1e-12);
            assert!((a.center_of_pressure_m[1] - s.foot.position[1] - c.mu * H).abs() < 1e-10);
        }
    }
    Ok(())
}

#[test]
fn flat_stop_at_and_either_side_of_the_motor_clock() -> Result<()> {
    for shift in [-1e-9, 0., 1e-9] {
        let mut c = grid(2000)[0];
        c.speed = c.mu * G * (0.008 + shift);
        let mut scene = Scene::new(c)?;
        let mut traction = 0.;
        for i in 1..=5 {
            let a = scene.advance(c, i * c.step())?.support.unwrap();
            assert_eq!(a.sticking, i > 4 || (i == 4 && shift <= 0.));
            traction += a.tangential_impulse_ns[1];
        }
        assert!((traction + M * c.speed).abs() < 1e-11);
        assert!(
            (scene.read()?.foot.position[1] - c.speed * c.speed / (2. * c.mu * G)).abs() < 1e-12
        );
    }
    Ok(())
}

#[test]
fn one_edge_takes_the_return_while_the_old_contact_separates() -> Result<()> {
    let t = trial(grid(2000)[2])?;
    let j = &t.returns[0];
    let k = (j.tick_end_ns / 2_000_000) as usize;
    let i = (t.first_stuck_tick_ns / 2_000_000) as usize;
    assert!(i < k);
    for p in &t.samples[i..] {
        assert!(p.frame.support.as_ref().unwrap().sticking);
        assert!((p.cumulative_slip_m - t.expected_stop_distance_m).abs() < 1e-10);
    }
    assert!(t.samples[i].frame.foot.velocity_m_s[1].abs() > 1e-3);
    let peak = t
        .samples
        .iter()
        .map(|s| s.frame.gaps_m[0])
        .fold(0., f64::max);
    assert!((0.009..0.010).contains(&peak));
    for p in &j.sole[..2] {
        assert!(p.incoming_speed_m_s < 0.);
        assert!(p.normal_impulse_ns > 0.4);
        assert!(p.outgoing_speed_m_s.abs() < 1e-10);
    }
    for p in &j.sole[2..] {
        assert!(p.incoming_speed_m_s.abs() < 1e-10);
        assert!(p.normal_impulse_ns.abs() < 1e-10);
        assert!(p.outgoing_speed_m_s > 0.);
    }
    assert!(j.energy_loss_j > 0.);
    assert!(t.samples[k - 1].frame.gaps_m[0] > 0.);
    assert!(t.samples[k].frame.gaps_m[2] > 0.);
    let support = &t.samples[k].frame.support.as_ref().unwrap().normal;
    assert!(support.corner_impulses_ns.iter().all(|j| *j > 0.));
    assert!(support.corner_forces_n[2].abs() < 1e-10);
    Ok(())
}

#[test]
fn reversing_and_yawing_the_motion_preserves_the_solution_at_all_clocks() -> Result<()> {
    let fine = trial(grid(250)[2])?;
    for step_us in [2000, 1000, 500, 250] {
        for c in grid(step_us).into_iter().filter(|c| c.mu > LIMIT) {
            let t = trial(c)?;
            let sign = c.speed.signum();
            let hit = &t.returns[0];
            let baseline = &fine.returns[0];
            assert!((hit.resolved_impact.time_s - baseline.resolved_impact.time_s).abs() < 1e-10);
            assert!(
                (hit.resolved_impact.normal_impulse_ns
                    - baseline.resolved_impact.normal_impulse_ns)
                    .abs()
                    < 1e-9
            );
            assert!((t.expected_stop_time_s - fine.expected_stop_time_s).abs() < 1e-10);
            for (i, s) in t.samples.iter().enumerate() {
                let f = &fine.samples[i * (step_us / 250) as usize];
                assert!((s.roll_rad - sign * f.roll_rad).abs() < 1e-10);
                assert!((s.cumulative_loss_j - f.cumulative_loss_j).abs() < 1e-9);
                assert!((DVec3::from(s.com_m).dot(c.lateral()) - sign * f.com_m[1]).abs() < 1e-10);
                assert!(
                    (s.frame.gaps_m[if sign > 0. { 0 } else { 2 }] - f.frame.gaps_m[0]).abs()
                        < 1e-10
                );
            }
        }
    }
    Ok(())
}

#[test]
fn independent_projected_solution_converges_through_two_transitions() -> Result<()> {
    let c = grid(2000)[2];
    let solve = |h| -> Result<_> {
        let mut r = Reference::new(c);
        let mut jump = None;
        for ns in (c.step()..=END).step_by(c.step() as usize) {
            if let Some(j) = r.advance(c, ns, h)? {
                assert!(jump.replace(j).is_none());
            }
        }
        Ok((r, jump.unwrap()))
    };
    let (fine, first) = solve(10e-6)?;
    let mut previous = [f64::INFINITY; 3];
    for step in [2e-3, 1e-3, 500e-6, 20e-6] {
        let (r, j) = solve(step)?;
        let errors = [
            (first.time - j.time).abs(),
            first.j.distance(j.j),
            r.state.v.distance(fine.state.v),
        ];
        if step == 20e-6 {
            assert!(errors[0] < 1e-10 && errors[1] < 1e-9 && errors[2] < 1e-9);
            assert!((r.stop.unwrap().0 - fine.stop.unwrap().0).abs() < 1e-10);
            assert!((r.distance - fine.distance).abs() < 1e-10);
        } else {
            for i in 0..3 {
                assert!(
                    errors[i] < previous[i] / 4.,
                    "h={step} errors={errors:?} previous={previous:?}"
                );
            }
        }
        previous = errors;
    }
    Ok(())
}

#[test]
fn bevy_pause_reset_and_replay_include_contact_exchange() -> Result<()> {
    replay::verify(grid(2000)[1], END, 0)?;
    replay::verify(grid(2000)[6], END, 1)
}

#[test]
fn do_not_overwrite_an_earlier_strike_in_one_reference_interval() {
    let c = Case {
        step_us: 500_000,
        mu: 0.3,
        ..grid(2000)[2]
    };
    let e = Reference::new(c).advance(c, c.step(), 20e-6).err().unwrap();
    assert!(e.to_string().contains("second reference strike"));
}
#[test]
fn stale_or_inconsistent_smooth_reactions_fail() -> Result<()> {
    let c = grid(2000)[0];
    let mut scene = Scene::new(c)?;
    let mut reference = Reference::new(c);
    let before = scene.read()?;
    let h = scene.advance(c, c.step())?;
    let s = scene.read()?;
    reference.advance(c, c.step(), 20e-6)?;
    let bad_loads: [fn(&mut AnkleSupport); 13] = [
        |a| a.sticking = true,
        |a| a.slip_distance_m = -1.,
        |a| a.friction_loss_j = -1.,
        |a| a.duration_s = 0.,
        |a| a.normal_impulse_ns = 0.,
        |a| a.slip_velocity_m_s[1] *= -1.,
        |a| a.slip_distance_m = 0.,
        |a| a.friction_loss_j = 0.,
        |a| a.tangential_force_n[0] = 1.,
        |a| a.tangential_impulse_ns[1] = 0.,
        |a| a.corner_forces_n[0] = -1.,
        |a| a.corner_forces_n.swap(0, 2),
        |a| a.corner_impulses_ns.swap(1, 3),
    ];
    for corrupt in bad_loads {
        let mut load = h.support.unwrap();
        corrupt(&mut load);
        assert!(Errors::default().load(c, load, &reference).is_err());
    }
    let bad_steps: [fn(&mut MovingAnkleStep); 6] = [
        |a| a.support = None,
        |a| a.liftoff_time_s = Some(0.),
        |a| a.airborne_duration_s = 0.001,
        |a| a.motor_work_j = 0.1,
        |a| a.mean_hinge_force_n[1] *= -1.,
        |a| a.tangential_impulse_ns[2] = 1.,
    ];
    for corrupt in bad_steps {
        let mut bad = h;
        corrupt(&mut bad);
        assert!(Errors::default().momentum(c, bad, before, s).is_err());
    }
    let mut bad = s;
    bad.normal = 0.;
    assert!(Errors::default().momentum(c, h, before, bad).is_err());
    let bad_states: [fn(&mut Observation); 7] = [
        |a| a.foot.orientation = [0.; 4],
        |a| a.leg.orientation = DQuat::from_rotation_y(0.1).to_array(),
        |a| a.foot.position[0] += 0.1,
        |a| a.leg.velocity[1] = 0.,
        |a| a.foot.angular_velocity[1] = 1.,
        |a| a.joint.position = 0.1,
        |a| a.joint.velocity = 1.,
    ];
    for corrupt in bad_states {
        let mut bad = s;
        corrupt(&mut bad);
        assert!(
            Errors::default()
                .pose(c, bad, reference.state, reference.state.energy())
                .is_err()
        );
    }
    Ok(())
}
#[test]
fn invalid_grip_impulses_or_motion_at_a_return_are_rejected() -> Result<()> {
    let c = grid(2000)[2];
    let mut scene = Scene::new(c)?;
    let mut reference = Reference::new(c);
    for ns in (c.step()..=END).step_by(c.step() as usize) {
        let h = scene.advance(c, ns)?;
        let jump = reference.advance(c, ns, 20e-6)?;
        if jump.is_none() {
            continue;
        }
        assert!(measure::impact(c, ns, h, None).is_err());
        assert!(measure::impact(c, ns, MovingAnkleStep::default(), jump).is_err());
        let corruptions: [fn(&mut MovingAnkleStep); 20] = [
            |a| a.sticking = false,
            |a| a.sole.as_mut().unwrap()[0].sticking = false,
            |a| a.sole.as_mut().unwrap()[2].sticking = true,
            |a| {
                let ends = a.sole.as_mut().unwrap();
                ends[0].tangential_impulse_ns[2] = 1e-6;
                ends[1].tangential_impulse_ns[2] = -1e-6;
            },
            |a| a.sole.as_mut().unwrap()[0].tangential_impulse_ns[0] = 10.,
            |a| a.sole.as_mut().unwrap()[3].impact.effective_mass_kg = f64::NAN,
            |a| a.sole.as_mut().unwrap()[2].impact.effective_mass_kg = -1.,
            |a| a.sole.as_mut().unwrap()[1].impact.time_s += 1e-9,
            |a| a.sole.as_mut().unwrap()[0].impact.normal_impulse_ns = 0.,
            |a| a.sole.as_mut().unwrap().swap(0, 2),
            |a| a.sole.as_mut().unwrap()[3].impact.outgoing_speed_m_s = 0.,
            |a| a.strike.impact.as_mut().unwrap().incoming_speed_m_s = 0.,
            |a| a.strike.impact.as_mut().unwrap().angular_impulse_nms[0] *= -1.,
            |a| a.incoming_tangent_m_s[1] += 0.01,
            |a| a.outgoing_tangent_m_s[1] += 0.01,
            |a| a.strike.hinge_impulse_ns[1] *= -1.,
            |a| a.strike.hinge_angular_impulse_nms[0] += 0.1,
            |a| a.strike.incoming_rate_rad_s = 1.,
            |a| a.strike.outgoing_rate_rad_s = 1.,
            |a| a.tangential_impulse_ns[1] = 0.,
        ];
        for corrupt in corruptions {
            let mut bad = h;
            corrupt(&mut bad);
            assert!(measure::impact(c, ns, bad, jump).is_err());
        }
        return Ok(());
    }
    Err("missing test return".into())
}
#[test]
fn no_successful_export_on_invalid_trial_or_short_write() -> Result<()> {
    let c = grid(2000)[0];
    let mut out = Vec::new();
    for bad in [Case { mu: f64::NAN, ..c }, Case { speed: 2., ..c }] {
        assert!(write_report(&mut out, [c, bad].into_iter()).is_err());
        assert!(out.is_empty());
    }
    let mut short = [0u8; 32];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    write_report(&mut out, [c].into_iter())?;
    let report: serde_json::Value = serde_json::from_slice(&out)?;
    assert_eq!(
        report["trials"][0]["samples"].as_array().unwrap().len(),
        191
    );
    Ok(())
}
