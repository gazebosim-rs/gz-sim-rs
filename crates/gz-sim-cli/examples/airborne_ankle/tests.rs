// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[path = "../rocking_ankle/replay/tests.rs"]
mod replay;

#[test]
fn bevy_pause_and_reset_preserve_departure_and_both_types_of_return() -> Result<()> {
    for c in [grid(2000)[0], grid(2000)[3]] {
        replay::verify(
            c,
            c.duration(),
            if c.drive == Drive::Command { 2 } else { 1 },
        )?;
    }
    Ok(())
}

fn release(t: &Trial) -> &Tick {
    t.samples
        .iter()
        .find(|s| s.liftoff_time_s.is_some())
        .unwrap()
}

#[test]
fn immediate_and_smooth_releases_keep_distinct_work_and_impulse_clocks() -> Result<()> {
    for c in grid(2000) {
        let t = trial(c)?;
        let launch = release(&t);
        let a = &launch.frame.support.as_ref().unwrap().normal;
        assert_eq!(a.corner_forces_n, [0.; 4]);
        assert!(!launch.loaded_at_end);
        let time = launch.liftoff_time_s.unwrap();
        let separation = if c.drive == Drive::Command {
            assert!((time - 0.030).abs() < 1e-12);
            assert_eq!(a.duration_s, 0.);
            assert_eq!(a.normal_impulse_ns, 0.);
            assert_eq!(a.motor_work_j, 0.);
            assert!(launch.motor_work_j.abs() > 1e-4);
            let flat = &t.landings[1];
            assert_eq!(flat.feature, "flat");
            assert!(flat.corner_impulses_ns.iter().all(|n| *n > 0.));
            assert!(flat.hit.resolved_impact.time_s > 0.08);
            0.003
        } else {
            assert!((0.067..0.0672).contains(&time));
            assert!(a.duration_s > 0.001 && a.duration_s < 0.002);
            assert!((a.duration_s + launch.airborne_duration_s - 0.002).abs() < 1e-12);
            assert!(a.normal_impulse_ns > 0.);
            assert_eq!(a.normal_impulse_ns, launch.frame.foot.normal_impulse_ns);
            assert_eq!(launch.motor_work_j, 0.);
            if c.drive == Drive::Coast {
                0.0001
            } else {
                0.029
            }
        };
        let first = &t.landings[0];
        assert!(c.name.starts_with(first.feature));
        assert_eq!(
            first.corner_impulses_ns.iter().filter(|&&j| j > 0.).count(),
            2
        );
        let landing = &t.samples[(first.hit.tick_end_ns / c.step()) as usize];
        assert!(landing.loaded_at_end);
        let load = &landing.frame.support.as_ref().unwrap().normal;
        assert!(load.normal_impulse_ns > 0. && load.duration_s > 0.);
        assert!((landing.airborne_duration_s + load.duration_s - 0.002).abs() < 1e-12);
        assert!(
            (landing.frame.foot.normal_impulse_ns
                - load.normal_impulse_ns
                - first.hit.resolved_impact.normal_impulse_ns)
                .abs()
                < 1e-10
        );
        let mut max_gap = 0_f64;
        let mut flight = 0.;
        for s in t.samples.iter().skip(1) {
            flight += s.airborne_duration_s;
            if s.frame.support.is_none() {
                assert!(!s.loaded_at_end);
                assert_eq!(s.frame.foot.normal_impulse_ns, 0.);
                assert!((s.airborne_duration_s - 0.002).abs() < 1e-12);
                let gap = s.frame.gaps_m.into_iter().fold(f64::INFINITY, f64::min);
                assert!(gap > 0.);
                max_gap = max_gap.max(gap);
            }
        }
        assert!(max_gap > separation);
        assert!((time + flight - first.hit.resolved_impact.time_s).abs() < 1e-10);
        assert!(t.samples.last().unwrap().loaded_at_end);
    }
    Ok(())
}

#[test]
fn opposite_drive_mirrors_the_arc_and_refining_the_clock_preserves_it() -> Result<()> {
    for pair in grid(250).chunks_exact(2) {
        let fine = trial(pair[0])?;
        for step_us in [2000, 1000, 500, 250] {
            let a = trial(Case { step_us, ..pair[0] })?;
            let b = trial(Case { step_us, ..pair[1] })?;
            let lift = release(&a).liftoff_time_s.unwrap();
            assert!((lift - release(&fine).liftoff_time_s.unwrap()).abs() < 1e-10);
            assert!((lift - release(&b).liftoff_time_s.unwrap()).abs() < 1e-10);
            for (i, hit) in a.landings.iter().enumerate() {
                for other in [&fine.landings[i], &b.landings[i]] {
                    assert!(
                        (hit.hit.resolved_impact.time_s - other.hit.resolved_impact.time_s).abs()
                            < 1e-10
                    );
                    assert!(
                        (hit.hit.resolved_impact.normal_impulse_ns
                            - other.hit.resolved_impact.normal_impulse_ns)
                            .abs()
                            < 1e-9
                    );
                }
            }
            for (i, (p, q)) in a.samples.iter().zip(&b.samples).enumerate() {
                let f = &fine.samples[i * (step_us / 250) as usize];
                assert!((p.com_m[0] + q.com_m[0]).abs() < 1e-10);
                assert!((p.com_m[2] - q.com_m[2]).abs() < 1e-10);
                assert!((p.frame.gaps_m[0] - q.frame.gaps_m[1]).abs() < 1e-10);
                assert!((p.frame.angle_rad + q.frame.angle_rad).abs() < 1e-10);
                assert!((p.frame.angle_rad - f.frame.angle_rad).abs() < 1e-10);
                assert!((p.frame.cumulative_work_j - f.frame.cumulative_work_j).abs() < 1e-9);
                assert!((p.cumulative_loss_j - f.cumulative_loss_j).abs() < 1e-9);
            }
        }
    }
    Ok(())
}

#[test]
fn refining_the_independent_integration_preserves_flight_and_jump_loads() -> Result<()> {
    for c in grid(2000).into_iter().step_by(2) {
        let mut coarse = Model::new(c.mu);
        let mut fine = Model::new(c.mu);
        for ns in (c.step()..=c.duration()).step_by(c.step() as usize) {
            let a = coarse.advance(c, ns, 20e-6)?;
            let b = fine.advance(c, ns, 10e-6)?;
            assert_eq!(a.supported, b.supported);
            assert!((a.air - b.air).abs() < 1e-10);
            assert!(coarse.exact.state.f.distance(fine.exact.state.f) < 1e-10);
            assert!(coarse.exact.state.vl.distance(fine.exact.state.vl) < 1e-9);
            assert!(
                coarse
                    .exact
                    .state
                    .impulse
                    .distance(fine.exact.state.impulse)
                    < 1e-9
            );
            assert_eq!(a.jump.is_some(), b.jump.is_some());
            if let (Some(p), Some(q)) = (a.jump, b.jump) {
                assert!((p.time - q.time).abs() < 1e-10);
                assert!(p.law.state.impulse.distance(q.law.state.impulse) < 1e-9);
                assert!((p.law.tangent - q.law.tangent).abs() < 1e-9);
            }
        }
    }
    Ok(())
}

#[test]
fn fabricated_timings_and_airborne_disturbances_fail() -> Result<()> {
    let c = grid(2000)[2];
    let mut exact = Model::new(c.mu);
    let mut scene = Scene::new(c)?;
    let ns = 68 * MS;
    for end in (c.step()..ns).step_by(c.step() as usize) {
        scene.advance(c, end)?;
        exact.advance(c, end, 20e-6)?;
    }
    let launch = scene.advance(c, ns)?;
    let phase = exact.advance(c, ns, 20e-6)?;
    timing(c, ns, launch, &phase)?;
    let terminal = MovingAnkleStep {
        liftoff_time_s: Some(0.002),
        ..launch
    };
    let reference = Interval {
        liftoff: Some(0.068),
        air: phase.air,
        supported: true,
        ..Default::default()
    };
    assert!(timing(c, ns, terminal, &reference).is_err());
    let corruptions: [fn(&mut MovingAnkleStep); 8] = [
        |h| h.airborne_duration_s = -1e-12,
        |h| h.airborne_duration_s = 0.002000001,
        |h| h.liftoff_time_s = None,
        |h| h.liftoff_time_s = Some(0.003),
        |h| h.liftoff_time_s = Some(f64::NAN),
        |h| h.liftoff_time_s = Some(0.001),
        |h| h.airborne_duration_s = 0.,
        |h| h.support = None,
    ];
    for corrupt in corruptions {
        let mut bad = launch;
        corrupt(&mut bad);
        assert!(timing(c, ns, bad, &phase).is_err());
    }
    let before = scene.read()?;
    scene.advance(c, ns + c.step())?;
    let after = scene.read()?;
    free_motion(before, after, 0.002)?;
    let mut bad = after;
    bad.foot.position[2] += 0.001;
    assert!(free_motion(before, bad, 0.002).is_err());
    let mut bad = after;
    bad.leg.velocity[0] += 0.001;
    assert!(free_motion(before, bad, 0.002).is_err());
    let mut bad = after;
    bad.foot.angular_velocity[1] += 0.001;
    assert!(free_motion(before, bad, 0.002).is_err());
    Ok(())
}

#[test]
fn missing_launch_or_failed_export_is_not_a_valid_trial() -> Result<()> {
    let c = grid(2000)[0];
    let mut out = Vec::new();
    for bad in [
        Case { sign: 0., ..c },
        Case { mu: f64::NAN, ..c },
        Case {
            sign: f64::NAN,
            ..c
        },
    ] {
        assert!(write_report(&mut out, [c, bad].into_iter()).is_err());
        assert!(out.is_empty());
    }
    let mut short = [0; 32];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    write_report(&mut out, [c].into_iter())?;
    let report: serde_json::Value = serde_json::from_slice(&out)?;
    assert_eq!(report["trials"][0]["landings"].as_array().unwrap().len(), 2);
    Ok(())
}

#[test]
fn one_coast_interval_resolves_both_contacts_and_preserves_the_motor_clock() -> Result<()> {
    for c in grid(250).into_iter().take(2) {
        let fine = trial(c)?;
        let grouped = sequence::run(c, &fine, 58_000)?;
        assert_eq!(
            grouped
                .samples
                .iter()
                .map(|s| s.frame.time_ns)
                .collect::<Vec<_>>(),
            [0, 30 * MS, 42 * MS, 100 * MS]
        );
        let first = &grouped.impacts[0];
        let last = &grouped.impacts[1];
        assert_eq!(first.tick_end_ns, 100 * MS);
        assert_eq!(last.tick_end_ns, 100 * MS);
        assert!(first.hit.time_s < last.hit.time_s);
        let s = &grouped.samples[3];
        assert_eq!(s.frame.torque_nm, 0.);
        assert_eq!(
            s.frame.cumulative_work_j,
            grouped.samples[2].frame.cumulative_work_j
        );
        assert!(
            (s.frame.strike_impulse_ns - first.hit.normal_impulse_ns - last.hit.normal_impulse_ns)
                .abs()
                < 1e-12
        );
        assert!(
            (s.airborne_duration_s + s.frame.support.as_ref().unwrap().duration_s - 0.058).abs()
                < 1e-13
        );
        assert!(sequence::run(c, &fine, 0).is_err());
        assert!(sequence::run(c, &fine, 125).is_err());
    }
    Ok(())
}

#[test]
fn coarsening_cannot_hide_a_wrong_reference_load_or_missing_strike() -> Result<()> {
    let c = grid(250)[0];
    let mut fine = trial(c)?;
    fine.landings[0].hit.expected_corner_impulses_ns[0] += 0.01;
    assert!(sequence::run(c, &fine, 58_000).is_err());
    fine.landings.clear();
    assert!(sequence::run(c, &fine, 58_000).is_err());
    assert!(sequence::write(&mut &mut [0_u8; 8][..]).is_err());
    Ok(())
}

#[test]
fn incorrect_motion_or_forces_on_the_fine_clock_cannot_validate_a_coarse_run() -> Result<()> {
    let c = grid(250)[0];
    let edits: [fn(&mut Trial); 15] = [
        |t| t.samples[1].expected_airborne_duration_s += 0.001,
        |t| t.samples[1].frame.mean_hinge_force_n[1] += 1.,
        |t| t.samples[120].expected_com_m[0] += 0.01,
        |t| t.samples[120].frame.foot.orientation_xyzw[0] += 0.01,
        |t| t.samples[120].frame.foot.position_m[1] += 0.01,
        |t| t.samples[120].frame.shank.velocity_m_s[2] += 0.01,
        |t| t.samples[120].frame.foot.angular_velocity_rad_s[1] += 0.01,
        |t| t.samples[120].cumulative_loss_j += 0.01,
        |t| t.samples[120].frame.cumulative_work_j += 0.01,
        |t| t.landings[1].expected_normal_impulse_ns += 0.01,
        |t| t.landings[0].hit.expected_time_s += 0.001,
        |t| t.landings[0].hit.expected_loss_j += 0.01,
        |t| t.landings[0].hit.expected_tangential_impulse_ns[0] += 0.01,
        |t| t.landings[1].hit.expected_corner_impulses_ns.swap(0, 1),
        |t| t.case = "other_leg",
    ];
    for (i, edit) in edits.into_iter().enumerate() {
        let mut fine = trial(c)?;
        edit(&mut fine);
        assert!(sequence::run(c, &fine, 58_000).is_err(), "corruption {i}");
    }
    Ok(())
}
