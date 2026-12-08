// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::{Last, Player};

#[test]
fn geometric_impulses_and_remaining_energy_agree_with_the_entire_train() -> Result<()> {
    for step in [2000, 10_000, 50_000, 200_000] {
        for c in grid(step) {
            let t = trial(c)?;
            let last = t.samples.last().unwrap();
            assert!(last.frame.gaps_m.iter().all(|g| g.abs() < 1e-11));
            assert!((last.cumulative_loss_j - 0.5 * M * c.speed * c.speed).abs() < 1e-9);
            assert!(
                last.frame
                    .support
                    .as_ref()
                    .unwrap()
                    .normal
                    .corner_forces_n
                    .iter()
                    .all(|f| (*f - M * G / 4.).abs() < 1e-9)
            );
            if c.mu <= LIMIT {
                assert!(t.returns.is_empty() && t.settlement.tail.is_none());
                assert_eq!(last.cumulative_impact_loss_j, 0.);
                continue;
            }
            let tail = t.settlement.tail.unwrap();
            let first = &t.returns[0];
            let mut sum = tail.normal_impulse_ns;
            for hit in &t.returns {
                sum += hit.resolved_impact.normal_impulse_ns;
            }
            assert!((sum - first.resolved_impact.normal_impulse_ns / (1. - RATIO)).abs() < 1e-9);
            assert!(
                (last.cumulative_impact_loss_j - first.energy_loss_j / (1. - RATIO * RATIO)).abs()
                    < 1e-9
            );
            assert!(tail.normal_impulse_ns > 0. && tail.energy_loss_j > 0.);
            for pair in t.returns.windows(2) {
                let a = pair[0].resolved_impact;
                let b = pair[1].resolved_impact;
                assert!(
                    b.time_s > a.time_s
                        && (b.normal_impulse_ns - RATIO * a.normal_impulse_ns).abs() < 1e-10
                );
                assert!(
                    (DVec3::from(pair[0].tangential_impulse_ns) * RATIO
                        + DVec3::from(pair[1].tangential_impulse_ns))
                    .length()
                        < 1e-10
                );
                let previous = pair[0].sole[0].normal_impulse_ns > 0.;
                assert_ne!(previous, pair[1].sole[0].normal_impulse_ns > 0.);
            }
        }
    }
    Ok(())
}

#[test]
fn independent_time_quadrature_agrees_with_integrating_each_rock() -> Result<()> {
    let c = grid(2000)[1];
    let mut direct = Reference::new(c);
    let mut predicted = Oracle::new(c, 0.);
    let mut count = 0;
    for ns in (c.step()..=2_000_000_000).step_by(c.step() as usize) {
        let direct_hit = direct.advance(c, ns, 10e-6)?;
        let expected = predicted.advance(c, ns)?;
        assert_eq!(expected.jumps.len(), usize::from(direct_hit.is_some()));
        if let Some(j) = direct_hit {
            count += 1;
            assert!((j.time - expected.jumps[0].time).abs() < 1e-10);
            assert!(j.j.distance(expected.jumps[0].j) < 1e-9);
        }
        assert!(direct.state.q.distance(predicted.model.state.q) < 1e-10);
        assert!(direct.state.v.distance(predicted.model.state.v) < 1e-9);
    }
    assert!(count >= 12);
    Ok(())
}

#[test]
fn coarse_steps_preserve_mirrored_and_rotated_timing_and_total_load() -> Result<()> {
    let base = trial(grid(2000)[1])?;
    let settled = base.settlement.settled_time_s.unwrap();
    for c in grid(200_000).into_iter().skip(1).take(3) {
        let t = trial(c)?;
        assert!(
            t.returns
                .windows(2)
                .any(|p| p[0].tick_end_ns == p[1].tick_end_ns)
        );
        assert!((t.settlement.settled_time_s.unwrap() - settled).abs() < 1e-10);
        assert!(t.returns.len() < base.returns.len());
        for (i, s) in t.samples.iter().enumerate().skip(1) {
            let fine = &base.samples[(i - 1) * 100 + 1..=i * 100];
            let total = fine
                .iter()
                .map(|z| DVec3::from(z.total_ground_impulse_ns))
                .sum::<DVec3>();
            let signed = c.speed.signum();
            let expected = c.world(total.y * signed, total.z);
            assert!(expected.distance(s.total_ground_impulse_ns.into()) < 1e-9);
            assert!((s.roll_rad - signed * fine.last().unwrap().roll_rad).abs() < 1e-10);
            for k in 0..4 {
                let n = fine.iter().map(|z| z.corner_impulses_ns[k]).sum::<f64>();
                let j = if signed < 0. { k ^ 2 } else { k };
                assert!((s.corner_impulses_ns[j] - n).abs() < 1e-9);
            }
        }
    }
    Ok(())
}

#[test]
fn new_push_at_rest_is_a_second_slide_in_the_same_world() -> Result<()> {
    let t = trial(restart())?;
    let r = t.restart.unwrap();
    let times = t.settlement.settled_time_s.unwrap();
    assert!((r.settlement.settled_time_s.unwrap() - r.time_s - times).abs() < 1e-10);
    let n = t.returns.partition_point(|e| e.tick_end_ns <= END);
    assert!(n > 1 && 2 * n == t.returns.len());
    for (a, b) in t.returns[..n].iter().zip(&t.returns[n..]) {
        assert!((b.resolved_impact.time_s - r.time_s - a.resolved_impact.time_s).abs() < 1e-10);
        assert!((a.tangential_impulse_ns[1] + b.tangential_impulse_ns[1]).abs() < 1e-9);
    }
    let last = t.samples.last().unwrap();
    assert!((last.cumulative_loss_j - M * t.speed_m_s.powi(2)).abs() < 1e-9);
    assert!(last.com_m[1].abs() < 1e-10);
    assert!((last.cumulative_slip_m - 2. * t.expected_stop_distance_m).abs() < 1e-10);
    Ok(())
}

#[test]
fn bevy_pause_and_reset_keep_coarse_impact_receipts_and_rest_reproducible() -> Result<()> {
    let c = grid(200_000)[3];
    let mut direct = Scene::new(c)?;
    let mut runner = Player::new(c)?;
    let verify = |r: &Player, b: Observation| {
        let obs = r.read().unwrap();
        assert_eq!(obs.foot, b.foot);
        assert_eq!(obs.leg, b.leg);
        assert_eq!(obs.joint, b.joint);
        assert_eq!(obs.normal, b.normal);
    };
    let initial = direct.read()?;
    let mut reports = Vec::new();
    runner.sim.set_paused(true);
    for ns in (c.step()..=END).step_by(c.step() as usize) {
        let h = direct.sequence(c)?;
        runner.sim.step_exact(1)?;
        assert_eq!(runner.sim.world().resource::<Last>().0, h);
        reports.push(h);
        let state = direct.read()?;
        verify(&runner, state);
        runner.sim.tick()?;
        assert_eq!(runner.sim.elapsed(), Duration::from_nanos(ns));
        assert_eq!(
            runner.sim.world().resource::<Last>().0,
            MovingAnkleSequence::default()
        );
        verify(&runner, state);
    }
    runner.sim.reset()?;
    assert_eq!(
        runner.sim.world().resource::<Last>().0,
        MovingAnkleSequence::default()
    );
    verify(&runner, initial);
    for h in reports {
        runner.sim.step_exact(1)?;
        assert_eq!(runner.sim.world().resource::<Last>().0, h);
    }
    verify(&runner, direct.read()?);
    Ok(())
}

#[test]
fn malformed_impacts_and_fictitious_tails_fail_validation() -> Result<()> {
    let c = grid(200_000)[1];
    let mut scene = Scene::new(c)?;
    let mut oracle = Oracle::new(c, 0.);
    let mut settlement = Settlement::default();
    assert!(settlement.require_rest(c).is_err());
    for ns in (c.step()..=END).step_by(c.step() as usize) {
        let h = scene.sequence(c)?;
        let e = oracle.advance(c, ns)?;
        let reject = |bad: &MovingAnkleSequence| {
            assert!(
                Settlement::default()
                    .validate(c, ns, bad, &e, &mut Vec::new())
                    .is_err()
            );
        };
        if h.impacts.len() == 1 {
            let mut bad = h.clone();
            bad.impacts.clear();
            bad.impact_losses_j.clear();
            reject(&bad);
        }
        if h.tail.is_none() {
            continue;
        }
        let corruptions: [fn(&mut MovingAnkleSequence); 31] = [
            |h| h.support = None,
            |h| h.motor_work_j = 1.,
            |h| h.airborne_duration_s = 0.1,
            |h| h.liftoff_times_s.push(0.),
            |h| h.support.as_mut().unwrap().motor_work_j = 0.1,
            |h| h.impact_losses_j.clear(),
            |h| {
                h.impacts.clear();
                h.impact_losses_j.clear();
            },
            |h| h.impacts[0].strike.impact = None,
            |h| h.impacts[0].strike.impact.as_mut().unwrap().time_s = 0.,
            |h| h.impacts[0].strike.impact.as_mut().unwrap().time_s = 0.3,
            |h| h.impacts[0].support = h.support,
            |h| h.impacts[0].airborne_duration_s = 1.,
            |h| h.impacts[0].liftoff_time_s = Some(0.),
            |h| h.impacts[0].motor_work_j = 1.,
            |h| h.impacts[0].mean_hinge_force_n[0] = 1.,
            |h| h.impact_losses_j[0] = -1.,
            |h| h.impact_losses_j[0] += 0.1,
            |h| h.tail = None,
            |h| h.settled_time_s = None,
            |h| h.settled_time_s = Some(0.3),
            |h| h.tail.as_mut().unwrap().duration_s *= 0.5,
            |h| *h.settled_time_s.as_mut().unwrap() -= 0.0001,
            |h| h.impacts[0].tangential_impulse_ns[0] += 0.1,
            |h| h.impacts[0].sole.as_mut().unwrap()[0].sticking ^= true,
            |h| h.tail.as_mut().unwrap().normal_impulse_ns = 0.,
            |h| h.tail.as_mut().unwrap().tangential_impulse_ns[0] = 1.,
            |h| h.tail.as_mut().unwrap().corner_impulses_ns.swap(0, 2),
            |h| h.tail.as_mut().unwrap().energy_loss_j = 0.,
            |h| h.corner_impulses_ns[0] += 0.1,
            |h| h.total_ground_impulse_ns[1] += 0.1,
            |h| h.impact_loss_j += 0.1,
        ];
        for change in corruptions {
            let mut bad = h.clone();
            change(&mut bad);
            reject(&bad);
        }
        settlement.validate(c, ns, &h, &e, &mut Vec::new())?;
        assert!(settlement.validate(c, ns, &h, &e, &mut Vec::new()).is_err());
        return Ok(());
    }
    Err("missing test tail".into())
}

#[test]
fn no_partial_success_on_short_writes_or_failed_trial() -> Result<()> {
    let c = grid(200_000)[1];
    let mut out = Vec::new();
    assert!(write_report(&mut out, [c, Case { mu: f64::NAN, ..c }].into_iter()).is_err());
    assert!(out.is_empty());
    let mut short = [0u8; 10];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    write_report(&mut out, [c].into_iter())?;
    let v: serde_json::Value = serde_json::from_slice(&out)?;
    assert!(
        v["trials"][0]["tail"]["normal_impulse_ns"]
            .as_f64()
            .unwrap()
            > 0.
    );
    Ok(())
}

#[test]
fn stale_contact_events_clear_on_reset_and_on_missing_ground() -> Result<()> {
    let c = grid(200_000)[1];
    let mut p = Player::new(c)?;
    p.sim.step_exact(2)?;
    assert_eq!(p.sim.world().resource::<Last>().0.impacts.len(), 1);
    p.sim.reset()?;
    assert_eq!(
        p.sim.world().resource::<Last>().0,
        MovingAnkleSequence::default()
    );
    p.sim.step_exact(2)?;
    let mut be = p
        .sim
        .world_mut()
        .resource_mut::<gz_physics::PhysicsBackend>();
    assert!(
        be.downcast_mut::<MultiFidelityBackend>()
            .unwrap()
            .remove(p.plane)
    );
    assert!(p.read().is_err());
    assert!(p.advance().is_err());
    assert_eq!(
        p.sim.world().resource::<Last>().0,
        MovingAnkleSequence::default()
    );
    Ok(())
}

#[test]
fn infeasible_contact_and_unfinished_motion_do_not_publish_settled_trials() -> Result<()> {
    let c = grid(50_000)[1];
    assert!(Player::new(Case { step_us: 0, ..c }).is_err());
    // A flat foot cannot sustain this traction. On the leading side
    // the friction torque would require a tensile normal reaction.
    let impossible = Case { mu: 3., ..c };
    let mut player = Player::new(impossible)?;
    let before = player.read()?;
    assert!(player.advance().is_err());
    assert_eq!(player.read()?.foot, before.foot);
    assert_eq!(player.read()?.leg, before.leg);
    let mut out = Vec::new();
    assert!(write_report(&mut out, [impossible].into_iter()).is_err());
    assert!(out.is_empty());
    // On a nearly frictionless floor the fixed observation period
    // ends before the exact stop. Reporting rest would be misleading.
    assert!(trial(Case { mu: 0.001, ..c }).is_err());
    let mut p = Player::new(c)?;
    let before = p.read()?;
    assert!(
        p.push(Case {
            speed: f64::NAN,
            ..c
        })
        .is_err()
    );
    assert_eq!(p.read()?.foot, before.foot);
    assert_eq!(p.read()?.leg, before.leg);
    Ok(())
}

#[test]
fn export_requires_a_complete_line_and_successful_flush() -> Result<()> {
    struct Sink(bool);
    impl Write for Sink {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            if self.0 && bytes == b"\n" {
                return Err(std::io::ErrorKind::BrokenPipe.into());
            }
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Err(std::io::ErrorKind::WriteZero.into())
        }
    }
    for line in [false, true] {
        let e = write_report(&mut Sink(line), [grid(200_000)[1]].into_iter()).unwrap_err();
        let expected = if line {
            std::io::ErrorKind::BrokenPipe
        } else {
            std::io::ErrorKind::WriteZero
        };
        assert_eq!(e.downcast_ref::<std::io::Error>().unwrap().kind(), expected);
    }
    Ok(())
}
