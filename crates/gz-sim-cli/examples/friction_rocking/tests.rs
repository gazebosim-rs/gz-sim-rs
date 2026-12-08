// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
#[path = "../rocking_ankle/replay/tests.rs"]
mod replay;

#[test]
fn grip_threshold_follows_the_pinned_shank_moment_balance() -> Result<()> {
    // If the sole stays fixed, only the shank accelerates around the
    // ankle. The ground supplies its entire horizontal COM acceleration.
    let threshold = flat_threshold(5.);
    assert!((threshold - 0.2637660837963746).abs() < 1e-14);
    for delta in [-1e-5, 1e-5] {
        let c = Case {
            mu: threshold + delta,
            ..grid(10)[0]
        };
        let mut sim = Scene::new(c)?;
        let a = sim.advance(c, c.step())?.support.unwrap();
        let reference = Reference::new(c.mu).end(5.);
        assert_eq!(a.sticking, delta > 0.);
        assert_eq!(a.sticking, reference.direction == 0.);
        assert!((a.tangential_force_n[0] - reference.tangent).abs() < 1e-6);
        assert!(a.corner_forces_n.iter().all(|n| *n > 0.));
        if delta > 0. {
            assert_eq!(a.slip_distance_m, 0.);
            assert_eq!(a.friction_loss_j, 0.);
        } else {
            assert!(a.slip_velocity_m_s[0] > 0.);
            assert!(a.slip_distance_m > 0. && a.friction_loss_j > 0.);
        }
    }
    Ok(())
}

#[test]
fn flat_slide_reverses_then_stops_partway_through_a_public_step() -> Result<()> {
    let low = trial(grid(2000)[0])?;
    let load = |i: usize| low.samples[i].frame.support.as_ref().unwrap();
    let mut distance = 0.;
    for pair in low.samples[..=9].windows(2) {
        let dx = pair[1].frame.foot.position_m[0] - pair[0].frame.foot.position_m[0];
        distance += dx.abs();
        assert!(pair[1].frame.gaps_m.iter().all(|z| z.abs() < 1e-11));
    }
    assert!(load(4).slip_velocity_m_s[0] > 0. && load(5).slip_velocity_m_s[0] < 0.);
    // The 8–10 ms tick includes a turnaround, so endpoint displacements
    // necessarily undercount the integrated distance.
    assert!(low.samples[9].cumulative_slip_m > distance + 1e-7);
    assert!(!load(8).sticking && load(9).sticking);
    assert!(load(9).slip_distance_m > 0. && load(9).friction_loss_j > 0.);
    assert_eq!(load(10).slip_distance_m, 0.);
    assert_eq!(load(10).friction_loss_j, 0.);
    Ok(())
}

#[test]
fn matched_schedules_preserve_slip_and_jump_measurements_across_clocks() -> Result<()> {
    for (i, case) in grid(250).into_iter().enumerate() {
        let fine = trial(case)?;
        let last = fine.samples.last().unwrap();
        match i {
            0 => assert!((0.049..0.050).contains(&last.cumulative_slip_m)),
            1 => assert!((0.003..0.0035).contains(&last.cumulative_slip_m)),
            _ => assert_eq!(last.cumulative_slip_m, 0.),
        }
        for step_us in [2000, 1000, 500] {
            let c = Case { step_us, ..case };
            let t = trial(c)?;
            for (k, s) in t.samples.iter().enumerate() {
                let j = k * (step_us / 250) as usize;
                let other = &fine.samples[j];
                assert_eq!(other.frame.torque_nm, s.frame.torque_nm);
                assert!((other.cumulative_loss_j - s.cumulative_loss_j).abs() < 1e-9);
                assert!((other.cumulative_slip_m - s.cumulative_slip_m).abs() < 1e-10);
                assert!((other.frame.angle_rad - s.frame.angle_rad).abs() < 1e-10);
                if k > 0 {
                    let a = s.frame.support.as_ref().unwrap();
                    let b = other.frame.support.as_ref().unwrap();
                    assert_eq!(a.sticking, b.sticking);
                    if i == 2 {
                        assert!(a.sticking && a.friction_loss_j == 0.);
                    }
                }
            }
            for (hit, other) in t.returns.iter().zip(&fine.returns) {
                assert_eq!(hit.sticking, i > 0);
                assert!(hit.energy_loss_j > 0.);
                assert!((hit.resolved_impact.time_s - other.resolved_impact.time_s).abs() < 1e-10);
                assert!(
                    (hit.tangential_impulse_ns[0] - other.tangential_impulse_ns[0]).abs() < 1e-9
                );
                if i == 1 {
                    assert!(hit.incoming_tangent_m_s[0].abs() > 1e-3);
                    assert!(hit.outgoing_tangent_m_s[0].abs() < 1e-9);
                }
            }
        }
    }
    Ok(())
}

#[test]
fn independent_smooth_and_jump_integration_converges_for_sliding_and_recapture() -> Result<()> {
    for c in &grid(2000) {
        let run = |max_step: f64| -> Result<_> {
            let mut x = Reference::new(c.mu);
            let mut totals = glam::DVec2::ZERO;
            let mut hits = Vec::new();
            for ns in (c.step()..=END).step_by(c.step() as usize) {
                if let Some(h) =
                    x.advance((ns - c.step()) as f64 * 1e-9, 0.002, c.effort(ns), max_step)?
                {
                    hits.push(glam::DVec2::new(h.time, h.law.tangent));
                }
                totals += glam::DVec2::new(x.sums.distance, x.sums.loss);
            }
            assert_eq!(hits.len(), 4);
            Ok((x.state, totals, hits))
        };
        let (reference, integrals, events) = run(10e-6)?;
        let (public, totals, jumps) = run(20e-6)?;
        assert!(public.f.distance(reference.f) < 1e-10);
        assert!(public.l.distance(reference.l) < 1e-10);
        assert!(public.vf.distance(reference.vf) < 1e-9);
        assert!(public.vl.distance(reference.vl) < 1e-9);
        assert!((totals.x - integrals.x).abs() < 1e-10);
        assert!((totals.y - integrals.y).abs() < 1e-10);
        for (a, b) in jumps.iter().zip(&events) {
            assert!((a.x - b.x).abs() < 1e-11);
            assert!((a.y - b.y).abs() < 1e-10);
        }
        let mut previous = f64::INFINITY;
        for step in [1e-3, 500e-6, 250e-6] {
            let (x, sums, hits) = run(step)?;
            let mut error = x.vl.distance(reference.vl).max(sums.distance(integrals));
            for (hit, other) in hits.iter().zip(&events) {
                error = error.max(hit.distance(*other));
            }
            assert!(
                error < previous / 4.,
                "step={step} error={error} previous={previous}"
            );
            previous = error;
        }
        assert!(previous < 1e-8);
    }
    Ok(())
}

#[test]
fn reject_corrupted_smooth_reactions_and_impact_reports() -> Result<()> {
    let c = grid(2000)[0];
    let mut scene = Scene::new(c)?;
    let mut exact = Reference::new(c.mu);
    for ns in (c.step()..=82 * MS).step_by(c.step() as usize) {
        let h = scene.advance(c, ns)?;
        let jump = exact.advance((ns - c.step()) as f64 * 1e-9, 0.002, c.effort(ns), 20e-6)?;
        if ns == c.step() {
            let corruptions: [fn(&mut AnkleSupport); 8] = [
                |a| a.sticking = true,
                |a| a.friction_loss_j = -1.,
                |a| a.slip_distance_m = -1.,
                |a| a.slip_velocity_m_s[0] *= -1.,
                |a| a.tangential_force_n[1] = 1.,
                |a| a.tangential_impulse_ns[0] = 0.,
                |a| a.friction_loss_j = 0.,
                |a| a.slip_distance_m = f64::NAN,
            ];
            for corrupt in corruptions {
                let mut a = h.support.unwrap();
                corrupt(&mut a);
                assert!(compare::smooth(c.mu, a, exact.end(5.), exact.sums).is_err());
            }
            let mut bad = h;
            bad.tangential_impulse_ns = h.support.unwrap().tangential_impulse_ns;
            let mut incoming = h;
            incoming.incoming_tangent_m_s = [0.1, 0., 0.];
            let mut outgoing = h;
            outgoing.outgoing_tangent_m_s = [0., 0.1, 0.];
            assert!(compare::jump(c, ns, incoming, None).is_err());
            assert!(compare::jump(c, ns, outgoing, None).is_err());
            assert!(compare::jump(c, ns, bad, None).is_err());
        }
        if ns == 82 * MS {
            assert!(jump.is_some());
            assert!(compare::jump(c, ns, h, None).is_err());
            assert!(compare::jump(c, ns, MovingAnkleStep::default(), jump).is_err());
            let corruptions: [fn(&mut MovingAnkleStep); 14] = [
                |h| h.sticking = true,
                |h| h.tangential_impulse_ns[2] = 0.01,
                |h| h.sole.as_mut().unwrap()[1].tangential_impulse_ns[0] = 0.,
                |h| h.sole.as_mut().unwrap()[2].tangential_impulse_ns[1] = 1.,
                |h| h.sole.as_mut().unwrap()[3].impact.effective_mass_kg = f64::NAN,
                |h| h.sole.as_mut().unwrap()[0].impact.time_s += 1e-9,
                |h| h.sole.as_mut().unwrap()[0].impact.normal_impulse_ns = -1.,
                |h| h.sole.as_mut().unwrap().swap(0, 2),
                |h| h.strike.impact.as_mut().unwrap().angular_impulse_nms[1] *= -1.,
                |h| h.incoming_tangent_m_s[0] = 0.,
                |h| h.outgoing_tangent_m_s[0] = 0.,
                |h| h.strike.hinge_impulse_ns[2] *= -1.,
                |h| h.strike.hinge_angular_impulse_nms[1] = 1.,
                |h| h.strike.outgoing_rate_rad_s = h.strike.incoming_rate_rad_s,
            ];
            for corrupt in corruptions {
                let mut bad = h;
                corrupt(&mut bad);
                assert!(compare::jump(c, ns, bad, jump).is_err());
            }
        }
    }
    Ok(())
}
#[test]
fn failed_cases_and_short_writes_do_not_pass() -> Result<()> {
    let c = grid(2000)[0];
    let mut bytes = Vec::new();
    assert!(write_report(&mut bytes, [c, Case { mu: f64::NAN, ..c }].into_iter()).is_err());
    assert!(bytes.is_empty());
    let mut short = [0u8; 32];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    write_report(&mut bytes, [c].into_iter())?;
    let value: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert_eq!(value["trials"][0]["returns"].as_array().unwrap().len(), 4);
    Ok(())
}
#[test]
fn paused_bevy_and_reset_reproduce_grip_transition_and_impact_ticks() -> Result<()> {
    replay::verify(grid(2000)[1], END, 4)
}
