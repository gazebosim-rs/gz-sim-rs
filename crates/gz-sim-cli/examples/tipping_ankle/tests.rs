// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::Last;

fn loads(x: &Tick) -> &Contact {
    x.frame.support.as_ref().unwrap()
}

#[test]
fn all_clocks_agree_on_trajectory_and_integrated_loads_through_transition() -> Result<()> {
    for (i, c) in grid(500).into_iter().enumerate() {
        let fine = trial(c)?;
        for step in [1000, 2000, 8000] {
            let coarse = trial(grid(step)[i])?;
            let stride = (step / 500) as usize;
            assert_eq!(
                coarse.samples.iter().filter(|t| t.reached_edge).count(),
                usize::from(c.edge)
            );
            if let Some(t) = coarse.edge_time_s {
                assert!((t - fine.edge_time_s.unwrap()).abs() < 1e-10);
            }
            for (k, x) in coarse.samples.iter().enumerate().skip(1) {
                let group = &fine.samples[(k - 1) * stride + 1..=k * stride];
                let end = group.last().unwrap();
                assert_eq!(x.frame.time_ns, end.frame.time_ns);
                assert_eq!(x.edge_corners, end.edge_corners);
                assert!((x.roll_rad - end.roll_rad).abs() < 1e-10);
                assert!((x.yaw_rad - end.yaw_rad).abs() < 1e-10);
                assert!((x.pitch_rad - end.pitch_rad).abs() < 1e-10);
                assert!((x.cumulative_loss_j - end.cumulative_loss_j).abs() < 1e-9);
                let mean = group
                    .iter()
                    .map(|y| DVec3::from(y.frame.mean_hinge_force_n))
                    .sum::<DVec3>()
                    / stride as f64;
                assert!(mean.distance(x.frame.mean_hinge_force_n.into()) < 1e-7);
                for j in 0..4 {
                    let n = group
                        .iter()
                        .map(|y| loads(y).load.normal.corner_impulses_ns[j])
                        .sum::<f64>();
                    let t = group
                        .iter()
                        .map(|y| DVec3::from(loads(y).corner_tangential_impulses_ns[j]))
                        .sum::<DVec3>();
                    assert!((n - loads(x).load.normal.corner_impulses_ns[j]).abs() < 1e-9);
                    assert!(t.distance(loads(x).corner_tangential_impulses_ns[j].into()) < 1e-9);
                    assert!((x.frame.gaps_m[j] - end.frame.gaps_m[j]).abs() < 1e-10);
                }
            }
        }
    }
    Ok(())
}

#[test]
fn reversal_swaps_loaded_corners_without_losing_initial_loads() -> Result<()> {
    for (i, j, mask) in [(0, 1, 2), (0, 2, 3), (4, 5, 2)] {
        let a = trial(grid(8000)[i])?;
        let b = trial(grid(8000)[j])?;
        let t = a.samples.iter().find(|t| t.reached_edge).unwrap();
        assert_eq!(t.edge_corners, Some([2, 3]));
        assert!(
            loads(t).load.normal.corner_impulses_ns[..2]
                .iter()
                .sum::<f64>()
                > 0.
        );
        let end = a.samples.last().unwrap();
        assert!(end.roll_rad < 0.);
        if i == 4 {
            assert!((end.frame.gaps_m[0] - 0.000616258).abs() < 1e-9);
        }
        for (x, y) in a.samples.iter().zip(&b.samples).skip(1) {
            assert!((x.roll_rad + y.roll_rad).abs() < 1e-11);
            for k in 0..4 {
                assert!((x.frame.gaps_m[k] - y.frame.gaps_m[k ^ mask]).abs() < 1e-11);
                let n = |s: &Tick, k: usize| loads(s).load.normal.corner_forces_n[k];
                assert!((n(x, k) - n(y, k ^ mask)).abs() < 1e-7);
            }
        }
    }
    Ok(())
}

fn same(a: Observation, b: Observation) {
    assert_eq!(a.foot, b.foot);
    assert_eq!(a.leg, b.leg);
    assert_eq!(a.joint, b.joint);
    assert_eq!(a.normal, b.normal);
}

#[test]
fn resume_from_flat_terminal_state_once_including_paused_boundary() -> Result<()> {
    for c in grid(2000).into_iter().filter(|c| c.edge) {
        let mut scene = Scene::new(c)?;
        let dt = Duration::from_nanos(c.step());
        let mut x = flat::State::initial(c);
        for _ in 0..horizon(c) / c.step() {
            let step = scene
                .world
                .step_free_ankle_slide(scene.joint, scene.plane, dt)?;
            let flat = x.advance(c, 20e-6)?;
            x = flat.end;
            assert_eq!(step.reached_edge, flat.edge);
            if flat.edge {
                break;
            }
        }
        assert!(x.margin(c).abs() < 1e-12);
        let mut state = State {
            q: x.q,
            v: x.v,
            ..Default::default()
        };
        let before = scene.read()?;
        assert_eq!(
            c.solve(&mut scene.world, scene.joint, scene.plane, Duration::ZERO)?,
            StepReport::default()
        );
        same(before, scene.read()?);
        for event in [Some(0.), None] {
            let old = scene.read()?;
            let h = c.solve(&mut scene.world, scene.joint, scene.plane, dt)?;
            let expected = state.advance(c, 20e-6)?;
            assert_eq!(expected.verify(c, &h)?, event);
            let s = scene.read()?;
            let mut errors = Errors::default();
            errors.load(c, &h.slide, old, s, &expected)?;
            errors.motion(
                c,
                s,
                expected.end,
                measure::energy(old) - h.slide.support.friction_loss_j,
            )?;
            state = expected.end;
        }
    }
    Ok(())
}

#[test]
fn pause_reset_and_replay_match_direct_calls_on_both_sides_of_liftoff() -> Result<()> {
    let c = grid(8000)[0];
    let mut p = Player::new(c)?;
    let initial = p.read()?;
    let mut scene = Scene::new(c)?;
    let mut reports = Vec::new();
    p.sim.set_paused(true);
    for _ in 0..horizon(c) / c.step() {
        let h = c.solve(
            &mut scene.world,
            scene.joint,
            scene.plane,
            Duration::from_nanos(c.step()),
        )?;
        p.sim.step_exact(1)?;
        assert_eq!(p.sim.world().resource::<Last>().0, h);
        reports.push(h);
        let time = p.sim.elapsed();
        p.sim.tick()?;
        assert_eq!(p.sim.elapsed(), time);
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        same(p.read()?, scene.read()?);
    }
    assert!(reports.iter().any(|h| h.slide.reached_edge));
    assert_eq!(reports.last().unwrap().edge_corners, Some([2, 3]));
    p.sim.reset()?;
    same(initial, p.read()?);
    for h in reports {
        assert_eq!(p.advance()?, h);
    }
    Ok(())
}

#[test]
fn an_unsupported_return_to_the_sole_is_atomic() -> Result<()> {
    let c = Case {
        mu: 0.48,
        local: DVec3::new(0.9, 0.6, 0.),
        ..grid(8000)[0]
    };
    let mut p = Player::new(c)?;
    let mut x = State::initial(c);
    for _ in 0..5 {
        let h = p.advance()?;
        let r = x.advance(c, 20e-6)?;
        r.verify(c, &h)?;
        x = r.end;
    }
    assert!(x.roll < 0. && x.rate > 0.);
    let prior = p.read()?;
    let time = p.sim.elapsed();
    assert!(x.advance(c, 20e-6).is_err());
    assert!(p.advance().is_err());
    same(prior, p.read()?);
    assert_eq!(p.sim.elapsed(), time);
    assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    Ok(())
}

#[test]
fn independent_reference_converges_across_unloading_and_roll() -> Result<()> {
    for i in [0, 3, 4] {
        let c = grid(8000)[i];
        let solve = |h| -> Result<_> {
            let mut x = State::initial(c);
            let mut impulse = [DVec3::ZERO; 4];
            let mut event = None;
            for k in 0..horizon(c) / c.step() {
                let step = x.advance(c, h)?;
                if let Some(t) = step.event {
                    assert!(event.replace((k * c.step()) as f64 * 1e-9 + t).is_none());
                }
                x = step.end;
                for (sum, j) in impulse.iter_mut().zip(x.ground) {
                    *sum += j;
                }
            }
            Ok((event.unwrap(), x, impulse))
        };
        let (t, x, j) = solve(10e-6)?;
        let mut last = f64::INFINITY;
        for h in [2e-3, 1e-3, 500e-6, 20e-6] {
            let (time, y, k) = solve(h)?;
            let error = x.q.distance(y.q)
                + x.v.distance(y.v)
                + (x.roll - y.roll).abs()
                + (x.rate - y.rate).abs()
                + j.iter().zip(k).map(|(a, b)| a.distance(b)).sum::<f64>();
            assert!(
                error < last / 2.,
                "case {i} h {h} error {error} prior {last}"
            );
            last = error;
            if h == 20e-6 {
                assert!(error < 1e-9 && (t - time).abs() < 1e-11);
                for (a, b) in x.end_forces(c)?.into_iter().zip(y.end_forces(c)?) {
                    assert!(a.distance(b) < 1e-7);
                }
            }
        }
    }
    Ok(())
}

#[test]
fn reject_wrong_transition_clock_and_loads_on_lifted_endpoints() -> Result<()> {
    let c = grid(8000)[4];
    let mut p = Player::new(c)?;
    let h = p.advance()?;
    let mut r = State::initial(c).advance(c, 20e-6)?;
    let mutations: [fn(&mut StepReport); 10] = [
        |h| h.edge_corners = Some([3, 2]),
        |h| h.slide.reached_edge = false,
        |h| h.edge_time_s = None,
        |h| h.edge_time_s = Some(-1e-12),
        |h| h.edge_time_s = Some(1e-3),
        |h| h.edge_time_s = Some(f64::NAN),
        |h| h.slide.support.corner_forces_n[3] = 0.,
        |h| h.slide.support.corner_forces_n[1] = 1.,
        |h| h.slide.corner_tractions_n[0][0] = 1.,
        |h| h.slide.support.center_of_pressure_m[1] += 1e-4,
    ];
    r.verify(c, &h)?;
    for mutate in mutations {
        let mut wrong = h;
        mutate(&mut wrong);
        assert!(r.verify(c, &wrong).is_err());
    }
    // An event at dt is invalid even within numerical timing tolerance.
    let mut wrong = h;
    wrong.edge_time_s = Some(r.duration);
    r.event = Some(r.duration - 1e-12);
    assert!(r.verify(c, &wrong).is_err());

    let next = p.advance()?;
    let expected = r.end.advance(c, 20e-6)?;
    assert_eq!(expected.verify(c, &next)?, None);
    let mut wrong = next;
    wrong.slide.support.corner_impulses_ns[0] = 1e-9;
    assert!(expected.verify(c, &wrong).is_err());
    let mut wrong = next;
    wrong.slide.corner_tangential_impulses_ns[1][0] = 1e-9;
    assert!(expected.verify(c, &wrong).is_err());
    Ok(())
}

#[test]
fn reject_unphysical_reference_and_incomplete_recordings() -> Result<()> {
    let c = grid(8000)[4];
    let r = State::initial(c).advance(c, 20e-6)?;
    let mut x = r.end;
    x.v = glam::DVec4::ZERO;
    assert!(x.rates(c).is_err());
    let mut x = r.end;
    x.rate = 100.;
    assert!(x.rates(c).is_err());
    assert!(linear::solve([[0., 1.]]).is_err());
    let mut out = Vec::new();
    assert!(write_report(&mut out, [c, Case { edge: false, ..c }].into_iter()).is_err());
    assert!(out.is_empty());
    assert!(write_report(&mut &mut [0u8; 1][..], std::iter::once(c)).is_err());
    Ok(())
}
