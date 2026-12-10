// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::Last;

fn same(a: Observation, b: Observation) {
    assert_eq!(a.foot, b.foot);
    assert_eq!(a.leg, b.leg);
    assert_eq!(a.joint, b.joint);
    assert_eq!(a.normal, b.normal);
}

#[test]
fn projected_split_respects_each_cone_and_the_remaining_freedom() -> Result<()> {
    use edge::split;
    // Margins along the edge are 3 and 8. Minimize x²+(F-x)².
    let normal = [5., 10.];
    let across = [4., -6.];
    for (f, want) in [(4., [2., 2.]), (9., [3., 6.]), (-11., [-3., -8.])] {
        let actual = split(1., normal, across, f)?;
        assert_eq!(actual, want);
        assert_eq!(split(1., [10., 5.], [-6., 4.], f)?, [want[1], want[0]]);
        let objective = |x: f64| x * x + (f - x).powi(2);
        for j in -300..=300 {
            let x = j as f64 / 100.;
            if (f - x).abs() <= 8. {
                assert!(objective(x) >= objective(actual[0]) - 1e-12);
            }
        }
    }
    assert!(split(1., normal, across, 11.001).is_err());
    assert!(split(1., normal, [5.1, 0.], 0.).is_err());
    Ok(())
}

#[test]
fn physical_projection_then_cone_failure_preserves_last_valid_state() -> Result<()> {
    let c = grid(100_000)[6];
    let mut s = Scene::new(c)?;
    let mut x = State::initial(c);
    for _ in 0..2 {
        c.solve(
            &mut s.world,
            s.joint,
            s.plane,
            Duration::from_nanos(c.step()),
        )?;
        x = x.advance(c, 20e-6)?.end;
    }
    assert!(x.anchored);
    let before = s.read()?;
    let c = Case { step_us: 2500, ..c };
    let coarse = x.advance(c, 2e-6)?;
    let r = x.advance(c, 1e-6)?;
    let h = c.solve(
        &mut s.world,
        s.joint,
        s.plane,
        Duration::from_nanos(c.step()),
    )?;
    let after = s.read()?;
    assert!(h.anchored && h.anchor_time_s.is_none());
    let a = h.grip.tipping.slide;
    Errors::default().load(c, &a, before, after, &r)?;
    let along = DQuat::from_array(after.foot.orientation) * DVec3::X;
    let forces = a.corner_tractions_n.map(DVec3::from);
    assert!((along.dot(forces[2] - forces[3])).abs() > 0.1);
    for i in [2, 3] {
        let margin = c.mu * a.support.corner_forces_n[i] - forces[i].length();
        if i == 2 {
            assert!(margin > 0.1);
        } else {
            assert!(margin.abs() < 1e-9);
        }
        assert!(coarse.end.ground[i].distance(r.end.ground[i]) < 1e-9);
    }
    let c = Case { step_us: 500, ..c };
    assert!(r.end.advance(c, 1e-6).is_err());
    assert!(
        c.solve(
            &mut s.world,
            s.joint,
            s.plane,
            Duration::from_nanos(c.step())
        )
        .is_err()
    );
    same(after, s.read()?);
    Ok(())
}

#[test]
fn nanosecond_neighbors_assign_the_second_stop_once() -> Result<()> {
    let c = grid(2000)[0];
    let mut end = None;
    // Second stop at 89.604532052... ms lies between two integer clocks.
    for ns in [89_604_532, 89_604_533] {
        let mut s = Scene::new(c)?;
        let mut step = |ns| c.solve(&mut s.world, s.joint, s.plane, Duration::from_nanos(ns));
        let a = step(ns)?;
        let b = step(100_000_000 - ns)?;
        assert!(a.grip.grip_time_s.is_some() && b.grip.grip_time_s.is_none());
        assert_eq!(a.anchored, ns == 89_604_533);
        assert_eq!(a.anchor_time_s.is_some(), a.anchored);
        assert_eq!(a.grip.gripping_corner.is_some(), !a.anchored);
        assert!(b.anchored && b.grip.gripping_corner.is_none());
        assert_eq!(b.anchor_time_s.is_some(), !a.anchored);
        let t = a
            .anchor_time_s
            .unwrap_or_else(|| ns as f64 * 1e-9 + b.anchor_time_s.unwrap());
        assert!((t - 0.0896045320524).abs() < 1e-11);
        let position = DVec3::from(s.read()?.foot.position);
        assert!(position.distance(*end.get_or_insert(position)) < 1e-10);
    }
    Ok(())
}

#[test]
fn bevy_pause_reset_and_reject_a_return_to_flat_without_committing() -> Result<()> {
    let c = grid(36000)[0];
    let mut p = Player::new(c)?;
    let mut direct = Scene::new(c)?;
    let original = p.read()?;
    let mut reports = Vec::new();
    p.sim.set_paused(true);
    for _ in 0..4 {
        let h = c.solve(
            &mut direct.world,
            direct.joint,
            direct.plane,
            Duration::from_nanos(c.step()),
        )?;
        p.sim.step_exact(1)?;
        assert_eq!(p.sim.world().resource::<Last>().0, h);
        reports.push(h);
        let t = p.sim.elapsed();
        p.sim.tick()?;
        assert_eq!(p.sim.elapsed(), t);
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        same(direct.read()?, p.read()?);
    }
    let both = reports[2];
    assert!(both.grip.grip_time_s.unwrap() < both.anchor_time_s.unwrap());
    assert!(both.grip.gripping_corner.is_none() && both.anchored);
    p.sim.reset()?;
    same(original, p.read()?);
    for h in reports {
        assert_eq!(h, p.advance()?);
    }
    let t = p.sim.elapsed();
    let before = p.read()?;
    assert!(p.advance().is_err());
    assert_eq!(p.sim.elapsed(), t);
    same(before, p.read()?);
    assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    Ok(())
}

fn impulse(x: &Tick, i: usize) -> DVec3 {
    let s = x.frame.support.as_ref().unwrap();
    DVec3::from(s.corner_tangential_impulses_ns[i]).with_z(s.load.normal.corner_impulses_ns[i])
}
#[test]
fn coarsening_preserves_each_corner_impulse_across_all_three_events() -> Result<()> {
    for (i, clocks) in [
        (0, vec![1000, 2000, 4000, 36000, 144000]),
        (6, vec![1000, 2000, 4000, 100000]),
    ] {
        let baseline = trial(grid(500)[i])?;
        let at = baseline.anchor.unwrap().anchor_time_s.unwrap();
        for step in clocks {
            let coarse = trial(grid(step)[i])?;
            let stride = (step / 500) as usize;
            assert!((coarse.anchor.unwrap().anchor_time_s.unwrap() - at).abs() < 1e-10);
            for (k, x) in coarse.samples.iter().enumerate().skip(1) {
                let fine = &baseline.samples[(k - 1) * stride + 1..=k * stride];
                let last = fine.last().unwrap();
                assert!((x.cumulative_loss_j - last.cumulative_loss_j).abs() < 1e-9);
                assert!((x.cumulative_slip_m - last.cumulative_slip_m).abs() < 1e-10);
                assert!((x.roll_rad - last.roll_rad).abs() < 1e-10);
                assert!((x.pitch_rad - last.pitch_rad).abs() < 1e-10);
                for j in 0..4 {
                    let integrated = fine.iter().map(|s| impulse(s, j)).sum::<DVec3>();
                    assert!(integrated.distance(impulse(x, j)) < 1e-9);
                }
            }
            if step == 144000 {
                let x = &coarse.samples[1];
                let a = x.edge_time_s.unwrap();
                let b = x.grip.as_ref().unwrap().times.grip_time_s.unwrap();
                let d = x.anchor.as_ref().unwrap().times.anchor_time_s.unwrap();
                assert!(a < b && b < d && d < x.time_s);
                assert!(x.frame.support.as_ref().unwrap().load.sticking);
                assert!(x.cumulative_loss_j > 0. && x.cumulative_slip_m > 0.);
            }
        }
    }
    Ok(())
}

#[test]
fn fixed_endpoints_do_no_work_while_the_foot_keeps_rolling() -> Result<()> {
    for (i, c) in grid(2000).into_iter().enumerate() {
        let trace = trial(c)?;
        let records = trace
            .samples
            .iter()
            .filter(|x| x.anchor.as_ref().unwrap().anchored)
            .collect::<Vec<_>>();
        if i >= 8 {
            assert!(records.is_empty());
            assert!(trace.anchor.unwrap().anchor_time_s.is_none());
            continue;
        }
        let first = records[0];
        let pins = first.edge_corners.unwrap();
        let mut peak = 0_f64;
        for &x in records.iter().skip(1) {
            let h = x.frame.support.as_ref().unwrap();
            assert!(h.load.sticking && x.anchor.as_ref().unwrap().times.anchor_time_s.is_none());
            assert_eq!(x.cumulative_loss_j, first.cumulative_loss_j);
            assert_eq!(x.cumulative_slip_m, first.cumulative_slip_m);
            let g = x.grip.as_ref().unwrap();
            assert!(g.gripping_corner.is_none());
            assert!((x.yaw_rad - first.yaw_rad).abs() < 1e-11);
            for j in pins {
                let p = DVec3::from(g.corner_positions_m[j]);
                let q = first.grip.as_ref().unwrap().corner_positions_m[j];
                assert!(p.distance(q.into()) < 1e-11 && g.corner_speeds_m_s[j] < 1e-11);
                assert!(g.corner_utilization[j] <= 1. + 1e-10);
                peak = peak.max(x.frame.gaps_m[j ^ 2]);
            }
        }
        let gap = |x: &Tick| x.frame.gaps_m[pins[0] ^ 2];
        assert!(peak > gap(first) && peak > gap(records.last().unwrap()));
        if i == 6 || i == 7 {
            assert!((peak - 0.0035325).abs() < 1e-6);
        }
    }
    Ok(())
}

#[test]
fn reference_timing_dynamics_and_reactions_converge() -> Result<()> {
    for c in [grid(144000)[0], grid(144000)[4], grid(200000)[6]] {
        let x = State::initial(c);
        let fine = x.advance(c, 10e-6)?;
        let coarse = x.advance(c, 20e-6)?;
        assert!((fine.anchor.unwrap() - coarse.anchor.unwrap()).abs() < 1e-11);
        let (a, b) = (fine.end, coarse.end);
        assert!(a.q.distance(b.q) < 1e-10 && a.v.distance(b.v) < 1e-9);
        assert!((a.rate - b.rate).abs() < 1e-9 && (a.roll - b.roll).abs() < 1e-10);
        for (p, q) in a.ground.into_iter().zip(b.ground) {
            assert!(p.distance(q) < 1e-10);
        }
        for (p, q) in a.end_forces(c)?.into_iter().zip(b.end_forces(c)?) {
            assert!(p.distance(q) < 1e-8);
        }
    }
    Ok(())
}

#[test]
fn reject_spurious_anchors_hidden_slip_and_load_redistribution() -> Result<()> {
    let c = grid(36000)[0];
    let mut p = Player::new(c)?;
    let mut state = State::initial(c);
    for _ in 0..2 {
        p.advance()?;
        state = state.advance(c, 20e-6)?.end;
    }
    let h = p.advance()?;
    let r = state.advance(c, 20e-6)?;
    r.verify_anchor(h.anchored, h.anchor_time_s)?;
    for (flag, time) in [
        (false, h.anchor_time_s),
        (true, None),
        (true, h.grip.grip_time_s),
        (true, Some(0.02)),
        (true, Some(0.04)),
        (true, Some(f64::NAN)),
    ] {
        assert!(r.verify_anchor(flag, time).is_err());
    }
    let before = p.read()?;
    let next = p.advance()?;
    let after = p.read()?;
    let expected = r.end.advance(c, 20e-6)?;
    let valid = next.grip.tipping.slide;
    let load = |slide: &FreeAnkleSlide| Errors::default().load(c, slide, before, after, &expected);
    load(&valid)?;
    let mut wrong = valid;
    wrong.support.sticking = false;
    assert!(load(&wrong).is_err());
    let mut wrong = valid;
    wrong.support.friction_loss_j = 1e-12;
    assert!(load(&wrong).is_err());
    let mut wrong = valid;
    wrong.support.slip_distance_m = 1e-12;
    assert!(load(&wrong).is_err());
    // Equal and opposite forces along the edge leave the wrench unchanged.
    let mut wrong = valid;
    let delta = 0.01 * (DQuat::from_array(after.foot.orientation) * DVec3::X);
    for (j, d) in [(2, delta), (3, -delta)] {
        wrong.corner_tractions_n[j] = (DVec3::from(wrong.corner_tractions_n[j]) + d).into();
    }
    assert!(load(&wrong).is_err());
    assert!(
        trial(Case {
            name: "single_grip",
            mu: 0.55,
            ..grid(2000)[0]
        })
        .is_err()
    );
    Ok(())
}
