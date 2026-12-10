// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use oracle::jump;
use player::Last;

fn same(a: Observation, b: Observation) {
    assert_eq!(a.foot, b.foot);
    assert_eq!(a.leg, b.leg);
    assert_eq!(a.joint, b.joint);
    assert_eq!(a.normal, b.normal);
}

#[test]
fn nanosecond_neighbors_and_resumed_loads_assign_the_strike_once() -> Result<()> {
    let c = grid(2000)[0];
    let mut end = None;
    // A full-precision 148.929330497... ms landing falls between these ticks.
    for ns in [148_929_330, 148_929_331] {
        let mut s = Scene::new(c)?;
        let mut step = |ns| c.solve(&mut s.world, s.joint, s.plane, Duration::from_nanos(ns));
        let a = step(ns)?;
        let b = step(160_000_000 - ns)?;
        assert_eq!(a.impact.is_some(), ns == 148_929_331);
        assert_eq!(b.impact.is_some(), a.impact.is_none());
        let at = |k: MovingAnkleStep| k.strike.impact.unwrap().time_s;
        let time = a
            .impact
            .map(at)
            .unwrap_or_else(|| ns as f64 * 1e-9 + at(b.impact.unwrap()));
        assert!((time - 0.14892933049787).abs() < 1e-11);
        assert_eq!(b.motion.grip.tipping.edge_corners, Some([0, 1]));
        let pos = DVec3::from(s.read()?.leg.position);
        assert!(pos.distance(*end.get_or_insert(pos)) < 1e-10);
    }
    Ok(())
}

#[test]
fn paused_crossing_reset_and_later_cone_failure_are_atomic() -> Result<()> {
    let c = grid(20000)[0];
    let mut p = Player::new(c)?;
    let initial = p.read()?;
    let mut s = Scene::new(c)?;
    let mut reports = Vec::new();
    p.sim.set_paused(true);
    for _ in 0..10 {
        let h = c.solve(
            &mut s.world,
            s.joint,
            s.plane,
            Duration::from_nanos(c.step()),
        )?;
        p.sim.step_exact(1)?;
        assert_eq!(p.sim.world().resource::<Last>().0, h);
        reports.push(h);
        let time = p.sim.elapsed();
        p.sim.tick()?;
        assert_eq!(p.sim.elapsed(), time);
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        same(p.read()?, s.read()?);
    }
    assert!(reports[7].impact.is_some());
    assert_eq!(reports.iter().filter(|x| x.impact.is_some()).count(), 1);
    p.sim.reset()?;
    same(p.read()?, initial);
    for h in reports {
        assert_eq!(p.advance()?, h);
    }
    let before = p.read()?;
    let clock = p.sim.elapsed();
    assert!(p.advance().is_err());
    same(before, p.read()?);
    assert_eq!(p.sim.elapsed(), clock);
    assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    Ok(())
}

fn hit(x: &Tick) -> Option<jump::Strike> {
    x.rebound.as_ref().unwrap().impact
}
fn corner(x: &Tick, i: usize) -> DVec3 {
    let a = x.frame.support.as_ref().unwrap();
    let j =
        DVec3::from(a.corner_tangential_impulses_ns[i]).with_z(a.load.normal.corner_impulses_ns[i]);
    j + hit(x).map_or(DVec3::ZERO, |h| {
        DVec3::from(h.corner_tangential_impulses_ns[i]).with_z(h.corner_impulses_ns[i])
    })
}

#[test]
fn coarse_ticks_preserve_per_corner_impulse_energy_and_hinge_average() -> Result<()> {
    for i in [0, 5] {
        let fine = trial(grid(500)[i])?;
        let time = fine.rebound.unwrap().impact_time_s.unwrap();
        for step in [1000, 2000, 4000, 20000, 100000, 200000] {
            let stride = (step / 500) as usize;
            let coarse = trial(grid(step)[i])?;
            let at = coarse.rebound.unwrap().impact_time_s.unwrap();
            assert!((time - at).abs() < 1e-10);
            for (k, x) in coarse.samples.iter().enumerate().skip(1) {
                let group = &fine.samples[(k - 1) * stride + 1..=k * stride];
                let last = group.last().unwrap();
                assert_eq!(x.edge_corners, last.edge_corners);
                assert!((x.cumulative_loss_j - last.cumulative_loss_j).abs() < 1e-9);
                assert!((x.roll_rad - last.roll_rad).abs() < 1e-10);
                let mean = group
                    .iter()
                    .map(|s| DVec3::from(s.frame.mean_hinge_force_n))
                    .sum::<DVec3>()
                    / stride as f64;
                assert!(mean.distance(x.frame.mean_hinge_force_n.into()) < 1e-7);
                for j in 0..4 {
                    let total = group.iter().map(|s| corner(s, j)).sum::<DVec3>();
                    assert!(total.distance(corner(x, j)) < 1e-9);
                }
                let a = x.frame.support.as_ref().unwrap();
                let normal = a.load.normal.normal_impulse_ns + x.frame.strike_impulse_ns;
                assert!((normal - x.frame.foot.normal_impulse_ns).abs() < 1e-10);
            }
            if step == 200000 {
                let x = &coarse.samples[1];
                let first = x.edge_time_s.unwrap();
                let pin = x.grip.as_ref().unwrap().times.grip_time_s.unwrap();
                let stop = x.anchor.as_ref().unwrap().times.anchor_time_s.unwrap();
                let impact = hit(x).unwrap().time_s;
                assert!(first < pin && pin < stop && stop < impact && impact < x.time_s);
            }
        }
    }
    Ok(())
}

#[test]
fn landing_unloads_old_edge_and_dissipates_energy_without_regular_slip() -> Result<()> {
    for (i, c) in grid(1000).into_iter().enumerate() {
        let trace = trial(c)?;
        let strikes = trace.samples.iter().filter(|s| hit(s).is_some()).count();
        if i >= 6 {
            assert_eq!(strikes, 0);
            continue;
        }
        assert_eq!(strikes, 1);
        let k = trace.samples.iter().position(|x| hit(x).is_some()).unwrap();
        let (old, new) = (&trace.samples[k - 1], &trace.samples[k]);
        let h = hit(new).unwrap();
        let old_edge = old.edge_corners.unwrap();
        assert_eq!(new.edge_corners, Some(old_edge.map(|j| j ^ 2)));
        let last = trace.samples.last().unwrap();
        for j in old_edge {
            assert_eq!(h.corner_impulses_ns[j], 0.);
            assert!(h.outgoing_normal_m_s[j] > 0.);
            assert!(h.corner_impulses_ns[j ^ 2] > 0.);
            assert!(h.incoming_normal_m_s[j ^ 2] < 0.);
            assert!(last.frame.gaps_m[j] > 0.0003);
            assert!(last.frame.gaps_m[j ^ 2].abs() < 1e-11);
        }
        assert!(h.energy_loss_j > 0.);
        assert!((new.cumulative_loss_j - old.cumulative_loss_j - h.energy_loss_j).abs() < 1e-10);
        assert_eq!(new.cumulative_loss_j, last.cumulative_loss_j);
        assert_eq!(old.cumulative_slip_m, last.cumulative_slip_m);
        assert!(new.frame.support.as_ref().unwrap().load.sticking);
        assert_eq!(new.frame.strike_impulse_ns, h.normal_impulse_ns);
    }
    Ok(())
}

#[test]
fn independent_projection_and_trajectory_converge_after_return() -> Result<()> {
    for i in [0, 2, 4, 5] {
        let c = grid(200000)[i];
        let initial = State::initial(c);
        let a = initial.advance(c, 20e-6)?;
        let b = initial.advance(c, 10e-6)?;
        let (u, v) = (a.rebound.unwrap(), b.rebound.unwrap());
        assert!((u.time_s - v.time_s).abs() < 1e-11);
        assert!((u.energy_loss_j - v.energy_loss_j).abs() < 1e-10);
        assert!((u.normal_impulse_ns - v.normal_impulse_ns).abs() < 1e-10);
        assert!(DVec3::from(u.hinge_impulse_ns).distance(v.hinge_impulse_ns.into()) < 1e-10);
        assert!(a.end.q.distance(b.end.q) < 1e-10 && a.end.v.distance(b.end.v) < 1e-9);
        assert!((a.end.rate - b.end.rate).abs() < 1e-9 && (a.end.roll - b.end.roll).abs() < 1e-10);
        for (p, q) in a.end.ground.into_iter().zip(b.end.ground) {
            assert!(p.distance(q) < 1e-9);
        }
    }
    Ok(())
}

#[test]
fn corrupted_strikes_cannot_hide_inside_a_valid_smooth_report() -> Result<()> {
    let c = grid(200000)[0];
    let mut scene = Scene::new(c)?;
    let h = c.solve(
        &mut scene.world,
        scene.joint,
        scene.plane,
        Duration::from_nanos(c.step()),
    )?;
    let initial = State::initial(c);
    let r = initial.advance(c, 20e-6)?;
    let impact = h.impact.unwrap();
    jump::compare(c, &r, Some(impact))?;
    assert!(jump::compare(c, &r, None).is_err());
    let early = initial.advance(grid(4000)[0], 20e-6)?;
    assert!(jump::compare(c, &early, Some(impact)).is_err());
    let changes: &[fn(&mut MovingAnkleStep)] = &[
        |x| x.sole = None,
        |x| x.strike.impact = None,
        |x| x.support = Some(AnkleSupport::default()),
        |x| x.airborne_duration_s = 0.002,
        |x| x.mean_hinge_force_n[1] = 1.,
        |x| x.sticking = false,
        |x| x.strike.impact.as_mut().unwrap().time_s = 0.,
        |x| x.sole.as_mut().unwrap()[0].sticking = false,
        |x| x.sole.as_mut().unwrap()[2].sticking = true,
        |x| x.sole.as_mut().unwrap()[3].impact.normal_impulse_ns = 1e-11,
        |x| x.sole.as_mut().unwrap()[0].tangential_impulse_ns[0] = 2.,
        |x| x.sole.as_mut().unwrap()[0].tangential_impulse_ns[2] = 1e-7,
        |x| x.sole.as_mut().unwrap()[0].impact.effective_mass_kg = f64::NAN,
        |x| x.sole.as_mut().unwrap()[2].impact.effective_mass_kg = 0.,
        |x| x.sole.as_mut().unwrap()[1].impact.point_m[1] += 1e-3,
        |x| x.sole.as_mut().unwrap()[1].impact.angular_impulse_nms[0] = 0.,
        |x| x.sole.as_mut().unwrap()[1].impact.incoming_speed_m_s = 0.,
        |x| x.sole.as_mut().unwrap()[2].impact.outgoing_speed_m_s = 0.,
        |x| x.sole.as_mut().unwrap()[0].outgoing_tangent_m_s[0] = 0.1,
        |x| x.strike.impact.as_mut().unwrap().effective_mass_kg = 0.,
        |x| x.strike.impact.as_mut().unwrap().point_m[0] = f64::NAN,
        |x| x.strike.impact.as_mut().unwrap().angular_impulse_nms = [0.; 3],
        |x| x.strike.impact.as_mut().unwrap().normal_impulse_ns = 0.,
        |x| x.strike.impact.as_mut().unwrap().incoming_speed_m_s = 0.,
        |x| x.strike.impact.as_mut().unwrap().outgoing_speed_m_s = 1e-5,
        |x| x.tangential_impulse_ns = [0.; 3],
        |x| x.incoming_tangent_m_s[0] = 0.1,
        |x| x.strike.hinge_impulse_ns = [0.; 3],
        |x| x.strike.hinge_angular_impulse_nms = [0.; 3],
        |x| x.strike.incoming_rate_rad_s = 0.,
        |x| x.strike.outgoing_rate_rad_s = 0.,
        |x| {
            x.strike.impact.as_mut().unwrap().time_s += 1e-4;
            for end in x.sole.as_mut().unwrap() {
                end.impact.time_s += 1e-4;
            }
        },
    ];
    for (i, change) in changes.iter().enumerate() {
        let mut wrong = impact;
        change(&mut wrong);
        assert!(
            jump::compare(c, &r, Some(wrong)).is_err(),
            "accepted corrupted strike {i}"
        );
    }
    Ok(())
}

#[test]
fn no_report_when_expected_landing_is_outside_recording() -> Result<()> {
    let mut bytes = Vec::new();
    let c = Case {
        step_us: 144000,
        ..grid(4000)[0]
    };
    assert!(write_report(&mut bytes, std::iter::once(c)).is_err());
    assert!(bytes.is_empty());
    Ok(())
}
