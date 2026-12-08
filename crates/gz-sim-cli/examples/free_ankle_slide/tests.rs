// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::Last;

#[test]
fn all_clocks_match_at_public_boundaries_and_at_the_clipped_terminal_state() -> Result<()> {
    for i in 0..grid(250).len() {
        let baseline = trial(grid(250)[i])?;
        for step in [500, 1000, 2000] {
            let t = trial(grid(step)[i])?;
            assert_eq!(t.edge_time_s.is_some(), baseline.edge_time_s.is_some());
            for (k, s) in t.samples.iter().enumerate() {
                let fine = if s.reached_edge {
                    baseline.samples.last().unwrap()
                } else {
                    &baseline.samples[k * (step / 250) as usize]
                };
                assert!((s.time_s - fine.time_s).abs() < 1e-10);
                assert!((s.pitch_rad - fine.pitch_rad).abs() < 1e-10);
                assert!((s.yaw_rad - fine.yaw_rad).abs() < 1e-10);
                assert!((s.cumulative_slip_m - fine.cumulative_slip_m).abs() < 1e-10);
                assert!((s.cumulative_loss_j - fine.cumulative_loss_j).abs() < 1e-9);
                if k > 0 {
                    let load = s.frame.support.as_ref().unwrap();
                    let start = (k - 1) * (step / 250) as usize + 1;
                    let end = (k * (step / 250) as usize).min(baseline.samples.len() - 1);
                    for side in 0..4 {
                        let sum = baseline.samples[start..=end]
                            .iter()
                            .map(|s| {
                                let h = s.frame.support.as_ref().unwrap();
                                DVec3::from(h.corner_tangential_impulses_ns[side])
                                    .with_z(h.load.normal.corner_impulses_ns[side])
                            })
                            .sum::<DVec3>();
                        let actual = DVec3::from(load.corner_tangential_impulses_ns[side])
                            .with_z(load.load.normal.corner_impulses_ns[side]);
                        assert!(sum.distance(actual) < 1e-9);
                    }
                }
            }
        }
    }
    Ok(())
}

#[test]
fn rigid_translation_only_when_the_hinge_is_at_the_shank_center() -> Result<()> {
    let c = grid(2000)[1];
    let t = trial(c)?;
    let u = c.local.normalize();
    for s in t.samples {
        assert!(s.pitch_rad.abs() < 1e-10 && s.yaw_rad.abs() < 1e-10);
        let d = c.local.length() * s.time_s - 0.5 * c.mu * G * s.time_s.powi(2);
        assert!(DVec3::from(s.frame.foot.position_m).distance((u * d).with_z(HZ)) < 1e-10);
        assert!((s.cumulative_loss_j - c.mu * M * G * d).abs() < 1e-10);
    }
    let free = trial(grid(2000)[0])?;
    let last = free.samples.last().unwrap();
    assert!(last.yaw_rad > 0.25 && last.pitch_rad > 0.5);
    let f = last.frame.support.as_ref().unwrap();
    let a = DVec3::from(f.corner_tractions_n[0]);
    let b = DVec3::from(f.corner_tractions_n[3]);
    assert!(a.cross(b).length() > 0.1);
    assert!((last.pitch_rad + last.frame.angle_rad).abs() < 1e-10);
    Ok(())
}

#[test]
fn mirrored_yaw_and_reversed_pitch_follow_the_local_contact_points() -> Result<()> {
    let base = trial(grid(2000)[0])?;
    for (i, mask, pitch_sign, yaw_sign) in [(2, 0, 1., 1.), (3, 2, 1., -1.), (4, 3, -1., 1.)] {
        let other = trial(grid(2000)[i])?;
        for (a, b) in base.samples.iter().zip(&other.samples).skip(1) {
            assert!((pitch_sign * a.pitch_rad - b.pitch_rad).abs() < 1e-10);
            assert!((other.yaw_rad + yaw_sign * a.yaw_rad - b.yaw_rad).abs() < 1e-10);
            let loads = |s: &Tick| {
                s.frame
                    .support
                    .as_ref()
                    .unwrap()
                    .load
                    .normal
                    .corner_forces_n
            };
            for j in 0..4 {
                assert!((loads(a)[j] - loads(b)[j ^ mask]).abs() < 1e-8);
            }
            assert!((a.cumulative_loss_j - b.cumulative_loss_j).abs() < 1e-9);
        }
    }
    Ok(())
}

#[test]
fn first_unloading_precedes_the_actual_support_boundary() -> Result<()> {
    let c = grid(2000)[5];
    let t = trial(c)?;
    let active = |s: &Tick| {
        s.frame
            .support
            .as_ref()
            .unwrap()
            .load
            .normal
            .corner_forces_n
            .iter()
            .filter(|x| **x > 1e-8)
            .count()
    };
    assert_eq!(active(&t.samples[1]), 4);
    assert!(
        t.samples
            .iter()
            .any(|s| !s.reached_edge && s.time_s > 0. && active(s) == 3)
    );
    let s = t.samples.last().unwrap();
    assert_eq!(active(s), 2);
    assert!(s.reached_edge && s.time_s < s.frame.time_ns as f64 * 1e-9);
    assert!((s.time_s - 0.043_093_535_598).abs() < 1e-10);
    let h = s.frame.support.as_ref().unwrap();
    let f = &s.frame.foot;
    let local = DQuat::from_array(f.orientation_xyzw).conjugate()
        * (DVec3::from(h.load.normal.center_of_pressure_m) - DVec3::from(f.position_m));
    assert!((local.y - W).abs() < 1e-10);
    assert!(
        (h.load.normal.duration_s - (s.time_s - t.samples[t.samples.len() - 2].time_s)).abs()
            < 1e-13
    );
    Ok(())
}

#[test]
fn oracle_converges_through_contact_changes() -> Result<()> {
    for i in [0, 5, 6] {
        let c = grid(2000)[i];
        let solve = |h| -> Result<_> {
            let mut x = State::initial(c);
            let mut impulse = [DVec3::ZERO; 4];
            let mut time = 0.;
            for _ in 0..END / c.step() {
                let expected = x.advance(c, h)?;
                x = expected.end;
                time += expected.duration;
                for (a, j) in impulse.iter_mut().zip(x.ground) {
                    *a += j;
                }
                if expected.edge {
                    break;
                }
            }
            Ok((time, x, impulse))
        };
        let (time, x, j) = solve(10e-6)?;
        let mut last = f64::INFINITY;
        for h in [2e-3, 1e-3, 500e-6, 20e-6] {
            let (t, y, k) = solve(h)?;
            let error = y.q.distance(x.q)
                + y.v.distance(x.v)
                + k.iter().zip(j).map(|(a, b)| a.distance(b)).sum::<f64>();
            assert!(
                error < last / 2.,
                "case {i} h {h} error {error} previous {last}"
            );
            last = error;
            if h == 20e-6 {
                assert!(error < 1e-9 && (time - t).abs() < 1e-11);
            }
        }
    }
    Ok(())
}

#[test]
fn pause_reset_and_atomic_refusal_after_an_edge() -> Result<()> {
    let c = grid(2000)[5];
    let mut p = Player::new(c)?;
    let mut scene = Scene::new(c)?;
    let original = p.read()?;
    let mut steps = Vec::new();
    p.sim.set_paused(true);
    for _ in 0..END / c.step() {
        let direct = c.solve(
            &mut scene.world,
            scene.joint,
            scene.plane,
            Duration::from_nanos(c.step()),
        )?;
        let state = scene.read()?;
        p.sim.step_exact(1)?;
        assert_eq!(p.sim.world().resource::<Last>().0, direct);
        steps.push(direct);
        p.sim.tick()?;
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        let read = p.read()?;
        assert_eq!(read.foot, state.foot);
        assert_eq!(read.leg, state.leg);
        assert_eq!(read.joint, state.joint);
        assert_eq!(read.normal, state.normal);
        if direct.reached_edge {
            break;
        }
    }
    assert!(steps.last().unwrap().reached_edge);
    p.sim.reset()?;
    assert_eq!(p.read()?.foot, original.foot);
    assert_eq!(p.read()?.leg, original.leg);
    for h in steps {
        assert_eq!(p.advance()?, h);
    }
    // A fault terminates the schedule. The unsupported continuation
    // must leave both the clock and the last accepted state intact.
    let clock = p.sim.elapsed();
    let before = p.read()?;
    assert!(p.advance().is_err());
    assert_eq!(clock, p.sim.elapsed());
    let after = p.read()?;
    assert_eq!(after.foot, before.foot);
    assert_eq!(after.leg, before.leg);
    assert_eq!(after.joint, before.joint);
    assert_eq!(after.normal, before.normal);
    assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    Ok(())
}

#[test]
fn reject_wrong_traction_directions_compensating_errors_and_missing_moments() -> Result<()> {
    let c = grid(2000)[0];
    let mut p = Player::new(c)?;
    let prev = p.read()?;
    let h = p.advance()?;
    let s = p.read()?;
    let r = State::initial(c).advance(c, 20e-6)?;
    let mutations: [fn(&mut StepReport); 26] = [
        |x| x.reached_edge = true,
        |x| x.support.duration_s = 0.,
        |x| x.support.duration_s = 0.003,
        |x| x.support.duration_s *= 0.5,
        |x| x.support.sticking = true,
        |x| x.support.motor_work_j = 1.,
        |x| x.support.friction_loss_j = -1.,
        |x| x.support.slip_distance_m = -1.,
        |x| x.support.corner_forces_n[0] = -1.,
        |x| x.support.corner_impulses_ns[0] = -1.,
        |x| {
            x.corner_tractions_n[0][2] = 1.;
            x.corner_tractions_n[1][2] = -1.;
        },
        |x| x.corner_tangential_impulses_ns[0][2] = 1.,
        |x| x.corner_tangential_impulses_ns[0][1] = 1.,
        |x| x.corner_tractions_n[0][0] *= -1.,
        |x| x.support.corner_impulses_ns.swap(0, 1),
        |x| x.corner_tangential_impulses_ns[1][1] *= -1.,
        |x| x.support.normal_impulse_ns = 0.,
        |x| x.support.center_of_pressure_m[0] += 1e-3,
        |x| x.support.slip_velocity_m_s[1] *= -1.,
        |x| x.support.tangential_impulse_ns[0] *= -1.,
        |x| x.support.tangential_force_n[1] *= -1.,
        |x| x.support.slip_distance_m *= 2.,
        |x| x.support.friction_loss_j *= 2.,
        |x| x.mean_hinge_force_n[2] *= -1.,
        |x| {
            x.support.corner_forces_n[1] *= 2.;
            x.corner_tractions_n[1] = x.corner_tractions_n[1].map(|a| 2. * a);
        },
        |x| x.support.corner_forces_n[0] = f64::NAN,
    ];
    for f in mutations {
        let mut bad = h;
        f(&mut bad);
        assert!(Errors::default().load(c, &bad, prev, s, &r).is_err());
    }
    let mut bad = s;
    bad.foot.velocity = [0.; 3];
    bad.foot.angular_velocity = [0.; 3];
    assert!(Errors::default().load(c, &h, prev, bad, &r).is_err());
    let mut bad = s;
    bad.normal = 0.;
    assert!(Errors::default().load(c, &h, prev, bad, &r).is_err());
    for i in 0..3 {
        let mut initial = prev;
        match i {
            0 => initial.foot.velocity[0] = 0.,
            1 => initial.leg.velocity[0] = 0.,
            _ => initial.leg.angular_velocity[0] = 0.1,
        }
        assert!(Errors::default().load(c, &h, initial, s, &r).is_err());
    }
    let corrupt: [fn(&mut Observation); 7] = [
        |x| x.foot.position[0] = 0.,
        |x| x.leg.velocity[1] = 0.,
        |x| x.foot.orientation = [0.; 4],
        |x| x.leg.orientation = DQuat::from_rotation_z(0.1).to_array(),
        |x| x.leg.angular_velocity[1] = 0.,
        |x| x.joint.position = 0.,
        |x| x.joint.velocity = 0.,
    ];
    for f in corrupt {
        let mut bad = s;
        f(&mut bad);
        assert!(
            Errors::default()
                .motion(c, bad, r.end, measure::energy(s))
                .is_err()
        );
    }
    assert!(
        Errors::default()
            .motion(c, s, r.end, measure::energy(prev))
            .is_err()
    );
    Ok(())
}

#[test]
fn no_successful_export_for_refused_truncated_or_misclassified_trials() -> Result<()> {
    let c = grid(2000)[5];
    let invalid = Case { mu: 2., ..c };
    assert!(State::initial(invalid).advance(invalid, 20e-6).is_err());
    for bad in [
        invalid,
        Case { mu: f64::NAN, ..c },
        Case { step_us: 0, ..c },
        Case { edge: false, ..c },
    ] {
        let mut out = Vec::new();
        assert!(write_report(&mut out, [c, bad].into_iter()).is_err());
        assert!(out.is_empty());
    }
    let mut short = [0u8; 64];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    let mut out = Vec::new();
    write_report(&mut out, [c].into_iter())?;
    let v: serde_json::Value = serde_json::from_slice(&out)?;
    assert_eq!(
        v["trials"][0]["edge_time_s"],
        v["trials"][0]["samples"]
            .as_array()
            .unwrap()
            .last()
            .unwrap()["time_s"]
    );
    Ok(())
}
