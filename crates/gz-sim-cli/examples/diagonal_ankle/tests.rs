// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::Last;

#[test]
fn endpoint_and_nanosecond_neighbors_survive_thousands_of_steps() -> Result<()> {
    for n in [1, 100, 4000, 10000] {
        for i in [0, 2, 3, 8] {
            for shift in [-1e-9, 0., 1e-9] {
                let mut c = grid(400_000 / n)[i];
                c.local = c.local.normalize() * (c.mu * G * (0.4 + shift));
                let mut s = Scene::new(c)?;
                let mut slip = 0.;
                for k in 1..=n + 1 {
                    let h = c.solve(
                        &mut s.world,
                        s.joint,
                        s.plane,
                        Duration::from_micros(c.step_us),
                    )?;
                    slip += h.support.slip_distance_m;
                    assert_eq!(
                        h.support.sticking,
                        k > n || (k == n && shift <= 0.),
                        "n={n} {c:?} tick {k} shift {shift}"
                    );
                }
                assert!((slip - c.local.length_squared() / (2. * c.mu * G)).abs() < 1e-10);
            }
        }
    }
    Ok(())
}

#[test]
fn only_nonnegative_minimum_norm_load_with_the_required_moments_is_selected() -> Result<()> {
    for (i, c) in grid(2000).into_iter().enumerate() {
        let mut p = Player::new(c)?;
        let h = p.advance()?;
        let f = h.support.corner_forces_n;
        if i < 4 {
            assert_eq!(f.iter().filter(|x| **x > 1e-10).count(), 4 - i);
        }
        let com = p.read()?.foot.position;
        let mut pressure = DVec3::ZERO;
        for k in 0..4 {
            pressure += f[k] * DVec3::from(SOLE[k]);
        }
        let cop = DVec3::from(com) + c.rotation() * pressure / (M * G);
        assert!(cop.distance(h.support.center_of_pressure_m.into()) < 1e-11);
        // Vary the self-equilibrated diagonal force. Every feasible
        // perturbation keeps both normal moments but increases cost.
        let cost = |x: [f64; 4]| x.iter().map(|v| v * v).sum::<f64>();
        for delta in [-0.1, 0.1] {
            let other = [f[0] + delta, f[1] - delta, f[2] - delta, f[3] + delta];
            assert!(other.iter().any(|x| *x < 0.) || cost(other) > cost(f));
        }
        let traction = DVec3::from(h.support.tangential_force_n);
        let u = (c.rotation() * c.local).normalize();
        assert!((traction.length() - c.mu * M * G).abs() < 1e-11);
        assert!(traction.cross(u).length() < 1e-11 && traction.dot(u) < 0.);
    }
    Ok(())
}

#[test]
fn diagonal_stops_preserve_travel_load_and_brake_impulse_on_partial_ticks() -> Result<()> {
    for step in CLOCKS {
        for c in grid(step) {
            let t = trial(c)?;
            let s = t.samples.last().unwrap();
            assert!((s.cumulative_slip_m - t.expected_stop_distance_m).abs() < 1e-11);
            assert!((s.cumulative_loss_j - 0.5 * M * c.local.length_squared()).abs() < 1e-10);
            let impulse = t
                .samples
                .iter()
                .map(|p| p.mean_brake_torque_nm)
                .sum::<f64>()
                * step as f64
                * 1e-6;
            assert!((impulse - c.leg_arm() * ML * c.local.x).abs() < 1e-10);
            let stop = &t.samples[(t.first_stuck_tick_ns / c.step()) as usize];
            let load = stop.frame.support.as_ref().unwrap();
            assert!(load.sticking && load.tangential_force_n == [0.; 3]);
            assert!(
                load.normal
                    .corner_forces_n
                    .iter()
                    .all(|f| (f - M * G / 4.).abs() < 1e-11)
            );
            assert!(DVec3::from(load.tangential_impulse_ns).length() > 1e-7);
            if c.braked {
                assert!(stop.mean_brake_torque_nm * c.local.x > 0.);
            } else {
                assert!(t.samples.iter().all(|z| z.mean_brake_torque_nm == 0.));
            }
        }
    }
    Ok(())
}

#[test]
fn corner_identity_follows_local_axes_and_pitch_brake_follows_fore_aft_slip() -> Result<()> {
    let reference = trial(grid(2000)[1])?;
    for (i, mask) in [(4, 1), (5, 2), (6, 3), (7, 0)] {
        let other = trial(grid(2000)[i])?;
        let sign = if mask & 1 == 0 { 1. } else { -1. };
        for (a, b) in reference.samples.iter().zip(other.samples).skip(1) {
            let x = a.frame.support.as_ref().unwrap();
            let y = b.frame.support.unwrap();
            for k in 0..4 {
                assert!(
                    (x.normal.corner_forces_n[k] - y.normal.corner_forces_n[k ^ mask]).abs()
                        < 1e-10
                );
            }
            assert!((sign * a.mean_brake_torque_nm - b.mean_brake_torque_nm).abs() < 1e-10);
            assert!((a.cumulative_slip_m - b.cumulative_slip_m).abs() < 1e-11);
        }
    }
    Ok(())
}

#[test]
fn just_inside_is_supported_and_outside_rejects_without_a_partial_step() -> Result<()> {
    for step in CLOCKS {
        for i in [2, 3, 8] {
            let c = grid(step)[i];
            trial(Case {
                mu: c.mu - 1e-8,
                ..c
            })?;
            reject(Case {
                mu: c.mu + 1e-8,
                ..c
            })?;
            assert!(reject(c).is_err());
        }
    }
    // Start under load then steer a fast slide beyond the narrower side.
    let c = Case {
        mu: 0.5,
        local: DVec3::new(0.48, 0.08, 0.),
        ..grid(2000)[1]
    };
    let mut s = Scene::new(c)?;
    let dt = Duration::from_nanos(c.step());
    c.solve(&mut s.world, s.joint, s.plane, dt)?;
    for id in [s.leg, s.body] {
        s.world.set_world_velocity(id, [0.25, 0.5, 0.], [0.; 3])?;
    }
    let before = s.read()?;
    let previous = s.world.normal_reaction_on(s.body, s.plane)?;
    assert!(matches!(
        c.solve(&mut s.world, s.joint, s.plane, dt),
        Err(PhysicsError::Unsupported { .. })
    ));
    let after = s.read()?;
    assert_eq!(before.leg, after.leg);
    assert_eq!(before.foot, after.foot);
    assert_eq!(before.joint, after.joint);
    assert_eq!(s.world.normal_reaction_on(s.body, s.plane)?, previous);
    Ok(())
}

#[test]
fn bevy_pause_reset_and_replay_clear_brake_and_support_reports() -> Result<()> {
    for i in [7, 9] {
        let c = grid(50_000)[i];
        let mut p = Player::new(c)?;
        let mut direct = Scene::new(c)?;
        let before = p.read()?;
        p.sim.set_paused(true);
        let mut reports = Vec::new();
        for tick in 1..=10 {
            let expected = c.solve(
                &mut direct.world,
                direct.joint,
                direct.plane,
                Duration::from_nanos(c.step()),
            )?;
            p.sim.step_exact(1)?;
            assert_eq!(p.sim.world().resource::<Last>().0, expected);
            assert_eq!(direct.read()?.leg, p.read()?.leg);
            reports.push(expected);
            p.sim.tick()?;
            assert_eq!(p.sim.elapsed(), Duration::from_nanos(tick * c.step()));
            assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
            assert_eq!(direct.read()?.foot, p.read()?.foot);
            assert_eq!(direct.read()?.normal, p.read()?.normal);
        }
        p.sim.reset()?;
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        assert_eq!(p.read()?.foot, before.foot);
        assert_eq!(p.read()?.leg, before.leg);
        for r in reports {
            assert_eq!(p.advance()?, r);
        }
        p.sim.reset()?;
        let mut backend = p
            .sim
            .world_mut()
            .resource_mut::<gz_physics::PhysicsBackend>();
        assert!(
            backend
                .downcast_mut::<MultiFidelityBackend>()
                .unwrap()
                .remove(p.plane)
        );
        assert!(p.advance().is_err());
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    }
    Ok(())
}

#[test]
fn reject_wrong_signed_loads_per_axis_clamping_and_inconsistent_motion() -> Result<()> {
    let c = grid(2000)[1];
    let mut p = Player::new(c)?;
    let prev = p.read()?;
    let h = p.advance()?;
    let s = p.read()?;
    let r = Sliding::new(c)?.at(c, c.step());
    let mutations: [fn(&mut StepReport); 18] = [
        |x| x.support.sticking = true,
        |x| x.support.motor_work_j = 1.,
        |x| x.support.friction_loss_j = -1.,
        |x| x.support.slip_distance_m = -1.,
        |x| x.support.duration_s = 0.,
        |x| x.support.normal_impulse_ns = 0.,
        |x| x.support.slip_velocity_m_s[1] *= -1.,
        |x| x.support.slip_distance_m = 0.,
        |x| x.support.friction_loss_j = 0.,
        |x| x.pin[2] *= -1.,
        |x| x.brake *= -1.,
        |x| x.support.tangential_impulse_ns[0] *= -1.,
        |x| x.support.tangential_force_n = [-0.32 * M * G, -0.32 * M * G, 0.],
        |x| x.support.center_of_pressure_m[0] += 1e-3,
        |x| x.support.corner_forces_n[0] = -1.,
        |x| x.support.corner_impulses_ns[1] = -1.,
        |x| x.support.corner_forces_n.swap(0, 1),
        |x| x.support.corner_impulses_ns.swap(0, 1),
    ];
    for f in mutations {
        let mut bad = h;
        f(&mut bad);
        assert!(Errors::default().load(c, bad, prev, s, &r).is_err());
    }
    let corrupt: [fn(&mut Observation); 7] = [
        |x| x.leg.position[0] += 0.1,
        |x| x.foot.velocity[1] += 0.1,
        |x| x.leg.orientation = [0.; 4],
        |x| x.foot.orientation = DQuat::from_rotation_z(0.1).to_array(),
        |x| x.leg.angular_velocity[1] = 0.3,
        |x| x.joint.velocity = 0.1,
        |x| x.joint.position = 0.2,
    ];
    for f in corrupt {
        let mut bad = s;
        f(&mut bad);
        assert!(
            Errors::default()
                .motion(
                    c,
                    bad,
                    &r,
                    h.support.slip_distance_m,
                    h.support.friction_loss_j
                )
                .is_err()
        );
    }
    let mut changed = s;
    changed.normal = 0.;
    assert!(Errors::default().load(c, h, prev, changed, &r).is_err());
    for id in [0, 1] {
        let mut wrong = prev;
        if id == 0 {
            wrong.foot.velocity[0] = 1.;
        } else {
            wrong.leg.velocity[0] = 1.;
        }
        assert!(Errors::default().load(c, h, wrong, s, &r).is_err());
    }
    assert!(Errors::default().motion(c, s, &r, 0., 0.).is_err());
    assert!(
        Errors::default()
            .motion(c, s, &r, h.support.slip_distance_m, 0.)
            .is_err()
    );
    Ok(())
}
#[test]
fn invalid_trials_and_incomplete_reports_are_errors() -> Result<()> {
    let c = grid(100_000)[0];
    for bad in [
        Case { mu: 0., ..c },
        Case { mu: 3., ..c },
        Case { mu: f64::NAN, ..c },
        Case {
            local: DVec3::ZERO,
            ..c
        },
        Case {
            local: DVec3::NAN,
            ..c
        },
    ] {
        assert!(Sliding::new(bad).is_err());
        let mut out = Vec::new();
        assert!(write_report(&mut out, [c, bad].into_iter()).is_err());
        assert!(out.is_empty());
    }
    assert!(trial(Case { mu: 0.001, ..c }).is_err());
    assert!(trial(Case { step_us: 0, ..c }).is_err());
    let mut short = [0u8; 32];
    assert!(write_report(&mut short.as_mut_slice(), [c].into_iter()).is_err());
    let mut full = Vec::new();
    write_report(&mut full, [c].into_iter())?;
    let report: serde_json::Value = serde_json::from_slice(&full)?;
    assert_eq!(report["rejected"].as_array().unwrap().len(), 8);
    Ok(())
}
