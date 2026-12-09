// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use player::Last;

fn grip(x: &Tick) -> &run::GripFrame {
    x.grip.as_ref().unwrap()
}

#[test]
fn all_quadrants_capture_once_and_keep_the_other_endpoint_moving() -> Result<()> {
    let corners = [
        Some(2),
        Some(1),
        Some(0),
        Some(3),
        Some(2),
        Some(2),
        Some(2),
        None,
        None,
    ];
    for (c, pin) in grid(500).into_iter().zip(corners) {
        let trace = trial(c)?;
        let mut anchor = None;
        let mut count = 0;
        for sample in &trace.samples {
            let g = grip(sample);
            if let Some(t) = g.times.grip_time_s {
                count += 1;
                assert!(t > 0. && t <= c.step() as f64 * 1e-9);
                assert_eq!(g.gripping_corner, pin);
            }
            if let Some(i) = g.gripping_corner {
                assert_eq!(count, 1);
                let point = DVec3::from(g.corner_positions_m[i]);
                let start = anchor.get_or_insert(point);
                assert!(start.distance(point) < 1e-11);
                assert!(g.corner_speeds_m_s[i] < 1e-11 && g.corner_speeds_m_s[i ^ 1] > 1e-3);
                assert!(g.corner_utilization[i] < 1.);
                assert!((g.corner_utilization[i ^ 1] - 1.).abs() < 1e-10);
                assert!(!sample.frame.support.as_ref().unwrap().load.sticking);
            }
        }
        assert_eq!(count, usize::from(pin.is_some()));
        assert_eq!(grip(trace.samples.last().unwrap()).gripping_corner, pin);
    }
    Ok(())
}

fn integrated_impulse(sample: &Tick, i: usize) -> DVec3 {
    let load = sample.frame.support.as_ref().unwrap();
    DVec3::from(load.corner_tangential_impulses_ns[i])
        .with_z(load.load.normal.corner_impulses_ns[i])
}

#[test]
fn coarsening_preserves_both_transitions_in_one_tick_and_each_corner_impulse() -> Result<()> {
    for (i, c) in grid(500).into_iter().enumerate() {
        let baseline = trial(c)?;
        for step in [1000, 2000, 4000, 20000] {
            let coarse = grid(step)[i];
            if !horizon(coarse).is_multiple_of(coarse.step()) {
                continue;
            }
            let trace = trial(coarse)?;
            if let Some(t) = trace.grip.unwrap().grip_time_s {
                assert!((t - baseline.grip.as_ref().unwrap().grip_time_s.unwrap()).abs() < 1e-10);
                if step == 20000 {
                    let x = trace.samples.last().unwrap();
                    assert!(x.edge_time_s.unwrap() < grip(x).times.grip_time_s.unwrap());
                    assert!(x.reached_edge);
                    // The corner diagonally opposite the pin unloaded
                    // during this same tick, after carrying some weight.
                    let opposite = grip(x).gripping_corner.unwrap() ^ 3;
                    assert!(integrated_impulse(x, opposite).z > 1e-4);
                    assert_eq!(
                        x.frame
                            .support
                            .as_ref()
                            .unwrap()
                            .load
                            .normal
                            .corner_forces_n[opposite],
                        0.
                    );
                }
            }
            let stride = (step / 500) as usize;
            for (k, x) in trace.samples.iter().enumerate().skip(1) {
                let fine = &baseline.samples[(k - 1) * stride + 1..=k * stride];
                let y = fine.last().unwrap();
                assert_eq!(grip(x).gripping_corner, grip(y).gripping_corner);
                assert!((x.cumulative_slip_m - y.cumulative_slip_m).abs() < 1e-10);
                assert!((x.cumulative_loss_j - y.cumulative_loss_j).abs() < 1e-9);
                for j in 0..4 {
                    let sum = fine.iter().map(|s| integrated_impulse(s, j)).sum::<DVec3>();
                    assert!(sum.distance(integrated_impulse(x, j)) < 1e-9);
                    let position = |s: &Tick| DVec3::from(grip(s).corner_positions_m[j]);
                    assert!(position(x).distance(position(y)) < 1e-9);
                }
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
fn bevy_pause_reset_replay_and_double_grip_rollback() -> Result<()> {
    let c = grid(4000)[0];
    let mut p = Player::new(c)?;
    let mut s = Scene::new(c)?;
    let initial = p.read()?;
    let mut steps = vec![];
    p.sim.set_paused(true);
    for _ in 0..horizon(c) / c.step() {
        let h = c.solve(
            &mut s.world,
            s.joint,
            s.plane,
            Duration::from_nanos(c.step()),
        )?;
        p.sim.step_exact(1)?;
        assert_eq!(p.sim.world().resource::<Last>().0, h);
        let clock = p.sim.elapsed();
        p.sim.tick()?;
        assert_eq!(p.sim.elapsed(), clock);
        assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
        same(s.read()?, p.read()?);
        steps.push(h);
    }
    p.sim.reset()?;
    same(initial, p.read()?);
    for h in steps {
        assert_eq!(p.advance()?, h);
    }
    let clock = p.sim.elapsed();
    let before = p.read()?;
    assert!(p.advance().is_err());
    same(before, p.read()?);
    assert_eq!(p.sim.elapsed(), clock);
    assert_eq!(p.sim.world().resource::<Last>().0, StepReport::default());
    Ok(())
}

#[test]
fn public_tick_split_one_nanosecond_around_the_first_grip() -> Result<()> {
    let c = grid(2000)[0];
    let mut end = None;
    // The 72.648758456... ms capture lies strictly between these ticks.
    for ns in [72_648_758, 72_648_759] {
        let mut s = Scene::new(c)?;
        let mut step = |ns| c.solve(&mut s.world, s.joint, s.plane, Duration::from_nanos(ns));
        let a = step(ns)?;
        let b = step(80_000_000 - ns)?;
        assert_eq!(a.gripping_corner.is_some(), ns == 72_648_759);
        assert_eq!(a.grip_time_s.is_some(), ns == 72_648_759);
        assert_eq!(b.grip_time_s.is_some(), ns == 72_648_758);
        assert_eq!(b.gripping_corner, Some(2));
        let at = a
            .grip_time_s
            .unwrap_or_else(|| ns as f64 * 1e-9 + b.grip_time_s.unwrap());
        assert!((at - 0.0726487584569).abs() < 1e-11);
        let observed = s.read()?;
        let pos = DVec3::from(observed.leg.position);
        assert!(pos.distance(*end.get_or_insert(pos)) < 1e-10);
    }
    Ok(())
}

fn reference(c: Case, h: f64) -> Result<(State, f64, [DVec3; 4])> {
    let mut x = State::initial(c);
    let mut grip = None;
    let mut impulse = [DVec3::ZERO; 4];
    for k in 0..horizon(c) / c.step() {
        let interval = x.advance(c, h)?;
        x = interval.end;
        if let Some(t) = interval.capture {
            assert!(grip.replace(t + (k * c.step()) as f64 * 1e-9).is_none());
        }
        for (j, d) in impulse.iter_mut().zip(x.ground) {
            *j += d;
        }
    }
    Ok((x, grip.unwrap(), impulse))
}

#[test]
fn reference_refinement_and_initial_stationary_corner() -> Result<()> {
    for i in [0, 1, 4, 5, 6] {
        let c = grid(4000)[i];
        let (x, t, impulse) = reference(c, 20e-6)?;
        let (y, u, j) = reference(c, 10e-6)?;
        assert!((t - u).abs() < 1e-11);
        assert!(x.q.distance(y.q) < 1e-10 && x.v.distance(y.v) < 1e-9);
        assert!((x.rate - y.rate).abs() < 1e-9 && (x.roll - y.roll).abs() < 1e-10);
        for (a, b) in impulse.into_iter().zip(j) {
            assert!(a.distance(b) < 1e-10);
        }
        let short = Case { step_us: 250, ..c };
        let r = State { grip: None, ..x }.advance(short, 20e-6)?;
        assert_eq!(r.capture, None);
        assert_eq!(r.end.grip, x.grip);
        assert!(x.rates(Case { mu: 1e-5, ..c }).is_err());
        if i == 0 {
            assert!(x.advance(c, 20e-6).is_err());
        }
    }
    Ok(())
}

#[test]
fn reject_corrupted_grip_receipts_and_static_traction_outside_the_cone() -> Result<()> {
    let c = grid(20000)[0];
    let mut p = Player::new(c)?;
    let mut state = State::initial(c);
    assert!(state.advance(c, 0.).is_err());
    assert!(state.advance(c, f64::NAN).is_err());
    assert!(trial(Case { step_us: 0, ..c }).is_err());
    assert!(
        trial(Case {
            step_us: 4000,
            local: DVec3::new(0.9, 0.6, 0.),
            ..c
        })
        .is_err()
    );
    for _ in 0..3 {
        p.advance()?;
        state = state.advance(c, 20e-6)?.end;
    }
    let before = p.read()?;
    let h = p.advance()?;
    let after = p.read()?;
    let expected = state.advance(c, 20e-6)?;
    expected.verify_grip(h.gripping_corner, h.grip_time_s)?;
    let i = h.gripping_corner.unwrap();
    for (pin, t) in [
        (None, h.grip_time_s),
        (Some(i ^ 1), h.grip_time_s),
        (Some(i), None),
        (Some(i), h.tipping.edge_time_s),
        (Some(i), Some(0.021)),
        (Some(i), Some(f64::NAN)),
        (Some(i), Some(0.010)),
    ] {
        assert!(expected.verify_grip(pin, t).is_err());
    }
    let load = |report: &FreeAnkleSlide, s| Errors::default().load(c, report, before, s, &expected);
    load(&h.tipping.slide, after)?;
    let mut false_stick = h.tipping.slide;
    false_stick.support.sticking = true;
    assert!(load(&false_stick, after).is_err());
    let mut overload = h.tipping.slide;
    overload.corner_tractions_n[i] = [c.mu * overload.support.corner_forces_n[i] + 1., 0., 0.];
    assert!(load(&overload, after).is_err());
    let mut drift = after;
    drift.foot.velocity[0] += 1e-5;
    assert!(load(&h.tipping.slide, drift).is_err());
    let mut out = Vec::new();
    assert!(
        write_report(
            &mut out,
            [
                c,
                Case {
                    name: "tipping_only",
                    step_us: 8000,
                    mu: 0.55,
                    ..c
                }
            ]
            .into_iter()
        )
        .is_err()
    );
    assert!(out.is_empty());
    Ok(())
}

// Rebuild the same already-gripped configuration on different materials.
// Only the friction limit changes. Both links retain the incoming twist.
fn resume(c: Case, x: State) -> Result<Scene> {
    let mut world = MultiFidelityBackend::new([0., 0., -G])?;
    let mu = IsotropicFriction::new(c.mu)?;
    let plane = world.spawn_material_plane(
        PlaneSpec {
            position: [0.; 3],
            orientation: DQuat::IDENTITY.to_array(),
            size: [10.; 2],
        },
        mu,
    )?;
    let bodies = x.bodies(c);
    let mut spawn = |j: usize, half_extents, mass| {
        let (p, v, q, w) = bodies[j];
        world.spawn_material_link(
            BodySpec {
                shape: Shape::Box { half_extents },
                mass: Some(mass),
                position: p.into(),
                velocity: v.into(),
            },
            RotationSpec {
                orientation: q.to_array(),
                angular_velocity: w.into(),
            },
            None,
            MaterialLinkMotion::Ordinary,
            mu,
        )
    };
    let body = spawn(0, FOOT, MF)?;
    let leg = spawn(1, LEG, ML)?;
    world.set_initial_restitution(body, Restitution::new(0.)?)?;
    let q = bodies[0].2;
    let hinge = bodies[0].0 + c.foot_arm() * (q * DVec3::Z);
    let joint = world.add_revolute(leg, body, hinge.into(), (q * DVec3::Y).into())?;
    Ok(Scene {
        world,
        body,
        leg,
        plane,
        joint,
    })
}

#[test]
fn fresh_scene_with_stationary_corner_uses_static_feasibility_without_another_stop() -> Result<()> {
    let c = grid(20000)[0];
    let (x, _, _) = reference(c, 20e-6)?;
    for mu in [c.mu, 1e-5] {
        let c = Case {
            mu,
            step_us: 500,
            ..c
        };
        let mut s = resume(c, x)?;
        let before = s.read()?;
        let result = c.solve(
            &mut s.world,
            s.joint,
            s.plane,
            Duration::from_nanos(c.step()),
        );
        if mu < 0.01 {
            assert!(x.rates(c).is_err());
            assert!(result.is_err());
            same(before, s.read()?);
        } else {
            let h = result?;
            assert_eq!(h.grip_time_s, None);
            assert_eq!(h.gripping_corner, x.grip);
            let expected = x.advance(c, 20e-6)?;
            Errors::default().load(c, &h.tipping.slide, before, s.read()?, &expected)?;
        }
    }
    Ok(())
}
