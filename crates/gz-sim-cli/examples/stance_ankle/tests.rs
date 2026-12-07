// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

fn named(name: &str) -> Case {
    grid(2000).into_iter().find(|c| c.name == name).unwrap()
}

#[test]
fn the_landing_impulse_and_supported_weight_have_distinct_clocks() -> Result<()> {
    for step_us in [2000, 1000, 500, 250] {
        for name in ["hold", "early", "late"] {
            let c = Case {
                step_us,
                ..named(name)
            };
            let t = trial(c)?;
            let hits = t
                .samples
                .iter()
                .filter(|s| s.strike_impulse_ns > 0.)
                .collect::<Vec<_>>();
            assert_eq!(hits.len(), 1);
            let f = hits[0];
            let load = f.support.as_ref().unwrap();
            let supported = (f.time_ns - c.hit) as f64 * 1e-9;
            assert_eq!(f.time_ns, c.hit.div_ceil(c.step()) * c.step());
            assert!((load.duration_s - supported).abs() < 1e-12);
            assert!((f.strike_impulse_ns - 14.4).abs() < 1e-10);
            assert!((load.normal_impulse_ns - 8. * G * supported).abs() < 1e-10);
            if name == "hold" {
                assert_eq!(load.duration_s, 0.);
            }
            for s in t.samples.iter().filter(|s| s.time_ns >= c.hit) {
                assert!(s.gaps_m.iter().all(|x| x.abs() < 1e-11));
                assert!(s.rate_rad_s.abs() < 1e-10);
                assert!((s.foot.position_m[2] - HZ).abs() < 1e-11);
                assert!(
                    s.support
                        .as_ref()
                        .unwrap()
                        .corner_forces_n
                        .iter()
                        .all(|f| (*f - 2. * G).abs() < 1e-10)
                );
            }
        }
    }
    Ok(())
}

#[test]
fn the_initial_threshold_includes_the_horizontal_pin_reaction() -> Result<()> {
    let s = Planar::rest();
    let limit = threshold();
    assert!(limit < 8. * G * HX);
    assert!(s.forces(limit).x.abs() < 1e-10);
    assert!(s.forces(limit - 0.01).x > 0.);
    assert_eq!(s.forces(limit + 0.01).x, 0.);
    let shift = trial(named("shift"))?;
    let heel = trial(named("heel_lift"))?;
    let toe = trial(named("toe_lift"))?;
    for ((f, a), b) in shift.samples.iter().zip(&heel.samples).zip(&toe.samples) {
        assert!(f.gaps_m.iter().all(|z| z.abs() < 1e-10 || f.time_ns < HIT));
        assert!((a.gaps_m[0] - b.gaps_m[1]).abs() < 1e-10);
        assert!((a.angle_rad + b.angle_rad).abs() < 1e-10);
        assert!((a.cumulative_work_j - b.cumulative_work_j).abs() < 1e-10);
        if f.time_ns <= COMMAND {
            assert_eq!(a.torque_nm, 0.);
            assert_eq!(a.cumulative_work_j, 0.);
        } else {
            assert!(a.gaps_m[0] > 0. && a.gaps_m[1].abs() < 1e-11);
            let [left, right, _, _] = f.support.as_ref().unwrap().corner_forces_n;
            assert!(right > left && left > 0.);
            assert!(a.cumulative_work_j > 0.);
        }
    }
    Ok(())
}

#[test]
fn the_delayed_release_keeps_the_partial_heel_impulse_and_the_reference_converges() -> Result<()> {
    let c = named("below_threshold");
    for step_us in [2000, 1000, 500, 250] {
        let t = trial(Case { step_us, ..c })?;
        let end_load = |f: &Frame| f.support.as_ref().unwrap().corner_forces_n[0];
        let i = t
            .samples
            .iter()
            .position(|f| f.time_ns > COMMAND && end_load(f) == 0.)
            .unwrap();
        let transition = &t.samples[i];
        assert!(end_load(&t.samples[i - 1]) > 0.);
        assert!(transition.time_ns >= 63_000_000 && transition.time_ns <= 64_000_000);
        assert!(transition.support.as_ref().unwrap().corner_impulses_ns[0] > 0.);
        assert!(
            t.samples[i + 1]
                .support
                .as_ref()
                .unwrap()
                .corner_impulses_ns[0]
                .abs()
                < 1e-12
        );
    }
    let simulate = |h: f64| {
        let mut state = Planar::rest();
        let mut impulse = glam::DVec2::ZERO;
        for _ in 0..30 {
            state.advance(0.002, c.torque, h);
            impulse += state.impulse;
        }
        (state, impulse)
    };
    let (finest, j) = simulate(0.625e-6);
    let mut previous = f64::INFINITY;
    for h in [100e-6, 20e-6, 10e-6, 5e-6] {
        let (s, p) = simulate(h);
        let err = (s.vf.z - finest.vf.z).abs();
        assert!(err < previous);
        previous = err;
        if h <= 10e-6 {
            assert!(err < 2e-10);
            assert!(p.distance(j) < 1e-10);
            assert!((s.corners()[0].y - finest.corners()[0].y).abs() < 1e-11);
        }
    }
    Ok(())
}

#[test]
fn bevy_pause_and_reset_repeat_the_impact_and_driven_turn() -> Result<()> {
    let c = named("heel_lift");
    let Scene {
        world,
        body,
        leg,
        plane,
        joint,
    } = Scene::new(c)?;
    let mut sim = Simulation::new(Duration::from_micros(c.step_us))?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            let result = (|| {
                if !t.dt.is_zero() && t.start_time >= Duration::from_nanos(COMMAND) {
                    solver.add_joint_effort(joint, c.torque)?;
                }
                solver.step_moving_ankle_plane(joint, plane, t.dt)
            })();
            if let Err(e) = result {
                fault.report(e);
            }
        },
    )?;
    let read = |s: &Simulation| {
        let be = s
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        (
            be.state(body).unwrap(),
            be.state(leg).unwrap(),
            be.joint_state(joint).unwrap(),
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let initial = read(&sim);
    sim.set_paused(true);
    sim.step_exact(10)?;
    let landing = read(&sim);
    assert!((landing.3 - 14.4).abs() < 1e-10);
    sim.tick()?;
    assert_eq!(read(&sim), landing);
    sim.step_exact(20)?;
    let rest = read(&sim);
    assert_eq!(sim.elapsed(), Duration::from_nanos(COMMAND));
    assert!((rest.3 - 8. * G * 0.002).abs() < 1e-10);
    sim.tick()?;
    assert_eq!(read(&sim), rest);
    sim.step_exact(30)?;
    let driven = read(&sim);
    let mut direct = Scene::new(c)?;
    for ns in (c.step()..=END).step_by(c.step() as usize) {
        direct.advance(c, ns)?;
    }
    let expected = direct.read()?;
    assert_eq!(
        driven,
        (expected.foot, expected.leg, expected.joint, expected.normal)
    );
    assert!(driven.2.position > 0.3 && driven.0.position[2] > HZ);
    sim.tick()?;
    assert_eq!(read(&sim), driven);
    sim.reset()?;
    assert_eq!(read(&sim), initial);
    sim.step_exact(60)?;
    assert_eq!(read(&sim), driven);
    Ok(())
}

fn landing() -> Result<(Case, Observation, MovingAnkleStep, Observation)> {
    let c = named("hold");
    let mut scene = Scene::new(c)?;
    for ns in (c.step()..HIT).step_by(c.step() as usize) {
        scene.advance(c, ns)?;
    }
    let before = scene.read()?;
    Ok((c, before, scene.advance(c, HIT)?, scene.read()?))
}

#[test]
fn reject_missing_repeated_mistimed_and_inconsistent_impacts() -> Result<()> {
    let (c, _, hit, _) = landing()?;
    assert!(landing::strike(c, HIT, MovingAnkleStep::default()).is_err());
    assert!(landing::strike(c, HIT + c.step(), hit).is_err());
    let mut bad = hit;
    bad.sole.as_mut().unwrap().swap(0, 1);
    assert!(landing::strike(c, HIT, bad).is_err());
    let mut bad = hit;
    bad.strike.hinge_impulse_ns[2] *= -1.;
    assert!(landing::strike(c, HIT, bad).is_err());
    for mass in [0., -1., f64::NAN, f64::INFINITY] {
        let mut bad = hit;
        bad.sole.as_mut().unwrap()[2].impact.effective_mass_kg = mass;
        assert!(landing::strike(c, HIT, bad).is_err());
    }
    for (stick, impulse) in [(true, [0.; 3]), (false, [0.01, 0., 0.])] {
        let mut bad = hit;
        bad.sticking = stick;
        bad.tangential_impulse_ns = impulse;
        assert!(landing::strike(c, HIT, bad).is_err());
        let mut bad = hit;
        let corner = &mut bad.sole.as_mut().unwrap()[1];
        corner.sticking = stick;
        corner.tangential_impulse_ns = impulse;
        assert!(landing::strike(c, HIT, bad).is_err());
    }
    let corruptions: [fn(&mut BoxPlaneImpact); 6] = [
        |p| p.time_s -= 1e-9,
        |p| p.angular_impulse_nms[0] += 0.1,
        |p| p.normal_impulse_ns *= 0.5,
        |p| p.incoming_speed_m_s *= -1.,
        |p| p.outgoing_speed_m_s = 0.2,
        |p| p.effective_mass_kg = 2.,
    ];
    for corrupt in corruptions {
        let mut bad = hit;
        corrupt(bad.strike.impact.as_mut().unwrap());
        assert!(landing::strike(c, HIT, bad).is_err());
    }
    Ok(())
}

#[test]
fn reject_stale_loads_bad_corners_and_double_counted_impulses() -> Result<()> {
    let (c, before, hit, after) = landing()?;
    let mut errors = Errors::default();
    let load = hit.support.unwrap();
    let x = Planar::rest();
    assert!(errors.support(true, None, 0., x, x.forces(0.)).is_err());
    assert!(
        errors
            .support(false, Some(&load.into()), 0., x, x.forces(0.))
            .is_err()
    );
    let corruptions: [fn(&mut Support); 6] = [
        |a| a.duration_s = 0.002,
        |a| a.normal_impulse_ns = 14.4,
        |a| a.corner_forces_n[2] = -1.,
        |a| a.corner_forces_n[0] = f64::NAN,
        |a| a.center_of_pressure_m[1] += 0.01,
        |a| {
            a.normal_impulse_ns = 0.01;
            a.corner_impulses_ns[1] = 0.01;
        },
    ];
    for corrupt in corruptions {
        let mut bad = Support::from(load);
        corrupt(&mut bad);
        assert!(
            errors
                .support(true, Some(&bad), 0., x, x.forces(0.))
                .is_err()
        );
    }
    let balance = |s, h| Errors::default().balance(c, HIT, before, s, h);
    let mut bad = hit;
    bad.support.as_mut().unwrap().normal_impulse_ns = after.normal;
    assert!(balance(after, bad).is_err());
    let mut bad = hit;
    bad.mean_hinge_force_n[2] *= -1.;
    assert!(balance(after, bad).is_err());
    let mut bad = hit;
    bad.support.as_mut().unwrap().motor_work_j = 1.;
    assert!(balance(after, bad).is_err());
    let mut drifting = after;
    drifting.leg.velocity[2] += 0.01;
    assert!(balance(drifting, hit).is_err());
    Ok(())
}

#[test]
fn reject_inconsistent_link_and_joint_motion_or_unearned_work() -> Result<()> {
    let (_, _, _, after) = landing()?;
    let corruptions: [fn(&mut Observation); 8] = [
        |s| s.foot.orientation = [0.; 4],
        |s| s.leg.orientation = DQuat::from_rotation_z(0.01).to_array(),
        |s| s.foot.position[2] += 0.01,
        |s| s.leg.velocity[1] = 0.01,
        |s| s.leg.angular_velocity[2] = -0.01,
        |s| s.joint.position = 0.1,
        |s| s.joint.velocity = -0.1,
        |s| s.foot.position[0] += 5e-10,
    ];
    for corrupt in corruptions {
        let mut bad = after;
        corrupt(&mut bad);
        assert!(
            Errors::default()
                .observe(Planar::rest(), bad, 0., 0., Planar::rest().energy())
                .is_err()
        );
    }
    assert!(
        Errors::default()
            .observe(Planar::rest(), after, 1., 0., Planar::rest().energy())
            .is_err()
    );
    Ok(())
}

#[test]
fn no_report_for_failed_trials_or_short_writes() -> Result<()> {
    let c = named("heel_lift");
    let mut out = Vec::new();
    let invalid = Case {
        torque: f64::NAN,
        ..c
    };
    assert!(write_report(&mut out, [c, invalid].into_iter()).is_err());
    assert!(out.is_empty());
    write_report(&mut out, [c].into_iter())?;
    let report: serde_json::Value = serde_json::from_slice(&out)?;
    assert_eq!(report["trials"][0]["samples"].as_array().unwrap().len(), 61);
    let mut limited = [0u8; 16];
    assert!(write_report(&mut limited.as_mut_slice(), [c].into_iter()).is_err());
    Ok(())
}

#[test]
fn do_not_reuse_a_landing_reaction_after_removing_the_plane_link_or_joint() -> Result<()> {
    let c = named("hold");
    for remove in 0..4 {
        let mut scene = Scene::new(c)?;
        for ns in (c.step()..=HIT).step_by(c.step() as usize) {
            scene.advance(c, ns)?;
        }
        assert!(scene.read()?.normal > 14.);
        let removed = match remove {
            0 => scene.world.remove(scene.body),
            1 => scene.world.remove(scene.leg),
            2 => scene.world.remove(scene.plane),
            _ => scene.world.remove_joint(scene.joint),
        };
        assert!(removed);
        assert!(scene.read().is_err());
        assert!(scene.advance(c, HIT + c.step()).is_err());
    }
    Ok(())
}
