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
fn shank_mass_changes_the_coupled_strike_but_not_the_released_pair() -> Result<()> {
    let a = trial(SHANK)?;
    let b = trial(named("heavy"))?;
    let j = a.landing.resolved_impact.normal_impulse_ns;
    assert!(b.landing.resolved_impact.normal_impulse_ns > j && j > a.free_impact.normal_impulse_ns);
    assert_eq!(
        a.free_impact.normal_impulse_ns,
        b.free_impact.normal_impulse_ns
    );
    for (f, g) in a.samples.iter().zip(&b.samples) {
        assert_eq!(f.free.map(|x| x.position_m), g.free.map(|x| x.position_m));
        assert_eq!(
            f.free_shank.map(|x| x.velocity_m_s),
            g.free_shank.map(|x| x.velocity_m_s)
        );
    }
    let h = &a.samples[10];
    assert!(h.shank.velocity_m_s[2] > a.incoming_shank.velocity_m_s[2]);
    assert!(h.foot.velocity_m_s[2] < 0.);
    assert!(a.landing.resolved_impact.outgoing_speed_m_s > 0.);
    Ok(())
}

#[test]
fn changing_the_public_clock_scales_the_mean_force_and_preserves_impulse() -> Result<()> {
    let reference = Reference::new(SHANK)?;
    for step_us in [2000, 1000, 500, 250] {
        let t = trial(Case { step_us, ..SHANK })?;
        let h = t.landing;
        let dt = step_us as f64 * 1e-6;
        assert!((h.average_ground_force_n * dt - reference.hit.normal_impulse_ns).abs() < 1e-10);
        assert!((DVec3::from(h.impact_equivalent_force_n) * dt).distance(reference.hinge) < 1e-10);
        assert!(
            (DVec3::from(h.impact_equivalent_couple_nm) * dt).distance(reference.couple) < 1e-10
        );
        let impact = t
            .samples
            .iter()
            .position(|frame| frame.time_ns == SHANK.hit_ns)
            .unwrap();
        let actual = |i: usize| DVec3::from(t.samples[i].mean_hinge_force_n);
        assert!(actual(impact - 1).length() < 1e-8);
        assert!((actual(impact) * dt).distance(reference.hinge) < 1e-10);
        assert!(actual(impact + 1).length() > 1.);
        assert_eq!(t.samples[impact + 1].average_ground_force_n, 0.);
        let integrated = t
            .samples
            .iter()
            .map(|s| s.average_ground_force_n * dt)
            .sum::<f64>();
        assert!((integrated - reference.hit.normal_impulse_ns).abs() < 1e-10);
    }
    Ok(())
}

#[test]
fn axis_reversal_and_nonzero_incoming_spin_preserve_the_same_contact_law() -> Result<()> {
    let normal = trial(SHANK)?.landing;
    let reversed = trial(named("reversed"))?.landing;
    let swing = trial(named("swinging"))?.landing;
    assert!((normal.outgoing_rate_rad_s + reversed.outgoing_rate_rad_s).abs() < 1e-10);
    assert!((swing.incoming_rate_rad_s - 2.5).abs() < 1e-10);
    assert!((normal.outgoing_rate_rad_s + 2.5 - swing.outgoing_rate_rad_s).abs() < 1e-10);
    for t in [reversed, swing] {
        assert!(DVec3::from(t.hinge_impulse_ns).distance(normal.hinge_impulse_ns.into()) < 1e-10);
        assert!(
            DVec3::from(t.hinge_angular_impulse_nms)
                .distance(normal.hinge_angular_impulse_nms.into())
                < 1e-10
        );
    }
    let tilted = trial(named("oblique"))?;
    let couple = DVec3::from(tilted.landing.hinge_angular_impulse_nms);
    assert!(couple.length() > 1e-3 && couple.dot(tilted.axis.into()).abs() < 1e-10);
    Ok(())
}

#[test]
fn a_one_nanosecond_shift_selects_the_correct_public_interval() -> Result<()> {
    for c in [
        SHANK,
        named("early"),
        named("late"),
        named("within_tick"),
        named("swinging"),
    ] {
        let t = trial(c)?;
        let hit = t
            .samples
            .iter()
            .filter(|s| s.foot.normal_impulse_ns > 0.)
            .collect::<Vec<_>>();
        assert_eq!(hit.len(), 1);
        assert_eq!(
            hit[0].time_ns,
            if c.hit_ns == 0 {
                2_000_000
            } else if c.hit_ns <= SHANK.hit_ns {
                20_000_000
            } else {
                22_000_000
            }
        );
        assert!((t.landing.resolved_impact.time_s - c.hit_ns as f64 * 1e-9).abs() < 1e-12);
        for s in t.samples {
            assert_eq!(s.free.is_some(), s.time_ns > c.hit_ns);
            assert_eq!(s.free_shank.is_some(), s.free.is_some());
        }
    }
    Ok(())
}

#[test]
fn bevy_pause_reset_and_replay_restore_both_bodies_and_the_ankle() -> Result<()> {
    let r = Reference::new(SHANK)?;
    let (Scene { world, body, plane }, shank, joint) = Scene::coupled(&r)?;
    let mut sim = Simulation::new(Duration::from_micros(SHANK.step_us))?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            if let Err(e) = solver.step_moving_ankle_plane(joint, plane, t.dt) {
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
            be.state(shank).unwrap(),
            be.joint_state(joint).unwrap(),
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let start = read(&sim);
    sim.set_paused(true);
    sim.step_exact(9)?;
    let before = read(&sim);
    assert_eq!(before.3, 0.);
    sim.tick()?;
    assert_eq!(read(&sim), before);
    sim.step_exact(1)?;
    let hit = read(&sim);
    assert_eq!(sim.elapsed(), Duration::from_millis(20));
    assert!((hit.3 - r.hit.normal_impulse_ns).abs() < 1e-10);
    assert!((hit.2.velocity - r.outgoing_rate).abs() < 1e-10);
    assert!(hit.2.position.abs() < 1e-10);
    sim.tick()?;
    assert_eq!(read(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(read(&sim).3, 0.);
    sim.reset()?;
    assert_eq!(read(&sim), start);
    sim.step_exact(10)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn receipts_cannot_drop_a_couple_or_reassign_a_strike() -> Result<()> {
    let r = Reference::new(SHANK)?;
    let (mut s, _, j) = Scene::coupled(&r)?;
    let dt = Duration::from_micros(SHANK.step_us);
    let mut step = || s.world.step_moving_ankle_plane(j, s.plane, dt);
    for _ in 0..9 {
        step()?;
    }
    let h = step()?.strike;
    let end = SHANK.hit_ns;
    let a = h.impact.unwrap();
    r.event(end, h)?;
    assert!(r.event(end + SHANK.step_ns(), h).is_err());
    assert!(
        r.event(end + SHANK.step_ns(), HingedBoxStep { impact: None, ..h })
            .is_err()
    );
    for bad in [
        HingedBoxStep::default(),
        HingedBoxStep {
            hinge_impulse_ns: [0.; 3],
            ..h
        },
        HingedBoxStep {
            hinge_angular_impulse_nms: [0.; 3],
            ..h
        },
        HingedBoxStep {
            incoming_rate_rad_s: 1.,
            ..h
        },
        HingedBoxStep {
            outgoing_rate_rad_s: f64::NAN,
            ..h
        },
    ] {
        assert!(r.event(end, bad).is_err());
    }
    for bad in [
        BoxPlaneImpact { time_s: -1e-9, ..a },
        BoxPlaneImpact {
            time_s: a.time_s - 1e-9,
            ..a
        },
        BoxPlaneImpact {
            normal_impulse_ns: -a.normal_impulse_ns,
            ..a
        },
        BoxPlaneImpact {
            effective_mass_kg: r.free.effective_mass_kg,
            ..a
        },
        BoxPlaneImpact {
            point_m: [0.; 3],
            ..a
        },
        BoxPlaneImpact {
            angular_impulse_nms: [0.; 3],
            ..a
        },
        BoxPlaneImpact {
            outgoing_speed_m_s: -1.,
            ..a
        },
    ] {
        assert!(
            r.event(
                end,
                HingedBoxStep {
                    impact: Some(bad),
                    ..h
                }
            )
            .is_err()
        );
    }
    assert!(s.reaction(s.body, -r.hit.normal_impulse_ns).is_err());
    Ok(())
}

#[test]
fn missing_joint_bad_clock_or_wrong_release_scene_fails_a_trial() -> Result<()> {
    let r = || Reference::new(SHANK);
    let pair = || Scene::coupled(&r()?);
    let free = || Scene::new(r()?.foot, 0.);
    let loose = || Scene::new(r()?.shank, 0.);
    let (mut s, leg, j) = pair()?;
    assert!(s.world.remove_joint(j));
    assert!(compare(r()?, (s, leg, j), free()?, loose()?).is_err());
    let mut removed = free()?;
    assert!(removed.world.remove(removed.body));
    assert!(compare(r()?, pair()?, removed, loose()?).is_err());
    assert!(compare(r()?, pair()?, loose()?, free()?).is_err());
    assert!(compare(r()?, pair()?, free()?, free()?).is_err());
    let mut gravity_shift = r()?;
    gravity_shift.foot.at_hit.x.z += 0.01;
    assert!(compare(gravity_shift, pair()?, free()?, loose()?).is_err());
    let mut wrong = r()?;
    wrong.couple += DVec3::X;
    assert!(compare(wrong, pair()?, free()?, loose()?).is_err());
    let mut bad_leg = r()?.shank;
    bad_leg.at_hit.x.x += 0.02;
    assert!(compare(r()?, pair()?, free()?, Scene::new(bad_leg, 0.)?).is_err());
    Ok(())
}

#[test]
fn invalid_grids_never_publish_and_storage_failures_propagate() -> Result<()> {
    let mut bytes = Vec::new();
    for c in [
        Case { rate: 1., ..SHANK },
        Case {
            shank_mass: 0.,
            ..SHANK
        },
        Case {
            shank_mass: -1.,
            ..SHANK
        },
        Case {
            hit_ns: 44_000_000,
            ..SHANK
        },
    ] {
        assert!(write_report(&mut bytes, [SHANK, c].into_iter()).is_err());
        assert!(bytes.is_empty());
    }
    let rows = || std::iter::once(SHANK);
    write_report(&mut bytes, rows())?;
    let report: serde_json::Value = serde_json::from_slice(&bytes)?;
    let row = &report["trials"][0];
    assert!(row["errors"]["shank_linear_jump_error_ns"].is_number());
    assert!(row["average_ground_force_n"].is_number());
    assert!(row.get("peak_ground_force_n").is_none());
    assert_eq!(row["samples"][22]["time_ns"], 44_000_000);
    assert!(write_report(&mut &mut [0u8; 8][..], rows()).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), rows()).is_err());
    Ok(())
}
