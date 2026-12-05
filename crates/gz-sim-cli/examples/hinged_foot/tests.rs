// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

fn named(name: &str) -> Case {
    cases(2000).into_iter().find(|c| c.label == name).unwrap()
}

#[test]
fn matched_incoming_corner_and_velocity_isolate_the_effect_of_the_pin() -> Result<()> {
    for c in [ANKLE, named("inclined")] {
        let t = trial(c)?;
        let s = t.strike;
        let f = t.free_impact;
        let v = DVec3::from(t.incoming.velocity_m_s);
        let arm = DQuat::from_array(t.incoming.orientation_xyzw) * DVec3::from(t.corner_local_m);
        let u = v + DVec3::from(t.incoming.angular_velocity_rad_s).cross(arm);
        for hit in [s.impact, f] {
            assert!(DVec3::from(hit.point_m).distance(t.incoming.corner_m.into()) < 1e-10);
            assert!((hit.incoming_speed_m_s - u.z).abs() < 1e-10);
            assert!((hit.outgoing_speed_m_s + u.z * c.restitution).abs() < 1e-10);
        }
        assert!(s.impact.effective_mass_kg > f.effective_mass_kg);
        assert!(s.impact.normal_impulse_ns > f.normal_impulse_ns);
        let couple = DVec3::from(s.hinge_angular_impulse_nms);
        assert!(couple.length() > 0.1 && couple.dot(c.axis).abs() < 1e-11);
        let applied = DVec3::from(s.hinge_impulse_ns) + DVec3::Z * s.impact.normal_impulse_ns;
        let after = DVec3::from(t.samples[15].resolved.velocity_m_s);
        assert!(applied.distance(MASS * (after - v)) < 1e-10);
        assert!(t.samples[15].free.is_none());
        assert!(
            (t.samples[16].free.unwrap().normal_impulse_ns - f.normal_impulse_ns).abs() < 1e-12
        );
    }
    Ok(())
}

#[test]
fn changing_axis_sign_only_reverses_joint_coordinates() -> Result<()> {
    let a = trial(ANKLE)?;
    let b = trial(named("reversed"))?;
    for (x, y) in a.samples.iter().zip(&b.samples) {
        let (x, y) = (x.resolved, y.resolved);
        assert!((x.angle_rad.unwrap() + y.angle_rad.unwrap()).abs() < 1e-11);
        assert!((x.rate_rad_s.unwrap() + y.rate_rad_s.unwrap()).abs() < 1e-11);
        assert!(DVec3::from(x.corner_m).distance(y.corner_m.into()) < 1e-11);
        assert!((x.normal_impulse_ns - y.normal_impulse_ns).abs() < 1e-11);
    }
    Ok(())
}

#[test]
fn refined_reference_agrees_and_ballistic_hinge_advances_at_constant_rate() -> Result<()> {
    let r = Reference::new(named("inclined"))?;
    for (t, rate) in [
        (-0.03, r.strike.incoming_rate_rad_s),
        (0.03, r.strike.outgoing_rate_rad_s),
    ] {
        assert!(
            r.integrate(t, rate, 25e-6)
                .distance(r.integrate(t, rate, 12.5e-6))
                < 1e-11
        );
    }
    let t = trial(named("zero_gravity"))?;
    for s in t.samples {
        let angle = s.time_ns.min(t.impact_ns) as f64 * 1e-9 * t.strike.incoming_rate_rad_s
            + s.time_ns.saturating_sub(t.impact_ns) as f64 * 1e-9 * t.strike.outgoing_rate_rad_s;
        assert!((angle - s.resolved.angle_rad.unwrap()).abs() < 1e-11);
    }
    Ok(())
}

#[test]
fn moving_the_event_by_one_nanosecond_changes_tick_ownership() -> Result<()> {
    for c in [
        named("early"),
        ANKLE,
        named("late"),
        named("within_tick"),
        named("initial_tangency"),
    ] {
        let t = trial(c)?;
        let landing = c.hit_ns.div_ceil(c.step_ns()).max(1);
        assert!((t.strike.impact.time_s - c.hit_ns as f64 * 1e-9).abs() < 1e-12);
        for f in &t.samples {
            assert_eq!(
                f.resolved.normal_impulse_ns > 0.,
                f.time_ns == landing * c.step_ns()
            );
            assert_eq!(f.free.is_some(), f.time_ns > c.hit_ns);
        }
    }
    Ok(())
}

#[test]
fn bevy_pause_reset_and_replay_restore_joint_clock_and_impulses() -> Result<()> {
    let r = Reference::new(ANKLE)?;
    let (Scene { world, body, plane }, joint) = Scene::pinned(&r)?;
    let mut sim = Simulation::new(Duration::from_micros(ANKLE.step_us))?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            if let Err(e) = solver.step_hinged_box_plane(joint, plane, t.dt) {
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
            be.joint_state(joint).unwrap(),
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let start = read(&sim);
    sim.set_paused(true);
    sim.step_exact(14)?;
    let before = read(&sim);
    assert_eq!(before.2, 0.);
    assert!(before.1.velocity > 0.);
    sim.tick()?;
    assert_eq!(read(&sim), before);
    sim.step_exact(1)?;
    let hit = read(&sim);
    assert_eq!(sim.elapsed(), Duration::from_millis(30));
    assert!((hit.2 - r.strike.impact.normal_impulse_ns).abs() < 1e-10);
    assert!((hit.1.velocity - r.strike.outgoing_rate_rad_s).abs() < 1e-10);
    assert!((hit.1.position - r.state(ANKLE.hit_ns).1.position).abs() < 1e-11);
    sim.tick()?;
    assert_eq!(read(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(read(&sim).2, 0.);
    sim.reset()?;
    assert_eq!(read(&sim), start);
    sim.step_exact(15)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn receipts_reject_stale_missing_shifted_or_inconsistent_impulses() -> Result<()> {
    let r = Reference::new(ANKLE)?;
    let (mut s, j) = Scene::pinned(&r)?;
    let dt = Duration::from_micros(ANKLE.step_us);
    let mut step = || s.world.step_hinged_box_plane(j, s.plane, dt);
    for _ in 0..14 {
        step()?;
    }
    let hit = step()?;
    let end = ANKLE.hit_ns;
    r.event(end, hit)?;
    assert!(r.event(end, HingedBoxStep::default()).is_err());
    assert!(r.event(end + ANKLE.step_ns(), hit).is_err());
    assert!(
        r.event(
            end + ANKLE.step_ns(),
            HingedBoxStep {
                impact: None,
                ..hit
            }
        )
        .is_err()
    );
    for bad in [
        HingedBoxStep {
            hinge_impulse_ns: [0.; 3],
            ..hit
        },
        HingedBoxStep {
            hinge_angular_impulse_nms: [0.; 3],
            ..hit
        },
        HingedBoxStep {
            incoming_rate_rad_s: -hit.incoming_rate_rad_s,
            ..hit
        },
        HingedBoxStep {
            outgoing_rate_rad_s: f64::NAN,
            ..hit
        },
    ] {
        assert!(r.event(end, bad).is_err());
    }
    let a = hit.impact.unwrap();
    for bad in [
        BoxPlaneImpact {
            time_s: a.time_s - 1e-9,
            ..a
        },
        BoxPlaneImpact { time_s: -1e-9, ..a },
        BoxPlaneImpact {
            normal_impulse_ns: -a.normal_impulse_ns,
            ..a
        },
        BoxPlaneImpact {
            point_m: [0.; 3],
            ..a
        },
        BoxPlaneImpact {
            incoming_speed_m_s: f64::NAN,
            ..a
        },
    ] {
        assert!(
            r.event(
                end,
                HingedBoxStep {
                    impact: Some(bad),
                    ..hit
                }
            )
            .is_err()
        );
    }
    assert!(r.free_event(end, None).is_err());
    assert!(r.free_event(end + 1, Some(a)).is_err());
    assert!(
        r.free_event(end, Some(BoxPlaneImpact { time_s: 0., ..a }))
            .is_err()
    );
    Ok(())
}

#[test]
fn missing_coordinates_bad_poses_and_load_discrepancies_are_detected() -> Result<()> {
    let r = Reference::new(ANKLE)?;
    let ns = ANKLE.hit_ns;
    let x = trial(ANKLE)?.samples[15].exact;
    for s in [
        Sample {
            angle_rad: None,
            ..x
        },
        Sample {
            orientation_xyzw: [0.; 4],
            ..x
        },
        Sample {
            normal_impulse_ns: -1.,
            ..x
        },
        Sample {
            position_m: [f64::NAN; 3],
            ..x
        },
    ] {
        assert!(Summary::default().record(&r, ns, s, x).is_err());
    }
    for s in [
        Sample {
            position_m: [0.; 3],
            ..x
        },
        Sample {
            normal_impulse_ns: 0.,
            ..x
        },
        Sample {
            rate_rad_s: Some(0.),
            ..x
        },
    ] {
        let mut stats = Summary::default();
        stats.record(&r, ns, s, x)?;
        assert!(stats.verify(&r).is_err());
    }
    Ok(())
}

#[test]
fn missing_or_perturbed_comparisons_fail_a_trial() -> Result<()> {
    let r = || Reference::new(ANKLE);
    let pinned = || Scene::pinned(&r()?);
    let free = || Scene::new(ANKLE, r()?.incoming());
    for foot in [true, false] {
        let missing = || -> Result<_> {
            let (mut s, j) = pinned()?;
            assert!(s.world.remove(if foot { s.body } else { s.plane }));
            Ok((s, j))
        };
        assert!(compare(r()?, missing()?, pinned()?, free()?).is_err());
        assert!(compare(r()?, pinned()?, missing()?, free()?).is_err());
        assert!(compare(r()?, pinned()?, pinned()?, missing()?.0).is_err());
    }
    let late = Scene::pinned(&Reference::new(named("late"))?)?;
    assert!(compare(r()?, pinned()?, late, free()?).is_err());
    let wrong = Scene::new(
        Case {
            restitution: 0.5,
            ..ANKLE
        },
        r()?.incoming(),
    )?;
    assert!(compare(r()?, pinned()?, pinned()?, wrong).is_err());
    Ok(())
}

#[test]
fn incomplete_grids_do_not_publish_and_io_failures_propagate() -> Result<()> {
    let mut data = Vec::new();
    for bad in [
        Case {
            axis: DVec3::Z,
            ..ANKLE
        },
        Case {
            restitution: 1.1,
            ..ANKLE
        },
        Case {
            hit_ns: END,
            ..ANKLE
        },
    ] {
        assert!(write_report(&mut data, [ANKLE, bad].into_iter()).is_err());
        assert!(data.is_empty());
    }
    let rows = || std::iter::once(ANKLE);
    write_report(&mut data, rows())?;
    let report: serde_json::Value = serde_json::from_slice(&data)?;
    let t = &report["trials"][0];
    assert!(t.get("ordinary_impact").is_none());
    assert!(t["ordinary"]["first_impulse_tick_end_ns"].is_number());
    assert!(t["resolved_impact"]["time_s"].is_number());
    assert_eq!(t["samples"][30]["time_ns"], END);
    assert!(write_report(&mut &mut [0u8; 8][..], rows()).is_err());
    data.pop();
    assert!(write_report(&mut data.as_mut_slice(), rows()).is_err());
    Ok(())
}

#[test]
fn invalid_initial_conditions_detached_ankle_or_second_pin_are_rejected() -> Result<()> {
    let r = Reference::new(ANKLE)?;
    assert!(
        Scene::new(
            Case {
                gravity: f64::NAN,
                ..ANKLE
            },
            r.incoming()
        )
        .is_err()
    );
    let mut malformed = r.incoming();
    malformed.orientation = [0.; 4];
    assert!(Scene::new(ANKLE, malformed).is_err());

    let (mut s, joint) = Scene::pinned(&r)?;
    assert!(s.world.remove_joint(joint));
    assert!(s.read(&r, Some(joint)).is_err());
    // An extra joint in the free trial must fail even if its body reads normally.
    let a = Scene::pinned(&r)?;
    let b = Scene::pinned(&r)?;
    let pinned_free = Scene::pinned(&r)?.0;
    assert!(compare(r, a, b, pinned_free).is_err());

    let mut invalid = Reference::new(ANKLE)?;
    invalid.anchor.y = f64::NAN;
    assert!(Scene::pinned(&invalid).is_err());
    let mut invalid = Reference::new(ANKLE)?;
    invalid.c.restitution = -1.;
    assert!(Scene::pinned(&invalid).is_err());
    Ok(())
}

#[test]
fn a_failed_final_flush_does_not_report_success() {
    struct FailedFlush;
    impl Write for FailedFlush {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Err(std::io::Error::other("storage failure"))
        }
    }
    assert!(write_report(&mut FailedFlush, std::iter::once(ANKLE)).is_err());
}
