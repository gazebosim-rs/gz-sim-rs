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
fn a_centered_drop_matches_the_closed_form_for_both_masses() -> Result<()> {
    for step_us in [2000, 1000, 500, 250] {
        let c = Case {
            step_us,
            ..named("balanced")
        };
        let t = trial(c)?;
        let j = -(1. + E) * c.contact_velocity.z * (2. + c.shank_mass);
        let h = t.landing.resolved_impact;
        assert!((h.normal_impulse_ns - j).abs() < 1e-10);
        assert!(DVec3::from(h.point_m).length() < 1e-12);
        assert!((h.effective_mass_kg - 8.).abs() < 1e-10);
        for p in &t.sole {
            assert!((p.normal_impulse_ns - j / 4.).abs() < 1e-10);
            assert!((p.outgoing_speed_m_s + E * p.incoming_speed_m_s).abs() < 1e-10);
        }
        let hit = t.samples.iter().find(|f| f.time_ns == c.hit_ns).unwrap();
        assert!(DVec3::from(hit.foot.angular_velocity_rad_s).length() < 1e-10);
        assert!((hit.average_ground_force_n * step_us as f64 * 1e-6 - j).abs() < 1e-10);
    }
    Ok(())
}

#[test]
fn moving_impulse_between_diagonals_preserves_the_wrench_but_increases_the_norm() -> Result<()> {
    for case in ["balanced", "offset", "clipped"] {
        let t = trial(named(case))?;
        let measured = t.sole.map(|p| p.normal_impulse_ns);
        let [a, b, c, d] = measured;
        let norm = |j: [f64; 4]| j.iter().map(|v| v * v).sum::<f64>();
        let wrench = |j: [f64; 4]| {
            let moment = t
                .sole
                .iter()
                .zip(j)
                .map(|(p, v)| DVec3::from(p.point_m).cross(v * DVec3::Z))
                .sum::<DVec3>();
            (j.iter().sum::<f64>(), moment)
        };
        let expected = wrench(measured);
        let [lo, hi] = t.equivalent_diagonal_shift_ns;
        assert!(hi - lo > 1.);
        for shift in [lo, hi] {
            let alternative = [a + shift, b - shift, c - shift, d + shift];
            assert!(alternative.iter().all(|&j| j >= 0.));
            let w = wrench(alternative);
            assert!((w.0 - expected.0).abs() < 1e-10 && w.1.distance(expected.1) < 1e-10);
            if shift.abs() > 1e-10 {
                assert!(norm(alternative) > norm(measured));
            }
            for (picked, actual) in constraints::minimum_norm(alternative)
                .into_iter()
                .zip(measured)
            {
                assert!((picked - actual).abs() < 1e-10);
            }
        }
    }
    Ok(())
}

#[test]
fn a_zero_by_convention_and_a_faster_separating_toe_have_distinct_motion() -> Result<()> {
    let clipped = trial(named("clipped"))?;
    let overhang = trial(named("unloaded"))?;
    let vertex = trial(named("vertex"))?;
    let slack = |p: Impact| p.outgoing_speed_m_s + E * p.incoming_speed_m_s;
    assert_eq!(clipped.sole[1].normal_impulse_ns, 0.);
    assert!(clipped.sole.iter().all(|p| slack(*p).abs() < 1e-10));
    for t in [&overhang, &vertex] {
        assert_eq!(t.incoming.velocity_m_s, clipped.incoming.velocity_m_s);
        assert_eq!(t.incoming.position_m, clipped.incoming.position_m);
        assert_eq!(t.equivalent_diagonal_shift_ns, [0., 0.]);
        for &p in &t.sole {
            if p.normal_impulse_ns == 0. {
                assert!(slack(p) > 0.01);
            } else {
                assert!(slack(p).abs() < 1e-10);
            }
        }
    }
    assert_eq!(
        overhang
            .sole
            .iter()
            .filter(|p| p.normal_impulse_ns > 0.)
            .count(),
        2
    );
    assert!(vertex.sole[2].normal_impulse_ns > 23.);
    assert!(overhang.samples[11].foot.corner_m[2] > clipped.samples[11].foot.corner_m[2]);
    Ok(())
}

#[test]
fn rotation_preserves_local_bit_order_and_spin_changes_the_incoming_speeds() -> Result<()> {
    let offset = trial(named("offset"))?;
    let turned = trial(named("turned"))?;
    let swing = trial(named("swinging"))?;
    assert!((swing.sole[0].incoming_speed_m_s - swing.sole[1].incoming_speed_m_s).abs() > 0.2);
    for (i, p) in turned.sole.iter().enumerate() {
        let a = offset.sole[i];
        assert!((a.normal_impulse_ns - p.normal_impulse_ns).abs() < 1e-10);
        assert!((DVec3::from(p.point_m) + DVec3::from(a.point_m)).length() < 1e-10);
        assert_eq!(p.point_m[0] > 0., i & 1 == 0);
        assert_eq!(p.point_m[1] > 0., i & 2 == 0);
    }
    Ok(())
}

#[test]
fn one_nanosecond_controls_which_tick_owns_all_four_contacts() -> Result<()> {
    for (case, time) in [
        ("early", 20_000_000),
        ("balanced", 20_000_000),
        ("late", 22_000_000),
        ("oblique", 22_000_000),
        ("swinging", 2_000_000),
    ] {
        let c = named(case);
        let t = trial(c)?;
        let times = t
            .samples
            .iter()
            .filter(|s| s.foot.normal_impulse_ns > 0.)
            .map(|s| s.time_ns)
            .collect::<Vec<_>>();
        assert_eq!(times, [time]);
        for p in t.sole {
            assert!((p.time_s - c.hit_ns as f64 * 1e-9).abs() < 1e-11);
        }
    }
    Ok(())
}

#[test]
fn bevy_preserves_the_paused_impact_and_repeats_all_motion_on_reset() -> Result<()> {
    let p = Prediction::new(named("unloaded"))?;
    let (Scene { world, body, plane }, leg, joint) = Scene::ankle(&p.reference, 0., 0.)?;
    let mut sim = Simulation::new(Duration::from_millis(2))?;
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
            be.state(leg).unwrap(),
            be.joint_state(joint).unwrap(),
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let initial = read(&sim);
    sim.set_paused(true);
    sim.step_exact(9)?;
    let before = read(&sim);
    assert_eq!(before.3, 0.);
    sim.tick()?;
    assert_eq!(read(&sim), before);
    sim.step_exact(1)?;
    let hit = read(&sim);
    assert_eq!(sim.elapsed(), Duration::from_millis(20));
    assert!((hit.3 - p.reference.hit.normal_impulse_ns).abs() < 1e-10);
    let f = State::from(hit.0);
    for (local, expected) in SOLE.into_iter().zip(p.after) {
        assert!((f.v + f.w.cross(f.q * local)).distance(expected) < 1e-10);
    }
    sim.tick()?;
    assert_eq!(read(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(read(&sim).3, 0.);
    sim.reset()?;
    assert_eq!(read(&sim), initial);
    sim.step_exact(10)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn forged_point_reports_and_inconsistent_resultants_fail_validation() -> Result<()> {
    let c = named("offset");
    let p = Prediction::new(c)?;
    let (mut s, _, j) = Scene::ankle(&p.reference, 0., 0.)?;
    let mut step = || {
        s.world
            .step_moving_ankle_plane(j, s.plane, Duration::from_millis(2))
    };
    for _ in 0..9 {
        step()?;
    }
    let hit = step()?;
    let points = hit.sole.unwrap();
    let a = points[0];
    let end = c.hit_ns;
    p.event(end, hit)?;
    assert!(p.event(end + c.step_ns(), hit).is_err());
    assert!(p.event(end, MovingAnkleStep::default()).is_err());
    assert!(
        p.event(
            end,
            MovingAnkleStep {
                edge: Some([a; 2]),
                ..hit
            }
        )
        .is_err()
    );
    assert!(
        p.event(
            end,
            MovingAnkleStep {
                strike: HingedBoxStep::default(),
                ..hit
            }
        )
        .is_err()
    );
    for bad in [
        points[1],
        EdgeContact {
            sticking: true,
            ..a
        },
        EdgeContact {
            tangential_impulse_ns: [1., 0., 0.],
            ..a
        },
        EdgeContact {
            incoming_tangent_m_s: [f64::NAN; 3],
            ..a
        },
        EdgeContact {
            outgoing_tangent_m_s: [0.; 3],
            ..a
        },
        EdgeContact {
            impact: BoxPlaneImpact {
                outgoing_speed_m_s: 0.,
                ..a.impact
            },
            ..a
        },
        EdgeContact {
            impact: BoxPlaneImpact {
                normal_impulse_ns: -1.,
                ..a.impact
            },
            ..a
        },
        EdgeContact {
            impact: BoxPlaneImpact {
                time_s: a.impact.time_s - 1e-9,
                ..a.impact
            },
            ..a
        },
    ] {
        let mut modified = points;
        modified[0] = bad;
        assert!(
            p.event(
                end,
                MovingAnkleStep {
                    sole: Some(modified),
                    ..hit
                }
            )
            .is_err()
        );
    }
    let h = hit.strike.impact.unwrap();
    for bad in [
        BoxPlaneImpact {
            normal_impulse_ns: 0.,
            ..h
        },
        BoxPlaneImpact {
            point_m: [0.; 3],
            ..h
        },
        BoxPlaneImpact {
            angular_impulse_nms: [0.; 3],
            ..h
        },
    ] {
        let strike = HingedBoxStep {
            impact: Some(bad),
            ..hit.strike
        };
        assert!(p.event(end, MovingAnkleStep { strike, ..hit }).is_err());
    }
    Ok(())
}

#[test]
fn nonplanar_nonclosing_or_incomplete_grids_never_publish() -> Result<()> {
    let c = named("balanced");
    let mut bytes = Vec::new();
    for bad in [
        SHANK,
        Case { rate: 1., ..c },
        Case {
            rate: 12.,
            hit_ns: 0,
            ..c
        },
        Case {
            shank_mass: -1.,
            ..c
        },
        Case {
            hit_ns: 60_000_000,
            ..c
        },
    ] {
        assert!(write_report(&mut bytes, [c, bad].into_iter()).is_err());
        assert!(bytes.is_empty());
    }
    let cases = || [c, named("clipped")].into_iter();
    write_report(&mut bytes, cases())?;
    let data: serde_json::Value = serde_json::from_slice(&bytes)?;
    assert_eq!(data["corner_load_rule"], "minimum_l2_nonnegative");
    assert_eq!(data["trials"][1]["sole"][1]["normal_impulse_ns"], 0.);
    assert!(write_report(&mut &mut [0u8; 8][..], cases()).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), cases()).is_err());
    Ok(())
}
