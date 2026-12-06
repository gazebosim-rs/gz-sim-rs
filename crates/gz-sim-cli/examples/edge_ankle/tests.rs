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
fn matched_arrivals_load_both_ends_then_only_one_as_the_axis_tilts() -> Result<()> {
    let symmetric = trial(named("balanced"))?;
    let tilted = trial(named("offset"))?;
    let single = trial(named("unloaded"))?;
    for t in [&symmetric, &tilted, &single] {
        assert_eq!(t.incoming.velocity_m_s, symmetric.incoming.velocity_m_s);
        assert_eq!(
            t.incoming.orientation_xyzw,
            symmetric.incoming.orientation_xyzw
        );
        let h = t.landing.resolved_impact;
        let [a, b] = t.edge;
        let moment = DVec3::from(a.angular_impulse_nms) + DVec3::from(b.angular_impulse_nms);
        assert!(moment.distance(h.angular_impulse_nms.into()) < 1e-10);
        assert!(
            (h.normal_impulse_ns
                - h.effective_mass_kg * (h.outgoing_speed_m_s - h.incoming_speed_m_s))
                .abs()
                < 1e-10
        );
        let f = &t.samples[10].foot;
        let q = DQuat::from_array(f.orientation_xyzw);
        for (i, local) in ENDS.iter().enumerate() {
            let arm = q * *local;
            let u = DVec3::from(f.velocity_m_s) + DVec3::from(f.angular_velocity_rad_s).cross(arm);
            assert!((u.z - t.edge[i].outgoing_speed_m_s).abs() < 1e-10);
            assert!((DVec3::from(f.position_m) + arm).distance(t.edge[i].point_m.into()) < 1e-10);
        }
    }
    assert!(
        (symmetric.edge[0].normal_impulse_ns - symmetric.edge[1].normal_impulse_ns).abs() < 1e-10
    );
    assert!(tilted.edge[1].normal_impulse_ns > 3. * tilted.edge[0].normal_impulse_ns);
    assert!(tilted.edge[0].normal_impulse_ns > 0.);
    assert!(tilted.landing.resolved_impact.point_m[1] > 0.03);
    assert_eq!(single.edge[0].normal_impulse_ns, 0.);
    assert!(single.edge[0].incoming_speed_m_s < 0.);
    assert!(single.edge[0].outgoing_speed_m_s > single.edge[1].outgoing_speed_m_s);
    assert_eq!(
        single.landing.resolved_impact.point_m,
        single.edge[1].point_m
    );
    Ok(())
}

#[test]
fn local_order_survives_world_axis_reversal_and_left_right_mirroring() -> Result<()> {
    let a = trial(named("offset"))?;
    let b = trial(named("turned"))?;
    assert!(a.edge[0].point_m[1] < a.edge[1].point_m[1]);
    assert!(b.edge[0].point_m[1] > b.edge[1].point_m[1]);
    let x = trial(named("unloaded"))?;
    let y = trial(named("mirrored"))?;
    for i in 0..2 {
        assert!((a.edge[i].normal_impulse_ns - b.edge[i].normal_impulse_ns).abs() < 1e-10);
        assert!((x.edge[i].normal_impulse_ns - y.edge[1 - i].normal_impulse_ns).abs() < 1e-10);
    }
    Ok(())
}

#[test]
fn both_normal_impulses_arrive_on_one_clock_even_with_spin_or_boundary_neighbors() -> Result<()> {
    for (label, ns) in [
        ("early", 20_000_000),
        ("offset", 20_000_000),
        ("late", 22_000_000),
        ("oblique", 22_000_000),
        ("swinging", 2_000_000),
    ] {
        let c = named(label);
        let t = trial(c)?;
        let events = t
            .samples
            .iter()
            .filter(|s| s.foot.normal_impulse_ns > 0.)
            .map(|s| s.time_ns)
            .collect::<Vec<_>>();
        assert_eq!(events, [ns]);
        for x in &t.edge {
            assert!((x.time_s - c.hit_ns as f64 * 1e-9).abs() < 1e-12);
        }
        if c.rate != 0. {
            assert!((t.edge[0].incoming_speed_m_s - t.edge[1].incoming_speed_m_s).abs() > 0.1);
            assert!((t.landing.incoming_rate_rad_s - c.rate).abs() < 1e-10);
        }
    }
    Ok(())
}

#[test]
fn endpoint_reports_reject_fictitious_friction_tension_and_swapped_or_stale_loads() -> Result<()> {
    let c = named("offset");
    let p = Prediction::new(c)?;
    let (mut scene, _, j) = Scene::ankle(&p.reference, 0., 0.)?;
    let mut step = || {
        scene
            .world
            .step_moving_ankle_plane(j, scene.plane, Duration::from_millis(2))
    };
    for _ in 0..9 {
        step()?;
    }
    let h = step()?;
    let ns = c.hit_ns;
    let [a, b] = h.edge.unwrap();
    p.event(ns, h)?;
    assert!(p.event(ns, MovingAnkleStep::default()).is_err());
    assert!(p.event(ns + c.step_ns(), h).is_err());
    assert!(
        p.event(
            ns,
            MovingAnkleStep {
                edge: Some([b, a]),
                ..h
            }
        )
        .is_err()
    );
    assert!(
        p.event(
            ns,
            MovingAnkleStep {
                strike: HingedBoxStep::default(),
                ..h
            }
        )
        .is_err()
    );
    for bad in [
        EdgeContact {
            sticking: true,
            ..a
        },
        EdgeContact {
            tangential_impulse_ns: [0., 1., 0.],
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
        assert!(
            p.event(
                ns,
                MovingAnkleStep {
                    edge: Some([bad, b]),
                    ..h
                }
            )
            .is_err()
        );
    }
    let hit = h.strike.impact.unwrap();
    for bad in [
        BoxPlaneImpact {
            normal_impulse_ns: 0.,
            ..hit
        },
        BoxPlaneImpact {
            point_m: [0.; 3],
            ..hit
        },
    ] {
        let strike = HingedBoxStep {
            impact: Some(bad),
            ..h.strike
        };
        assert!(p.event(ns, MovingAnkleStep { strike, ..h }).is_err());
    }
    Ok(())
}

#[test]
fn bevy_restores_the_same_two_point_jump_after_pause_and_reset() -> Result<()> {
    let c = named("offset");
    let p = Prediction::new(c)?;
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
    assert!((hit.2.velocity - p.reference.outgoing_rate).abs() < 1e-10);
    let foot = State::from(hit.0);
    for (i, arm) in ENDS.into_iter().enumerate() {
        let speed = (foot.v + foot.w.cross(foot.q * arm)).z;
        assert!((speed - p.after[i].z).abs() < 1e-10);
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
fn malformed_edge_inputs_and_incomplete_records_are_rejected() -> Result<()> {
    let c = named("balanced");
    let mut bytes = Vec::new();
    for bad in [
        SHANK,
        Case { rate: 1., ..c },
        Case {
            hit_ns: 0,
            axis: DVec3::X,
            rate: 20.,
            ..c
        },
        Case {
            hit_ns: 60_000_000,
            ..c
        },
        Case {
            shank_mass: -1.,
            ..c
        },
    ] {
        assert!(write_report(&mut bytes, [c, bad].into_iter()).is_err());
        assert!(bytes.is_empty());
    }
    let rows = || grid(2000).into_iter();
    write_report(&mut bytes, rows())?;
    let summary: serde_json::Value = serde_json::from_slice(&bytes)?;
    let end = &summary["trials"][2]["edge"][0];
    assert_eq!(end["normal_impulse_ns"], 0.);
    assert!(end["point_m"].is_array());
    assert!(write_report(&mut &mut [0u8; 4][..], rows()).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), rows()).is_err());
    Ok(())
}
