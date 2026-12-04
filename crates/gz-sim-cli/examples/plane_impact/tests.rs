// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

const DROP: Case = Case {
    step_us: 1000,
    impact_ns: 1_000_000,
    gravity: 9.81,
    restitution: 0.6,
};

#[test]
fn public_tick_end_owns_the_boundary_once() {
    let end = DROP.step_ns();
    assert_eq!(DROP.verify_clock(end, Some(0.001)).unwrap(), Some(1e6));
    assert_eq!(DROP.verify_clock(2 * end, None).unwrap(), None);
    for t in [
        None,
        Some(-1e-9),
        Some(0.001000001),
        Some(0.000999999),
        Some(f64::NAN),
    ] {
        assert!(DROP.verify_clock(end, t).is_err());
    }
    assert!(DROP.verify_clock(2 * end, Some(0.)).is_err());
    let later = Case {
        impact_ns: end + 1,
        ..DROP
    };
    assert_eq!(later.exact(end).impulse_ns, 0.);
    assert_eq!(later.exact(2 * end).impulse_ns, 8.);
    assert!(later.verify_clock(end, Some(0.001)).is_err());
    assert_eq!(
        later.verify_clock(2 * end, Some(1e-9)).unwrap(),
        Some(1_000_001.)
    );
    let tangent = Case {
        impact_ns: 0,
        ..DROP
    };
    assert_eq!(tangent.exact(0).vz_m_s, -SPEED);
    assert_eq!(tangent.exact(0).impulse_ns, 0.);
    assert_eq!(tangent.verify_clock(end, Some(0.)).unwrap(), Some(0.));
}

#[test]
fn sticking_combines_a_single_collision_with_post_impact_support() {
    let c = Case {
        impact_ns: 999_999,
        restitution: 0.,
        ..DROP
    };
    let first = c.exact(1_000_000);
    assert_eq!(first.z_m, RADIUS);
    assert_eq!(first.vz_m_s, 0.);
    assert!((first.impulse_ns - 5.00000001962).abs() < 1e-14);
    assert!((c.exact(2_000_000).impulse_ns - 0.01962).abs() < 1e-14);
    let outgoing = c.exact(END_NS).vz_m_s;
    let initial = c.exact(0).vz_m_s;
    let balance = MASS * (outgoing - initial + 0.020 * c.gravity);
    assert!((balance - c.total_impulse()).abs() < 1e-14);
}

#[test]
fn nonfinite_negative_and_mislabeled_reactions_fail_closed() {
    let valid = DROP.exact(1_000_000);
    for bad in [
        Sample {
            z_m: f64::NAN,
            ..valid
        },
        Sample {
            vz_m_s: f64::INFINITY,
            ..valid
        },
        Sample {
            impulse_ns: f64::NAN,
            ..valid
        },
        Sample {
            impulse_ns: -1.,
            ..valid
        },
    ] {
        assert!(Summary::default().record(1_000_000, bad, valid).is_err());
    }
    let mut scene = Scene::new(DROP).unwrap();
    assert!(scene.read(Some(1.)).is_err());
    assert!(scene.backend.remove(scene.floor));
    assert!(scene.read(None).is_err());
    assert!(scene.backend.remove(scene.ball));
    assert!(scene.read(None).is_err());
    for case in [
        Case {
            gravity: f64::NAN,
            ..DROP
        },
        Case {
            restitution: 2.,
            ..DROP
        },
    ] {
        assert!(trial(case).unwrap_err().to_string().contains("impact_ns"));
    }
}

#[test]
fn missing_extra_or_shifted_impulses_fail_even_when_totals_agree() {
    for (first, second) in [(0., 0.), (8., 8.), (0., 8.), (7.999, 0.001)] {
        let mut result = Summary::default();
        for (end, impulse_ns) in [(1_000_000, first), (2_000_000, second)] {
            let exact = DROP.exact(end);
            result
                .record(
                    end,
                    Sample {
                        impulse_ns,
                        ..exact
                    },
                    exact,
                )
                .unwrap();
        }
        assert!(DROP.verify(&result).is_err());
    }
    let valid = || Summary {
        total_impulse_ns: 8.,
        first_impact_ns: Some(1e6),
        first_impulse_tick_end_ns: Some(1_000_000),
        ..Default::default()
    };
    DROP.verify(&valid()).unwrap();
    for bad in [
        Summary {
            max_position_error_m: 1e-5,
            ..valid()
        },
        Summary {
            max_velocity_error_m_s: 1e-5,
            ..valid()
        },
        Summary {
            total_impulse_ns: 8.1,
            ..valid()
        },
    ] {
        assert!(DROP.verify(&bad).is_err());
    }
}

#[test]
fn bevy_runs_one_solve_per_advancing_tick_and_reset_replays_the_impact() -> Result<()> {
    let case = Case {
        impact_ns: 125_000,
        ..DROP
    };
    let Scene {
        backend,
        ball,
        floor,
    } = Scene::new(case)?;
    let dt = Duration::from_micros(case.step_us);
    let mut sim = Simulation::new(dt)?;
    install_with_step(
        &mut sim,
        backend,
        move |time: Res<UpdateInfo>, fault: Res<StepFault>, mut physics: ResMut<PhysicsBackend>| {
            let world = physics.downcast_mut::<MultiFidelityBackend>().unwrap();
            if let Err(e) = world.step_sphere_plane(ball, floor, time.dt) {
                fault.report(e);
            }
        },
    )?;
    let observe = |sim: &Simulation| {
        let world = sim
            .world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<MultiFidelityBackend>()
            .unwrap();
        let state = world.state(ball).unwrap();
        let impulse = world
            .normal_reaction_on(ball, floor)
            .unwrap()
            .unwrap()
            .impulse[2];
        (state, impulse)
    };
    let initial = observe(&sim);
    sim.set_paused(true);
    sim.tick()?;
    assert_eq!(observe(&sim), initial);
    sim.step_exact(1)?;
    let hit = observe(&sim);
    assert_eq!(sim.elapsed(), dt);
    let expected = case.exact(case.step_ns());
    assert!((hit.0.position[2] - expected.z_m).abs() < 1e-12);
    assert!((hit.0.velocity[2] - expected.vz_m_s).abs() < 1e-12);
    assert!((hit.1 - expected.impulse_ns).abs() < 1e-12);
    sim.tick()?;
    assert_eq!(observe(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(observe(&sim).1, 0.);
    sim.reset()?;
    assert_eq!(observe(&sim), initial);
    sim.step_exact(1)?;
    assert_eq!(observe(&sim), hit);
    Ok(())
}

#[test]
fn report_contains_every_clock_and_never_infers_ordinary_impact_time() -> Result<()> {
    let mut buffer = Vec::new();
    write_report(&mut buffer)?;
    let report: Value = serde_json::from_slice(&buffer)?;
    let rows = report["trials"].as_array().unwrap();
    assert_eq!(rows.len(), 336);
    for row in rows {
        let dt = row["step_us"].as_u64().unwrap() * 1000;
        let samples = row["samples"].as_array().unwrap();
        assert_eq!(samples.len() as u64, 1 + END_NS / dt);
        assert_eq!(samples.first().unwrap()["time_ns"], 0);
        assert_eq!(samples.last().unwrap()["time_ns"], END_NS);
        assert!(row["ordinary"].get("first_impact_ns").is_none());
        assert!(row["resolved"]["first_impact_ns"].is_number());
        assert!(row["ordinary"]["first_impulse_tick_end_ns"].is_number());
    }
    Ok(())
}

#[test]
fn changed_initial_gap_or_material_cannot_pass_as_the_same_trial() -> Result<()> {
    let compare_to = |altered| compare(DROP, Scene::new(DROP)?, Scene::new(altered)?);
    let shifted = Case {
        impact_ns: DROP.impact_ns + 1,
        ..DROP
    };
    assert!(
        compare_to(shifted)
            .unwrap_err()
            .to_string()
            .contains("missing impact")
    );
    let softer = Case {
        restitution: 0.,
        ..DROP
    };
    assert!(
        compare_to(softer)
            .unwrap_err()
            .to_string()
            .contains("position error")
    );
    // The opt-in solver must refuse a non-isolated pair instead of
    // silently dropping the second dynamic body.
    let mut extra = Scene::new(DROP)?;
    extra.backend.spawn_link(
        BodySpec {
            shape: Shape::Sphere { radius: RADIUS },
            mass: Some(MASS),
            position: [2., 0., 0.5],
            velocity: [0.; 3],
        },
        RotationSpec::default(),
        None,
    )?;
    assert!(compare(DROP, Scene::new(DROP)?, extra).is_err());
    let mut missing = Scene::new(DROP)?;
    missing.backend.remove(missing.ball);
    assert!(compare(DROP, missing, Scene::new(DROP)?).is_err());
    let mut incomplete = Scene::new(DROP)?;
    incomplete.backend.remove(incomplete.floor);
    assert!(compare(DROP, Scene::new(DROP)?, incomplete).is_err());
    Ok(())
}

#[test]
fn an_incomplete_write_or_a_failed_flush_is_not_a_successful_report() {
    struct FailedFlush;
    impl Write for FailedFlush {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Err(std::io::Error::other("storage failure"))
        }
    }
    let report = json!({});
    assert!(emit(&mut &mut [0; 1][..], &report).is_err());
    assert!(emit(&mut &mut [0; 2][..], &report).is_err());
    assert!(emit(&mut FailedFlush, &report).is_err());
}
