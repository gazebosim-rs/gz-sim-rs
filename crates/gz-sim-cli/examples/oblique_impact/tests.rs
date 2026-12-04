// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut, Resource};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

fn named(name: &str) -> Case {
    cases(2000).into_iter().find(|c| c.case == name).unwrap()
}

#[test]
fn slide_loses_energy_and_reaches_the_solid_sphere_rolling_speed() {
    let t = trial(DEFAULT).unwrap();
    let hit = t.samples[1].resolved;
    let roller = t.samples.last().unwrap().resolved;
    // Impact followed by exactly 1 ms of sustained support and sliding.
    check("normal", hit.normal_impulse_ns - 5.01962, 1e-12).unwrap();
    check("friction", hit.tangential_impulse_ns[0] + 1.254905, 1e-12).unwrap();
    check("rolling velocity", roller.velocity_m_s[0] - 2.75, 1e-10).unwrap();
    check(
        "rolling spin",
        roller.angular_velocity_rad_s[1] - 27.5,
        1e-10,
    )
    .unwrap();
    assert!(roller.energy_j < hit.energy_j);
    assert!(DVec3::from(roller.slip_m_s).length() < 1e-10);
    assert!(
        t.samples
            .iter()
            .skip(100)
            .all(|f| DVec3::from(f.resolved.tangential_impulse_ns).length() < 1e-12)
    );
}

#[test]
fn friction_opposes_contact_slip_even_when_it_speeds_up_the_center() {
    let overspin = trial(named("overspin")).unwrap();
    let hit = overspin.samples[1].resolved;
    assert!(hit.velocity_m_s[0] > 1.6 && hit.tangential_impulse_ns[0] > 0.);
    assert!(hit.angular_velocity_rad_s[1] < 43.);
    let diagonal = trial(named("diagonal")).unwrap();
    let j = diagonal.samples[1].resolved.tangential_impulse_ns;
    assert!(j[0] > 0. && j[1] < 0.);
    assert!((j[1] / j[0] + 0.8).abs() < 1e-12);
    let stick = trial(named("impact_stick")).unwrap();
    let hit = stick.samples[1].resolved;
    assert!(DVec3::from(hit.slip_m_s).length() < 1e-12);
    assert!(DVec3::from(hit.tangential_impulse_ns).length() < 0.25 * hit.normal_impulse_ns);
}

#[test]
fn no_friction_no_slip_or_axial_spin_delivers_no_tangential_kick() {
    for name in ["frictionless", "rolling_entry", "axial_spin"] {
        let c = named(name);
        for f in trial(c).unwrap().samples {
            assert!(DVec3::from(f.resolved.tangential_impulse_ns).length() < 1e-12);
            assert!(DVec3::from(f.resolved.angular_velocity_rad_s).distance(c.spin) < 1e-10);
        }
    }
}

#[test]
fn changing_axis_oracle_is_converged_and_disagrees_with_a_single_mean_axis() {
    let start = DVec3::new(2., -5., 7.);
    let end = DVec3::new(1., 26., 7.);
    let coarse = reference::changing_axis(start, end, 0.25, 0.0002);
    let fine = reference::changing_axis(start, end, 0.25, 0.0001);
    assert!((coarse * fine.inverse()).xyz().length() < 1e-10);
    let single = DQuat::from_scaled_axis(0.125 * (start + end));
    assert!((coarse * single.inverse()).xyz().length() > 0.1);
    trial(named("mixed_spin")).unwrap();
}

#[test]
fn a_nanosecond_changes_interval_ownership_for_impacts_and_rolling() {
    for c in cases(1000)
        .into_iter()
        .filter(|c| c.case.ends_with("boundary"))
    {
        let t = trial(c).unwrap();
        if c.case == "impact_boundary" {
            let end = 1_000_000;
            let r = Reference::new(c);
            assert_eq!(r.sample(end).normal_impulse_ns > 0., c.impact_ns <= end);
        } else {
            let ns = t.rolling_ns.unwrap().round() as u64;
            let last = Reference::new(c).sample(100_000_000);
            assert_eq!(
                DVec3::from(last.slip_m_s).length() < 1e-10,
                ns <= 100_000_000
            );
        }
    }
}

#[test]
fn stale_missing_and_misplaced_impacts_are_refused() {
    let mut s = Summary::default();
    for bad in [
        None,
        Some(0.),
        Some(0.001000001),
        Some(-1e-9),
        Some(f64::NAN),
    ] {
        assert!(s.clock(DEFAULT, 2_000_000, bad).is_err());
    }
    assert!(s.clock(DEFAULT, 4_000_000, Some(0.)).is_err());
    let tangent = named("initial_tangency");
    s.clock(tangent, 2_000_000, Some(0.)).unwrap();
    assert!(s.clock(tangent, 4_000_000, Some(0.)).is_err());
}

#[test]
fn a_reversed_impulse_wrong_energy_or_wrong_spin_fails_the_corresponding_gate() {
    let r = Reference::new(DEFAULT);
    let exact = r.sample(2_000_000);
    for (label, bad) in [
        (
            "tangential impulse",
            Sample {
                tangential_impulse_ns: [1.254905, 0., 0.],
                ..exact
            },
        ),
        (
            "spin",
            Sample {
                angular_velocity_rad_s: [0.; 3],
                ..exact
            },
        ),
        (
            "energy",
            Sample {
                energy_j: exact.energy_j + 0.02,
                ..exact
            },
        ),
        (
            "orientation",
            Sample {
                orientation_xyzw: DQuat::IDENTITY.to_array(),
                ..exact
            },
        ),
        (
            "normal impulse",
            Sample {
                normal_impulse_ns: 0.,
                ..exact
            },
        ),
    ] {
        let mut s = Summary::default();
        s.record(DEFAULT, 2_000_000, bad, exact).unwrap();
        assert!(s.verify(&r).unwrap_err().to_string().contains(label));
    }
    let mut s = Summary::default();
    for bad in [
        Sample {
            orientation_xyzw: [0.; 4],
            ..exact
        },
        Sample {
            normal_impulse_ns: -0.1,
            ..exact
        },
        Sample {
            velocity_m_s: [f64::NAN; 3],
            ..exact
        },
    ] {
        assert!(s.record(DEFAULT, 2_000_000, bad, exact).is_err());
    }
    s.record(DEFAULT, 2_000_000, exact, exact).unwrap();
    assert!(
        s.verify(&r)
            .unwrap_err()
            .to_string()
            .contains("rolling interval")
    );
}

#[test]
fn bevy_observes_the_friction_impulse_once_and_can_repeat_after_reset() -> Result<()> {
    #[derive(Resource, Default)]
    struct Tangent([f64; 3]);
    let Scene { world, ball, floor } = Scene::new(DEFAULT)?;
    let mut sim = Simulation::new(Duration::from_millis(2))?;
    sim.world_mut().insert_resource(Tangent::default());
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>,
              fault: Res<StepFault>,
              mut be: ResMut<PhysicsBackend>,
              mut load: ResMut<Tangent>| {
            let backend = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            match backend.step_sphere_plane(ball, floor, t.dt) {
                Ok(receipt) => load.0 = receipt.tangential_impulse_ns,
                Err(e) => fault.report(e),
            }
        },
    )?;
    let read = |sim: &Simulation| {
        (
            sim.world()
                .resource::<PhysicsBackend>()
                .state(ball)
                .unwrap(),
            sim.world().resource::<Tangent>().0,
        )
    };
    let start = read(&sim);
    sim.set_paused(true);
    sim.tick()?;
    assert_eq!(read(&sim), start);
    sim.step_exact(1)?;
    let hit = read(&sim);
    assert!((hit.1[0] + 1.254905).abs() < 1e-12);
    assert!(hit.0.angular_velocity[1] > 0.);
    sim.tick()?;
    assert_eq!(read(&sim), (hit.0, [0.; 3]));
    sim.step_exact(100)?;
    assert!(DVec3::from(read(&sim).1).length() < 1e-12);
    sim.reset()?;
    assert_eq!(read(&sim).0, start.0);
    sim.step_exact(1)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn invalid_materials_and_bad_initial_states_never_emit_a_partial_report() {
    for invalid in [
        Case {
            friction: -0.1,
            ..DEFAULT
        },
        Case {
            restitution: 1.1,
            ..DEFAULT
        },
        Case {
            spin: DVec3::NAN,
            ..DEFAULT
        },
    ] {
        let mut output = Vec::new();
        let error = write_report(&mut output, [DEFAULT, invalid].into_iter()).unwrap_err();
        assert!(error.to_string().contains("supported_slide"));
        assert!(output.is_empty());
    }
}

#[test]
fn incomplete_or_inconsistent_scenes_cannot_be_compared() -> Result<()> {
    let scene = || Scene::new(DEFAULT);
    let shifted = Case {
        impact_ns: DEFAULT.impact_ns + 1,
        ..DEFAULT
    };
    assert!(compare(DEFAULT, scene()?, Scene::new(shifted)?).is_err());
    assert!(compare(shifted, scene()?, scene()?).is_err());
    assert!(
        compare(
            DEFAULT,
            scene()?,
            Scene::new(Case {
                friction: 0.,
                ..DEFAULT
            })?
        )
        .is_err()
    );
    let missing = |sphere: bool| -> Result<Scene> {
        let mut s = scene()?;
        assert!(s.world.remove(if sphere { s.ball } else { s.floor }));
        Ok(s)
    };
    for sphere in [true, false] {
        assert!(compare(DEFAULT, missing(sphere)?, scene()?).is_err());
        assert!(compare(DEFAULT, scene()?, missing(sphere)?).is_err());
    }
    assert!(missing(true)?.ordinary(Duration::from_millis(1)).is_err());
    let mut unsupported = scene()?;
    unsupported
        .world
        .add_world_wrench(unsupported.ball, [1., 0., 0.], [0.; 3])?;
    assert!(compare(DEFAULT, scene()?, unsupported).is_err());
    Ok(())
}

#[test]
fn playback_keeps_a_common_clock_and_records_write_failures() -> Result<()> {
    struct RefuseFlush;
    impl Write for RefuseFlush {
        fn write(&mut self, v: &[u8]) -> std::io::Result<usize> {
            Ok(v.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Err(std::io::Error::other("flush failed"))
        }
    }
    let mut bytes = Vec::new();
    let grid = || {
        [
            DEFAULT,
            Case {
                step_us: 250,
                ..DEFAULT
            },
        ]
        .into_iter()
    };
    write_report(&mut bytes, grid())?;
    let report: serde_json::Value = serde_json::from_slice(&bytes)?;
    for t in report["trials"].as_array().unwrap() {
        assert!(t["ordinary"].get("first_impact_ns").is_none());
        assert!(t["resolved"]["first_impact_ns"].is_number());
        let rows = t["samples"].as_array().unwrap();
        assert_eq!(rows.len(), 151);
        for (i, row) in rows.iter().enumerate() {
            assert_eq!(row["time_ns"], i * 2_000_000);
        }
    }
    let mut small = [0u8; 8];
    assert!(write_report(&mut &mut small[..], grid()).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), grid()).is_err());
    assert!(write_report(&mut RefuseFlush, grid()).is_err());
    Ok(())
}
