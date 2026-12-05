// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::prelude::{Res, ResMut};
use gz_physics::{PhysicsBackend, install_with_step};
use gz_physics_multifidelity::BoxPlaneImpact;
use gz_sim_core::{Simulation, StepFault, UpdateInfo};

fn named(label: &str) -> Case {
    cases(2000).into_iter().find(|c| c.label == label).unwrap()
}

#[test]
fn opposite_corners_change_the_sign_of_both_angular_impulses() {
    for (c, sign) in [(TOE, -1.), (named("heel"), 1.)] {
        let t = trial(c).unwrap();
        let hit = t.resolved_impact;
        assert!(hit.effective_mass_kg > 0. && hit.effective_mass_kg < c.mass);
        assert!(hit.angular_impulse_nms[0] * sign > 0.);
        assert!(hit.angular_impulse_nms[1] * sign > 0.);
        assert_eq!(hit.angular_impulse_nms[2], 0.);
        assert!(hit.point_m[2].abs() < 1e-12);
        assert!((hit.outgoing_speed_m_s + c.e * hit.incoming_speed_m_s).abs() < 1e-10);
        // The vertex rebounds while the COM is still moving downward.
        assert!(t.samples[16].resolved.velocity_m_s[2] < 0.);
    }
}

#[test]
fn backward_and_forward_flight_recover_the_impact_and_converge_under_refinement() {
    for c in [named("weighted"), named("spinning"), named("steep_rebound")] {
        let r = Reference::new(c).unwrap();
        let start = r.state(0);
        let spin = DVec3::from(start.angular_velocity);
        let (pose, w) = reference::flight(
            c,
            DQuat::from_array(start.orientation),
            spin,
            r.impact.time_s,
            0.0000125,
        );
        assert!(w.distance(c.spin) < 1e-10);
        let hit = r.state(c.hit_ns);
        let orientation = DQuat::from_array(hit.orientation);
        assert!((pose * orientation.inverse()).xyz().length() < 1e-11);
        let post = DVec3::from(hit.angular_velocity);
        let (q, w) = reference::flight(
            c,
            orientation,
            post,
            (c.end_ns - c.hit_ns) as f64 * 1e-9,
            0.0000125,
        );
        let end = r.state(c.end_ns);
        assert!(w.distance(DVec3::from(end.angular_velocity)) < 1e-9);
        assert!(
            (q * DQuat::from_array(end.orientation).inverse())
                .xyz()
                .length()
                < 1e-11
        );
    }
}

#[test]
fn rotated_inertia_changes_the_impulse_at_fixed_pose_and_speed() {
    let c = named("weighted");
    let weighted = trial(c).unwrap();
    let uniform = trial(Case {
        authored: false,
        ..c
    })
    .unwrap();
    let a = weighted.resolved_impact;
    let b = uniform.resolved_impact;
    assert!(DVec3::from(a.point_m).distance(b.point_m.into()) < 1e-10);
    assert!((a.normal_impulse_ns - b.normal_impulse_ns).abs() > 0.1);
}

#[test]
fn a_one_nanosecond_shift_changes_public_boundary_ownership() {
    for c in cases(2000).into_iter().filter(|c| c.label == "boundary") {
        let t = trial(c).unwrap();
        let at_boundary = c.hit_ns <= 30_000_000;
        assert_eq!(t.samples[15].resolved.normal_impulse_ns > 0., at_boundary);
        assert_eq!(t.samples[16].resolved.normal_impulse_ns > 0., !at_boundary);
        assert!((t.resolved_impact.time_s - c.hit_ns as f64 * 1e-9).abs() < 1e-12);
    }
    let tangent = trial(named("initial_tangency")).unwrap();
    assert_eq!(tangent.resolved_impact.time_s, 0.);
    assert_eq!(tangent.samples[0].resolved.normal_impulse_ns, 0.);
    assert!(tangent.samples[1].resolved.normal_impulse_ns > 0.);
}

#[test]
fn timestamps_application_point_and_impulse_cannot_be_forged() {
    let r = Reference::new(TOE).unwrap();
    let a = r.impact;
    let valid = BoxPlaneImpact {
        time_s: 0.001,
        point_m: a.point_m,
        effective_mass_kg: a.effective_mass_kg,
        normal_impulse_ns: a.normal_impulse_ns,
        angular_impulse_nms: a.angular_impulse_nms,
        incoming_speed_m_s: a.incoming_speed_m_s,
        outgoing_speed_m_s: a.outgoing_speed_m_s,
    };
    let end = 32_000_000;
    assert!(r.event(end, None).is_err());
    assert!(r.event(end + TOE.step_ns(), Some(valid)).is_err());
    r.event(end, Some(valid)).unwrap();
    for bad in [
        BoxPlaneImpact {
            time_s: 0.001000001,
            ..valid
        },
        BoxPlaneImpact {
            time_s: f64::NAN,
            ..valid
        },
        BoxPlaneImpact {
            point_m: [0.; 3],
            ..valid
        },
        BoxPlaneImpact {
            effective_mass_kg: TOE.mass,
            ..valid
        },
        BoxPlaneImpact {
            angular_impulse_nms: [0.; 3],
            ..valid
        },
        BoxPlaneImpact {
            normal_impulse_ns: -a.normal_impulse_ns,
            ..valid
        },
        BoxPlaneImpact {
            incoming_speed_m_s: TOE.speed,
            ..valid
        },
        BoxPlaneImpact {
            outgoing_speed_m_s: f64::INFINITY,
            ..valid
        },
    ] {
        assert!(r.event(end, Some(bad)).is_err());
    }
}

#[test]
fn nonfinite_observations_and_displaced_or_missing_loads_are_rejected() {
    let exact = Reference::new(TOE).unwrap().sample(32_000_000);
    for bad in [
        Sample {
            orientation_xyzw: [0.; 4],
            ..exact
        },
        Sample {
            normal_impulse_ns: -1.,
            ..exact
        },
        Sample {
            velocity_m_s: [f64::NAN; 3],
            ..exact
        },
    ] {
        assert!(Summary::default().record(32_000_000, bad, exact).is_err());
    }
    for bad in [
        Sample {
            corner_m: [0.; 3],
            ..exact
        },
        Sample {
            angular_velocity_rad_s: [0.; 3],
            ..exact
        },
        Sample {
            normal_impulse_ns: 0.,
            ..exact
        },
    ] {
        let mut s = Summary::default();
        s.record(32_000_000, bad, exact).unwrap();
        assert!(s.verify().is_err());
    }
}

#[test]
fn bevy_advances_once_and_reset_repeats_the_same_corner_response() -> Result<()> {
    let r = Reference::new(TOE)?;
    let Scene { world, body, plane } = Scene::new(TOE, r.state(0))?;
    let dt = Duration::from_micros(TOE.step_us);
    let mut sim = Simulation::new(dt)?;
    install_with_step(
        &mut sim,
        world,
        move |t: Res<UpdateInfo>, fault: Res<StepFault>, mut be: ResMut<PhysicsBackend>| {
            let solver = be.downcast_mut::<MultiFidelityBackend>().unwrap();
            if let Err(e) = solver.step_box_plane(body, plane, t.dt) {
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
            be.normal_reaction_on(body, plane).unwrap().unwrap().impulse[2],
        )
    };
    let initial = read(&sim);
    sim.set_paused(true);
    sim.step_exact(15)?;
    let incoming = read(&sim);
    assert_eq!(incoming.1, 0.);
    sim.tick()?;
    assert_eq!(read(&sim), incoming);
    sim.step_exact(1)?;
    let hit = read(&sim);
    assert_eq!(sim.elapsed(), Duration::from_millis(32));
    assert!((hit.1 - r.impact.normal_impulse_ns).abs() < 1e-10);
    assert!(
        DVec3::from(hit.0.angular_velocity).distance(r.state(32_000_000).angular_velocity.into())
            < 1e-9
    );
    sim.tick()?;
    assert_eq!(read(&sim), hit);
    sim.step_exact(1)?;
    assert_eq!(read(&sim).1, 0.);
    sim.reset()?;
    assert_eq!(read(&sim), initial);
    sim.step_exact(16)?;
    assert_eq!(read(&sim), hit);
    Ok(())
}

#[test]
fn edge_contacts_invalid_parameters_or_incomplete_trials_never_publish() {
    for bad in [
        Case { roll: 0., ..TOE },
        Case { pitch: 0., ..TOE },
        Case { e: 1.1, ..TOE },
        Case { mass: -1., ..TOE },
        Case {
            end_ns: TOE.step_ns(),
            ..TOE
        },
    ] {
        let mut buffer = Vec::new();
        assert!(write_report(&mut buffer, [TOE, bad].into_iter()).is_err());
        assert!(buffer.is_empty());
    }
}

#[test]
fn changing_or_removing_either_contact_body_is_detected() -> Result<()> {
    let reference = || Reference::new(TOE);
    let initial = reference()?.state(0);
    let scene = || Scene::new(TOE, initial);
    let missing = |foot: bool| -> Result<Scene> {
        let mut s = scene()?;
        assert!(s.world.remove(if foot { s.body } else { s.plane }));
        Ok(s)
    };
    for foot in [true, false] {
        assert!(compare(TOE, reference()?, missing(foot)?, scene()?).is_err());
        assert!(compare(TOE, reference()?, scene()?, missing(foot)?).is_err());
    }
    // Delay the arrival, change only the rebound, or start with an
    // unsupported flush face. The same nominal receipt must never pass.
    let mut late = initial;
    late.position[2] += 0.01;
    let mut flush = initial;
    flush.position[2] = TOE.half.z;
    flush.orientation = DQuat::IDENTITY.to_array();
    for bad in [
        Scene::new(TOE, late)?,
        Scene::new(Case { e: 0.8, ..TOE }, initial)?,
        Scene::new(TOE, flush)?,
    ] {
        assert!(compare(TOE, reference()?, scene()?, bad).is_err());
    }
    Ok(())
}

#[test]
fn report_keeps_actual_samples_and_does_not_assign_substep_times_to_ordinary_impulses() -> Result<()>
{
    struct FailedFlush;
    impl Write for FailedFlush {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Err(std::io::Error::other("storage failure"))
        }
    }
    let rows = || [TOE, named("steep_rebound")].into_iter();
    let mut bytes = Vec::new();
    write_report(&mut bytes, rows())?;
    let report: serde_json::Value = serde_json::from_slice(&bytes)?;
    for row in report["trials"].as_array().unwrap() {
        assert!(row.get("ordinary_impact").is_none());
        assert!(row["ordinary"]["first_impulse_tick_end_ns"].is_number());
        assert!(row["resolved_impact"]["time_s"].is_number());
        let samples = row["samples"].as_array().unwrap();
        assert_eq!(samples[0]["time_ns"], 0);
        assert_eq!(samples.last().unwrap()["time_ns"], row["duration_ns"]);
        for frame in samples {
            let s = &frame["resolved"];
            let get3 = |v: &serde_json::Value| {
                DVec3::from(serde_json::from_value::<[f64; 3]>(v.clone()).unwrap())
            };
            let q =
                DQuat::from_array(serde_json::from_value(s["orientation_xyzw"].clone()).unwrap());
            let corner = get3(&s["position_m"]) + q * get3(&row["corner_local_m"]);
            assert!(corner.distance(get3(&s["corner_m"])) < 1e-12);
        }
    }
    assert!(write_report(&mut &mut [0u8; 8][..], rows()).is_err());
    bytes.pop();
    assert!(write_report(&mut bytes.as_mut_slice(), rows()).is_err());
    assert!(write_report(&mut FailedFlush, rows()).is_err());
    Ok(())
}
