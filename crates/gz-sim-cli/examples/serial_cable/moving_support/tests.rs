// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

fn load_fixture(xml: &str) -> Result<(Simulation, sdformat::Sdf)> {
    Ok((
        load_world_with_sdf_step(
            xml,
            "test.sdf",
            "default",
            &sdformat::NoResources,
            PhysicsEngine::MultiFidelity,
        )?,
        sdformat::load_str(xml, "test.sdf", &sdformat::NoResources)?,
    ))
}

#[test]
fn reset_during_receiver_loading_repeats_every_observation_and_contact_event() -> Result<()> {
    let (mut sim, sdf) = load_fixture(WORLD)?;
    let mut first = Vec::new();
    let stop = simulate(&mut sim, &sdf, 2, false, |_sim, r, label| {
        first.push((serde_json::to_vec(r)?, label));
        if r.tick == 10700 {
            assert!(r.shelf_vz_m_s.abs() > 0.001);
            assert!(r.boundary_impulses_ns[3][2] < 0.);
            return Err("reset during loaded handoff".into());
        }
        Ok(())
    })
    .unwrap_err();
    assert_eq!(stop.to_string(), "reset during loaded handoff");
    gz_sim_scene::reset_loaded_world(&mut sim, |_| ())?;
    let outcome = simulate(&mut sim, &sdf, 2, false, |_sim, r, label| {
        if let Some(expected) = first.get(r.tick) {
            assert_eq!(
                &(serde_json::to_vec(r)?, label),
                expected,
                "tick {}",
                r.tick
            );
        }
        Ok(())
    })?;
    outcome.qualify()?;
    assert!((outcome.measured_weight_n / G - 0.022).abs() < 0.00005);
    assert!((outcome.final_mean_drive_minus_empty_n - 0.21582).abs() < 1e-6);
    assert!(outcome.peak_shelf_momentum_residual_ns < 1e-12);
    assert!(outcome.first_shelf_contact_tick.unwrap() < outcome.release_command_tick.unwrap());
    Ok(())
}

#[test]
fn missing_receiver_or_cable_bindings_refuse_the_run() -> Result<()> {
    let (mut sim, sdf) = load_fixture(WORLD)?;
    let robot = Robot::load(&sim, &sdf)?;
    let rx = Receiver::bind(&sim)?;
    let bad = Receiver {
        body: BodyId::from_raw(u64::MAX),
        guide: rx.guide,
    };
    assert!(bad.state(&sim).is_err());
    assert!(bad.drive(&mut sim, 1).is_err());
    let entities = |sim: &Simulation, name: &str| {
        sim.world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
            .unwrap()
            .id()
    };
    let guide = entities(&sim, "default::receiver::guide");
    sim.world_mut().entity_mut(guide).remove::<EntityId>();
    assert!(Receiver::bind(&sim).is_err());
    let body = entities(&sim, "default::receiver::shelf");
    sim.world_mut().entity_mut(body).remove::<BodyHandle>();
    assert!(Receiver::bind(&sim).is_err());
    sim.world_mut().entity_mut(body).remove::<Name>();
    assert!(Receiver::bind(&sim).is_err());
    let (other, _) = load_fixture(
        &WORLD
            .replace(
                r#"name="cable" substeps="2""#,
                r#"name="different" substeps="2""#,
            )
            .replace(r#"material="cable""#, r#"material="different""#),
    )?;
    assert!(read(&other, &robot, &rx, 0, 0., false).is_err());
    Ok(())
}

#[test]
fn invalid_output_requests_preserve_existing_files() -> Result<()> {
    assert!(record([].into_iter()).is_err());
    assert!(record([OsString::from("unused"), OsString::from("extra")].into_iter()).is_err());
    let staging = tempfile::tempdir()?;
    let saved = staging.path().join("saved");
    std::fs::write(&saved, b"prior")?;
    assert!(record([saved.clone().into_os_string()].into_iter()).is_err());
    assert_eq!(std::fs::read(&saved)?, b"prior");
    assert!(trial(&saved, 1, false).is_err());
    assert!(record([staging.path().join("missing/child").into_os_string()].into_iter()).is_err());
    Ok(())
}

#[test]
fn a_lost_receiver_impulse_or_an_unloaded_grasp_cannot_qualify_as_delivery() -> Result<()> {
    let (mut sim, sdf) = load_fixture(&world(1))?;
    let mut outcome = simulate(&mut sim, &sdf, 1, false, |_, _, _| Ok(()))?;
    outcome.qualify()?;
    outcome.peak_shelf_momentum_residual_ns = 0.001;
    assert!(outcome.qualify().is_err());
    outcome.peak_shelf_momentum_residual_ns = 0.;
    outcome.open_jaws = true;
    assert!(outcome.qualify().is_err());
    let (mut sim, sdf) = load_fixture(&world(4))?;
    let out = simulate(&mut sim, &sdf, 4, true, |_, _, _| Ok(()))?;
    out.qualify()?;
    assert_eq!(out.first_shelf_contact_tick, None);
    assert_eq!(out.release_command_tick, None);
    assert_eq!(out.final_mean_shelf_load_n, 0.);
    Ok(())
}

#[test]
fn failed_observer_and_physics_step_report_the_last_committed_tick() -> Result<()> {
    let (mut sim, sdf) = load_fixture(WORLD)?;
    let err = simulate(&mut sim, &sdf, 2, false, |_, _, _| {
        Err("capture unavailable".into())
    })
    .unwrap_err();
    assert_eq!(err.to_string(), "capture unavailable");
    assert!(sim.elapsed().is_zero());
    sim.add_systems(
        gz_sim_core::Phase::PhysicsPrepare,
        |fault: bevy_ecs::prelude::Res<gz_sim_core::StepFault>| {
            fault.report(std::io::Error::other("interrupted physics"));
        },
    );
    let err = simulate(&mut sim, &sdf, 2, false, |_, _, _| Ok(()))
        .unwrap_err()
        .to_string();
    assert!(
        err.contains("tick 1") && err.contains("interrupted physics"),
        "{err}"
    );
    Ok(())
}

#[test]
fn incomplete_contact_and_actuator_bindings_cannot_supply_measurements() -> Result<()> {
    let xml = WORLD.replace(
        r#"<box link="default::obstacle::bar" coupling="one_way"/>"#,
        "",
    );
    let (mut sim, sdf) = load_fixture(&xml)?;
    let robot = Robot::load(&sim, &sdf)?;
    let rx = Receiver::bind(&sim)?;
    sim.step_exact(1)?;
    assert!(read(&sim, &robot, &rx, 1, 0., false).is_err());
    let bad = Receiver {
        body: rx.body,
        guide: u64::MAX,
    };
    assert!(bad.drive(&mut sim, 2).is_err());

    let (mut sim, sdf) = load_fixture(WORLD)?;
    let robot = Robot::load(&sim, &sdf)?;
    let rx = Receiver::bind(&sim)?;
    let bad = Receiver {
        body: BodyId::from_raw(u64::MAX),
        guide: rx.guide,
    };
    assert!(read(&sim, &robot, &bad, 0, 0., false).is_err());
    let collider = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::receiver::shelf::top")
                && e.get::<gz_sim_scene::EntityKind>() == Some(&gz_sim_scene::EntityKind::Collision)
        })
        .unwrap()
        .id();
    sim.world_mut().entity_mut(collider).remove::<WorldPose>();
    assert!(read(&sim, &robot, &rx, 0, 0., false).is_err());
    assert!(simulate(&mut sim, &sdf, 2, false, |_, _, _| Ok(())).is_err());
    let shelf = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.get::<Name>()
                .is_some_and(|n| n.0 == "default::receiver::shelf")
        })
        .unwrap()
        .id();
    sim.world_mut().entity_mut(shelf).remove::<BodyHandle>();
    assert!(simulate(&mut sim, &sdf, 2, false, |_, _, _| Ok(())).is_err());
    sim.world_mut().entity_mut(collider).remove::<Name>();
    assert!(simulate(&mut sim, &sdf, 2, false, |_, _, _| Ok(())).is_err());
    Ok(())
}
