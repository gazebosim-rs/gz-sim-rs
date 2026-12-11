// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use sdformat::NoResources;
const XML: &str = include_str!("../fixtures/r2_contact.sdf");
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "r2-contact",
        "default",
        &NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap()
}
fn named(sim: &Simulation, name: &str) -> (Entity, u64) {
    let e = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap();
    (e.id(), e.get::<EntityId>().unwrap().get())
}
fn without_sensor() -> String {
    let a = XML.find("<sensor ").unwrap();
    let b = a + XML[a..].find("</sensor>").unwrap() + 9;
    format!("{}{}", &XML[..a], &XML[b..])
}
#[test]
fn absence_demand_cadence_pause_removal_and_reset_preserve_owned_sensor_lifetime() {
    let baseline = load(&without_sensor());
    let counts = baseline.scheduled_system_counts();
    let mut sim = load(XML);
    assert_eq!(sim.scheduled_system_counts(), (counts.0 + 1, counts.1 + 1));
    let (sensor, id) = named(&sim, "default::rig::body::touch");
    set_contact_interest(&mut sim, []);
    sim.step_exact(20).unwrap();
    assert!(sim.world().get::<ContactSample>(sensor).is_none());
    assert!(
        sim.world()
            .get::<ContactSensor>(sensor)
            .unwrap()
            .schedule
            .is_due(sim.elapsed())
    );
    set_contact_interest(&mut sim, [sensor, sensor]);
    sim.step_exact(1).unwrap();
    assert_eq!(
        sim.world().get::<ContactSample>(sensor).unwrap().time,
        Duration::from_millis(21)
    );
    sim.step_exact(8).unwrap();
    assert_eq!(
        sim.world().get::<ContactSample>(sensor).unwrap().time,
        Duration::from_millis(21)
    );
    sim.step_exact(1).unwrap();
    assert_eq!(
        sim.world().get::<ContactSample>(sensor).unwrap().time,
        Duration::from_millis(30)
    );
    let time = sim.elapsed();
    sim.tick().unwrap();
    assert_eq!(sim.elapsed(), time);
    set_contact_interest(&mut sim, []);
    assert!(sim.world().get::<ContactSample>(sensor).is_none());
    let model = named(&sim, "default::rig").1;
    remove_model(&mut sim, model).unwrap();
    assert!(!sim.world().contains_resource::<Installed>());
    assert_eq!(sim.scheduled_system_counts(), counts);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    let sensor = gz_sim_core::entity_by_id(sim.world(), id).unwrap();
    clear_contact_interest(&mut sim);
    sim.step_exact(1).unwrap();
    let sample = sim.world().get::<ContactSample>(sensor).unwrap();
    assert_eq!((sample.epoch, sample.time), (1, Duration::from_millis(1)));
    assert_eq!(sample.reading.len(), 1);
    let p = &sample.reading[0];
    assert_eq!(p.other.name, "support::body::floor");
    assert!(p.depth > 0.0 && p.normal[2] > 0.999999);
}
#[test]
fn explicit_selector_topic_precedence_and_refusal_boundaries_are_not_silently_normalized() {
    let sim = load(XML);
    let (sensor, _) = named(&sim, "default::rig::body::touch");
    assert_eq!(
        sim.world().get::<ContactPublication>(sensor).unwrap().topic,
        "/r2/contacts"
    );
    let xml = XML.replace("<topic>/r2/contacts</topic>", "");
    let sim = load(&xml);
    let (sensor, _) = named(&sim, "default::rig::body::touch");
    assert_eq!(
        sim.world().get::<ContactPublication>(sensor).unwrap().topic,
        "/world/default/model/rig/link/body/sensor/touch/contact"
    );
    for xml in [
        XML.replace(
            "<collision>shape</collision>",
            "<collision>missing</collision>",
        ),
        XML.replace(
            "<collision>shape</collision>",
            "<collision>shape</collision><collision>shape</collision>",
        ),
        XML.replace("<topic>/r2/contacts</topic>", "<topic>bad topic</topic>"),
        XML.replace(
            "<sphere><radius>0.5</radius></sphere>",
            "<plane><normal>0 0 1</normal><size>1 1</size></plane>",
        ),
        XML.replace(
            "<update_rate>100</update_rate>",
            "<update_rate>1e-300</update_rate>",
        ),
    ] {
        assert!(
            load_world_with_sdf_step(
                &xml,
                "bad-contact",
                "default",
                &NoResources,
                PhysicsEngine::Rapier
            )
            .is_err()
        );
    }
    assert!(
        load_world_with_sdf_step(
            XML,
            "wrong-backend",
            "default",
            &NoResources,
            PhysicsEngine::Tpe
        )
        .is_err()
    );
}
#[test]
fn selection_identity_tampering_is_terminal_and_never_reuses_a_stale_sample() {
    let mut sim = load(XML);
    let (sensor, _) = named(&sim, "default::rig::body::touch");
    sim.step_exact(1).unwrap();
    sim.world_mut()
        .get_mut::<ContactPublication>(sensor)
        .unwrap()
        .collision
        .id += 1;
    assert!(sim.step_exact(9).is_err());
    assert!(sim.world().get::<ContactSample>(sensor).is_none());
}
