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

const COMPOUND_XML: &str = include_str!("../fixtures/r10_contact.sdf");

#[test]
fn compound_parts_attribute_both_sides_and_each_primitive_without_body_fallback() {
    for geometry in [
        "<sphere><radius>0.5</radius></sphere>",
        "<box><size>1 1 1</size></box>",
        "<cylinder><radius>0.5</radius><length>1</length></cylinder>",
        "<capsule><radius>0.25</radius><length>0.5</length></capsule>",
    ] {
        let xml = COMPOUND_XML.replace("<sphere><radius>0.5</radius></sphere>", geometry);
        let mut sim = load(&xml);
        sim.step_exact(1).unwrap();
        for (sensor_name, selected_name, other_name, x, normal_z) in [
            ("touch_left", "left", "left_floor", -1.0, -1.0),
            ("touch_right", "right", "right_floor", 1.0, 1.0),
        ] {
            let sensor = named(&sim, &format!("default::rig::body::{sensor_name}")).0;
            let selected = named(&sim, &format!("default::rig::body::{selected_name}")).1;
            let other = named(&sim, &format!("default::support::body::{other_name}")).1;
            let publication = sim.world().get::<ContactPublication>(sensor).unwrap();
            assert_eq!(publication.collision.id, selected);
            assert_eq!(
                publication.collision.name,
                format!("rig::body::{selected_name}")
            );
            let sample = sim.world().get::<ContactSample>(sensor).unwrap();
            assert_eq!((sample.epoch, sample.time), (0, Duration::from_millis(1)));
            assert!(!sample.reading.is_empty(), "{geometry}: {sensor_name}");
            assert!(sample.reading.len() <= MAX_CONTACT_POINTS);
            for point in &sample.reading {
                assert_eq!(point.other.id, other);
                assert_eq!(point.other.name, format!("support::body::{other_name}"));
                assert!(point.position.into_iter().all(f64::is_finite));
                assert!((point.position[0] - x).abs() <= 0.51);
                if geometry.starts_with("<sphere>") {
                    // The two reactions produce torque. Native depth/anchors are
                    // from the last narrow phase; positions transform those
                    // anchors through the actual post-step collider poses.
                    let backend = sim.world().resource::<PhysicsBackend>();
                    let pose = |name| {
                        let link = named(&sim, name).0;
                        backend
                            .state(sim.world().get::<BodyHandle>(link).unwrap().id())
                            .unwrap()
                    };
                    let rig = pose("default::rig::body");
                    let support = pose("default::support::body");
                    let anchor = |state: gz_physics::BodyState, local| {
                        DVec3::from_array(state.position)
                            + DQuat::from_array(state.orientation) * DVec3::from_array(local)
                    };
                    let expected = (anchor(rig, [x, 0.0, -normal_z * 0.5])
                        + anchor(support, [x, 0.0, -normal_z * 0.45]))
                        * 0.5;
                    assert!((DVec3::from_array(point.position) - expected).length() < 1e-6);
                }
                assert!(point.normal[0].abs() < 1e-6 && point.normal[1].abs() < 1e-6);
                assert!((point.normal[2] - normal_z).abs() < 1e-6);
                assert!((point.depth - 0.05).abs() < 1e-6);
            }
        }
    }
}

#[test]
fn two_sensors_keep_independent_demand_rates_pause_reset_and_removal() {
    let mut sim = load(COMPOUND_XML);
    let (left, left_id) = named(&sim, "default::rig::body::touch_left");
    let (right, right_id) = named(&sim, "default::rig::body::touch_right");
    let identities: Vec<_> = [
        "default::rig::body::left",
        "default::rig::body::right",
        "default::support::body::left_floor",
        "default::support::body::right_floor",
    ]
    .into_iter()
    .map(|name| (name, named(&sim, name).1))
    .collect();
    set_contact_interest(&mut sim, [left]);
    sim.step_exact(1).unwrap();
    assert!(sim.world().get::<ContactSample>(left).is_some());
    assert!(sim.world().get::<ContactSample>(right).is_none());
    sim.step_exact(9).unwrap();
    assert_eq!(
        sim.world().get::<ContactSample>(left).unwrap().time,
        Duration::from_millis(10)
    );
    set_contact_interest(&mut sim, [left, right]);
    sim.step_exact(1).unwrap();
    assert_eq!(
        sim.world().get::<ContactSample>(left).unwrap().time,
        Duration::from_millis(10)
    );
    assert_eq!(
        sim.world().get::<ContactSample>(right).unwrap().time,
        Duration::from_millis(11)
    );
    sim.step_exact(9).unwrap();
    for sensor in [left, right] {
        assert_eq!(
            sim.world().get::<ContactSample>(sensor).unwrap().time,
            Duration::from_millis(20)
        );
    }
    sim.tick().unwrap();
    assert_eq!(sim.elapsed(), Duration::from_millis(20));
    set_contact_interest(&mut sim, [right]);
    assert!(sim.world().get::<ContactSample>(left).is_none());
    sim.step_exact(20).unwrap();
    assert!(sim.world().get::<ContactSample>(left).is_none());
    assert_eq!(
        sim.world().get::<ContactSample>(right).unwrap().time,
        Duration::from_millis(40)
    );
    let support = named(&sim, "default::support").1;
    remove_model(&mut sim, support).unwrap();
    sim.step_exact(20).unwrap();
    assert!(
        sim.world()
            .get::<ContactSample>(right)
            .unwrap()
            .reading
            .is_empty()
    );
    let rig = named(&sim, "default::rig").1;
    remove_model(&mut sim, rig).unwrap();
    assert!(!sim.world().contains_resource::<Installed>());
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    for (name, id) in identities {
        assert_eq!(named(&sim, name).1, id);
    }
    let left = gz_sim_core::entity_by_id(sim.world(), left_id).unwrap();
    let right = gz_sim_core::entity_by_id(sim.world(), right_id).unwrap();
    clear_contact_interest(&mut sim);
    sim.step_exact(1).unwrap();
    for sensor in [left, right] {
        let sample = sim.world().get::<ContactSample>(sensor).unwrap();
        assert_eq!((sample.epoch, sample.time), (1, Duration::from_millis(1)));
        assert!(!sample.reading.is_empty());
    }
}

#[test]
fn compound_live_identity_part_pose_and_parent_drift_cannot_reuse_samples() {
    for corruption in 0..9 {
        let mut sim = load(COMPOUND_XML);
        let left = named(&sim, "default::rig::body::touch_left").0;
        let right = named(&sim, "default::rig::body::touch_right").0;
        sim.step_exact(1).unwrap();
        let collision = named(&sim, "default::rig::body::left").0;
        let old = *sim.world().get::<CollisionBinding>(collision).unwrap();
        match corruption {
            0 => {
                sim.world_mut()
                    .entity_mut(collision)
                    .insert(CollisionBinding { part: 1, ..old });
            }
            1 => {
                sim.world_mut()
                    .entity_mut(collision)
                    .insert(CollisionBinding { part: 2, ..old });
            }
            2 => {
                sim.world_mut()
                    .get_mut::<Name>(collision)
                    .unwrap()
                    .0
                    .push_str("_changed");
            }
            3 => {
                sim.world_mut()
                    .get_mut::<LocalPose>(collision)
                    .unwrap()
                    .0
                    .translation[0] += 0.1;
            }
            4 => {
                let wrong = named(&sim, "default::support::body").0;
                sim.world_mut().entity_mut(collision).insert(ChildOf(wrong));
            }
            5 => {
                let other = named(&sim, "default::rig::body::right").0;
                sim.world_mut().entity_mut(other).insert(old);
            }
            6 => {
                sim.world_mut()
                    .entity_mut(collision)
                    .insert(EntityKind::Visual);
            }
            7 => {
                sim.world_mut()
                    .entity_mut(collision)
                    .remove::<CollisionBinding>();
            }
            8 => {
                sim.world_mut().entity_mut(collision).despawn();
            }
            _ => unreachable!(),
        }
        assert!(sim.step_exact(19).is_err(), "corruption {corruption}");
        // The due owner is invalidated, never republished from stale native geometry.
        assert!(sim.world().get::<ContactSample>(left).is_none());
        // The other sensor's older sample is not rewritten as a new successful cut.
        if let Some(sample) = sim.world().get::<ContactSample>(right) {
            assert_eq!(sample.time, Duration::from_millis(1));
        }
    }
}

#[test]
fn compound_permissions_require_a_complete_bounded_contact_plan() {
    let third_collision = "<collision name='third'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision>";
    let third_sensor = "<sensor name='third' type='contact'><contact><collision>left</collision></contact></sensor>";
    let no_contact = COMPOUND_XML
        .lines()
        .filter(|line| !line.starts_with("<sensor ") && !line.starts_with("<contact>"))
        .collect::<Vec<_>>()
        .join("\n");
    for xml in [
        COMPOUND_XML.replace("<collision name='left'>", &format!("{third_collision}<collision name='left'>")),
        COMPOUND_XML.replace("<sensor name='touch_left'", &format!("{third_sensor}<sensor name='touch_left'")),
        COMPOUND_XML.replace("<collision>left</collision>", "<collision>missing</collision>"),
        COMPOUND_XML.replace("<collision>left</collision>", "<collision>rig::body::left</collision>"),
        COMPOUND_XML.replace("<collision>left</collision>", "<collision>left</collision><collision>right</collision>"),
        COMPOUND_XML.replace("<sphere><radius>0.5</radius></sphere>", "<plane><normal>0 0 1</normal><size>1 1</size></plane>"),
        COMPOUND_XML.replace("<inertial><mass>", "<inertial><pose>0.1 0 0 0 0 0</pose><mass>"),
        COMPOUND_XML.replace("<geometry><sphere>", "<surface><friction><ode><mu>0.2</mu></ode></friction></surface><geometry><sphere>"),
        COMPOUND_XML.replace("</model>\n</world>", "<joint name='fixed' type='fixed'><parent>body</parent><child>body</child></joint></model>\n</world>"),
        no_contact,
    ] {
        assert!(load_world_with_sdf_step(&xml, "bad-compound-contact", "default", &NoResources, PhysicsEngine::Rapier).is_err(), "unexpected admission: {xml}");
    }
    // Total collision identities, not the number of bodies, is the bound.
    for (models, admitted) in [(64, true), (65, false)] {
        let mut xml =
            String::from("<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>");
        for i in 0..models {
            xml.push_str(&format!("<model name='m{i}'><static>true</static><link name='body'><collision name='a'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><collision name='b'><pose>1 0 0 0 0 0</pose><geometry><sphere><radius>0.1</radius></sphere></geometry></collision>"));
            if i == 0 {
                xml.push_str("<sensor name='touch' type='contact'><contact><collision>a</collision></contact></sensor>");
            }
            xml.push_str("</link></model>");
        }
        xml.push_str("</world></sdf>");
        assert_eq!(
            load_world_with_sdf_step(
                &xml,
                "bounded-contact-identities",
                "default",
                &NoResources,
                PhysicsEngine::Rapier
            )
            .is_ok(),
            admitted
        );
    }
}

#[test]
fn one_offset_primitive_keeps_part_zero_against_the_other_compound_second_child() {
    let xml = COMPOUND_XML
        .lines()
        .filter(|line| {
            !line.starts_with("<collision name='right'>")
                && !line.starts_with("<sensor name='touch_right'")
                && !line.starts_with("<contact><collision>right</collision>")
        })
        .collect::<Vec<_>>()
        .join("\n");
    let mut sim = load(&xml);
    let sensor = named(&sim, "default::rig::body::touch_left").0;
    let other = named(&sim, "default::support::body::left_floor").1;
    sim.step_exact(1).unwrap();
    let sample = sim.world().get::<ContactSample>(sensor).unwrap();
    assert_eq!(sample.reading.len(), 1);
    assert_eq!(sample.reading[0].other.id, other);
    assert_eq!(sample.reading[0].other.name, "support::body::left_floor");
    assert!(sample.reading[0].normal[2] < -0.999999);
    assert!((sample.reading[0].depth - 0.05).abs() < 1e-6);
}

#[test]
fn absent_link_or_model_cannot_hide_a_live_native_contact_body() {
    for path in ["default::support::body", "default::support"] {
        let mut sim = load(COMPOUND_XML);
        let left = named(&sim, "default::rig::body::touch_left").0;
        let link = named(&sim, "default::support::body").0;
        let ghost = sim.world().get::<BodyHandle>(link).unwrap().id();
        sim.step_exact(1).unwrap();
        assert!(
            !sim.world()
                .get::<ContactSample>(left)
                .unwrap()
                .reading
                .is_empty()
        );
        assert!(initial::contact_collisions_intact(sim.world()));
        let removed = named(&sim, path).0;
        sim.world_mut().entity_mut(removed).despawn();
        assert!(
            sim.world()
                .resource::<PhysicsBackend>()
                .state(ghost)
                .is_some()
        );
        assert!(!initial::contact_collisions_intact(sim.world()));
        assert!(sim.step_exact(9).is_err(), "ghost from {path}");
        assert!(sim.world().get::<ContactSample>(left).is_none());
        // Refusal observes the ghost; it does not remove or silently repair it.
        assert!(
            sim.world()
                .resource::<PhysicsBackend>()
                .state(ghost)
                .is_some()
        );
    }
}

#[test]
fn runtime_collision_cannot_impersonate_an_authored_native_part() {
    let mut sim = load(COMPOUND_XML);
    let sensor = named(&sim, "default::rig::body::touch_left").0;
    let link = named(&sim, "default::rig::body").0;
    let collision = named(&sim, "default::rig::body::left").0;
    let binding = *sim.world().get::<CollisionBinding>(collision).unwrap();
    sim.step_exact(1).unwrap();
    let observer = sim.world().get::<ContactSensor>(sensor).unwrap().clone();
    let original = read_contacts(sim.world(), sensor, &observer).unwrap();
    assert!(!original.is_empty());
    let before = sim.world().resource::<PhysicsBackend>().state(binding.body);
    let counterfeit = spawn_node(
        &mut sim,
        Some(link),
        "default::rig::body::counterfeit",
        EntityKind::Collision,
        Transform::default(),
        Transform::default(),
    )
    .unwrap();
    sim.world_mut().entity_mut(counterfeit).insert(binding);
    assert_ne!(
        sim.world().get::<EntityId>(counterfeit).unwrap().get(),
        sim.world().get::<EntityId>(collision).unwrap().get()
    );
    // Every original binding is intact. A new public ID still cannot borrow an
    // existing native body/part, even with a genuine parent and binding value.
    assert!(initial::contact_collisions_intact(sim.world()));
    assert!(!initial::owns_contact_collision(
        sim.world(),
        counterfeit,
        binding
    ));
    assert_eq!(
        read_contacts(sim.world(), sensor, &observer),
        Err(PhysicsError::InvalidValue)
    );
    assert_eq!(
        sim.world().resource::<PhysicsBackend>().state(binding.body),
        before
    );
    assert!(sim.step_exact(9).is_err());
    assert!(sim.world().get::<ContactSample>(sensor).is_none());
    assert!(sim.world().get_entity(counterfeit).is_ok());
}

#[test]
fn lost_collision_identity_or_blueprint_cannot_reuse_native_contact_samples() {
    for lose_blueprint in [false, true] {
        let mut sim = load(COMPOUND_XML);
        let sensor = named(&sim, "default::rig::body::touch_left").0;
        let collision = named(&sim, "default::rig::body::left").0;
        let binding = *sim.world().get::<CollisionBinding>(collision).unwrap();
        sim.step_exact(1).unwrap();
        let observer = sim.world().get::<ContactSensor>(sensor).unwrap().clone();
        assert!(
            !read_contacts(sim.world(), sensor, &observer)
                .unwrap()
                .is_empty()
        );
        assert!(initial::owns_contact_collision(
            sim.world(),
            collision,
            binding
        ));
        let before = sim.world().resource::<PhysicsBackend>().state(binding.body);
        if lose_blueprint {
            sim.world_mut()
                .remove_resource::<initial::InitialScene>()
                .unwrap();
        } else {
            sim.world_mut().entity_mut(collision).remove::<EntityId>();
        }
        // The immutable-blueprint boundary rejects both loss of identity and
        // loss of its authority; live native geometry is not a substitute.
        assert!(!initial::owns_contact_collision(
            sim.world(),
            collision,
            binding
        ));
        assert!(!initial::contact_collisions_intact(sim.world()));
        assert_eq!(
            read_contacts(sim.world(), sensor, &observer),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(
            sim.world().resource::<PhysicsBackend>().state(binding.body),
            before
        );
        assert!(sim.step_exact(9).is_err());
        assert!(sim.world().get::<ContactSample>(sensor).is_none());
    }
}

#[test]
fn missing_or_foreign_physics_owner_refuses_observation_without_repair() {
    for foreign_owner in [false, true] {
        let mut sim = load(COMPOUND_XML);
        let sensor = named(&sim, "default::rig::body::touch_left").0;
        let collision = named(&sim, "default::rig::body::left").0;
        let binding = *sim.world().get::<CollisionBinding>(collision).unwrap();
        sim.step_exact(1).unwrap();
        let observer = sim.world().get::<ContactSensor>(sensor).unwrap().clone();
        let original_points = read_contacts(sim.world(), sensor, &observer).unwrap();
        assert!(!original_points.is_empty());
        let owned = sim.world_mut().remove_resource::<PhysicsBackend>().unwrap();
        let before = owned.state(binding.body);
        let foreign_before = if foreign_owner {
            let mut other = load(COMPOUND_XML);
            let foreign = other
                .world_mut()
                .remove_resource::<PhysicsBackend>()
                .unwrap();
            // IDs coincide in independent native worlds; matching a number is
            // not proof of owning the loader's saved physics state.
            let state = foreign.state(binding.body);
            assert!(state.is_some());
            sim.world_mut().insert_resource(foreign);
            state
        } else {
            None
        };
        let sample_before = sim.world().get::<ContactSample>(sensor).unwrap().time;
        let clock_before = sim.elapsed();
        assert!(!initial::matches_physics_owner(sim.world()));
        assert!(!initial::contact_collisions_intact(sim.world()));
        assert_eq!(
            read_contacts(sim.world(), sensor, &observer),
            Err(PhysicsError::InvalidValue)
        );
        assert_eq!(owned.state(binding.body), before);
        assert_eq!(sim.elapsed(), clock_before);
        assert_eq!(
            sim.world().get::<ContactSample>(sensor).unwrap().time,
            sample_before
        );
        if let Some(foreign) = sim.world_mut().remove_resource::<PhysicsBackend>() {
            assert_eq!(foreign.state(binding.body), foreign_before);
        }
        sim.world_mut().insert_resource(owned);
        assert!(initial::contact_collisions_intact(sim.world()));
        assert_eq!(
            read_contacts(sim.world(), sensor, &observer).unwrap(),
            original_points
        );
    }
}

#[test]
fn compound_contact_loader_propagates_unrepresentable_child_geometry() {
    // The finite positive radius is valid SDF. At authored x=+/-1 its extent
    // cannot be represented in f64: native compound admission must refuse the
    // collapsed AABB rather than silently drop a collision or its offset.
    let xml = COMPOUND_XML.replace("<radius>0.5</radius>", "<radius>1e-200</radius>");
    let source = sdformat::load_str(&xml, "unrepresentable-contact", &NoResources).unwrap();
    assert!(preflight(&source, &source.worlds[0], PhysicsEngine::Rapier).unwrap());
    let result = load_world_with_sdf_step(
        &xml,
        "unrepresentable-contact",
        "default",
        &NoResources,
        PhysicsEngine::Rapier,
    );
    assert!(
        matches!(&result, Err(LoadError::Physics(PhysicsError::InvalidValue))),
        "unexpected loader error: {:?}",
        result.as_ref().err()
    );
}
