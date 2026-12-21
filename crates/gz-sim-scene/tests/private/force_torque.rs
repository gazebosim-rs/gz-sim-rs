// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use sdformat::NoResources;
const XML: &str = include_str!("../fixtures/r15_force_torque.sdf");
const FIXED_XML: &str = include_str!("../fixtures/r16_force_torque.sdf");
const FIXED_FORCE: [f64; 3] = [-4.0, 6.0, 20.0];
const FIXED_TORQUE: [f64; 3] = [14.5, -17.0, 8.0];
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "r15-force-torque",
        "default",
        &NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap()
}
fn named(sim: &Simulation, name: &str) -> (Entity, u64) {
    let entity = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap();
    (entity.id(), entity.get::<EntityId>().unwrap().get())
}
fn sensor(sim: &Simulation) -> Entity {
    sim.world()
        .iter_entities()
        .find(|e| e.contains::<ForceTorqueSensor>())
        .expect("one configured force-torque sensor")
        .id()
}
fn near(actual: [f64; 3], expected: [f64; 3], tolerance: f64) {
    for (actual, expected) in actual.into_iter().zip(expected) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "{actual} differs from {expected}"
        );
    }
}
fn without_sensor() -> String {
    strip_sensor(XML)
}
fn strip_sensor(xml: &str) -> String {
    let start = xml.find("<sensor ").unwrap();
    let end = start + xml[start..].find("</sensor>").unwrap() + "</sensor>".len();
    format!("{}{}", &xml[..start], &xml[end..])
}
#[test]
fn equilibrium_reads_support_and_offset_moment_in_both_directions() {
    for (direction, sign) in [("parent_to_child", 1.0), ("child_to_parent", -1.0)] {
        let mut sim = load(&XML.replace("parent_to_child", direction));
        let entity = sensor(&sim);
        for _ in 0..3 {
            sim.step_exact(10).unwrap();
            let sample = sim.world().get::<ForceTorqueSample>(entity).unwrap();
            near(sample.force, [0.0, 0.0, 20.0 * sign], 1e-5);
            near(sample.torque, [0.0, -20.0 * sign, 0.0], 1e-5);
        }
    }
}
#[test]
fn orientation_frames_rotate_the_same_joint_origin_wrench_without_sensor_translation_shift() {
    let child_rotation = DQuat::from_euler(glam::EulerRot::ZYX, 0.4, -0.2, 0.3);
    let sensor_rotation = DQuat::from_euler(glam::EulerRot::ZYX, -0.5, 0.25, 0.15);
    for (frame, rotation, frame_id) in [
        ("parent", DQuat::IDENTITY, "default"),
        ("child", child_rotation, "rig::body"),
        ("sensor", sensor_rotation, "rig::hinge::load"),
    ] {
        let xml = XML
            .replace("1 0 -1 0 0 0", "1 0 -1 0.3 -0.2 0.4")
            .replace("<frame>parent</frame>", &format!("<frame>{frame}</frame>"))
            .replace(
                "<update_rate>",
                "<pose>7 8 9 0.15 0.25 -0.5</pose><update_rate>",
            );
        let mut sim = load(&xml);
        sim.step_exact(10).unwrap();
        let entity = sensor(&sim);
        let sample = sim.world().get::<ForceTorqueSample>(entity).unwrap();
        near(
            sample.force,
            (rotation.conjugate() * DVec3::new(0.0, 0.0, 20.0)).to_array(),
            1e-5,
        );
        near(
            sample.torque,
            (rotation.conjugate() * DVec3::new(0.0, -20.0, 0.0)).to_array(),
            1e-5,
        );
        assert_eq!(
            sim.world()
                .get::<ForceTorquePublication>(entity)
                .unwrap()
                .frame_id,
            frame_id
        );
    }
}
#[test]
fn moving_pendulum_reaction_closes_linear_momentum_without_static_gravity_echo() {
    let xml = XML.replace("<xyz>0 0 1</xyz>", "<xyz>0 1 0</xyz>").replace(
        "<update_rate>100</update_rate>",
        "<update_rate>0</update_rate>",
    );
    let mut sim = load(&xml);
    let body = named(&sim, "default::rig::body").0;
    let sensor = sensor(&sim);
    let mut previous = sim.world().get::<Velocity>(body).unwrap().linear;
    let mut horizontal = false;
    for _ in 0..30 {
        sim.step_exact(1).unwrap();
        let velocity = sim.world().get::<Velocity>(body).unwrap().linear;
        let expected = (DVec3::from_array(velocity) - DVec3::from_array(previous)) * 2000.0
            + DVec3::new(0.0, 0.0, 20.0);
        let sample = sim.world().get::<ForceTorqueSample>(sensor).unwrap();
        near(sample.force, expected.to_array(), 1e-5);
        horizontal |= sample.force[0].abs() > 0.1;
        previous = velocity;
    }
    assert!(horizontal, "dynamic reaction is not a static gravity echo");
}
#[test]
fn supported_public_intervals_report_force_instead_of_impulse() {
    for dt in ["0.001", "0.002"] {
        let mut sim = load(&XML.replace("<max_step_size>0.001", &format!("<max_step_size>{dt}")));
        sim.step_exact(10).unwrap();
        let sample = sim.world().get::<ForceTorqueSample>(sensor(&sim)).unwrap();
        near(sample.force, [0.0, 0.0, 20.0], 1e-5);
        near(sample.torque, [0.0, -20.0, 0.0], 1e-5);
    }
}
#[test]
fn absence_demand_cadence_pause_removal_and_loaded_reset_own_the_complete_lifetime() {
    loaded_lifetime(XML, [0.0, 0.0, 20.0]);
}
#[test]
fn fixed_sensor_owns_demand_cadence_pause_removal_and_loaded_reset() {
    loaded_lifetime(FIXED_XML, FIXED_FORCE);
}
fn loaded_lifetime(xml: &str, expected_force: [f64; 3]) {
    let baseline = load(&without_sensor());
    let counts = baseline.scheduled_system_counts();
    assert!(!baseline.world().contains_resource::<Installed>());
    let mut sim = load(xml);
    assert_eq!(sim.scheduled_system_counts(), (counts.0 + 3, counts.1 + 2));
    let entity = sensor(&sim);
    let id = sim.world().get::<EntityId>(entity).unwrap().get();
    let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
    set_force_torque_interest(&mut sim, []);
    sim.step_exact(20).unwrap();
    assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(native)
            .unwrap()
            .is_none()
    );
    set_force_torque_interest(&mut sim, [entity, entity]);
    sim.step_exact(1).unwrap();
    assert_eq!(
        sim.world().get::<ForceTorqueSample>(entity).unwrap().time,
        Duration::from_millis(21)
    );
    sim.step_exact(8).unwrap();
    assert_eq!(
        sim.world().get::<ForceTorqueSample>(entity).unwrap().time,
        Duration::from_millis(21)
    );
    sim.step_exact(1).unwrap();
    let before = *sim.world().get::<ForceTorqueSample>(entity).unwrap();
    assert_eq!(before.time, Duration::from_millis(30));
    sim.tick().unwrap();
    assert_eq!(
        *sim.world().get::<ForceTorqueSample>(entity).unwrap(),
        before
    );
    set_force_torque_interest(&mut sim, []);
    assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
    let model = named(&sim, "default::rig").1;
    remove_model(&mut sim, model).unwrap();
    assert!(!sim.world().contains_resource::<Installed>());
    assert!(!sim.world().contains_resource::<Interest>());
    assert_eq!(initial_force_torque_publications(&sim).unwrap().count(), 1);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    let restored = entity_by_id(sim.world(), id).unwrap();
    clear_force_torque_interest(&mut sim);
    assert!(sim.world().get::<ForceTorqueSample>(restored).is_none());
    sim.step_exact(1).unwrap();
    let sample = sim.world().get::<ForceTorqueSample>(restored).unwrap();
    assert_eq!((sample.time, sample.epoch), (Duration::from_millis(1), 1));
    near(sample.force, expected_force, 1e-5);
}
#[test]
fn configured_sensor_rejects_commands_before_pending_state_changes() {
    commands_refuse(XML, "default::rig::hinge", [0.0, 0.0, 20.0]);
}
#[test]
fn fixed_sensor_refuses_commands_without_mutating_pending_state() {
    commands_refuse(FIXED_XML, "default::rig::mount", FIXED_FORCE);
}
fn commands_refuse(xml: &str, joint_name: &str, expected_force: [f64; 3]) {
    let mut sim = load(xml);
    let joint = named(&sim, joint_name);
    let body = named(&sim, "default::rig::body").1;
    for torque in [0.0, 1.0] {
        assert!(set_joint_force(&mut sim, joint.1, torque).is_err());
        assert!(queue_joint_effort(&mut sim, joint.1, torque).is_err());
    }
    assert!(queue_link_world_wrench(&mut sim, body, [1.0, 0.0, 0.0], [0.0; 3]).is_err());
    assert!(queue_link_world_velocity(&mut sim, body, [0.0; 3], [0.0; 3]).is_err());
    assert!(sim.world().get::<JointForceCommand>(joint.0).is_none());
    assert!(pending_link_world_wrench(&sim, body).is_none());
    sim.step_exact(1).unwrap();
    near(
        sim.world()
            .get::<ForceTorqueSample>(sensor(&sim))
            .unwrap()
            .force,
        expected_force,
        1e-5,
    );
}
#[test]
fn metadata_mutation_faults_before_a_new_step_and_original_metadata_remains_immutable() {
    for change_name in [false, true] {
        let mut sim = load(XML);
        sim.step_exact(1).unwrap();
        let entity = sensor(&sim);
        let original = initial_force_torque_publications(&sim)
            .unwrap()
            .next()
            .unwrap()
            .clone();
        if change_name {
            sim.world_mut()
                .get_mut::<Name>(entity)
                .unwrap()
                .0
                .push_str("-changed");
        } else {
            sim.world_mut()
                .get_mut::<ForceTorquePublication>(entity)
                .unwrap()
                .topic = "/changed".into();
        }
        let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
        assert!(sim.step_exact(1).is_err());
        assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
        assert!(
            sim.world()
                .resource::<PhysicsBackend>()
                .downcast_ref::<RapierBackend>()
                .unwrap()
                .joint_reaction_sample(native)
                .unwrap()
                .is_none()
        );
        assert_eq!(
            initial_force_torque_publications(&sim).unwrap().next(),
            Some(&original)
        );
    }
}
#[test]
fn foreign_physics_with_coincident_numeric_ids_cannot_supply_measurements() {
    let mut sim = load(XML);
    let entity = sensor(&sim);
    let mut other = load(XML);
    let foreign = other
        .world_mut()
        .remove_resource::<PhysicsBackend>()
        .unwrap();
    sim.world_mut().insert_resource(foreign);
    assert!(!valid(
        sim.world(),
        entity,
        sim.world().get::<ForceTorqueSensor>(entity).unwrap()
    ));
    assert!(sim.step_exact(1).is_err());
    assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
}
#[test]
fn explicit_topic_and_default_name_are_preserved_and_unsupported_envelopes_refuse() {
    let sim = load(&XML.replace("<topic>/r15/wrench</topic>", ""));
    assert_eq!(
        sim.world()
            .get::<ForceTorquePublication>(sensor(&sim))
            .unwrap()
            .topic,
        "/world/default/model/rig/joint/hinge/sensor/load/wrench"
    );
    let variants = [
        XML.replace("<topic>/r15/wrench</topic>", "<topic>bad topic</topic>"),
        XML.replace("<update_rate>100</update_rate>", "<update_rate>nan</update_rate>"),
        XML.replace("<update_rate>", "<frame_id>invented</frame_id><update_rate>"),
        XML.replace("<update_rate>", "<gz_frame_id>invented</gz_frame_id><update_rate>"),
        XML.replace("<update_rate>", "<visualize>true</visualize><update_rate>"),
        XML.replace("<update_rate>", "<enable_metrics>true</enable_metrics><update_rate>"),
        XML.replace("<force_torque>", "<force_torque><force><x><noise type='gaussian'><stddev>1</stddev></noise></x></force>"),
        XML.replace("<axis><xyz>0 0 1</xyz></axis>", "<axis><xyz>0 0 1</xyz><dynamics><damping>1</damping></dynamics></axis>"),
        XML.replace("<axis><xyz>0 0 1</xyz></axis>", "<axis><xyz>0 0 1</xyz><dynamics><spring_stiffness>1</spring_stiffness></dynamics></axis>"),
        XML.replace("<axis><xyz>0 0 1</xyz></axis>", "<axis><xyz>0 0 1</xyz><limit><lower>-1</lower><upper>1</upper></limit></axis>"),
        XML.replace("<parent>world</parent>", "<parent>body</parent>"),
        XML.replace("<model name='rig'>", "<model name='rig'><static>true</static>"),
        XML.replace("<model name='rig'>", "<model name='rig'><plugin name='gz::sim::systems::ApplyJointForce' filename='gz-sim-apply-joint-force-system'><joint_name>hinge</joint_name></plugin>"),
        XML.replace("</model>", "</model><model name='extra'><link name='extra'/></model>"),
        XML.replace("</joint>", "<sensor name='second' type='force_torque'><force_torque/></sensor></joint>"),
    ];
    for xml in variants {
        assert!(
            load_world_with_sdf_step(
                &xml,
                "refused-r15",
                "default",
                &NoResources,
                PhysicsEngine::Rapier
            )
            .is_err(),
            "accepted {xml}"
        );
    }
    for engine in [PhysicsEngine::Tpe, PhysicsEngine::MultiFidelity] {
        assert!(
            load_world_with_sdf_step(XML, "refused-r15-backend", "default", &NoResources, engine)
                .is_err()
        );
    }
}

#[test]
fn displaced_link_center_reports_moment_about_joint_not_body_or_sensor_origin() {
    let mut sim = load(&XML.replace(
        "<pose>1 0 -1 0 0 0</pose>",
        "<pose>1.4 -0.3 -0.8 0 0 0</pose>",
    ));
    sim.step_exact(10).unwrap();
    let sample = sim.world().get::<ForceTorqueSample>(sensor(&sim)).unwrap();
    near(sample.force, [0.0, 0.0, 20.0], 1e-5);
    near(sample.torque, [-6.0, -28.0, 0.0], 1e-5);
}

#[test]
fn offset_inertial_center_remains_outside_the_admitted_rapier_sensor_domain() {
    let xml = XML.replace(
        "<inertial><mass>",
        "<inertial><pose>0.4 -0.3 0.2 0 0 0</pose><mass>",
    );
    assert!(matches!(
        load_world_with_sdf_step(
            &xml,
            "offset-inertial-center",
            "default",
            &NoResources,
            PhysicsEngine::Rapier,
        ),
        Err(LoadError::Unsupported {
            entity,
            feature: "offset center of mass",
        }) if entity == "default::rig::body"
    ));
}

#[test]
fn removal_of_last_sensor_component_retires_native_recording_and_stale_ecs_sample() {
    component_removal(XML, [0.0, 0.0, 20.0], [0.0, -20.0, 0.0]);
}
#[test]
fn fixed_sensor_component_removal_and_reset_retire_and_restore_observer_identity() {
    component_removal(FIXED_XML, FIXED_FORCE, FIXED_TORQUE);
}
fn component_removal(xml: &str, expected_force: [f64; 3], expected_torque: [f64; 3]) {
    let mut sim = load(xml);
    sim.step_exact(1).unwrap();
    let entity = sensor(&sim);
    let id = sim.world().get::<EntityId>(entity).unwrap().get();
    let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(native)
            .unwrap()
            .is_some()
    );
    sim.world_mut()
        .entity_mut(entity)
        .remove::<ForceTorqueSensor>();
    retire_if_unused(&mut sim).unwrap();
    assert!(!sim.world().contains_resource::<Installed>());
    assert!(sim.world().get::<ForceTorqueAttachment>(entity).is_some());
    assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(native)
            .unwrap()
            .is_none()
    );
    sim.step_exact(1).unwrap();
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(native)
            .unwrap()
            .is_none()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    let restored = entity_by_id(sim.world(), id).unwrap();
    assert!(sim.world().contains_resource::<Installed>());
    assert!(sim.world().get::<ForceTorqueAttachment>(restored).is_some());
    assert!(sim.world().get::<ForceTorqueSensor>(restored).is_some());
    assert!(sim.world().get::<ForceTorqueSample>(restored).is_none());
    sim.step_exact(10).unwrap();
    let sample = sim.world().get::<ForceTorqueSample>(restored).unwrap();
    assert_eq!(sample.epoch, 1);
    near(sample.force, expected_force, 1e-5);
    near(sample.torque, expected_torque, 1e-5);
    let restored_native = sim
        .world()
        .get::<ForceTorqueSensor>(restored)
        .unwrap()
        .native;
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(restored_native)
            .unwrap()
            .is_some()
    );
    sim.world_mut()
        .entity_mut(restored)
        .remove::<ForceTorqueSensor>();
    retire_if_unused(&mut sim).unwrap();
    assert!(sim.world().get::<ForceTorqueAttachment>(restored).is_some());
    sim.step_exact(1).unwrap();
    assert!(sim.world().get::<ForceTorqueSample>(restored).is_none());
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(restored_native)
            .unwrap()
            .is_none()
    );
}

fn assert_retired_fault(sim: &Simulation, entity: Entity, native: JointId) {
    assert!(sim.world().resource::<StepFault>().error().is_some());
    assert!(sim.world().get::<ForceTorqueSample>(entity).is_none());
    assert!(
        sim.world()
            .resource::<PhysicsBackend>()
            .downcast_ref::<RapierBackend>()
            .unwrap()
            .joint_reaction_sample(native)
            .unwrap()
            .is_none()
    );
}
#[test]
fn corrupted_output_orientation_retires_previous_ecs_and_native_measurement() {
    for frame in ["child", "sensor"] {
        for rotation in [[0.0, 0.0, 0.0, 2.0], [f64::NAN, 0.0, 0.0, 1.0]] {
            let mut sim =
                load(&XML.replace("<frame>parent</frame>", &format!("<frame>{frame}</frame>")));
            sim.step_exact(1).unwrap();
            let entity = sensor(&sim);
            let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
            let target = if frame == "child" {
                named(&sim, "default::rig::body").0
            } else {
                entity
            };
            sim.world_mut()
                .get_mut::<WorldPose>(target)
                .unwrap()
                .rotation = rotation;
            sample(sim.world_mut());
            assert_retired_fault(&sim, entity, native);
        }
    }
}
#[test]
fn missing_or_wrong_completed_interval_cannot_republish_a_previous_measurement() {
    for missing in [true, false] {
        let mut sim = load(XML);
        sim.step_exact(1).unwrap();
        let entity = sensor(&sim);
        let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
        if missing {
            sim.world_mut()
                .resource_mut::<PhysicsBackend>()
                .downcast_mut::<RapierBackend>()
                .unwrap()
                .clear_joint_reaction_demand();
        } else {
            sim.world_mut().resource_mut::<UpdateInfo>().dt = Duration::from_millis(2);
        }
        sample(sim.world_mut());
        assert_retired_fault(&sim, entity, native);
    }
}
#[test]
fn cadence_overflow_retires_previous_measurement_instead_of_partial_publication() {
    let mut sim = load(XML);
    sim.step_exact(1).unwrap();
    let entity = sensor(&sim);
    let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
    sim.world_mut().resource_mut::<UpdateInfo>().sim_time = Duration::MAX;
    sample(sim.world_mut());
    assert_retired_fault(&sim, entity, native);
}
#[test]
fn lost_joint_or_child_ownership_retires_previous_measurement_before_physics() {
    for joint in [true, false] {
        let mut sim = load(XML);
        sim.step_exact(1).unwrap();
        let entity = sensor(&sim);
        let native = sim.world().get::<ForceTorqueSensor>(entity).unwrap().native;
        if joint {
            let target = named(&sim, "default::rig::hinge").0;
            sim.world_mut().entity_mut(target).remove::<JointHandle>();
        } else {
            let target = named(&sim, "default::rig::body").0;
            sim.world_mut().entity_mut(target).remove::<BodyHandle>();
        }
        prepare(sim.world_mut());
        assert_retired_fault(&sim, entity, native);
    }
}

#[test]
fn fixed_joint_measures_all_six_components_in_every_orientation_and_direction() {
    // F = -m*g; T = r_COM x F, all about the authored WORLD joint origin.
    // Tilted gravity makes the third constrained rotation observable too.
    let child_rotation = DQuat::from_euler(glam::EulerRot::ZYX, 0.4, -0.2, 0.3);
    let sensor_rotation = DQuat::from_euler(glam::EulerRot::ZYX, -0.5, 0.25, 0.15);
    for (direction, sign) in [("parent_to_child", 1.0), ("child_to_parent", -1.0)] {
        for (frame, rotation, frame_id) in [
            ("parent", DQuat::IDENTITY, "default"),
            ("child", child_rotation, "rig::body"),
            ("sensor", sensor_rotation, "rig::mount::load"),
        ] {
            let xml = FIXED_XML
                .replace("1 0.5 -0.75 0 0 0", "1 0.5 -0.75 0.3 -0.2 0.4")
                .replace("parent_to_child", direction)
                .replace("<frame>parent</frame>", &format!("<frame>{frame}</frame>"))
                .replace(
                    "<update_rate>",
                    "<pose>7 8 9 0.15 0.25 -0.5</pose><update_rate>",
                );
            let mut sim = load(&xml);
            for _ in 0..3 {
                sim.step_exact(10).unwrap();
                let entity = sensor(&sim);
                let sample = sim.world().get::<ForceTorqueSample>(entity).unwrap();
                near(
                    sample.force,
                    (rotation.conjugate() * DVec3::from_array(FIXED_FORCE) * sign).to_array(),
                    1e-5,
                );
                near(
                    sample.torque,
                    (rotation.conjugate() * DVec3::from_array(FIXED_TORQUE) * sign).to_array(),
                    1e-5,
                );
                assert_eq!(
                    sim.world()
                        .get::<ForceTorquePublication>(entity)
                        .unwrap()
                        .frame_id,
                    frame_id
                );
            }
        }
    }
}

#[test]
fn fixed_sensor_admission_is_narrow_and_other_joint_paths_keep_their_boundary() {
    let unsupported = [
        strip_sensor(FIXED_XML),
        FIXED_XML.replace("<sensor ", "<axis><xyz>1 0 0</xyz></axis><sensor "),
        FIXED_XML.replace("<sensor ", "<axis2><xyz>0 1 0</xyz></axis2><sensor "),
        FIXED_XML.replace(
            "<sensor ",
            "<physics><ode><provide_feedback>true</provide_feedback></ode></physics><sensor ",
        ),
        FIXED_XML.replace("type='fixed'", "type='ball'"),
        FIXED_XML.replace("<parent>world</parent>", "<parent>body</parent>"),
        FIXED_XML.replace(
            "<force_torque>",
            "<force_torque><torque><z><noise type='gaussian'><stddev>1</stddev></noise></z></torque>",
        ),
        FIXED_XML.replace(
            "</model>",
            "</model><model name='ground'><static>true</static><link name='ground'/></model>",
        ),
        FIXED_XML.replace(
            "</joint>",
            "<sensor name='second' type='force_torque'><force_torque/></sensor></joint>",
        ),
    ];
    for xml in unsupported {
        assert!(
            load_world_with_sdf_step(
                &xml,
                "refused-r16",
                "default",
                &NoResources,
                PhysicsEngine::Rapier
            )
            .is_err(),
            "accepted {xml}"
        );
    }
    for engine in [PhysicsEngine::Tpe, PhysicsEngine::MultiFidelity] {
        assert!(
            load_world_with_sdf_step(
                FIXED_XML,
                "refused-r16-backend",
                "default",
                &NoResources,
                engine
            )
            .is_err()
        );
    }
    // The pre-existing unsensored reduced fixed-joint path remains admitted.
    assert!(
        load_world_with_sdf_step(
            &strip_sensor(FIXED_XML),
            "retained-fixed",
            "default",
            &NoResources,
            PhysicsEngine::MultiFidelity,
        )
        .is_ok()
    );
    let sim = load(&FIXED_XML.replace("<topic>/r16/wrench</topic>", ""));
    assert_eq!(
        sim.world()
            .get::<ForceTorquePublication>(sensor(&sim))
            .unwrap()
            .topic,
        "/world/default/model/rig/joint/mount/sensor/load/wrench"
    );
}

#[test]
fn fixed_sensor_preserves_explicit_application_claims_without_admitting_builtin_plugins() {
    let mut claims = PluginClaims::default();
    claims.claim("app::Observe", "app-observe").unwrap();
    let load_claimed = |xml: &str, claims: Option<&PluginClaims>| {
        load_world_with_runtime(
            xml,
            "r16-claimed-metadata",
            "default",
            &NoResources,
            WorldLoadOptions {
                engine: PhysicsEngine::Rapier,
                ..Default::default()
            },
            WorldRuntimeOptions {
                plugin_claims: claims,
                ..Default::default()
            },
        )
    };
    let plugin =
        "<plugin name='app::Observe' filename='app-observe'><label>load-cell</label></plugin>";
    for (closing, scope, owner) in [
        ("</world>", PluginScope::World, "default"),
        (
            "</sensor>",
            PluginScope::JointSensor,
            "default::rig::mount::load",
        ),
    ] {
        let xml = FIXED_XML.replace(closing, &format!("{plugin}{closing}"));
        assert!(matches!(
            load_claimed(&xml, None),
            Err(LoadError::Unsupported { .. })
        ));
        let mut sim = load_claimed(&xml, Some(&claims)).unwrap();
        let records = &sim.world().resource::<ClaimedPlugins>().0;
        assert_eq!(records.len(), 1);
        assert_eq!(
            (records[0].scope, records[0].owner.as_str()),
            (scope, owner)
        );
        assert_eq!(records[0].plugin.name, "app::Observe");
        assert_eq!(records[0].plugin.filename, "app-observe");
        assert!(records[0].plugin.xml.contains("<label>load-cell</label>"));
        // Claims retain application metadata; they do not install a force producer.
        sim.step_exact(10).unwrap();
        let sample = sim.world().get::<ForceTorqueSample>(sensor(&sim)).unwrap();
        near(sample.force, FIXED_FORCE, 1e-5);
        near(sample.torque, FIXED_TORQUE, 1e-5);
    }
    for (name, filename) in [
        ("gz::sim::systems::Imu", "gz-sim-imu-system"),
        (
            "gz::sim::systems::UserCommands",
            "gz-sim-user-commands-system",
        ),
    ] {
        assert!(claims.claim(name, filename).is_err());
        let xml = FIXED_XML.replace(
            "</world>",
            &format!("<plugin name='{name}' filename='{filename}'/></world>"),
        );
        assert!(matches!(
            load_claimed(&xml, Some(&claims)),
            Err(LoadError::Unsupported { .. })
        ));
    }
}
