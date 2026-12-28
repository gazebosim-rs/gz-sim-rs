// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn magnetometer_system_metadata_is_closed_unique_and_inert_without_a_sensor() {
    let plugin =
        "<plugin name='gz::sim::systems::Magnetometer' filename='gz-sim-magnetometer-system'/>";
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
    let parsed = sdformat::load_str(&xml, "magnetic-intent.sdf", &sdformat::NoResources).unwrap();
    assert!(!validate(&parsed.worlds[0]).unwrap());
    let mut sim = load_world_with_sdf_step(
        &xml,
        "magnetic-intent.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let baseline = load_world_with_sdf_step(
        plain,
        "plain.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    assert!(
        !sim.world()
            .contains_resource::<crate::magnetometer::Installed>()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    for plugins in [
        format!("{plugin}{plugin}"),
        plugin.replace("/>", "><use_units_gauss>false</use_units_gauss></plugin>"),
        plugin.replace("plugin ", "plugin extra='x' "),
        plugin.replace("plugin ", "plugin xmlns:e='urn:e' e:flag='x' "),
        plugin.replace(
            "gz-sim-magnetometer-system",
            "libgz-sim-magnetometer-system.so",
        ),
        plugin.replace("gz::sim::systems::Magnetometer", "Magnetometer"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let parsed =
            sdformat::load_str(&xml, "bad-magnetic-intent.sdf", &sdformat::NoResources).unwrap();
        assert!(validate(&parsed.worlds[0]).is_err(), "{plugins}");
    }
}

#[test]
fn altimeter_metadata_is_exact_empty_unique_and_installs_no_absent_sensor_work() {
    let plugin = "<plugin name='gz::sim::systems::Altimeter' filename='gz-sim-altimeter-system'/>";
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
    let sdf = sdformat::load_str(&xml, "altimeter-system.sdf", &sdformat::NoResources).unwrap();
    assert!(!validate(&sdf.worlds[0]).unwrap());
    let mut sim = load_world(
        &xml,
        "altimeter-system.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    let baseline = load_world(
        plain,
        "plain.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    assert!(
        !sim.world()
            .contains_resource::<crate::altimeter::Installed>()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    for plugins in [
        format!("{plugin}{plugin}"),
        plugin.replace("/>", "><topic>other</topic></plugin>"),
        plugin.replace("plugin ", "plugin extra='x' "),
        plugin.replace("gz-sim-altimeter-system", "libgz-sim-altimeter-system.so"),
        plugin.replace("gz::sim::systems::Altimeter", "Altimeter"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let sdf = sdformat::load_str(&xml, "invalid-altimeter-system.sdf", &sdformat::NoResources)
            .unwrap();
        assert!(validate(&sdf.worlds[0]).is_err(), "{plugins}");
    }
    let model = format!(
        "<sdf version='1.12'><world name='w'><model name='m'>{plugin}<link name='l'/></model></world></sdf>"
    );
    assert!(
        load_world(
            &model,
            "model-altimeter.sdf",
            "w",
            std::time::Duration::from_millis(1),
            &sdformat::NoResources
        )
        .is_err()
    );
}

#[test]
fn air_pressure_metadata_is_exact_empty_unique_and_installs_no_absent_sensor_work() {
    let plugin =
        "<plugin name='gz::sim::systems::AirPressure' filename='gz-sim-air-pressure-system'/>";
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
    let sdf = sdformat::load_str(&xml, "air_pressure-system.sdf", &sdformat::NoResources).unwrap();
    assert!(!validate(&sdf.worlds[0]).unwrap());
    let mut sim = load_world(
        &xml,
        "air_pressure-system.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    let baseline = load_world(
        plain,
        "plain.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    assert!(
        !sim.world()
            .contains_resource::<crate::air_pressure::Installed>()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    for plugins in [
        format!("{plugin}{plugin}"),
        plugin.replace("/>", "><topic>other</topic></plugin>"),
        plugin.replace("plugin ", "plugin extra='x' "),
        plugin.replace(
            "gz-sim-air-pressure-system",
            "libgz-sim-air-pressure-system.so",
        ),
        plugin.replace("gz::sim::systems::AirPressure", "AirPressure"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let sdf = sdformat::load_str(
            &xml,
            "invalid-air_pressure-system.sdf",
            &sdformat::NoResources,
        )
        .unwrap();
        assert!(validate(&sdf.worlds[0]).is_err(), "{plugins}");
    }
    let model = format!(
        "<sdf version='1.12'><world name='w'><model name='m'>{plugin}<link name='l'/></model></world></sdf>"
    );
    assert!(
        load_world(
            &model,
            "model-air_pressure.sdf",
            "w",
            std::time::Duration::from_millis(1),
            &sdformat::NoResources
        )
        .is_err()
    );
}

#[test]
fn raw_record_must_match_the_owned_metadata() {
    let record = "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>";
    let xml = format!("<sdf version='1.12'><world name='w'>{record}</world></sdf>");
    let mut sdf = sdformat::load_str(&xml, "raw-world.sdf", &sdformat::NoResources).unwrap();
    for raw in [
        "<".into(),
        record.replace("plugin ", "other "),
        record.replace("name='gz::sim::systems::Physics'", "name='other'"),
        record.replace("filename='gz-sim-physics-system'", "filename='other'"),
        record.replace("name='gz::sim::systems::Physics'", ""),
        record.replace("filename='gz-sim-physics-system'", ""),
        record.replace("<plugin ", "<plugin xmlns:e='urn:e' e:flag='x' "),
        record.replace("/>", "><?instruction value?></plugin>"),
    ] {
        sdf.worlds[0].plugins[0].xml = raw.clone();
        assert!(validate(&sdf.worlds[0]).is_err(), "{raw}");
    }
    sdf.worlds[0].plugins[0].xml = record.replace(
        "name='gz::sim::systems::Physics'",
        "name=' gz::sim::systems::Physics '",
    );
    validate(&sdf.worlds[0]).unwrap();
}

#[test]
fn imu_and_user_commands_metadata_is_exact_empty_unique_and_installs_nothing() {
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let baseline = load_world_with_sdf_step(
        plain,
        "plain.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    for (name, library) in [
        ("Imu", "gz-sim-imu-system"),
        ("UserCommands", "gz-sim-user-commands-system"),
    ] {
        let plugin = format!("<plugin name='gz::sim::systems::{name}' filename='{library}'/>");
        let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
        let parsed = sdformat::load_str(&xml, "intent.sdf", &sdformat::NoResources).unwrap();
        assert!(!validate(&parsed.worlds[0]).unwrap(), "{name}");
        let mut sim = load_world_with_sdf_step(
            &xml,
            "intent.sdf",
            "w",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        assert_eq!(
            sim.scheduled_system_counts(),
            baseline.scheduled_system_counts(),
            "{name}"
        );
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        assert_eq!(
            sim.scheduled_system_counts(),
            baseline.scheduled_system_counts(),
            "{name}"
        );
        let duplicate = format!("{plugin}{plugin}");
        let configured = plugin.replace("/>", "><x/></plugin>");
        for (plugins, feature) in [
            (&duplicate, format!("duplicate {name} configuration")),
            (&configured, format!("{name} system configuration")),
        ] {
            let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
            let parsed = sdformat::load_str(&xml, "bad.sdf", &sdformat::NoResources).unwrap();
            assert!(
                matches!(validate(&parsed.worlds[0]), Err(LoadError::Unsupported { feature: actual, .. }) if actual == feature),
                "{plugins}"
            );
        }
        for plugins in [
            plugin.replace("plugin ", "plugin extra='x' "),
            plugin.replace(library, &format!("lib{library}.so")),
            plugin.replace(&format!("gz::sim::systems::{name}"), name),
        ] {
            let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
            let parsed = sdformat::load_str(&xml, "bad.sdf", &sdformat::NoResources).unwrap();
            assert!(validate(&parsed.worlds[0]).is_err(), "{plugins}");
        }
    }
}

#[test]
fn sensors_intent_is_world_only_bare_unique_and_can_share_physics() {
    let sensors = "<plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>";
    let physics = "<plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>";
    let ogre2 = sensors.replace("/>", "><render_engine> ogre2 </render_engine></plugin>");
    for (plugins, expected) in [
        ("".to_owned(), false),
        (physics.to_owned(), false),
        (sensors.to_owned(), true),
        (format!("{physics}{sensors}"), true),
        (format!("{sensors}{physics}"), true),
        (ogre2.clone(), true),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let sdf = sdformat::load_str(&xml, "systems.sdf", &sdformat::NoResources).unwrap();
        assert_eq!(validate(&sdf.worlds[0]).unwrap(), expected);
    }
    for plugins in [
        format!("{sensors}{sensors}"),
        format!("{physics}{physics}{sensors}"),
        sensors.replace("/>", "><render_engine>ogre</render_engine></plugin>"),
        sensors.replace("/>", "><render_engine>optix</render_engine></plugin>"),
        sensors.replace("/>", "><render_engine/></plugin>"),
        sensors.replace(
            "/>",
            "><render_engine><![CDATA[ogre2]]></render_engine></plugin>",
        ),
        ogre2.replace("<render_engine>", "<render_engine flag='x'>"),
        ogre2.replace("</plugin>", "<render_engine>ogre2</render_engine></plugin>"),
        ogre2.replace(
            "</plugin>",
            "<background_color>0 0 0</background_color></plugin>",
        ),
        sensors.replace("/>", "><unknown/></plugin>"),
        sensors.replace("plugin ", "plugin flag='x' "),
        sensors.replace("plugin ", "plugin xmlns:e='urn:e' e:flag='x' "),
        sensors.replace("gz-sim-sensors-system", "other"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let sdf = sdformat::load_str(&xml, "systems.sdf", &sdformat::NoResources).unwrap();
        assert!(validate(&sdf.worlds[0]).is_err(), "{plugins}");
    }
    let xml = format!("<sdf version='1.12'><world name='w'>{sensors}</world></sdf>");
    let mut sdf = sdformat::load_str(&xml, "raw-sensors.sdf", &sdformat::NoResources).unwrap();
    // The loader rejects PI XML itself. Mutating the owned raw record exercises
    // the additional plugin-validation boundary, as in the existing raw test.
    sdf.worlds[0].plugins[0].xml = sensors.replace("/>", "><?instruction value?></plugin>");
    assert!(matches!(
        validate(&sdf.worlds[0]),
        Err(LoadError::Unsupported {
            feature: "Sensors system configuration",
            ..
        })
    ));
}

#[test]
fn the_sensors_system_of_a_model_serves_the_world() {
    let sensors = "<plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>";
    let ogre2 = sensors.replace("/>", "><render_engine>ogre2</render_engine></plugin>");
    let load = |world: &str, outer: &str, nested: &str| {
        let link = "<link name='l'><collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision></link>";
        let xml = format!(
            "<sdf version='1.12'><world name='w'>{world}<model name='m'><static>true</static>{outer}{link}<model name='n'><static>true</static>{nested}{link}</model></model></world></sdf>"
        );
        let step = std::time::Duration::from_millis(1);
        load_world(&xml, "robot.sdf", "w", step, &sdformat::NoResources)
    };
    let serves = |world: &str, outer: &str, nested: &str| {
        let sim = load(world, outer, nested).unwrap();
        let of = |kind| {
            let entities = sim.world().iter_entities();
            entities
                .filter(|e| e.get::<EntityKind>() == Some(&kind))
                .filter(|e| e.contains::<RenderingSensorsConfiguration>())
                .count()
        };
        assert_eq!(of(EntityKind::Model), 0);
        of(EntityKind::World) == 1
    };
    assert!(!serves("", "", ""));
    assert!(serves("", sensors, ""));
    assert!(serves("", "", &ogre2));
    // Each robot of a fleet brings its own.
    assert!(serves(sensors, &ogre2, sensors));
    assert!(serves("", &format!("{sensors}{sensors}"), &ogre2));
    let other = ogre2.replace("ogre2", "ogre");
    for (outer, nested) in [(other.as_str(), ""), ("", other.as_str())] {
        for world in ["", sensors] {
            assert!(matches!(
                load(world, outer, nested),
                Err(LoadError::Unsupported {
                    feature: "model plugins",
                    ..
                })
            ));
        }
    }
}

#[test]
fn sensors_configuration_metadata_survives_loaded_reset_without_installing_work() {
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let declared = plain.replace("name='w'/>", "name='w'><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/></world>");
    let mut sim = load_world(
        &declared,
        "intent.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    let baseline = load_world(
        plain,
        "plain.sdf",
        "w",
        std::time::Duration::from_millis(1),
        &sdformat::NoResources,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    let world = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<EntityKind>() == Some(&EntityKind::World))
        .unwrap()
        .id();
    assert!(
        sim.world()
            .get::<RenderingSensorsConfiguration>(world)
            .is_some()
    );
    assert!(
        !sim.world()
            .iter_entities()
            .any(|e| e.contains::<CameraSensor>())
    );
    sim.world_mut()
        .entity_mut(world)
        .remove::<RenderingSensorsConfiguration>();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert!(
        sim.world()
            .iter_entities()
            .any(|e| e.get::<EntityKind>() == Some(&EntityKind::World)
                && e.contains::<RenderingSensorsConfiguration>())
    );
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
}

#[test]
fn air_speed_system_metadata_is_closed_unique_and_inert_without_a_sensor() {
    let plugin = "<plugin name='gz::sim::systems::AirSpeed' filename='gz-sim-air-speed-system'/>";
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
    let parsed = sdformat::load_str(&xml, "air-speed-intent.sdf", &sdformat::NoResources).unwrap();
    assert!(!validate(&parsed.worlds[0]).unwrap());
    let mut sim = load_world_with_sdf_step(
        &xml,
        "air-speed-intent.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let baseline = load_world_with_sdf_step(
        plain,
        "plain.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    assert!(
        !sim.world()
            .contains_resource::<crate::air_speed::Installed>()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    for plugins in [
        format!("{plugin}{plugin}"),
        plugin.replace(
            "/>",
            "><unexpected_option>false</unexpected_option></plugin>",
        ),
        plugin.replace("plugin ", "plugin extra='x' "),
        plugin.replace("plugin ", "plugin xmlns:e='urn:e' e:flag='x' "),
        plugin.replace("gz-sim-air-speed-system", "libgz-sim-air-speed-system.so"),
        plugin.replace("gz::sim::systems::AirSpeed", "AirSpeed"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let parsed =
            sdformat::load_str(&xml, "bad-air-speed-intent.sdf", &sdformat::NoResources).unwrap();
        assert!(validate(&parsed.worlds[0]).is_err(), "{plugins}");
    }
}

#[test]
fn logical_camera_system_metadata_is_closed_unique_and_inert_without_a_sensor() {
    let plugin =
        "<plugin name='gz::sim::systems::LogicalCamera' filename='gz-sim-logical-camera-system'/>";
    let plain = "<sdf version='1.12'><world name='w'/></sdf>";
    let xml = format!("<sdf version='1.12'><world name='w'>{plugin}</world></sdf>");
    let parsed =
        sdformat::load_str(&xml, "logical-camera-intent.sdf", &sdformat::NoResources).unwrap();
    assert!(!validate(&parsed.worlds[0]).unwrap());
    let mut sim = load_world_with_sdf_step(
        &xml,
        "logical-camera-intent.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let baseline = load_world_with_sdf_step(
        plain,
        "plain.sdf",
        "w",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    assert!(
        !sim.world()
            .contains_resource::<crate::logical_camera::Installed>()
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        sim.scheduled_system_counts(),
        baseline.scheduled_system_counts()
    );
    for plugins in [
        format!("{plugin}{plugin}"),
        plugin.replace(
            "/>",
            "><unexpected_option>false</unexpected_option></plugin>",
        ),
        plugin.replace("plugin ", "plugin extra='x' "),
        plugin.replace("plugin ", "plugin xmlns:e='urn:e' e:flag='x' "),
        plugin.replace(
            "gz-sim-logical-camera-system",
            "libgz-sim-logical-camera-system.so",
        ),
        plugin.replace("gz::sim::systems::LogicalCamera", "LogicalCamera"),
    ] {
        let xml = format!("<sdf version='1.12'><world name='w'>{plugins}</world></sdf>");
        let parsed = sdformat::load_str(
            &xml,
            "bad-logical-camera-intent.sdf",
            &sdformat::NoResources,
        )
        .unwrap();
        assert!(validate(&parsed.worlds[0]).is_err(), "{plugins}");
    }
}

#[test]
fn scalar_camera_presets_do_not_expand_any_loaded_pair() {
    let xml = include_str!("../fixtures/camera-binding.sdf");
    let large = xml
        .replace("<width>64</width>", "<width>320</width>")
        .replace("<height>64</height>", "<height>240</height>");
    let sim = load_world_with_sdf_step(
        &large,
        "scalar320",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let camera = sim
        .world()
        .iter_entities()
        .find_map(|node| node.get::<CameraSensor>())
        .unwrap();
    assert_eq!(
        (
            camera.0.camera().unwrap().image_width,
            camera.0.camera().unwrap().image_height
        ),
        (320, 240)
    );
    for dimensions in [(319, 240), (320, 239), (640, 480)] {
        let bad = large
            .replace(
                "<width>320</width>",
                &format!("<width>{}</width>", dimensions.0),
            )
            .replace(
                "<height>240</height>",
                &format!("<height>{}</height>", dimensions.1),
            );
        assert!(
            load_world_with_sdf_step(
                &bad,
                "bad-scalar",
                "default",
                &sdformat::NoResources,
                PhysicsEngine::Tpe
            )
            .is_err()
        );
    }
    for fixture in [
        include_str!("../../../../examples/m63_two_rgb_cameras.sdf"),
        include_str!("../../../../examples/m69_two_depth_cameras.sdf"),
        include_str!("../../../../examples/m71_mixed_cameras.sdf"),
    ] {
        assert!(
            load_world_with_sdf_step(
                fixture,
                "small-pair",
                "default",
                &sdformat::NoResources,
                PhysicsEngine::Rapier
            )
            .is_ok()
        );
        let large = fixture
            .replacen("<width>64</width>", "<width>320</width>", 1)
            .replacen("<height>64</height>", "<height>240</height>", 1);
        assert!(matches!(
            load_world_with_sdf_step(
                &large,
                "large-pair",
                "default",
                &sdformat::NoResources,
                PhysicsEngine::Rapier
            ),
            Err(LoadError::Unsupported {
                feature: "paired cameras require 64 by 64 targets",
                ..
            })
        ));
    }
}
