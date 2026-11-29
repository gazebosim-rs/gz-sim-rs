// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    CameraSensor, EntityKind, Name, PhysicsEngine, SceneResetError,
    initial_camera_output_identities, load_world_with_sdf_step, remove_model, reset_loaded_world,
    supports_camera_sensor, supports_triggered_rgb_camera_sensor,
};
use sdformat::{Camera, Sensor, SensorConfig};
use std::{sync::Arc, time::Duration};

fn metadata(kind: &str, triggered: bool) -> Sensor {
    let mut camera = Camera {
        image_width: 64,
        image_height: 64,
        triggered,
        ..Default::default()
    };
    camera.lens.has_intrinsics = false;
    camera.lens.has_projection = false;
    Sensor {
        kind: kind.into(),
        config: SensorConfig::Camera(Box::new(camera)),
        ..Default::default()
    }
}

fn config(sensor: &mut Sensor) -> &mut Camera {
    let SensorConfig::Camera(camera) = &mut sensor.config else {
        panic!("camera fixture")
    };
    camera
}

fn source() -> String {
    include_str!("fixtures/camera-binding.sdf").replace(
        "</camera>",
        "<triggered>true</triggered><trigger_topic>/original/trigger</trigger_topic></camera>",
    )
}

fn load(xml: &str, engine: PhysicsEngine) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "triggered-original.sdf",
        "default",
        &sdformat::NoResources,
        engine,
    )
    .unwrap()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get()
}

#[test]
fn explicit_triggered_rgb_admission_preserves_legacy_and_shared_metadata_limits() {
    for kind in ["camera", "depth_camera"] {
        for triggered in [false, true] {
            let sensor = metadata(kind, triggered);
            assert_eq!(supports_camera_sensor(&sensor), !triggered);
            assert_eq!(
                supports_triggered_rgb_camera_sensor(&sensor),
                kind == "camera" && triggered
            );
        }
    }
    let original = metadata("camera", true);
    // Each mutation is independently outside the already retained calibrated
    // camera domain; the selected path changes only trigger/RGB admission.
    let invalid: [fn(&mut Sensor); 15] = [
        |s| s.visualize = true,
        |s| s.enable_metrics = true,
        |s| s.kind = "imu".into(),
        |s| config(s).image_width = 65,
        |s| config(s).image_height = 63,
        |s| config(s).anti_aliasing = 1,
        |s| config(s).save_frames = true,
        |s| config(s).horizontal_fov = f64::NAN,
        |s| config(s).near_clip = 0.0,
        |s| config(s).far_clip = f64::INFINITY,
        |s| config(s).visibility_mask = 0x8000_0000,
        |s| config(s).has_depth_near_clip = true,
        |s| config(s).has_segmentation_type = true,
        |s| {
            let c = config(s);
            c.lens.has_intrinsics = true;
            c.lens.intrinsics.fx = 0.0;
        },
        |s| {
            let c = config(s);
            c.lens.has_projection = true;
            c.lens.projection.tx = f64::NAN;
        },
    ];
    for change in invalid {
        let mut sensor = original.clone();
        change(&mut sensor);
        assert!(!supports_triggered_rgb_camera_sensor(&sensor));
    }
    let depth = source().replace("type=\"camera\"", "type=\"depth_camera\"");
    // M117 admits this same metadata without widening legacy/RGB execution.
    let loaded_depth = load_world_with_sdf_step(
        &depth,
        "triggered-depth.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let depth_entity = loaded_depth
        .world()
        .iter_entities()
        .find(|entity| entity.contains::<CameraSensor>())
        .unwrap();
    let metadata = &depth_entity.get::<CameraSensor>().unwrap().0;
    assert!(!supports_camera_sensor(metadata));
    assert!(!supports_triggered_rgb_camera_sensor(metadata));
    // Trigger topic wire validation belongs to the application; the metadata
    // predicate must not normalize or rewrite the authored value.
    for topic in ["", "/cam/", "explicit trigger"] {
        let mut sensor = original.clone();
        config(&mut sensor).trigger_topic = topic.into();
        assert!(supports_triggered_rgb_camera_sensor(&sensor));
        assert_eq!(sensor.camera().unwrap().trigger_topic, topic);
    }
}

#[test]
fn original_camera_iterator_distinguishes_bare_from_loaded_empty_without_side_effects() {
    let bare = Simulation::new(Duration::from_millis(1)).unwrap();
    assert!(matches!(
        initial_camera_output_identities(&bare),
        Err(SceneResetError::MissingInitialState)
    ));
    let sim = load(
        "<sdf version='1.12'><world name='default'/></sdf>",
        PhysicsEngine::Tpe,
    );
    let before = (
        sim.elapsed(),
        sim.epoch(),
        sim.scheduled_system_counts(),
        sim.world().entities().len(),
    );
    assert_eq!(initial_camera_output_identities(&sim).unwrap().count(), 0);
    assert_eq!(
        before,
        (
            sim.elapsed(),
            sim.epoch(),
            sim.scheduled_system_counts(),
            sim.world().entities().len()
        )
    );
}

#[test]
fn immutable_original_camera_survives_live_drift_removal_and_loaded_reset() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        let mut sim = load(&source(), engine);
        sim.initialize_schedules().unwrap();
        let camera_id = id(&sim, "default::robot::body::camera");
        let model_id = id(&sim, "default::robot");
        let original = initial_camera_output_identities(&sim)
            .unwrap()
            .next()
            .unwrap();
        assert_eq!(original.id, camera_id);
        assert_eq!(original.kind, EntityKind::Sensor);
        assert_eq!(original.scoped_name, "default::robot::body::camera");
        assert_eq!(
            original.default_image_topic,
            "/world/default/model/robot/link/body/sensor/camera/image"
        );
        assert_eq!(original.sensor.0.topic, "/explicit-camera");
        let saved = Arc::clone(&original.sensor.0);
        let entity = entity_by_id(sim.world(), camera_id).unwrap();
        assert!(Arc::ptr_eq(
            &sim.world().get::<CameraSensor>(entity).unwrap().0,
            &saved
        ));
        let before = (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts());
        let mut changed = (*saved).clone();
        changed.topic = "/live-surrogate".into();
        config(&mut changed).trigger_topic = "/live-trigger".into();
        sim.world_mut()
            .entity_mut(entity)
            .insert((CameraSensor(Arc::new(changed)), Name("surrogate".into())));
        let original = initial_camera_output_identities(&sim)
            .unwrap()
            .next()
            .unwrap();
        assert!(Arc::ptr_eq(&original.sensor.0, &saved));
        assert_eq!(original.scoped_name, "default::robot::body::camera");
        assert_eq!(
            original.sensor.0.camera().unwrap().trigger_topic,
            "/original/trigger"
        );
        assert_eq!(
            before,
            (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts())
        );
        remove_model(&mut sim, model_id).unwrap();
        assert!(entity_by_id(sim.world(), camera_id).is_none());
        let removed = initial_camera_output_identities(&sim)
            .unwrap()
            .next()
            .unwrap();
        assert!(Arc::ptr_eq(&removed.sensor.0, &saved));
        assert_eq!(
            removed.default_image_topic,
            "/world/default/model/robot/link/body/sensor/camera/image"
        );
        reset_loaded_world(&mut sim, |sim| {
            let restored = entity_by_id(sim.world(), camera_id).unwrap();
            assert!(Arc::ptr_eq(
                &sim.world().get::<CameraSensor>(restored).unwrap().0,
                &saved
            ));
            assert_eq!(
                sim.world().get::<Name>(restored).unwrap().0,
                "default::robot::body::camera"
            );
        })
        .unwrap();
        assert_eq!(sim.epoch(), before.1 + 1);
        assert_eq!(initial_camera_output_identities(&sim).unwrap().count(), 1);
    }
}

#[test]
fn original_camera_paths_use_saved_typed_nested_ancestry_and_all_camera_kinds() {
    let camera = "<sensor name='eye' type='camera'><camera><image><width>64</width><height>64</height></image><clip><near>0.1</near><far>100</far></clip><triggered>true</triggered></camera></sensor>";
    let depth = camera
        .replace(
            "name='eye' type='camera'",
            "name='depth' type='depth_camera'",
        )
        .replace(
            "<triggered>true</triggered>",
            "<triggered>false</triggered>",
        );
    let xml = format!(
        "<sdf version='1.12'><world name='default'><model name='outer'><static>true</static><link name='root'><collision name='base'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision></link><model name='inner'><static>true</static><link name='body'><collision name='base'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision>{camera}{depth}</link></model></model></world></sdf>"
    );
    let sim = load(&xml, PhysicsEngine::Rapier);
    let mut originals: Vec<_> = initial_camera_output_identities(&sim).unwrap().collect();
    originals.sort_by_key(|row| row.id);
    assert_eq!(originals.len(), 2);
    for row in originals {
        let local = &row.sensor.0.name;
        assert_eq!(row.kind, EntityKind::Sensor);
        assert_eq!(
            row.scoped_name,
            format!("default::outer::inner::body::{local}")
        );
        assert_eq!(
            row.default_image_topic,
            format!("/world/default/model/outer/model/inner/link/body/sensor/{local}/image")
        );
        let entity = entity_by_id(sim.world(), row.id).unwrap();
        assert!(Arc::ptr_eq(
            &row.sensor.0,
            &sim.world().get::<CameraSensor>(entity).unwrap().0
        ));
    }
}
