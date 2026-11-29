// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    CameraSensor, Name, PhysicsEngine, initial_camera_output_identities, load_world_with_sdf_step,
    remove_model, reset_loaded_world, supports_camera_sensor,
    supports_triggered_depth_camera_sensor, supports_triggered_rgb_camera_sensor,
};
use sdformat::{Camera, Sensor, SensorConfig};
use std::sync::Arc;

fn metadata(kind: &str, triggered: bool) -> Sensor {
    Sensor {
        kind: kind.into(),
        config: SensorConfig::Camera(Box::new(Camera {
            image_width: 64,
            image_height: 64,
            triggered,
            ..Default::default()
        })),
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
    include_str!("fixtures/camera-binding.sdf")
        .replace("type=\"camera\"", "type=\"depth_camera\"")
        .replace(
            "</camera>",
            "<triggered>true</triggered><trigger_topic>/depth/trigger</trigger_topic></camera>",
        )
}

fn load(xml: &str, engine: PhysicsEngine) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m117-depth.sdf",
        "default",
        &sdformat::NoResources,
        engine,
    )
    .unwrap()
}

#[test]
fn selected_triggered_depth_preserves_legacy_rgb_and_calibrated_domain_limits() {
    for kind in ["camera", "depth_camera", "imu"] {
        for triggered in [false, true] {
            let sensor = metadata(kind, triggered);
            assert_eq!(
                supports_triggered_depth_camera_sensor(&sensor),
                kind == "depth_camera" && triggered
            );
            assert_eq!(
                supports_triggered_rgb_camera_sensor(&sensor),
                kind == "camera" && triggered
            );
            assert_eq!(supports_camera_sensor(&sensor), kind != "imu" && !triggered);
        }
    }
    let original = metadata("depth_camera", true);
    let invalid: [fn(&mut Sensor); 17] = [
        |s| s.visualize = true,
        |s| s.enable_metrics = true,
        |s| config(s).image_width = 63,
        |s| config(s).image_height = 65,
        |s| config(s).anti_aliasing = 1,
        |s| config(s).save_frames = true,
        |s| config(s).horizontal_fov = f64::NAN,
        |s| config(s).near_clip = 0.0,
        |s| config(s).far_clip = f64::INFINITY,
        |s| config(s).visibility_mask = 0x8000_0000,
        |s| config(s).has_depth_near_clip = true,
        |s| config(s).has_depth_far_clip = true,
        |s| config(s).has_segmentation_type = true,
        |s| config(s).has_bounding_box_type = true,
        |s| config(s).image_noise.mean = 1.0,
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
        assert!(!supports_triggered_depth_camera_sensor(&sensor));
    }
    for topic in ["", "/depth/", "explicit trigger"] {
        let mut sensor = original.clone();
        config(&mut sensor).trigger_topic = topic.into();
        assert!(supports_triggered_depth_camera_sensor(&sensor));
        assert_eq!(sensor.camera().unwrap().trigger_topic, topic);
    }
}

#[test]
fn loaded_triggered_depth_keeps_authored_original_through_removal_and_reset() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        let mut sim = load(&source(), engine);
        sim.initialize_schedules().unwrap();
        let camera = sim
            .world()
            .iter_entities()
            .find(|e| e.contains::<CameraSensor>())
            .unwrap();
        let camera_id = camera.get::<EntityId>().unwrap().get();
        let original = Arc::clone(&camera.get::<CameraSensor>().unwrap().0);
        assert!(supports_triggered_depth_camera_sensor(&original));
        assert!(!supports_camera_sensor(&original));
        assert!(!supports_triggered_rgb_camera_sensor(&original));
        let model_id = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::robot"))
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        let before = (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts());
        let saved = initial_camera_output_identities(&sim)
            .unwrap()
            .next()
            .unwrap();
        assert_eq!(saved.id, camera_id);
        assert_eq!(
            saved.default_image_topic,
            "/world/default/model/robot/link/body/sensor/camera/image"
        );
        assert!(Arc::ptr_eq(&original, &saved.sensor.0));
        assert_eq!(
            saved.sensor.0.camera().unwrap().trigger_topic,
            "/depth/trigger"
        );
        assert_eq!(
            before,
            (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts())
        );
        remove_model(&mut sim, model_id).unwrap();
        assert!(entity_by_id(sim.world(), camera_id).is_none());
        let absent = initial_camera_output_identities(&sim)
            .unwrap()
            .next()
            .unwrap();
        assert!(Arc::ptr_eq(&original, &absent.sensor.0));
        assert_eq!(absent.id, camera_id);
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        let restored = entity_by_id(sim.world(), camera_id).unwrap();
        let sensor = &sim.world().get::<CameraSensor>(restored).unwrap().0;
        assert!(Arc::ptr_eq(sensor, &original));
        assert!(supports_triggered_depth_camera_sensor(sensor));
        assert_eq!(sim.elapsed(), std::time::Duration::ZERO);
        assert_eq!(sim.epoch(), before.1 + 1);
    }
}

#[test]
fn invalid_triggered_depth_metadata_is_still_a_typed_loader_refusal() {
    for xml in [
        source().replace("<width>64</width>", "<width>65</width>"),
        source().replace(
            "<anti_aliasing>4</anti_aliasing>",
            "<anti_aliasing>1</anti_aliasing>",
        ),
        source().replace("<near>0.1</near>", "<near>0</near>"),
    ] {
        assert!(matches!(
            load_world_with_sdf_step(&xml, "invalid-depth.sdf", "default", &sdformat::NoResources, PhysicsEngine::Tpe),
            Err(gz_sim_scene::LoadError::Unsupported { entity, feature: "non-IMU sensors" })
                if entity == "default::robot::body::camera"
        ));
    }
}
