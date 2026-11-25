// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_render_protocol::{Geometry, Request};
use gz_render_scene::{
    SnapshotError, camera_calibrations, extract_camera, extract_triggered_rgb_camera,
    triggered_rgb_camera_calibrations,
};
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    CameraSensor, EntityKind, PhysicsEngine, VisualGeometry, VisualProperties, WorldPose,
    load_world_with_sdf_step, reset_loaded_world,
};
use sdformat::{Camera, Sensor, SensorConfig};
use std::sync::Arc;

fn config(sensor: &mut Sensor) -> &mut Camera {
    let SensorConfig::Camera(camera) = &mut sensor.config else {
        panic!("camera fixture")
    };
    camera
}

fn metadata(triggered: bool) -> Sensor {
    let mut camera = Camera {
        image_width: 64,
        image_height: 64,
        horizontal_fov: std::f64::consts::FRAC_PI_2,
        triggered,
        ..Default::default()
    };
    camera.lens.has_intrinsics = false;
    camera.lens.has_projection = false;
    Sensor {
        kind: "camera".into(),
        config: SensorConfig::Camera(Box::new(camera)),
        ..Default::default()
    }
}

fn load(source: &str) -> (Simulation, u64) {
    let sim = load_world_with_sdf_step(
        source,
        "triggered-snapshot.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let id = sim
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    (sim, id)
}

fn replace_sensor(sim: &mut Simulation, id: u64, sensor: Sensor) {
    let entity = entity_by_id(sim.world(), id).unwrap();
    sim.world_mut()
        .entity_mut(entity)
        .insert(CameraSensor(Arc::new(sensor)));
}

#[test]
fn selected_triggered_calibration_keeps_independent_intrinsics_projection_and_legacy_refusal() {
    for has_k in [false, true] {
        for has_p in [false, true] {
            let mut sensor = metadata(true);
            let c = config(&mut sensor);
            c.lens.has_intrinsics = has_k;
            c.lens.intrinsics.fx = 40.0;
            c.lens.intrinsics.fy = 41.0;
            c.lens.intrinsics.cx = 20.0;
            c.lens.intrinsics.cy = 21.0;
            c.lens.intrinsics.skew = -0.25;
            c.lens.has_projection = has_p;
            c.lens.projection.fx = 52.0;
            c.lens.projection.fy = 36.0;
            c.lens.projection.cx = 11.0;
            c.lens.projection.cy = 45.0;
            c.lens.projection.tx = -0.125;
            c.lens.projection.ty = 0.25;
            assert!(matches!(
                camera_calibrations(&sensor, 7),
                Err(SnapshotError::InvalidCamera(7))
            ));
            let selected = triggered_rgb_camera_calibrations(&sensor, 7).unwrap();
            let k = selected.intrinsics.config();
            let p = selected.projection.config();
            let expected = if has_k {
                [40.0, 41.0, 20.0, 21.0, -0.25]
            } else {
                [32.0, 32.0, 32.0, 32.0, 0.0]
            };
            for (actual, expected) in [k.fx, k.fy, k.cx, k.cy, k.skew].into_iter().zip(expected) {
                assert!((actual - expected).abs() < 1e-12);
            }
            if has_p {
                assert_eq!(
                    [p.fx, p.fy, p.cx, p.cy, p.skew],
                    [52.0, 36.0, 11.0, 45.0, 0.0]
                );
                assert_eq!(selected.projection_offsets, [-0.125, 0.25]);
            } else {
                assert_eq!(p, k);
                assert_eq!(selected.projection_offsets, [0.0; 2]);
            }
            assert_eq!([p.tx, p.ty], [0.0; 2]);
            config(&mut sensor).triggered = false;
            assert!(matches!(
                triggered_rgb_camera_calibrations(&sensor, 7),
                Err(SnapshotError::InvalidCamera(7))
            ));
            let periodic = camera_calibrations(&sensor, 7).unwrap();
            assert_eq!(periodic.intrinsics.config(), k);
            assert_eq!(periodic.projection.config(), p);
            config(&mut sensor).triggered = true;
            sensor.kind = "depth_camera".into();
            assert!(matches!(
                triggered_rgb_camera_calibrations(&sensor, 7),
                Err(SnapshotError::InvalidCamera(7))
            ));
        }
    }
}

#[test]
fn selected_triggered_requests_preserve_geometry_visibility_and_periodic_snapshot_bytes() {
    let source = include_str!("../../../examples/m67_rgb_ellipsoid.sdf")
        .replace("</camera>", "<triggered>true</triggered></camera>");
    let (mut sim, camera_id) = load(&source);
    sim.initialize_schedules().unwrap();
    let camera_entity = entity_by_id(sim.world(), camera_id).unwrap();
    let mut visuals: Vec<_> = sim
        .world()
        .iter_entities()
        .filter(|e| e.contains::<VisualGeometry>())
        .map(|e| e.id())
        .collect();
    visuals.sort_by_key(|e| sim.world().get::<EntityId>(*e).unwrap().get());
    assert_eq!(visuals.len(), 3);
    for shape in [
        sdformat::Geometry::Box {
            size: [1.0, 2.0, 3.0],
        },
        sdformat::Geometry::Sphere { radius: 0.5 },
        sdformat::Geometry::Cylinder {
            radius: 0.5,
            length: 1.0,
        },
        sdformat::Geometry::Capsule {
            radius: 0.5,
            length: 1.0,
        },
        sdformat::Geometry::Ellipsoid {
            radii: [0.5, 0.75, 1.0],
        },
    ] {
        for (entity, flags) in visuals.iter().zip([1, 2, 3]) {
            sim.world_mut()
                .get_mut::<VisualGeometry>(*entity)
                .unwrap()
                .0 = Arc::new(shape.clone());
            sim.world_mut()
                .get_mut::<VisualProperties>(*entity)
                .unwrap()
                .0
                .visibility_flags = flags;
        }
        for mask in [0, 1, 2, 3] {
            let mut sensor = (*sim.world().get::<CameraSensor>(camera_entity).unwrap().0).clone();
            config(&mut sensor).visibility_mask = mask;
            config(&mut sensor).triggered = true;
            replace_sensor(&mut sim, camera_id, sensor.clone());
            let before = (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts());
            let selected = extract_triggered_rgb_camera(&sim, camera_id, 9, [0.0; 3]).unwrap();
            assert!(selected.wire_valid());
            let expected_ids: Vec<_> = visuals
                .iter()
                .zip([1, 2, 3])
                .filter(|(_, flags)| flags & mask != 0)
                .map(|(e, _)| sim.world().get::<EntityId>(*e).unwrap().get())
                .collect();
            let actual_ids: Vec<_> = match &selected {
                Request::CalibratedSnapshot {
                    visuals, camera, ..
                } => {
                    assert!(
                        expected_ids.is_empty() || matches!(shape, sdformat::Geometry::Box { .. })
                    );
                    assert!((camera.fx - 32.0).abs() < 1e-12);
                    assert_eq!(camera.translation, [0.0; 3]);
                    visuals.iter().map(|v| v.id).collect()
                }
                Request::CalibratedShapeSnapshot {
                    visuals, camera, ..
                } => {
                    assert_eq!(camera.rotation, [0.0, 0.0, 0.0, 1.0]);
                    assert!(visuals.iter().all(|v| match (&shape, &v.geometry) {
                        (
                            sdformat::Geometry::Sphere { radius: a },
                            Geometry::Sphere { radius: b },
                        ) => a == b,
                        (
                            sdformat::Geometry::Cylinder {
                                radius: a,
                                length: l,
                            },
                            Geometry::Cylinder {
                                radius: b,
                                length: m,
                            },
                        )
                        | (
                            sdformat::Geometry::Capsule {
                                radius: a,
                                length: l,
                            },
                            Geometry::Capsule {
                                radius: b,
                                length: m,
                            },
                        ) => a == b && l == m,
                        (
                            sdformat::Geometry::Ellipsoid { radii: a },
                            Geometry::Ellipsoid { radii: b },
                        ) => a == b,
                        _ => false,
                    }));
                    visuals.iter().map(|v| v.id).collect()
                }
                _ => panic!("selected RGB request"),
            };
            assert_eq!(actual_ids, expected_ids);
            assert_eq!(
                before,
                (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts())
            );
            assert_eq!(
                extract_camera(&sim, camera_id, 9, [0.0; 3]),
                Err(SnapshotError::InvalidCamera(camera_id))
            );
            config(&mut sensor).triggered = false;
            replace_sensor(&mut sim, camera_id, sensor);
            assert_eq!(
                selected,
                extract_camera(&sim, camera_id, 9, [0.0; 3]).unwrap()
            );
        }
    }
}

#[test]
fn selected_snapshot_refusals_preserve_identity_pose_and_request_precedence() {
    let source = include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace("</camera>", "<triggered>true</triggered></camera>");
    let (mut sim, id) = load(&source);
    let entity = entity_by_id(sim.world(), id).unwrap();
    let origin = [1_000_000_000.0, 0.0, 0.0];
    let before = (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts());
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 0, origin),
        Err(SnapshotError::InvalidRequest)
    );
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 1, [f64::NAN; 3]),
        Err(SnapshotError::InvalidRequest)
    );
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id + 100, 1, origin),
        Err(SnapshotError::MissingCamera(id + 100))
    );
    sim.world_mut().entity_mut(entity).insert(EntityKind::Link);
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 1, origin),
        Err(SnapshotError::MissingCamera(id))
    );
    sim.world_mut()
        .entity_mut(entity)
        .insert(EntityKind::Sensor);
    let pose = sim
        .world_mut()
        .entity_mut(entity)
        .take::<WorldPose>()
        .unwrap();
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 1, origin),
        Err(SnapshotError::MissingCamera(id))
    );
    sim.world_mut().entity_mut(entity).insert(WorldPose {
        rotation: [0.0; 4],
        ..pose
    });
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 1, origin),
        Err(SnapshotError::InvalidCamera(id))
    );
    sim.world_mut().entity_mut(entity).insert(pose);
    let original = sim.world().get::<CameraSensor>(entity).unwrap().clone();
    let mut sensor = (*original.0).clone();
    config(&mut sensor).far_clip = 2e-300;
    config(&mut sensor).near_clip = 1e-300;
    replace_sensor(&mut sim, id, sensor);
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 1, origin),
        Err(SnapshotError::InvalidCamera(id))
    );
    sim.world_mut().entity_mut(entity).insert(original);
    assert!(
        extract_triggered_rgb_camera(&sim, id, 1, origin)
            .unwrap()
            .wire_valid()
    );
    assert_eq!(
        before,
        (sim.elapsed(), sim.epoch(), sim.scheduled_system_counts())
    );
}

#[test]
fn loaded_triggered_snapshot_uses_committed_pose_time_and_restored_original_epoch() {
    let source = include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace("</camera>", "<triggered>true</triggered></camera>");
    let (mut sim, id) = load(&source);
    let origin = [1_000_000_000.0, 0.0, 0.0];
    let entity = entity_by_id(sim.world(), id).unwrap();
    let original = sim.world().get::<CameraSensor>(entity).unwrap().clone();
    sim.initialize_schedules().unwrap();
    sim.step_exact(3).unwrap();
    let Request::CalibratedSnapshot {
        request_id,
        stamp,
        camera,
        visuals,
        ..
    } = extract_triggered_rgb_camera(&sim, id, 12, origin).unwrap()
    else {
        panic!("box-free calibrated camera")
    };
    assert_eq!(request_id, 12);
    assert!(visuals.is_empty());
    assert_eq!(
        (stamp.seconds, stamp.nanoseconds),
        (sim.elapsed().as_secs(), sim.elapsed().subsec_nanos())
    );
    assert_eq!(stamp.epoch, sim.epoch());
    assert_eq!(camera.translation, [1_000_000_000.0, 3.0, 0.0]);
    let mut changed = (*original.0).clone();
    config(&mut changed).triggered = false;
    replace_sensor(&mut sim, id, changed);
    assert_eq!(
        extract_triggered_rgb_camera(&sim, id, 13, origin),
        Err(SnapshotError::InvalidCamera(id))
    );
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    let restored = entity_by_id(sim.world(), id).unwrap();
    assert!(Arc::ptr_eq(
        &original.0,
        &sim.world().get::<CameraSensor>(restored).unwrap().0
    ));
    let Request::CalibratedSnapshot {
        stamp: reset,
        camera: restored_camera,
        ..
    } = extract_triggered_rgb_camera(&sim, id, 14, origin).unwrap()
    else {
        panic!("restored camera")
    };
    assert_eq!(reset.epoch, stamp.epoch + 1);
    assert_eq!((reset.seconds, reset.nanoseconds), (0, 0));
    assert_eq!(restored_camera, camera);
}
