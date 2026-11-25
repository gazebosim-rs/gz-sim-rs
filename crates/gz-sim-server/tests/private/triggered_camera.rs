// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::Server;
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, remove_model};
use std::{num::NonZeroUsize, time::Duration};

const CAMERA: &str = include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf");
const PEERS: &str = "<sensor name='scan' type='lidar'><update_rate>100</update_rate><topic>/m116/scan</topic><lidar><scan><horizontal><samples>3</samples><resolution>1</resolution><min_angle>-0.3</min_angle><max_angle>0.3</max_angle></horizontal></scan><range><min>0</min><max>20</max></range></lidar></sensor><sensor name='imu' type='imu'><update_rate>50</update_rate><topic>/m116/imu</topic><imu/></sensor>";

fn source(topic: &str, peers: bool) -> String {
    CAMERA.replace("<world name=\"default\">", "<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>")
        .replace("<topic>/explicit-camera</topic>", &format!("<topic>{topic}</topic>"))
        .replace("<camera>", "<camera><triggered>true</triggered>")
        .replace("</link>", &format!("{}</link>", if peers { PEERS } else { "" }))
}

fn load(xml: &str) -> (Simulation, u64) {
    let sim = load_world_with_sdf_step(
        xml,
        "m116-camera-reservations.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let id = sim
        .world()
        .iter_entities()
        .find(|entity| entity.contains::<CameraSensor>())
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    (sim, id)
}

fn options() -> ServerOptions {
    ServerOptions {
        partition: format!("m116-reservations-{}", uuid::Uuid::new_v4()),
        lidar_point_clouds: true,
        ..Default::default()
    }
}

fn keys(options: &ServerOptions, topics: [&str; 3]) -> [String; 3] {
    topics.map(|topic| options.topic_key(topic).unwrap())
}

fn refs(keys: &[String; 3]) -> [&str; 3] {
    [&keys[0], &keys[1], &keys[2]]
}

fn transport() -> zenoh::Config {
    let mut config = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        config.insert_json5(key, value).unwrap();
    }
    config
}

#[test]
fn triggered_camera_preflight_uses_literal_pre_remap_siblings_without_world_mutation() {
    let (sim, id) = load(&source("/cam/", false));
    let mut config = options();
    for (from, to) in [
        ("/cam/", "/moved/image"),
        ("/cam/camera_info", "/moved/info"),
        ("/camtrigger", "/moved/event"),
        ("/moved/event", "/not-a-second-hop"),
    ] {
        config.add_topic_remap(from, to).unwrap();
    }
    // These siblings are native-policy literals, not a call to the new resolver.
    let expected = keys(&config, ["/cam/", "/cam/camera_info", "/camtrigger"]);
    let before = (
        sim.elapsed(),
        sim.epoch(),
        sim.world().iter_entities().count(),
    );
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();
    let mut wrong = expected.clone();
    wrong[2] = config.topic_key("/moved/image/trigger").unwrap();
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&wrong)),
        Err(Error::CameraTopics)
    ));
    assert_eq!(
        (
            sim.elapsed(),
            sim.epoch(),
            sim.world().iter_entities().count()
        ),
        before
    );
    assert_eq!(sim.elapsed(), Duration::ZERO);

    let explicit = source("/cam/", false).replace(
        "<triggered>true</triggered>",
        "<triggered>true</triggered><trigger_topic>/explicit-event</trigger_topic>",
    );
    let (sim, id) = load(&explicit);
    let expected = keys(&config, ["/cam/", "/cam/camera_info", "/explicit-event"]);
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();
    let invalid = explicit.replace("/explicit-event", "/event with space");
    let (sim, id) = load(&invalid);
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::Setup(crate::SetupError::InvalidName))
    ));
}

#[test]
fn triggered_camera_preflight_reserves_world_and_current_and_removed_sensor_channels() {
    let (mut sim, id) = load(&source("/explicit-camera", true));
    let raw = [
        "/explicit-camera",
        "/camera_info",
        "/explicit-camera/trigger",
    ];
    let targets = [
        "/clock",
        "/world/default/clock",
        "/world/default/control",
        "/world/default/pose/info",
        "/world/default/remove",
        "/world/default/remove/blocking",
        "/m116/scan",
        "/m116/scan/points",
        "/m116/scan/set_rate",
        "/m116/imu",
        "/m116/imu/set_rate",
    ];
    for removed in [false, true] {
        if removed {
            let model = sim
                .world()
                .iter_entities()
                .find(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Model))
                .unwrap()
                .get::<EntityId>()
                .unwrap()
                .get();
            assert!(remove_model(&mut sim, model).unwrap().contains(&id));
            assert!(entity_by_id(sim.world(), id).is_none());
        }
        for target in targets {
            for (channel, &raw_topic) in raw.iter().enumerate() {
                let mut config = options();
                config.add_topic_remap(raw_topic, target).unwrap();
                let expected = keys(&config, raw);
                assert!(
                    matches!(
                        validate_triggered_rgb_camera_endpoints(
                            &sim,
                            "default",
                            &config,
                            id,
                            refs(&expected)
                        ),
                        Err(Error::CameraTopics)
                    ),
                    "removed={removed} channel={channel} peer={target}"
                );
            }
        }
    }
}

#[test]
fn triggered_camera_preflight_rejects_identity_metadata_and_ancestry_surrogates() {
    for corruption in [
        "metadata",
        "name",
        "local-name",
        "parent",
        "missing-name",
        "missing-local",
    ] {
        let (mut sim, id) = load(&source("/explicit-camera", false));
        let entity = entity_by_id(sim.world(), id).unwrap();
        let config = options();
        let expected = keys(
            &config,
            [
                "/explicit-camera",
                "/camera_info",
                "/explicit-camera/trigger",
            ],
        );
        match corruption {
            "metadata" => {
                let metadata = sim.world().get::<CameraSensor>(entity).unwrap();
                let forged = CameraSensor(Arc::new((*metadata.0).clone()));
                sim.world_mut().entity_mut(entity).insert(forged);
            }
            "name" => {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(Name("not::the::loaded::camera".into()));
            }
            "local-name" => {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(LocalName(String::new()));
            }
            "parent" => {
                sim.world_mut().entity_mut(entity).remove::<ChildOf>();
            }
            "missing-name" => {
                sim.world_mut().entity_mut(entity).remove::<Name>();
            }
            "missing-local" => {
                sim.world_mut().entity_mut(entity).remove::<LocalName>();
            }
            _ => unreachable!(),
        }
        assert!(
            matches!(
                validate_triggered_rgb_camera_endpoints(
                    &sim,
                    "default",
                    &config,
                    id,
                    refs(&expected)
                ),
                Err(Error::CameraIdentity)
            ),
            "{corruption}"
        );
        assert_eq!(sim.elapsed(), Duration::ZERO);
    }
}

#[test]
fn triggered_camera_preflight_keeps_absent_original_and_refuses_replacement_or_extra_roles() {
    let (mut sim, id) = load(&source("/explicit-camera", false));
    let config = options();
    let expected = keys(
        &config,
        [
            "/explicit-camera",
            "/camera_info",
            "/explicit-camera/trigger",
        ],
    );
    let model = sim
        .world()
        .iter_entities()
        .find(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Model))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut sim, model).unwrap();
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id + 1, refs(&expected)),
        Err(Error::CameraIdentity)
    ));

    let (mut pending, pending_id) = load(&source("/explicit-camera", false));
    let camera = entity_by_id(pending.world(), pending_id).unwrap();
    pending
        .world_mut()
        .entity_mut(camera)
        .insert(PendingResetRemoval);
    validate_triggered_rgb_camera_endpoints(
        &pending,
        "default",
        &config,
        pending_id,
        refs(&expected),
    )
    .unwrap();
    // Moving a public component cannot register a replacement as the original
    // world-local identity. The immutable initial role still reserves its keys.
    let metadata = pending.world().get::<CameraSensor>(camera).unwrap().clone();
    let identity = pending
        .world_mut()
        .entity_mut(camera)
        .take::<EntityId>()
        .unwrap();
    pending
        .world_mut()
        .entity_mut(camera)
        .remove::<CameraSensor>();
    pending
        .world_mut()
        .spawn((identity, EntityKind::Sensor, metadata, PendingResetRemoval));
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(
            &pending,
            "default",
            &config,
            pending_id,
            refs(&expected)
        ),
        Err(Error::CameraIdentity)
    ));

    let extra = source("/explicit-camera", false).replace("</link>", "<sensor name='extra' type='camera'><camera><triggered>true</triggered><image><width>64</width><height>64</height><format>R8G8B8</format></image><clip><near>0.1</near><far>100</far></clip></camera></sensor></link>");
    let (sim, id) = load(&extra);
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
}

#[test]
fn triggered_camera_world_reservation_survives_no_live_owner_and_cannot_be_overwritten() {
    let (mut sim, id) = load(&source("/explicit-camera", false));
    let model = sim
        .world()
        .iter_entities()
        .find(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Model))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut sim, model).unwrap();
    let config = options();
    let expected = keys(
        &config,
        [
            "/explicit-camera",
            "/camera_info",
            "/explicit-camera/trigger",
        ],
    );
    let server = Server::with_external_triggered_rgb_camera_output(
        sim,
        "default",
        config.clone(),
        transport(),
        NonZeroUsize::new(2).unwrap(),
        id,
        expected.clone(),
    )
    .unwrap();
    let before = server.world_io.reserved_keys();
    for key in &expected {
        assert!(before.contains(key));
        assert!(server.world_io.imu_output(key.clone()).is_err());
    }
    assert!(
        server
            .world_io
            .reserve_camera_keys(keys(
                &config,
                ["/other/image", "/other/info", "/other/event"]
            ))
            .is_err()
    );
    assert_eq!(server.world_io.reserved_keys(), before);
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
    assert!(entity_by_id(server.simulation().world(), id).is_none());
}

#[test]
fn triggered_camera_preflight_distinguishes_missing_initial_state_and_rejects_invalid_names() {
    let sim = Simulation::new(Duration::from_millis(1)).unwrap();
    let config = options();
    let expected = keys(
        &config,
        [
            "/explicit-camera",
            "/camera_info",
            "/explicit-camera/trigger",
        ],
    );
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, 1, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
    let (sim, id) = load(&source("/explicit-camera", false));
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "", &config, id, refs(&expected)),
        Err(Error::Setup(crate::SetupError::InvalidName))
    ));
    let duplicate = [&expected[0][..], &expected[0][..], &expected[2][..]];
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, duplicate),
        Err(Error::CameraTopics)
    ));
    let absent = source("/explicit-camera", false).replace(
        "<triggered>true</triggered>",
        "<triggered>false</triggered>",
    );
    let (sim, id) = load(&absent);
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
}

#[derive(Debug, PartialEq)]
struct CameraIdentityBoundary {
    entity: Entity,
    id: Option<u64>,
    kind: Option<EntityKind>,
    name: Option<String>,
    local: Option<String>,
    parent: Option<Entity>,
    metadata: Option<usize>,
    pending: bool,
}

#[derive(Debug, PartialEq)]
struct CameraPreflightBoundary {
    time: Duration,
    epoch: u64,
    entities: Vec<CameraIdentityBoundary>,
}

fn camera_preflight_boundary(sim: &Simulation) -> CameraPreflightBoundary {
    let mut entities = sim
        .world()
        .iter_entities()
        .map(|entity| CameraIdentityBoundary {
            entity: entity.id(),
            id: entity.get::<EntityId>().map(EntityId::get),
            kind: entity.get::<EntityKind>().copied(),
            name: entity.get::<Name>().map(|name| name.0.clone()),
            local: entity.get::<LocalName>().map(|name| name.0.clone()),
            parent: entity.get::<ChildOf>().map(ChildOf::parent),
            metadata: entity
                .get::<CameraSensor>()
                .map(|sensor| Arc::as_ptr(&sensor.0) as usize),
            pending: entity.contains::<PendingResetRemoval>(),
        })
        .collect::<Vec<_>>();
    entities.sort_by_key(|entity| entity.entity);
    CameraPreflightBoundary {
        time: sim.elapsed(),
        epoch: sim.epoch(),
        entities,
    }
}

#[test]
fn triggered_camera_endpoint_policy_keeps_default_explicit_and_refused_metadata_distinct() {
    let xml = source("", false).replace("<triggered>true</triggered>", "<triggered>true</triggered><camera_info_topic>/authored/info</camera_info_topic><trigger_topic>/authored/event</trigger_topic>");
    let (sim, id) = load(&xml);
    let entity = entity_by_id(sim.world(), id).unwrap();
    let metadata = sim.world().get::<CameraSensor>(entity).unwrap();
    let raw_image = "/world/default/model/robot/link/body/sensor/camera/image";
    let mut config = options();
    for (from, to) in [
        (raw_image, "/mapped/image"),
        ("/authored/info", "/mapped/info"),
        ("/authored/event", "/mapped/event"),
        ("/mapped/event", "/not-a-second-hop"),
    ] {
        config.add_topic_remap(from, to).unwrap();
    }
    let expected = keys(&config, [raw_image, "/authored/info", "/authored/event"]);
    assert_ne!(expected[2], config.topic_key("/mapped/event").unwrap());
    let before = camera_preflight_boundary(&sim);
    assert_eq!(endpoints(metadata, raw_image, &config).unwrap(), expected);
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();

    let mut invalid = (*metadata.0).clone();
    invalid.topic = "//".into();
    assert!(matches!(
        endpoints(&CameraSensor(Arc::new(invalid)), raw_image, &config),
        Err(Error::Setup(crate::SetupError::InvalidName))
    ));
    let mut periodic = (*metadata.0).clone();
    let sdformat::SensorConfig::Camera(camera) = &mut periodic.config else {
        panic!("fixture must retain camera metadata");
    };
    camera.triggered = false;
    assert!(matches!(
        endpoints(&CameraSensor(Arc::new(periodic)), raw_image, &config),
        Err(Error::CameraIdentity)
    ));
    assert_eq!(camera_preflight_boundary(&sim), before);
    assert!(metadata.0.topic.is_empty());
    assert_eq!(
        metadata.0.camera().unwrap().camera_info_topic,
        "/authored/info"
    );
    assert!(metadata.0.camera().unwrap().triggered);
}

#[test]
fn triggered_camera_bare_registered_hierarchy_admits_and_refuses_pending_without_original() {
    let (loaded, loaded_id) = load(&source("", false));
    let metadata = loaded
        .world()
        .get::<CameraSensor>(entity_by_id(loaded.world(), loaded_id).unwrap())
        .unwrap()
        .clone();
    let mut sim = Simulation::new(Duration::from_millis(1)).unwrap();
    let world = sim
        .world_mut()
        .spawn((
            EntityKind::World,
            LocalName("bare".into()),
            Name("bare".into()),
        ))
        .id();
    gz_sim_core::assign_id(sim.world_mut(), world).unwrap();
    let model = sim
        .world_mut()
        .spawn((
            EntityKind::Model,
            LocalName("rig".into()),
            Name("bare::rig".into()),
            ChildOf(world),
        ))
        .id();
    gz_sim_core::assign_id(sim.world_mut(), model).unwrap();
    let link = sim
        .world_mut()
        .spawn((
            EntityKind::Link,
            LocalName("body".into()),
            Name("bare::rig::body".into()),
            ChildOf(model),
        ))
        .id();
    gz_sim_core::assign_id(sim.world_mut(), link).unwrap();
    let camera = sim
        .world_mut()
        .spawn((
            EntityKind::Sensor,
            LocalName("eye".into()),
            Name("bare::rig::body::eye".into()),
            ChildOf(link),
            metadata.clone(),
        ))
        .id();
    let id = gz_sim_core::assign_id(sim.world_mut(), camera).unwrap();
    let config = options();
    let expected = keys(
        &config,
        [
            "/world/bare/model/rig/link/body/sensor/eye/image",
            "/world/bare/model/rig/link/body/sensor/eye/camera_info",
            "/world/bare/model/rig/link/body/sensor/eye/image/trigger",
        ],
    );
    assert!(matches!(
        gz_sim_scene::initial_camera_output_identities(&sim),
        Err(gz_sim_scene::SceneResetError::MissingInitialState)
    ));
    let before = camera_preflight_boundary(&sim);
    validate_triggered_rgb_camera_endpoints(&sim, "bare", &config, id, refs(&expected)).unwrap();
    assert_eq!(camera_preflight_boundary(&sim), before);
    sim.world_mut()
        .entity_mut(camera)
        .insert(PendingResetRemoval);
    let pending = camera_preflight_boundary(&sim);
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "bare", &config, id, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
    assert_eq!(camera_preflight_boundary(&sim), pending);
    sim.world_mut()
        .entity_mut(camera)
        .remove::<PendingResetRemoval>();
    assert_eq!(camera_preflight_boundary(&sim), before);
    validate_triggered_rgb_camera_endpoints(&sim, "bare", &config, id, refs(&expected)).unwrap();
    assert!(Arc::ptr_eq(
        &sim.world().get::<CameraSensor>(camera).unwrap().0,
        &metadata.0
    ));
}

#[test]
fn triggered_camera_ancestry_faults_refuse_without_mutation_and_repair_exactly() {
    for fault in ["link-kind", "ancestor-name", "model-cycle"] {
        let (mut sim, id) = load(&source("/explicit-camera", false));
        let camera = entity_by_id(sim.world(), id).unwrap();
        let link = sim.world().get::<ChildOf>(camera).unwrap().parent();
        let model = sim.world().get::<ChildOf>(link).unwrap().parent();
        let world = sim.world().get::<ChildOf>(model).unwrap().parent();
        let model_name = sim.world().get::<Name>(model).unwrap().0.clone();
        let config = options();
        let expected = keys(
            &config,
            [
                "/explicit-camera",
                "/camera_info",
                "/explicit-camera/trigger",
            ],
        );
        let original = camera_preflight_boundary(&sim);
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected))
            .unwrap();
        let mut extra = None;
        match fault {
            "link-kind" => {
                sim.world_mut().entity_mut(link).insert(EntityKind::Model);
            }
            "ancestor-name" => {
                sim.world_mut()
                    .entity_mut(model)
                    .insert(Name("wrong::ancestor".into()));
            }
            "model-cycle" => {
                // Two distinct model nodes exercise cycle detection without a
                // self-parent relationship, which Bevy rejects at insertion.
                let other = sim
                    .world_mut()
                    .spawn((
                        EntityKind::Model,
                        LocalName("loop".into()),
                        Name("loop".into()),
                        ChildOf(model),
                    ))
                    .id();
                gz_sim_core::assign_id(sim.world_mut(), other).unwrap();
                sim.world_mut().entity_mut(model).insert(ChildOf(other));
                extra = Some(other);
            }
            _ => unreachable!(),
        }
        let corrupted = camera_preflight_boundary(&sim);
        let refusal =
            validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected));
        let after_refusal = camera_preflight_boundary(&sim);
        // Break a cycle before assertions or cleanup can traverse descendants.
        match fault {
            "link-kind" => {
                sim.world_mut().entity_mut(link).insert(EntityKind::Link);
            }
            "ancestor-name" => {
                sim.world_mut().entity_mut(model).insert(Name(model_name));
            }
            "model-cycle" => {
                sim.world_mut().entity_mut(model).insert(ChildOf(world));
                sim.world_mut().entity_mut(extra.unwrap()).despawn();
            }
            _ => unreachable!(),
        }
        assert!(matches!(refusal, Err(Error::CameraIdentity)), "{fault}");
        assert_eq!(after_refusal, corrupted, "{fault}");
        assert_eq!(camera_preflight_boundary(&sim), original, "{fault}");
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected))
            .unwrap();
    }
}

#[test]
fn triggered_camera_registered_original_without_sensor_refuses_and_restores_same_arc() {
    let (mut sim, id) = load(&source("/explicit-camera", false));
    let camera = entity_by_id(sim.world(), id).unwrap();
    let config = options();
    let expected = keys(
        &config,
        [
            "/explicit-camera",
            "/camera_info",
            "/explicit-camera/trigger",
        ],
    );
    let before = camera_preflight_boundary(&sim);
    let metadata = sim
        .world_mut()
        .entity_mut(camera)
        .take::<CameraSensor>()
        .unwrap();
    assert_eq!(entity_by_id(sim.world(), id), Some(camera));
    let absent = camera_preflight_boundary(&sim);
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
    assert_eq!(camera_preflight_boundary(&sim), absent);
    assert_eq!(sim.world().get::<EntityId>(camera).unwrap().get(), id);
    sim.world_mut().entity_mut(camera).insert(metadata.clone());
    assert!(Arc::ptr_eq(
        &sim.world().get::<CameraSensor>(camera).unwrap().0,
        &metadata.0
    ));
    assert_eq!(camera_preflight_boundary(&sim), before);
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();
}

#[test]
fn triggered_camera_constructor_rejects_mismatched_keys_before_opening_io() {
    let (sim, id) = load(&source("/explicit-camera", false));
    let config = options();
    let expected = keys(
        &config,
        [
            "/explicit-camera",
            "/camera_info",
            "/explicit-camera/trigger",
        ],
    );
    let before = camera_preflight_boundary(&sim);
    validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)).unwrap();
    assert_eq!(camera_preflight_boundary(&sim), before);
    let mut wrong = expected;
    wrong[2] = config.topic_key("/different/event").unwrap();
    // Construction must retain the pure preflight's exact typed refusal;
    // its transport setup occurs only after that preflight succeeds.
    assert!(matches!(
        Server::with_external_triggered_rgb_camera_output(
            sim,
            "default",
            config,
            transport(),
            NonZeroUsize::new(2).unwrap(),
            id,
            wrong
        ),
        Err(Error::CameraTopics)
    ));
}
