// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::Server;
use gz_sim_scene::{PhysicsEngine, load_world_with_sdf_step, remove_model, reset_loaded_world};
use std::{num::NonZeroUsize, time::Duration};

fn source(topic: &str, peers: bool) -> String {
    include_str!("../../../gz-sim-scene/tests/fixtures/camera-binding.sdf")
        .replace("<world name=\"default\">", "<world name=\"default\"><plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'/>")
        .replace("type=\"camera\"", "type=\"depth_camera\"")
        .replace("<topic>/explicit-camera</topic>", &format!("<topic>{topic}</topic>"))
        .replace("<camera>", "<camera><triggered>true</triggered>")
        .replace("</link>", &format!("{}</link>", if peers {
            "<sensor name='imu' type='imu'><update_rate>50</update_rate><topic>/m117/imu</topic><imu/></sensor><sensor name='scan' type='lidar'><update_rate>100</update_rate><topic>/m117/scan</topic><lidar><scan><horizontal><samples>3</samples><resolution>1</resolution><min_angle>-0.3</min_angle><max_angle>0.3</max_angle></horizontal></scan><range><min>0</min><max>20</max></range></lidar></sensor>"
        } else { "" }))
}

fn load(xml: &str) -> (Simulation, u64) {
    let sim = load_world_with_sdf_step(
        xml,
        "m117-server-depth.sdf",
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
        partition: format!("m117-server-{}", uuid::Uuid::new_v4()),
        lidar_point_clouds: true,
        ..Default::default()
    }
}
fn keys(config: &ServerOptions, topics: [&str; 3]) -> [String; 3] {
    topics.map(|topic| config.topic_key(topic).unwrap())
}
fn refs(keys: &[String; 3]) -> [&str; 3] {
    [&keys[0], &keys[1], &keys[2]]
}
fn transport() -> zenoh::Config {
    zenoh::Config::from_json5("{mode:'peer',listen:{endpoints:[]},connect:{endpoints:[]},scouting:{multicast:{enabled:false},gossip:{enabled:false}}}").unwrap()
}
fn boundary(sim: &Simulation) -> (Duration, u64, Vec<String>) {
    let mut rows = sim
        .world()
        .iter_entities()
        .map(|entity| {
            format!(
                "{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{}",
                entity.id(),
                entity.get::<EntityId>().map(EntityId::get),
                entity.get::<EntityKind>(),
                entity.get::<Name>().map(|name| name.0.as_str()),
                entity.get::<LocalName>().map(|name| name.0.as_str()),
                entity.get::<ChildOf>().map(ChildOf::parent),
                entity
                    .get::<CameraSensor>()
                    .map(|sensor| format!("{:p}", Arc::as_ptr(&sensor.0))),
                entity.contains::<PendingResetRemoval>()
            )
        })
        .collect::<Vec<_>>();
    rows.sort();
    (sim.elapsed(), sim.epoch(), rows)
}

#[test]
fn triggered_depth_selection_keeps_rgb_periodic_and_legacy_domains_closed() {
    let config = options();
    let expected = keys(
        &config,
        ["/m117/image", "/m117/camera_info", "/m117/image/trigger"],
    );
    let xml = source("/m117/image", false);
    let (sim, id) = load(&xml);
    let before = boundary(&sim);
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    assert!(matches!(
        validate_triggered_rgb_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::CameraIdentity)
    ));
    assert_eq!(boundary(&sim), before);
    assert!(matches!(
        Server::with_external_camera_output(
            sim,
            "default",
            config.clone(),
            transport(),
            NonZeroUsize::new(2).unwrap(),
            id
        ),
        Err(Error::CameraIdentity)
    ));
    for rejected in [
        xml.replace("depth_camera", "camera"),
        xml.replace(
            "<triggered>true</triggered>",
            "<triggered>false</triggered>",
        ),
    ] {
        let (sim, id) = load(&rejected);
        let before = boundary(&sim);
        assert!(matches!(
            validate_triggered_depth_camera_endpoints(
                &sim,
                "default",
                &config,
                id,
                refs(&expected)
            ),
            Err(Error::CameraIdentity)
        ));
        assert_eq!(boundary(&sim), before);
    }
    let (sim, _) = load(&xml);
    assert!(matches!(
        Server::new(sim, "default", config, NonZeroUsize::new(2).unwrap()),
        Err(Error::CameraOutputRequired)
    ));
}

#[test]
fn triggered_depth_endpoints_normalize_before_one_remap_and_preserve_metadata() {
    let xml = source("/cam/", false).replace(
        "<triggered>true</triggered>",
        "<triggered>true</triggered><camera_info_topic>/authored/info</camera_info_topic>",
    );
    let (sim, id) = load(&xml);
    let mut config = options();
    for (from, to) in [
        ("/cam/", "/mapped/image"),
        ("/authored/info", "/mapped/info"),
        ("/camtrigger", "/mapped/event"),
        ("/mapped/event", "/not-a-second-hop"),
    ] {
        config.add_topic_remap(from, to).unwrap();
    }
    let expected = keys(&config, ["/cam/", "/authored/info", "/camtrigger"]);
    let before = boundary(&sim);
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    let mut wrong = expected.clone();
    wrong[2] = config.topic_key("/mapped/image/trigger").unwrap();
    assert!(matches!(
        validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&wrong)),
        Err(Error::CameraTopics)
    ));
    assert_eq!(boundary(&sim), before);
    let entity = entity_by_id(sim.world(), id).unwrap();
    assert_eq!(
        sim.world().get::<CameraSensor>(entity).unwrap().0.topic,
        "/cam/"
    );
    let explicit = xml.replace(
        "<triggered>true</triggered>",
        "<triggered>true</triggered><trigger_topic>/explicit/event</trigger_topic>",
    );
    let (sim, id) = load(&explicit);
    let expected = keys(&config, ["/cam/", "/authored/info", "/explicit/event"]);
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    let (sim, id) = load(&source("", false));
    let expected = keys(
        &config,
        [
            "/world/default/model/robot/link/body/sensor/camera/image",
            "/world/default/model/robot/link/body/sensor/camera/camera_info",
            "/world/default/model/robot/link/body/sensor/camera/image/trigger",
        ],
    );
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    let (sim, id) = load(&explicit.replace("/explicit/event", "/event with space"));
    assert!(matches!(
        validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected)),
        Err(Error::Setup(crate::SetupError::InvalidName))
    ));
}

#[test]
fn triggered_depth_all_three_keys_collide_with_live_and_removed_original_families() {
    let (mut sim, id) = load(&source("/m117/image", true));
    let raw = ["/m117/image", "/m117/camera_info", "/m117/image/trigger"];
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
        }
        for target in [
            "/clock",
            "/world/default/clock",
            "/world/default/control",
            "/world/default/pose/info",
            "/world/default/remove",
            "/world/default/remove/blocking",
            "/m117/imu",
            "/m117/imu/set_rate",
            "/m117/scan",
            "/m117/scan/points",
            "/m117/scan/set_rate",
        ] {
            for raw_topic in raw {
                let mut config = options();
                config.add_topic_remap(raw_topic, target).unwrap();
                let expected = keys(&config, raw);
                let before = boundary(&sim);
                assert!(
                    matches!(
                        validate_triggered_depth_camera_endpoints(
                            &sim,
                            "default",
                            &config,
                            id,
                            refs(&expected)
                        ),
                        Err(Error::CameraTopics)
                    ),
                    "removed={removed} channel={raw_topic} target={target}"
                );
                assert_eq!(boundary(&sim), before);
            }
        }
    }
}

#[test]
fn triggered_depth_identity_and_ancestry_drift_refuse_without_mutation_then_repair() {
    for corruption in ["metadata", "name", "local", "kind", "parent"] {
        let (mut sim, id) = load(&source("/m117/image", false));
        let entity = entity_by_id(sim.world(), id).unwrap();
        let saved = sim.world().get::<CameraSensor>(entity).unwrap().clone();
        let parent = sim.world().get::<ChildOf>(entity).unwrap().parent();
        let name = sim.world().get::<Name>(entity).unwrap().0.clone();
        let local = sim.world().get::<LocalName>(entity).unwrap().0.clone();
        let original = boundary(&sim);
        match corruption {
            "metadata" => {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(CameraSensor(Arc::new((*saved.0).clone())));
            }
            "name" => {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(Name("wrong::camera".into()));
            }
            "local" => {
                sim.world_mut()
                    .entity_mut(entity)
                    .insert(LocalName(String::new()));
            }
            "kind" => {
                sim.world_mut().entity_mut(entity).insert(EntityKind::Link);
            }
            "parent" => {
                sim.world_mut().entity_mut(entity).remove::<ChildOf>();
            }
            _ => unreachable!(),
        }
        let config = options();
        let expected = keys(
            &config,
            ["/m117/image", "/m117/camera_info", "/m117/image/trigger"],
        );
        let corrupt = boundary(&sim);
        assert!(
            matches!(
                validate_triggered_depth_camera_endpoints(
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
        assert_eq!(boundary(&sim), corrupt);
        sim.world_mut().entity_mut(entity).insert((
            saved.clone(),
            Name(name),
            LocalName(local),
            EntityKind::Sensor,
            ChildOf(parent),
        ));
        assert_eq!(boundary(&sim), original);
        validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
            .unwrap();
        assert!(Arc::ptr_eq(
            &sim.world().get::<CameraSensor>(entity).unwrap().0,
            &saved.0
        ));
    }
}

#[test]
fn triggered_depth_removed_original_reserves_keys_and_loaded_reset_restores_exact_role() {
    let (mut sim, id) = load(&source("/m117/image", false));
    let config = options();
    let expected = keys(
        &config,
        ["/m117/image", "/m117/camera_info", "/m117/image/trigger"],
    );
    let camera = entity_by_id(sim.world(), id).unwrap();
    let saved = sim.world().get::<CameraSensor>(camera).unwrap().clone();
    sim.world_mut()
        .entity_mut(camera)
        .insert(PendingResetRemoval);
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    sim.world_mut()
        .entity_mut(camera)
        .remove::<PendingResetRemoval>();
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
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(sim.epoch(), 1);
    assert_eq!(sim.elapsed(), Duration::ZERO);
    let camera = entity_by_id(sim.world(), id).unwrap();
    assert!(Arc::ptr_eq(
        &sim.world().get::<CameraSensor>(camera).unwrap().0,
        &saved.0
    ));
    validate_triggered_depth_camera_endpoints(&sim, "default", &config, id, refs(&expected))
        .unwrap();
    let mut server = Server::with_external_triggered_depth_camera_output(
        sim,
        "default",
        config.clone(),
        transport(),
        NonZeroUsize::new(2).unwrap(),
        id,
        expected.clone(),
    )
    .unwrap();
    for key in &expected {
        assert!(server.world_io.reserved_keys().contains(key));
        assert!(server.world_io.imu_output(key.clone()).is_err());
    }
    let before = server.world_io.reserved_keys();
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
    server.shutdown();
    assert!(matches!(server.tick(), Err(Error::WorldClosed)));
}

#[test]
fn triggered_depth_constructor_preserves_typed_preflight_and_absent_original_reservation() {
    let config = options();
    let expected = keys(
        &config,
        ["/m117/image", "/m117/camera_info", "/m117/image/trigger"],
    );
    let (sim, id) = load(&source("/m117/image", false));
    let mut wrong = expected.clone();
    wrong[2] = config.topic_key("/wrong/event").unwrap();
    assert!(matches!(
        Server::with_external_triggered_depth_camera_output(
            sim,
            "default",
            config.clone(),
            transport(),
            NonZeroUsize::new(2).unwrap(),
            id,
            wrong
        ),
        Err(Error::CameraTopics)
    ));
    let (mut sim, id) = load(&source("/m117/image", false));
    let model = sim
        .world()
        .iter_entities()
        .find(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Model))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    remove_model(&mut sim, model).unwrap();
    let server = Server::with_external_triggered_depth_camera_output(
        sim,
        "default",
        config,
        transport(),
        NonZeroUsize::new(2).unwrap(),
        id,
        expected.clone(),
    )
    .unwrap();
    assert!(entity_by_id(server.simulation().world(), id).is_none());
    for key in &expected {
        assert!(server.world_io.reserved_keys().contains(key));
    }
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
}
