// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Entity, EntityWrench, Vector3d, WorldControl, WorldReset, Wrench, entity::Type},
    prost::{Message, Name as ProtoName},
};
use gz_sim_scene::{Name, PhysicsEngine, Velocity, load_world_with_sdf_step};
use gz_sim_server::{Input, Server, ServerOptions};
use std::{
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;
#[path = "../../../tests/support/wire_peer.rs"]
mod wire_peer;
const XML: &str = include_str!("../../../examples/m35_apply_link_wrench.sdf");
fn load(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "m35.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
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
fn motion(sim: &Simulation) -> ([f64; 3], [f64; 3]) {
    let v = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::rig::body"))
        .unwrap()
        .get::<Velocity>()
        .unwrap();
    (v.linear, v.angular)
}
fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() <= 1e-12, "{actual} != {expected}");
}
fn vector(x: f64, y: f64, z: f64) -> Vector3d {
    Vector3d {
        x,
        y,
        z,
        ..Default::default()
    }
}
fn target(id: u64) -> Entity {
    Entity {
        id,
        r#type: Type::Link as i32,
        ..Default::default()
    }
}
fn wrench(id: u64, force: f64, torque: f64) -> EntityWrench {
    EntityWrench {
        entity: Some(target(id)),
        wrench: Some(Wrench {
            force: Some(vector(force, 0.0, 0.0)),
            torque: Some(vector(0.0, 0.0, torque)),
            ..Default::default()
        }),
        ..Default::default()
    }
}
fn wait(server: &mut Server, phase: &'static str, ready: impl FnMut(&Server) -> bool) {
    wait_until(
        server,
        phase,
        Instant::now() + Duration::from_secs(5),
        ready,
    );
}
fn wait_until(
    server: &mut Server,
    phase: &'static str,
    deadline: Instant,
    mut ready: impl FnMut(&Server) -> bool,
) {
    assert!(Instant::now() < deadline, "{phase}: expired wrench phase");
    while !ready(server) {
        assert!(
            Instant::now() < deadline,
            "{phase}: canonical wrench admission deadline; counters={:?}; ingress={:?}; elapsed={:?}; epoch={}",
            server.counters(),
            server.ingress_statistics(),
            server.simulation().elapsed(),
            server.simulation().epoch()
        );
        if let Err(error) = server.update() {
            panic!(
                "{phase}: canonical wrench update failed: {error}; counters={:?}; ingress={:?}; elapsed={:?}; epoch={}",
                server.counters(),
                server.ingress_statistics(),
                server.simulation().elapsed(),
                server.simulation().epoch()
            );
        }
        if !ready(server) {
            // Paused updates publish clocks; let network callbacks run between polls.
            std::thread::sleep(
                Duration::from_millis(1).min(deadline.saturating_duration_since(Instant::now())),
            );
        }
    }
    assert!(Instant::now() < deadline, "{phase}: late wrench phase");
}
fn step(server: &mut Server, n: u32) {
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        multi_step: n,
        ..Default::default()
    }));
    for _ in 0..n {
        server.update().unwrap();
    }
}
fn reset(server: &mut Server) {
    assert!(server.apply_local_control(WorldControl {
        pause: true,
        reset: Some(WorldReset {
            all: true,
            ..Default::default()
        }),
        ..Default::default()
    }));
    server.update().unwrap();
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
}
struct Network {
    observer: zenoh::Session,
    clients: zenoh::Config,
}
impl Network {
    fn new() -> Self {
        let mut cfg = zenoh::Config::default();
        for (k, v) in [
            ("mode", "\"peer\""),
            ("listen/endpoints", "[\"tcp/127.0.0.1:0\"]"),
            ("connect/endpoints", "[]"),
            ("scouting/multicast/enabled", "false"),
            ("scouting/gossip/enabled", "false"),
        ] {
            cfg.insert_json5(k, v).unwrap();
        }
        let observer = zenoh::open(cfg).wait().unwrap();
        let endpoints: Vec<_> = observer
            .info()
            .locators()
            .wait()
            .into_iter()
            .map(|x| x.to_string())
            .collect();
        assert_eq!(endpoints.len(), 1);
        assert_ne!(endpoints[0], "tcp/127.0.0.1:0");
        let config = serde_json::json!({"mode":"client","listen":{"endpoints":[]},"connect":{"endpoints":endpoints,"timeout_ms":2000},"scouting":{"multicast":{"enabled":false},"gossip":{"enabled":false}},"transport":{"shared_memory":{"enabled":false}}});
        Self {
            observer,
            clients: zenoh::Config::from_json5(&config.to_string()).unwrap(),
        }
    }
    fn options(&self) -> ServerOptions {
        ServerOptions {
            partition: format!("m35-{}", uuid::Uuid::new_v4()),
            ..Default::default()
        }
    }
    fn server(
        &self,
        sim: Simulation,
        options: ServerOptions,
    ) -> Result<Server, gz_sim_server::Error> {
        Server::with_zenoh_config(
            sim,
            "default",
            options,
            self.clients.clone(),
            NonZeroUsize::new(8).unwrap(),
        )
    }
}
#[test]
fn real_canonical_inputs_preserve_pause_add_clear_validation_reset_and_shutdown() {
    let network = Network::new();
    let options = network.options();
    let sim = load(XML);
    let body = id(&sim, "default::rig::body");
    let keys = [
        "/world/default/wrench",
        "/world/default/wrench/persistent",
        "/world/default/wrench/clear",
    ]
    .map(|s| options.topic_key(s).unwrap());
    let once = network
        .observer
        .declare_publisher(keys[0].clone())
        .wait()
        .unwrap();
    let persistent = network
        .observer
        .declare_publisher(keys[1].clone())
        .wait()
        .unwrap();
    let clear = network
        .observer
        .declare_publisher(keys[2].clone())
        .wait()
        .unwrap();
    let mut server = network.server(sim, options).unwrap();
    assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
    let input_types = [
        EntityWrench::full_name(),
        EntityWrench::full_name(),
        Entity::full_name(),
    ];
    let setup_deadline = Instant::now() + Duration::from_secs(5);
    wait_until(
        &mut server,
        "rust initial all-three input matching",
        setup_deadline,
        |_| {
            once.matching_status().wait().unwrap().matching()
                && persistent.matching_status().wait().unwrap().matching()
                && clear.matching_status().wait().unwrap().matching()
        },
    );
    let original_generations: [_; 3] = std::array::from_fn(|slot| {
        wire_peer::input_generation_until(
            &network.observer,
            &keys[slot],
            &input_types[slot],
            None,
            setup_deadline,
        )
    });
    for slot in 0..3 {
        let original = &original_generations[slot];
        assert!(original.is_input_generation(&keys[slot], &input_types[slot], None));
        assert!(!original.is_input_generation(&keys[slot], &input_types[slot], Some(original)));
        assert!(!original.is_input_generation(&keys[(slot + 1) % 3], &input_types[slot], None));
        assert!(!original.is_input_generation(&keys[slot], "gz.msgs.Double", None));
    }
    // A cached real record cannot bypass the shared phase deadline.
    let expired = Instant::now();
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            wire_peer::input_generation_until(
                &network.observer,
                &keys[0],
                &input_types[0],
                None,
                expired,
            )
        }))
        .is_err()
    );
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            wait_until(&mut server, "expired matching control", expired, |_| true);
        }))
        .is_err()
    );
    server.record_inputs();
    once.put(wrench(body, 4.0, 2.0).encode_to_vec())
        .attachment(EntityWrench::full_name())
        .wait()
        .unwrap();
    wait(&mut server, "rust once admission queued=1", |s| {
        s.counters().link_wrenches_queued == 1
    });
    assert_eq!(motion(server.simulation()), ([0.0; 3], [0.0; 3]));
    assert_eq!(server.simulation().elapsed(), Duration::ZERO);
    step(&mut server, 1);
    close(motion(server.simulation()).0[0], 0.002);
    close(motion(server.simulation()).1[2], 0.002);
    for value in [wrench(body, 1.0, 2.0), wrench(body, 3.0, 4.0)] {
        persistent
            .put(value.encode_to_vec())
            .attachment(EntityWrench::full_name())
            .wait()
            .unwrap();
    }
    wait(&mut server, "rust persistent admission queued=3", |s| {
        s.counters().link_wrenches_queued == 3
    });
    step(&mut server, 2);
    close(motion(server.simulation()).0[0], 0.006);
    close(motion(server.simulation()).1[2], 0.014);
    clear
        .put(target(body).encode_to_vec())
        .attachment(Entity::full_name())
        .wait()
        .unwrap();
    wait(&mut server, "rust clear admission clears=1", |s| {
        s.counters().link_wrench_clears_queued == 1
    });
    let recorded = server.take_recorded_inputs();
    let recorded: Vec<_> = recorded.iter().map(|timed| timed.input).collect();
    let applied = |force, torque, persistent| Input::LinkWrench {
        entity: body,
        force: [force, 0.0, 0.0],
        torque: [0.0, 0.0, torque],
        persistent,
    };
    assert_eq!(
        recorded,
        [
            applied(4.0, 2.0, false),
            applied(1.0, 2.0, true),
            applied(3.0, 4.0, true),
            Input::ClearLinkWrench { entity: body },
        ]
    );
    server.update().unwrap();
    step(&mut server, 2);
    close(motion(server.simulation()).0[0], 0.006);
    let received = server.counters().wrench_messages_received;
    let rejected = server.counters().wrench_messages_rejected;
    let mut nonzero = wrench(body, 1.0, 0.0);
    nonzero.wrench.as_mut().unwrap().force_offset = Some(vector(0.1, 0.0, 0.0));
    let mut nonfinite = wrench(body, 1.0, 0.0);
    nonfinite.wrench.as_mut().unwrap().force = Some(vector(f64::NAN, 0.0, 0.0));
    let mut model = wrench(id(server.simulation(), "default::rig"), 1.0, 0.0);
    model.entity.as_mut().unwrap().r#type = Type::Model as i32;
    let missing_entity = EntityWrench {
        wrench: Some(Wrench::default()),
        ..Default::default()
    };
    let missing_wrench = EntityWrench {
        entity: Some(target(body)),
        ..Default::default()
    };
    let unknown = wrench(u64::MAX, 1.0, 0.0);
    for value in [
        nonzero,
        nonfinite,
        model,
        missing_entity,
        missing_wrench,
        unknown,
    ] {
        once.put(value.encode_to_vec())
            .attachment(EntityWrench::full_name())
            .wait()
            .unwrap();
    }
    once.put(wrench(body, 1.0, 0.0).encode_to_vec())
        .attachment("gz.msgs.Double")
        .wait()
        .unwrap();
    once.put(vec![0xff])
        .attachment(EntityWrench::full_name())
        .wait()
        .unwrap();
    wait(&mut server, "rust invalid batch received=baseline+8", |s| {
        s.counters().wrench_messages_received == received + 8
    });
    assert_eq!(server.counters().wrench_messages_rejected, rejected + 8);
    assert_eq!(server.counters().link_wrenches_queued, 3);
    // ID takes precedence over a conflicting name. Name-only admission is exact.
    let mut by_id = wrench(body, 2.0, 0.0);
    by_id.entity.as_mut().unwrap().name = "missing::body".into();
    once.put(by_id.encode_to_vec())
        .attachment(EntityWrench::full_name())
        .wait()
        .unwrap();
    let mut by_name = wrench(0, 2.0, 0.0);
    by_name.entity.as_mut().unwrap().name = "default::rig::body".into();
    persistent
        .put(by_name.encode_to_vec())
        .attachment(EntityWrench::full_name())
        .wait()
        .unwrap();
    wait(&mut server, "rust ID/name admission queued=5", |s| {
        s.counters().link_wrenches_queued == 5
    });
    reset(&mut server);
    assert_eq!(server.simulation().epoch(), 1);
    step(&mut server, 1);
    assert_eq!(motion(server.simulation()), ([0.0; 3], [0.0; 3]));
    // Matching alone can still describe a retired declaration. Require each
    // route's old MS node to be replaced, under the original five-second budget.
    // Discovery is a readiness precondition, not a callback or command receipt.
    let reset_deadline = Instant::now() + Duration::from_secs(5);
    let reset_generations: [_; 3] = std::array::from_fn(|slot| {
        wire_peer::input_generation_until(
            &network.observer,
            &keys[slot],
            &input_types[slot],
            Some(&original_generations[slot]),
            reset_deadline,
        )
    });
    for slot in 0..3 {
        assert!(reset_generations[slot].is_input_generation(
            &keys[slot],
            &input_types[slot],
            Some(&original_generations[slot]),
        ));
        assert!(!reset_generations[slot].is_input_generation(
            &keys[slot],
            &input_types[slot],
            Some(&original_generations[(slot + 1) % 3]),
        ));
    }
    wait_until(
        &mut server,
        "rust reset all-three input matching",
        reset_deadline,
        |_| {
            once.matching_status().wait().unwrap().matching()
                && persistent.matching_status().wait().unwrap().matching()
                && clear.matching_status().wait().unwrap().matching()
        },
    );
    once.put(
        EntityWrench {
            entity: Some(target(body)),
            wrench: Some(Wrench::default()),
            ..Default::default()
        }
        .encode_to_vec(),
    )
    .attachment(EntityWrench::full_name())
    .wait()
    .unwrap();
    wait(
        &mut server,
        "rust post-reset once admission queued=6",
        |s| s.counters().link_wrenches_queued == 6,
    );
    persistent
        .put(wrench(body, 100.0, 3.0).encode_to_vec())
        .attachment(EntityWrench::full_name())
        .wait()
        .unwrap();
    wait(
        &mut server,
        "rust post-reset persistent admission queued=7",
        |s| s.counters().link_wrenches_queued == 7,
    );
    let before = motion(server.simulation());
    let mut sim = server.into_simulation();
    sim.step_exact(1).unwrap();
    assert_eq!(motion(&sim), before);
}
#[test]
fn all_three_keys_alias_atomically_and_absent_system_does_not_declare_inputs() {
    let network = Network::new();
    let raw = [
        "/world/default/wrench",
        "/world/default/wrench/persistent",
        "/world/default/wrench/clear",
    ];
    for i in 0..3 {
        for j in 0..3 {
            if i == j {
                continue;
            }
            let mut options = network.options();
            options.add_topic_remap(raw[i], raw[j]).unwrap();
            assert!(network.server(load(XML), options).is_err());
        }
    }
    for from in raw {
        for reserved in ["/clock", "/world/default/clock", "/world/default/control"] {
            let mut options = network.options();
            options.add_topic_remap(from, reserved).unwrap();
            assert!(network.server(load(XML), options).is_err());
        }
    }
    let xml=XML.replace("  <plugin name=\"gz::sim::systems::ApplyLinkWrench\" filename=\"gz-sim-apply-link-wrench-system\"/>\n","");
    let options = network.options();
    let key = options.topic_key(raw[0]).unwrap();
    let mut server = network.server(load(&xml), options).unwrap();
    let publisher = network.observer.declare_publisher(key).wait().unwrap();
    server.update().unwrap();
    assert!(!publisher.matching_status().wait().unwrap().matching());
    assert_eq!(server.counters().wrench_messages_received, 0);
    server.shutdown();
}
#[test]
fn actual_wire_entity_wrench_and_clear_messages_drive_the_rust_world() {
    let network = Network::new();
    let options = network.options();
    let sim = load(XML);
    let body = id(&sim, "default::rig::body");
    let mut server = network.server(sim, options.clone()).unwrap();
    assert!(server.prepare_run(Duration::from_secs(5)).unwrap());
    let inputs = wire_peer::Inputs::new(
        network.clients.clone(),
        [
            "/world/default/wrench",
            "/world/default/wrench/persistent",
            "/world/default/wrench/clear",
        ]
        .into_iter()
        .enumerate()
        .map(|(slot, topic)| {
            (
                options.topic_key(topic).unwrap(),
                if slot == 2 {
                    "gz.msgs.Entity"
                } else {
                    "gz.msgs.EntityWrench"
                },
            )
        })
        .collect(),
    );
    inputs.wait_matching(&[0, 1, 2], true);
    let once = wrench(body, 4.0, 2.0);
    assert_eq!(
        inputs.send(0, "gz.msgs.EntityWrench", &once),
        once.encode_to_vec()
    );
    wait(&mut server, "cpp once admission queued=1", |s| {
        s.counters().link_wrenches_queued == 1
    });
    step(&mut server, 1);
    close(motion(server.simulation()).0[0], 0.002);
    close(motion(server.simulation()).1[2], 0.002);
    for message in [wrench(body, 1.0, 2.0), wrench(body, 3.0, 4.0)] {
        assert_eq!(
            inputs.send(1, "gz.msgs.EntityWrench", &message),
            message.encode_to_vec()
        );
    }
    wait(&mut server, "cpp persistent admission queued=3", |s| {
        s.counters().link_wrenches_queued == 3
    });
    step(&mut server, 2);
    close(motion(server.simulation()).0[0], 0.006);
    close(motion(server.simulation()).1[2], 0.014);
    let clear = target(body);
    assert_eq!(
        inputs.send(2, "gz.msgs.Entity", &clear),
        clear.encode_to_vec()
    );
    wait(&mut server, "cpp clear admission clears=1", |s| {
        s.counters().link_wrench_clears_queued == 1
    });
    server.update().unwrap();
    step(&mut server, 2);
    close(motion(server.simulation()).0[0], 0.006);
    close(motion(server.simulation()).1[2], 0.014);
    assert_eq!(
        (
            server.counters().wrench_messages_received,
            server.counters().wrench_messages_rejected
        ),
        (4, 0)
    );
    server.shutdown();
}

#[test]
fn inactive_configured_server_refuses_template_reactivation_before_any_mutation() {
    let mut sim = load(XML);
    let source = sdformat::load_str(XML, "m35.sdf", &sdformat::NoResources).unwrap();
    let template =
        gz_sim_scene::prepare_model_template(&sim, &source, &source.worlds[0].models[0]).unwrap();
    for name in ["default::rig", "default::other"] {
        let identity = id(&sim, name);
        gz_sim_scene::remove_model(&mut sim, identity).unwrap();
    }
    assert!(!gz_sim_scene::apply_link_wrench_active(&sim));
    let network = Network::new();
    let options = network.options();
    let once = network
        .observer
        .declare_publisher(options.topic_key("/world/default/wrench").unwrap())
        .wait()
        .unwrap();
    let mut server = network.server(sim, options).unwrap();
    let before: std::collections::BTreeSet<_> = server
        .simulation()
        .world()
        .iter_entities()
        .filter_map(|e| e.get::<EntityId>().map(EntityId::get))
        .collect();
    let epoch = server.simulation().epoch();
    let time = server.simulation().elapsed();
    assert!(matches!(
        server.spawn_model_template(
            &template,
            gz_sim_scene::WorldPose {
                translation: [0.0, 6.0, 0.0],
                rotation: [0.0, 0.0, 0.0, 1.0]
            }
        ),
        Err(gz_sim_server::Error::ApplyLinkWrenchReactivation)
    ));
    let after: std::collections::BTreeSet<_> = server
        .simulation()
        .world()
        .iter_entities()
        .filter_map(|e| e.get::<EntityId>().map(EntityId::get))
        .collect();
    assert_eq!(after, before);
    assert_eq!(
        (server.simulation().epoch(), server.simulation().elapsed()),
        (epoch, time)
    );
    assert!(!once.matching_status().wait().unwrap().matching());
    assert_eq!(server.counters().link_wrenches_queued, 0);
    reset(&mut server);
    assert!(gz_sim_scene::apply_link_wrench_active(server.simulation()));
    assert_eq!(
        id(server.simulation(), "default::rig::body"),
        id(&load(XML), "default::rig::body")
    );
    server.shutdown();
}
