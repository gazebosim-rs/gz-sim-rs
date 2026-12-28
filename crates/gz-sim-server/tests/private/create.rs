// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::ServerOptions;
use crate::tests::{isolated_server, public_id};
use gz_sim_core::EntityId;
use gz_sim_proto::msgs::{Pose, Quaternion, Vector3d, WorldControl, WorldReset};
use gz_sim_scene::{LocalName, PhysicsEngine, load_world_with_sdf_step, model_state};
use sdformat::{Resource, ResourceResolver};
use std::num::NonZeroUsize;

const GROUND: &str = "<model name='ground'><static>true</static><link name='l'>\
    <collision name='c'><geometry><box><size>20 20 1</size></box></geometry></collision>\
    <visual name='v'><geometry><box><size>20 20 1</size></box></geometry></visual></link></model>";

fn server(partition: &str, engine: PhysicsEngine) -> Server {
    let xml = format!("<sdf version='1.12'><world name='default'>{GROUND}</world></sdf>");
    let sim = load_world_with_sdf_step(
        &xml,
        "create.sdf",
        "default",
        &sdformat::NoResources,
        engine,
    )
    .unwrap();
    let options = ServerOptions {
        partition: partition.into(),
        ..Default::default()
    };
    isolated_server(sim, "default", options, NonZeroUsize::new(4).unwrap()).unwrap()
}

/// A crate of 0.4 m, 5 m up unless the request says otherwise.
fn sdf(link: &str) -> String {
    format!(
        "<?xml version='1.0'?><sdf version='1.9'><model name='crate'><pose>1 2 5 0 0 0</pose>\
         <link name='wood'><inertial><mass>2</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>\
         <collision name='hull'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></collision>\
         <visual name='paint'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual>{link}</link></model></sdf>"
    )
}

fn wanted(name: &str) -> EntityFactory {
    EntityFactory {
        from: Some(From::Sdf(sdf(""))),
        name: name.into(),
        ..Default::default()
    }
}

fn at(x: f64, z: f64) -> Option<Pose> {
    Some(Pose {
        position: Some(Vector3d {
            x,
            z,
            ..Default::default()
        }),
        ..Default::default()
    })
}

fn ask(server: &mut Server, request: &EntityFactory) -> bool {
    crate::tests::ask(
        server,
        "create",
        request.encode_to_vec(),
        Server::poll_create,
    )
}

fn names(server: &Server) -> Vec<String> {
    let mut names: Vec<_> = server
        .simulation()
        .world()
        .iter_entities()
        .filter(|entity| entity.contains::<EntityId>())
        .filter_map(|entity| Some(entity.get::<LocalName>()?.0.clone()))
        .collect();
    names.sort();
    names
}

fn height(server: &Server, id: u64) -> f64 {
    model_state(server.simulation(), id).unwrap().translation[2]
}

#[test]
fn a_created_model_falls_onto_the_loaded_ones_until_a_reset_removes_it() {
    for (partition, engine) in [
        ("create-rapier", PhysicsEngine::Rapier),
        ("create-multifidelity", PhysicsEngine::MultiFidelity),
    ] {
        let mut server = server(partition, engine);
        let loaded = names(&server);
        let turned = EntityFactory {
            pose: Some(Pose {
                orientation: Some(Quaternion {
                    z: 3.0,
                    ..Default::default()
                }),
                ..at(3.0, 1.0).unwrap()
            }),
            ..wanted("box")
        };
        assert!(ask(&mut server, &turned));
        // Only the second engine has friction in SDF.
        let mut own = sdf("");
        if engine == PhysicsEngine::MultiFidelity {
            own = own.replace("</collision>", "<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>");
        }
        let own = EntityFactory {
            from: Some(From::Sdf(own)),
            ..Default::default()
        };
        assert!(ask(&mut server, &own));
        assert_eq!(server.counters().models_created, 2);
        let [asked, own] = ["default::box", "default::crate"].map(|name| public_id(&server, name));
        let state = model_state(server.simulation(), asked).unwrap();
        assert_eq!(state.translation, [3.0, 0.0, 1.0]);
        assert_eq!(state.rotation, [0.0, 0.0, 1.0, 0.0]);
        let state = model_state(server.simulation(), own).unwrap();
        assert_eq!(state.translation, [1.0, 2.0, 5.0]);
        // Its parts keep their names.
        public_id(&server, "default::box::wood::hull");
        public_id(&server, "default::box::wood::paint");

        server.simulation.set_paused(false);
        for _ in 0..1000 {
            server.update().unwrap();
        }
        assert!((height(&server, asked) - 0.7).abs() < 0.01, "{engine:?}");
        assert!(height(&server, own) < 1.0, "{engine:?}");

        assert!(server.apply_control(WorldControl {
            reset: Some(WorldReset {
                all: true,
                ..Default::default()
            }),
            ..Default::default()
        }));
        server.update().unwrap();
        assert_eq!(names(&server), loaded, "{engine:?}");
        assert!(ask(&mut server, &wanted("box")));
    }
}

#[test]
fn a_taken_name_is_refused_or_numbered() {
    let mut server = server("create-names", PhysicsEngine::Rapier);
    let numbered = |name: &str| EntityFactory {
        allow_renaming: true,
        ..wanted(name)
    };
    assert!(!ask(&mut server, &wanted("ground")));
    assert!(ask(&mut server, &numbered("ground")));
    assert!(ask(&mut server, &numbered("ground")));
    assert!(ask(&mut server, &numbered("free")));
    for name in ["default::ground_0", "default::ground_1", "default::free"] {
        public_id(&server, name);
    }
    // Models from templates get these.
    assert!(!ask(&mut server, &wanted("runtime_7")));
    assert!(ask(&mut server, &wanted("runtime_a")));
    assert!(ask(&mut server, &wanted("runtime")));
    assert!(ask(&mut server, &numbered("runtime_a")));
    assert_eq!(server.counters().models_created, 6);
    assert_eq!(server.counters().create_requests_rejected, 2);
}

#[test]
fn what_cannot_be_created_changes_nothing() {
    let mut server = server("create-refused", PhysicsEngine::Rapier);
    let before = names(&server);
    let with = |sdf: String| EntityFactory {
        from: Some(From::Sdf(sdf)),
        ..wanted("a")
    };
    let link = |inside: &str| {
        with(sdf("").replace("<link name='wood'>", &format!("<link name='wood'>{inside}")))
    };
    let from = |from| EntityFactory {
        from,
        ..wanted("a")
    };
    let posed = |pose| EntityFactory {
        pose,
        ..wanted("a")
    };
    let requests = [
        (from(None), "only a model in SDF"),
        (
            from(Some(From::CloneName("ground".into()))),
            "only a model in SDF",
        ),
        // Nothing resolves files by default.
        (
            from(Some(From::SdfFilename("crate.sdf".into()))),
            "crate.sdf",
        ),
        (
            EntityFactory {
                relative_to: "ground".into(),
                ..wanted("a")
            },
            "relative to the world",
        ),
        (
            EntityFactory {
                entity_namespace: "robot".into(),
                ..wanted("a")
            },
            "namespaces",
        ),
        (posed(at(f64::NAN, 0.0)), "cannot be represented"),
        (
            posed(Some(Pose {
                orientation: Some(Quaternion::default()),
                ..Default::default()
            })),
            "no direction",
        ),
        (wanted("a::b"), "cannot name a model"),
        (wanted("ground"), "a model named ground exists"),
        (with("not SDF".into()), "XML"),
        (with("<sdf version='1.9'/>".into()), "model"),
        (
            with("<sdf version='1.9'><world name='w'/></sdf>".into()),
            "model",
        ),
        (
            with(sdf("<sensor name='s' type='imu'/>")),
            "only a model of one link",
        ),
        (
            with(sdf(
                "<collision name='second'><geometry><sphere><radius>1</radius></sphere></geometry></collision>",
            )),
            "collision count",
        ),
        (link("<gravity>false</gravity>"), "gravity"),
        (
            with(sdf("").replace("name='hull'>", "name='hull'><pose>1 0 0 0 0 0</pose>")),
            "collision",
        ),
    ];
    let mut refuse = |request: &EntityFactory, why: &str| {
        let payload = request.encode_to_vec();
        let answer = crate::tests::answer(&mut server, "create", payload, Server::poll_create);
        let header = answer.header.unwrap();
        assert!(!answer.data && header.data[0].key == "error");
        let error = &header.data[0].value[0];
        assert!(error.contains(why), "{why}: {error}");
    };
    for (request, why) in &requests {
        refuse(request, why);
    }
    server.record_inputs();
    assert!(!ask(&mut server, &wanted("a")));
    assert_eq!(names(&server), before);
    assert_eq!(server.counters().create_requests_rejected, 17);
}

#[test]
fn several_models_are_created_up_to_the_first_that_cannot_be() {
    let mut server = server("create-multiple", PhysicsEngine::Rapier);
    let mut create = |names: [&str; 3]| {
        let request = EntityFactoryV {
            data: names.map(wanted).into(),
            ..Default::default()
        };
        let payload = request.encode_to_vec();
        crate::tests::ask(&mut server, "create_multiple", payload, Server::poll_create)
    };
    assert!(create(["a", "b", "c"]));
    assert!(!create(["d", "a", "e"]));
    public_id(&server, "default::d");
    assert!(!names(&server).contains(&"e".to_owned()));
}

struct Crates;
impl ResourceResolver for Crates {
    fn resolve(&self, uri: &str, _: &str) -> Result<Resource, String> {
        assert_eq!(uri, "crate.sdf");
        Ok(Resource {
            canonical_uri: "crates/crate.sdf".into(),
            xml: sdf(""),
        })
    }
}

impl gz_sim_scene::ModelResources for Crates {}

#[test]
fn a_model_file_is_found_as_an_include_is() {
    let mut server = server("create-file", PhysicsEngine::Rapier);
    server.set_resources(Crates);
    let file = EntityFactory {
        from: Some(From::SdfFilename("crate.sdf".into())),
        ..wanted("a")
    };
    assert!(ask(&mut server, &file));
    public_id(&server, "default::a");
}

/// Pallets have their origin on the floor, and some models show nothing.
#[test]
fn a_created_link_may_be_off_the_origin_and_have_any_visuals() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let mut server = server(&format!("create-offset-{engine:?}"), engine);
        let loaded = names(&server);
        let visual = "<visual name='paint'><geometry><box><size>0.4 0.4 0.4</size></box></geometry></visual>";
        let second = visual
            .replace("paint", "label")
            .replace("'>", "'><pose>0.2 0 0 0 0 0</pose>");
        let raised = |visuals: &str, fixed: &str| {
            let sdf = sdf("")
                .replace(
                    "<link name='wood'>",
                    &format!("{fixed}<link name='wood'><pose>0 0.5 0.2 0 0 0</pose>"),
                )
                .replace(visual, visuals);
            Some(From::Sdf(sdf))
        };
        let quarter = Pose {
            orientation: Some(Quaternion {
                z: 1.0,
                w: 1.0,
                ..Default::default()
            }),
            ..at(3.0, 0.5).unwrap()
        };
        let slab = EntityFactory {
            from: raised(&format!("{visual}{second}"), "<static>true</static>"),
            pose: Some(quarter),
            ..wanted("slab")
        };
        let hidden = EntityFactory {
            from: raised("", ""),
            pose: at(-3.0, 1.0),
            ..wanted("hidden")
        };
        assert!(ask(&mut server, &slab));
        assert!(ask(&mut server, &hidden));
        server.simulation.set_paused(false);
        for _ in 0..1000 {
            server.update().unwrap();
        }
        let near = |name: &str, expected: [f64; 3]| {
            let world = server.simulation().world();
            let entity = gz_sim_core::entity_by_id(world, public_id(&server, name)).unwrap();
            let actual = world
                .get::<gz_sim_scene::WorldPose>(entity)
                .unwrap()
                .translation;
            let far = actual
                .iter()
                .zip(expected)
                .any(|(a, b)| (a - b).abs() > 0.01);
            assert!(!far, "{engine:?} {name}: {actual:?}");
        };
        near("default::slab", [3.0, 0.0, 0.5]);
        near("default::slab::wood", [2.5, 0.0, 0.7]);
        near("default::slab::wood::hull", [2.5, 0.0, 0.7]);
        near("default::slab::wood::label", [2.5, 0.2, 0.7]);
        near("default::hidden", [-3.0, 0.0, 0.5]);
        near("default::hidden::wood", [-3.0, 0.5, 0.7]);

        let slab = public_id(&server, "default::slab");
        assert_eq!(
            gz_sim_scene::remove_model(&mut server.simulation, slab)
                .unwrap()
                .len(),
            5
        );
        assert!(server.apply_control(WorldControl {
            reset: Some(WorldReset {
                all: true,
                ..Default::default()
            }),
            ..Default::default()
        }));
        server.update().unwrap();
        assert_eq!(names(&server), loaded, "{engine:?}");
    }
}

/// What it is made of, but for the lines of its source, and where it is after a fall.
fn made_and_moved(server: &mut Server) -> (Vec<String>, Vec<String>) {
    let world = server.simulation().world();
    let part = |name: &str| {
        let id = public_id(server, &format!("default::odd{name}"));
        world.entity(gz_sim_core::entity_by_id(world, id).unwrap())
    };
    let mut material = part("::l::v")
        .get::<gz_sim_scene::VisualMaterial>()
        .unwrap()
        .0
        .clone();
    material.source = sdformat::Source {
        uri: String::new(),
        line: 0,
        column: 0,
    };
    let made = vec![
        format!("{material:?}"),
        format!(
            "{:?}",
            part("::l::v").get::<gz_sim_scene::VisualProperties>()
        ),
        format!(
            "{:?}",
            part("::l::c").get::<gz_sim_scene::CollisionDensity>()
        ),
        format!("{:?}", part("::l").get::<gz_sim_scene::LinkProperties>()),
    ];
    let link = part("::l").id();
    server.simulation.set_paused(false);
    let moved = (0..1500)
        .map(|_| {
            server.update().unwrap();
            let link = server.simulation().world().entity(link);
            let pose = link.get::<gz_sim_scene::WorldPose>().unwrap();
            format!("{pose:?} {:?}", link.get::<gz_sim_scene::Velocity>())
        })
        .collect();
    (made, moved)
}

#[test]
fn a_created_model_is_and_moves_as_a_loaded_one() {
    let bounce = "<plugin name='gz::sim::systems::ContactMaterial' filename='gz-sim-contact-material-system'><restitution link='l'>0.7</restitution></plugin>";
    let cylinder = "<cylinder><radius>0.2</radius><length>0.5</length></cylinder>";
    let cube = "<box><size>0.4 0.6 0.2</size></box>";
    for (case, engine, friction, shape, plugin) in [
        ("rapier", PhysicsEngine::Rapier, false, cube, ""),
        ("cylinder", PhysicsEngine::Rapier, false, cylinder, ""),
        ("bounce", PhysicsEngine::MultiFidelity, false, cube, bounce),
        ("friction", PhysicsEngine::MultiFidelity, true, cube, ""),
    ] {
        // Not every engine has a center of mass off the link's origin.
        let center = match engine {
            PhysicsEngine::MultiFidelity => "0.05 0.02 0",
            _ => "0 0 0",
        };
        let model = format!(
            "<model name='odd'><pose>0 0 0.8 0.5 0.3 0</pose><allow_auto_disable>false</allow_auto_disable><link name='l'>\
             <inertial><pose>{center} 0.4 0 0.3</pose><mass>3</mass><inertia><ixx>0.05</ixx><iyy>0.08</iyy><izz>0.1</izz></inertia></inertial>\
             <collision name='c'><density>400</density><geometry>{shape}</geometry></collision>\
             <visual name='v'><cast_shadows>false</cast_shadows><geometry>{shape}</geometry><material><diffuse>0.1 0.2 0.3 1</diffuse></material></visual></link>{plugin}</model>"
        );
        let load = |models: &str, partition: &str| {
            let ground = GROUND.replace("<link", "<pose>0 0 0 0.2 0 0</pose><link");
            let xml =
                format!("<sdf version='1.12'><world name='default'>{ground}{models}</world></sdf>");
            let sim = gz_sim_scene::load_world_with_runtime(
                &xml,
                "create.sdf",
                "default",
                &sdformat::NoResources,
                gz_sim_scene::WorldLoadOptions {
                    engine,
                    ..Default::default()
                },
                gz_sim_scene::WorldRuntimeOptions {
                    sdf_default_friction: friction,
                    ..Default::default()
                },
            )
            .unwrap();
            let options = ServerOptions {
                partition: format!("create-{partition}-{case}"),
                ..Default::default()
            };
            isolated_server(sim, "default", options, NonZeroUsize::new(4).unwrap()).unwrap()
        };
        let mut loaded = load(&model, "loaded");
        let mut created = load("", "created");
        let sdf = format!("<sdf version='1.12'>{model}</sdf>");
        created
            .create_model(ModelSource::Sdf(&sdf), None, false, None)
            .unwrap();
        let (made, moved) = made_and_moved(&mut loaded);
        let (made_later, moved_later) = made_and_moved(&mut created);
        assert_eq!(made, made_later, "{case}");
        assert_ne!(moved[0], moved[1499]);
        assert_eq!(moved.last(), moved_later.last(), "{case}");
        assert!(moved == moved_later, "{case}");
    }
}

#[test]
fn a_created_model_stays_awake_if_it_asks() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let xml =
            "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity></world></sdf>";
        let resources = &sdformat::NoResources;
        let sim = load_world_with_sdf_step(xml, "a.sdf", "default", resources, engine).unwrap();
        let options = ServerOptions {
            partition: format!("create-awake-{engine:?}"),
            ..Default::default()
        };
        let budget = NonZeroUsize::new(4).unwrap();
        let mut server = isolated_server(sim, "default", options, budget).unwrap();
        let awake = sdf("").replace(
            "<link ",
            "<allow_auto_disable>false</allow_auto_disable><link ",
        );
        let id = server
            .create_model(ModelSource::Sdf(&awake), None, false, None)
            .unwrap();
        let mut state = model_state(server.simulation(), id).unwrap();
        state.linear_velocity = [0.001, 0.0, 0.0];
        server.set_model_state(id, state).unwrap();
        server.simulation.set_paused(false);
        for _ in 0..4000 {
            server.update().unwrap();
        }
        let x = model_state(server.simulation(), id).unwrap().translation[0];
        assert!((x - 1.004).abs() < 1e-5, "{engine:?}: {x}");
    }
}

#[test]
fn a_created_model_that_fails_the_check_is_gone_again() {
    let mut server = server("create-check", PhysicsEngine::Rapier);
    let before = names(&server);
    for bad in ["bad", "worse"] {
        server.add_create_check(move |sim, id| {
            let model = gz_sim_core::entity_by_id(sim.world(), id).unwrap();
            match sim.world().get::<LocalName>(model).unwrap().0 == bad {
                true => Err("it is bad".into()),
                false => Ok(()),
            }
        });
    }
    assert!(!ask(&mut server, &wanted("bad")));
    assert!(!ask(&mut server, &wanted("worse")));
    assert_eq!(names(&server), before);
    assert_eq!(server.counters().models_created, 0);
    assert_eq!(server.counters().create_requests_rejected, 2);
    assert!(ask(&mut server, &wanted("good")));
}
