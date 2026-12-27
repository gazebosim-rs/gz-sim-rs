// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Whole producer-delta controls; execution waits for the qualified R6 pin.
use gz_physics::{BodyState, PhysicsBackend};
use gz_sim_core::{EntityId, Simulation, next_entity_id};
use gz_sim_scene::{
    BodyHandle, LoadError, Name, PhysicsEngine, WorldEditError, load_world_with_sdf_step,
    prepare_model_template, queue_link_force_at_point, reset_loaded_world,
};
use sdformat::{NoResources, Resource, ResourceResolver};
use std::{cell::RefCell, time::Duration};

const MODEL: &str = "<model name='m'><link name='body'><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='shape'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><visual name='shape'><geometry><sphere><radius>0.1</radius></sphere></geometry></visual></link></model>";
fn world(model: &str) -> String {
    format!("<sdf version='1.12'><world name='w'><gravity>0 0 0</gravity>{model}</world></sdf>")
}
fn load(xml: &str, engine: PhysicsEngine) -> Result<Simulation, LoadError> {
    load_world_with_sdf_step(xml, "r6.sdf", "w", &NoResources, engine)
}

#[test]
fn any_explicit_bounce_group_is_rejected_before_backend_lowering() {
    let friction = "<friction><ode><mu>0.5</mu><mu2>0.5</mu2></ode></friction>";
    assert!(
        load(
            &world(&MODEL.replace(
                "</collision>",
                &format!("<surface>{friction}</surface></collision>")
            )),
            PhysicsEngine::MultiFidelity
        )
        .is_ok()
    );
    for bounce in [
        "<bounce><restitution_coefficient>1</restitution_coefficient></bounce>",
        "<bounce><restitution_coefficient>0.4</restitution_coefficient><threshold>-2</threshold></bounce>",
    ] {
        for material in [String::new(), friction.into()] {
            let model = MODEL.replace(
                "</collision>",
                &format!("<surface>{material}{bounce}</surface></collision>"),
            );
            for (model, expected) in [
                (model.clone(), "w::m::body"),
                (
                    format!("<model name='outer'>{model}</model>"),
                    "w::outer::m::body",
                ),
            ] {
                let xml = world(&model);
                let parsed = sdformat::load_str(&xml, "r6.sdf", &NoResources).unwrap();
                let model = &parsed.worlds[0].models[0];
                let link = if model.links.is_empty() {
                    &model.models[0].links[0]
                } else {
                    &model.links[0]
                };
                let retained = link.collisions[0].surface.bounce.as_ref().unwrap();
                assert_eq!(retained.source.as_ref().unwrap().uri, "r6.sdf");
                let stated = if bounce.contains("0.4") {
                    (0.4, -2.)
                } else {
                    (1., 100000.)
                };
                assert_eq!(
                    (retained.restitution_coefficient, retained.threshold),
                    stated
                );
                for engine in [
                    PhysicsEngine::Rapier,
                    PhysicsEngine::MultiFidelity,
                    PhysicsEngine::Tpe,
                ] {
                    assert!(
                        matches!(load(&xml,engine),Err(LoadError::Unsupported{entity,feature:"collision bounce metadata"}) if entity==expected),
                        "{engine:?}: {xml}"
                    );
                }
            }
        }
    }
    // The new optional metadata does not broaden existing explicit surface support.
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
        assert!(matches!(
            load(
                &world(&MODEL.replace(
                    "</collision>",
                    &format!("<surface>{friction}</surface></collision>")
                )),
                engine
            ),
            Err(LoadError::Unsupported {
                feature: "collision surface parameters",
                ..
            })
        ));
    }
}

fn body(sim: &Simulation) -> (u64, BodyState) {
    let e = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "w::m::body"))
        .unwrap();
    (
        e.get::<EntityId>().unwrap().get(),
        sim.world()
            .resource::<PhysicsBackend>()
            .state(e.get::<BodyHandle>().unwrap().id())
            .unwrap(),
    )
}
#[test]
fn typed_source_less_bounce_cannot_be_accepted_as_a_clone_template() {
    let xml = world(MODEL);
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let sim = load(&xml, engine).unwrap();
        let mut parsed = sdformat::load_str(&xml, "r6.sdf", &NoResources).unwrap();
        assert!(prepare_model_template(&sim, &parsed, &parsed.worlds[0].models[0]).is_ok());
        parsed.worlds[0].models[0].links[0].collisions[0]
            .surface
            .bounce = Some(sdformat::Bounce::default());
        assert!(prepare_model_template(&sim, &parsed, &parsed.worlds[0].models[0]).is_ok());
        let before = (
            body(&sim),
            sim.elapsed(),
            sim.epoch(),
            sim.world().entities().len(),
            next_entity_id(sim.world()),
        );
        parsed.worlds[0].models[0].links[0].collisions[0]
            .surface
            .bounce = Some(sdformat::Bounce {
            restitution_coefficient: 0.4,
            ..Default::default()
        });
        assert!(
            parsed.worlds[0].models[0].links[0].collisions[0]
                .surface
                .source
                .is_none()
        );
        assert!(matches!(
            prepare_model_template(&sim, &parsed, &parsed.worlds[0].models[0]),
            Err(WorldEditError::UnsupportedModel)
        ));
        assert_eq!(
            (
                body(&sim),
                sim.elapsed(),
                sim.epoch(),
                sim.world().entities().len(),
                next_entity_id(sim.world())
            ),
            before
        );
    }
}

fn capsule(inertial: &str, pose: &str) -> String {
    world(&format!(
        "<model name='m'><link name='body'>{inertial}<collision name='c'>{pose}<density>2710</density><geometry><capsule><radius>0.1</radius><length>2</length></capsule></geometry></collision></link></model>"
    ))
}
fn compare(a: BodyState, b: BodyState) {
    for (a, b) in a
        .position
        .into_iter()
        .chain(a.orientation)
        .chain(a.velocity)
        .chain(a.angular_velocity)
        .zip(
            b.position
                .into_iter()
                .chain(b.orientation)
                .chain(b.velocity)
                .chain(b.angular_velocity),
        )
    {
        assert!((a - b).abs() < 1e-11, "{a} != {b}");
    }
}
#[test]
fn translated_capsule_auto_inertia_matches_retained_explicit_values_and_torque_response() {
    // Unchanged f246 producer oracle: auto_capsule_translation_native.json,
    // old_translated_closed root_values[1], retained preexisting numeric evidence.
    let mass = f64::from_bits(4640594411333572742);
    let transverse = f64::from_bits(4634586273137697559);
    let axial = f64::from_bits(4606252678533712520);
    let manual = format!(
        "<inertial><pose>1 0 0 0 0 0</pose><mass>{mass}</mass><inertia><ixx>{transverse}</ixx><iyy>{transverse}</iyy><izz>{axial}</izz></inertia></inertial>"
    );
    for pose in [
        "<pose>1 0 0 0 0 0</pose>",
        "<pose degrees='false' rotation_format='euler_rpy'>1 0 0 0 0 0</pose>",
    ] {
        let auto = capsule("<inertial auto='true'/>", pose);
        let explicit = capsule(&manual, pose);
        let parsed = sdformat::load_str(&auto, "r6.sdf", &NoResources).unwrap();
        let inertial = &parsed.worlds[0].models[0].links[0].inertial;
        assert_eq!(inertial.pose.transform.translation, [1., 0., 0.]);
        for (actual, expected) in [
            (inertial.mass, mass),
            (inertial.inertia[0], transverse),
            (inertial.inertia[1], transverse),
            (inertial.inertia[2], axial),
        ] {
            assert!(actual.to_bits().abs_diff(expected.to_bits()) <= 4);
        }
        assert_eq!(&inertial.inertia[3..], &[0.; 3]);
        let mut a = load(&auto, PhysicsEngine::MultiFidelity).unwrap();
        let mut b = load(&explicit, PhysicsEngine::MultiFidelity).unwrap();
        for _ in 0..2 {
            for sim in [&mut a, &mut b] {
                let id = body(sim).0;
                queue_link_force_at_point(sim, id, [1., 0.2, 0.], [0., 0., 10.]).unwrap();
                sim.step_exact(10).unwrap();
            }
            let first = body(&a).1;
            let second = body(&b).1;
            assert!(first.angular_velocity[0] > 0. && first.velocity[2] > 0.);
            compare(first, second);
            assert_eq!(a.elapsed(), Duration::from_millis(10));
            reset_loaded_world(&mut a, |_| ()).unwrap();
            reset_loaded_world(&mut b, |_| ()).unwrap();
            compare(body(&a).1, body(&b).1);
        }
        for engine in [PhysicsEngine::Rapier, PhysicsEngine::Tpe] {
            for xml in [&auto, &explicit] {
                assert!(matches!(
                    load(xml, engine),
                    Err(LoadError::Unsupported {
                        feature: "offset collision pose",
                        ..
                    })
                ));
            }
        }
    }
}

struct Included(RefCell<Vec<(String, String)>>);
impl ResourceResolver for Included {
    fn resolve(&self, uri: &str, parent: &str) -> Result<Resource, String> {
        self.0.borrow_mut().push((uri.into(), parent.into()));
        assert_eq!((uri, parent), ("model://fixture", "file:///r6/world.sdf"));
        Ok(Resource {
            canonical_uri: "file:///r6/model.sdf".into(),
            xml: format!("<sdf version='1.12'>{MODEL}</sdf>"),
        })
    }
}
fn included(params: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='w'><include><uri>model://fixture</uri><name>placed</name><experimental:params>{params}</experimental:params></include></world></sdf>"
    )
}
#[test]
fn resolved_include_custom_sensors_keep_includer_source_and_remain_unsupported() {
    let resources = Included(RefCell::default());
    let empty = included("");
    let parsed = sdformat::load_str(&empty, "file:///r6/world.sdf", &resources).unwrap();
    assert!(parsed.worlds[0].models[0].links[0].sensors.is_empty());
    assert_eq!(
        parsed.worlds[0].models[0].links[0].source.uri,
        "file:///r6/model.sdf"
    );
    for engine in [
        PhysicsEngine::Rapier,
        PhysicsEngine::MultiFidelity,
        PhysicsEngine::Tpe,
    ] {
        let mut sim =
            load_world_with_sdf_step(&empty, "file:///r6/world.sdf", "w", &resources, engine)
                .unwrap();
        sim.step_exact(1).unwrap();
        assert_eq!(sim.elapsed(), Duration::from_millis(1));
    }
    let xml = included(
        "\n<sensor element_id='body' action='add' name='probe' type='custom' gz:type='future'><topic>/future</topic></sensor>\n",
    );
    let parsed = sdformat::load_str(&xml, "file:///r6/world.sdf", &resources).unwrap();
    let link = &parsed.worlds[0].models[0].links[0];
    let sensor = &link.sensors[0];
    assert_eq!(link.source.uri, "file:///r6/model.sdf");
    assert_eq!(sensor.kind, "custom");
    assert_eq!(sensor.topic, "/future");
    assert_eq!(
        sensor.custom().unwrap().custom_type.as_deref(),
        Some("future")
    );
    assert_eq!(
        (
            sensor.source.uri.as_str(),
            sensor.source.line,
            sensor.source.column
        ),
        ("file:///r6/world.sdf", 2, 1)
    );
    assert!(sensor.extensions.is_empty() && sensor.plugins.is_empty());
    for engine in [
        PhysicsEngine::Rapier,
        PhysicsEngine::MultiFidelity,
        PhysicsEngine::Tpe,
    ] {
        assert!(
            matches!(load_world_with_sdf_step(&xml,"file:///r6/world.sdf","w",&resources,engine),Err(LoadError::Unsupported{entity,feature:"non-IMU sensors"}) if entity=="w::placed::body::probe")
        );
    }
    assert!(
        resources
            .0
            .borrow()
            .iter()
            .all(|(uri, parent)| uri == "model://fixture" && parent == "file:///r6/world.sdf")
    );
    assert_eq!(resources.0.borrow().len(), 8);
}
