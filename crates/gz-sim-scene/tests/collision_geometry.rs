// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    CollisionGeometry, EntityKind, Name, PhysicsEngine, WorldPose, load_world_with_sdf_step,
    prepare_model_template, remove_model, reset_loaded_world, spawn_model_template,
};
use sdformat::{Geometry, NoResources};
use std::sync::Arc;

const XML: &str = "<sdf version='1.12'><world name='w'><gravity>0 0 0</gravity><model name='box'><link name='body'><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='c'><geometry><box><size>1 2 3</size></box></geometry></collision><visual name='v'><geometry><sphere><radius>9</radius></sphere></geometry></visual></link></model><model name='pair'><static>true</static><link name='body'><collision name='a'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision><collision name='b'><pose>3 0 0 0 0 0</pose><geometry><box><size>4 5 6</size></box></geometry></collision></link></model></world></sdf>";

fn load() -> Simulation {
    let engine = PhysicsEngine::MultiFidelity;
    load_world_with_sdf_step(XML, "shapes.sdf", "w", &NoResources, engine).unwrap()
}

/// Every entity that has a collision shape, by name.
fn shapes(sim: &Simulation) -> Vec<(String, EntityKind, Geometry)> {
    let mut found: Vec<_> = sim
        .world()
        .iter_entities()
        .filter_map(|e| {
            Some((
                e.get::<Name>()?.0.clone(),
                *e.get::<EntityKind>()?,
                Geometry::clone(&e.get::<CollisionGeometry>()?.0),
            ))
        })
        .collect();
    found.sort_by(|a, b| a.0.cmp(&b.0));
    found
}

fn declared() -> Vec<(String, EntityKind, Geometry)> {
    [
        ("w::box::body::c", Geometry::Box { size: [1., 2., 3.] }),
        ("w::pair::body::a", Geometry::Sphere { radius: 0.5 }),
        ("w::pair::body::b", Geometry::Box { size: [4., 5., 6.] }),
    ]
    .map(|(name, shape)| (name.into(), EntityKind::Collision, shape))
    .into()
}

fn id(sim: &Simulation, name: &str) -> u64 {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .and_then(|e| e.get::<EntityId>())
        .unwrap()
        .get()
}

#[test]
fn each_collision_holds_the_shape_it_declares() {
    assert_eq!(shapes(&load()), declared());
}

#[test]
fn reset_brings_back_replaced_and_removed_shapes() {
    let mut sim = load();
    let collision = entity_by_id(sim.world(), id(&sim, "w::pair::body::b")).unwrap();
    sim.world_mut()
        .entity_mut(collision)
        .insert(CollisionGeometry(Arc::new(Geometry::Sphere { radius: 7. })));
    let removed = id(&sim, "w::box");
    remove_model(&mut sim, removed).unwrap();
    assert_eq!(shapes(&sim).len(), 2);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(shapes(&sim), declared());
}

#[test]
fn a_spawned_clone_has_its_models_shape() {
    let mut sim = load();
    let parsed = sdformat::load_str(XML, "shapes.sdf", &NoResources).unwrap();
    let template = prepare_model_template(&sim, &parsed, &parsed.worlds[0].models[0]).unwrap();
    let pose = WorldPose {
        translation: [20., 0., 0.],
        rotation: [0., 0., 0., 1.],
    };
    spawn_model_template(&mut sim, &template, pose).unwrap();
    let cloned: Vec<_> = shapes(&sim)
        .into_iter()
        .filter(|shape| !declared().contains(shape))
        .map(|(_, kind, shape)| (kind, shape))
        .collect();
    assert_eq!(
        cloned,
        [(EntityKind::Collision, Geometry::Box { size: [1., 2., 3.] })]
    );
}
