// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    EntityKind, JointDefinition, LoadError, Name, PhysicsEngine, Velocity, WorldLoadOptions,
    WorldPhysics, WorldPose, WorldRuntimeOptions, load_urdf_world, load_urdf_world_with_runtime,
    load_world_with_sdf_step, remove_model, reset_loaded_world,
};
use sdformat::{ErrorCode, NoResources, Resource, ResourceResolver};
use std::{
    sync::atomic::{AtomicUsize, Ordering},
    time::Duration,
};

const BODY: &str = include_str!("fixtures/r3_body.urdf");
const HINGE: &str = include_str!("fixtures/r3_continuous.urdf");

fn options(engine: PhysicsEngine) -> WorldLoadOptions<'static> {
    WorldLoadOptions {
        engine,
        step: None,
        noise_seed: [0; 32],
        gpu_worker: None,
    }
}

fn state(sim: &Simulation, name: &str) -> (u64, [f64; 3], [f64; 4], [f64; 3]) {
    let entity = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap();
    let pose = entity.get::<WorldPose>().unwrap();
    (
        entity.get::<EntityId>().unwrap().get(),
        pose.translation,
        pose.rotation,
        entity.get::<Velocity>().unwrap().linear,
    )
}

#[test]
fn explicit_body_obeys_cpu_physics_and_restores_identity_motion_after_reset() {
    for engine in [
        PhysicsEngine::Rapier,
        PhysicsEngine::MultiFidelity,
        PhysicsEngine::Tpe,
    ] {
        let mut sim =
            load_urdf_world(BODY, "body.urdf", "custom", &NoResources, options(engine)).unwrap();
        let initial = state(&sim, "custom::body_robot::body");
        assert_eq!(initial.1, [0.; 3]);
        assert_eq!(sim.world().resource::<WorldPhysics>().step_override, None);
        sim.step_exact(10).unwrap();
        assert_eq!(sim.elapsed(), Duration::from_millis(10));
        let advanced = state(&sim, "custom::body_robot::body");
        assert_eq!(advanced.1[0..2], [0., 0.]);
        if engine == PhysicsEngine::Tpe {
            assert_eq!(advanced, initial);
        } else {
            assert!(advanced.1[2] < 0.);
            assert!((advanced.3[2] + 0.098).abs() < 1e-10);
        }
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        assert_eq!(sim.elapsed(), Duration::ZERO);
        assert_eq!(state(&sim, "custom::body_robot::body"), initial);
        sim.step_exact(10).unwrap();
        assert_eq!(state(&sim, "custom::body_robot::body"), advanced);
        let model = sim
            .world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "custom::body_robot"))
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        assert!(remove_model(&mut sim, model).unwrap().contains(&initial.0));
        assert!(
            !sim.world()
                .iter_entities()
                .any(|e| e.get::<EntityKind>() == Some(&EntityKind::Link))
        );
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        assert_eq!(state(&sim, "custom::body_robot::body"), initial);
    }
}

#[test]
fn explicit_continuous_joint_preserves_frames_step_override_and_reset() {
    let mut selected = options(PhysicsEngine::Rapier);
    selected.step = Some(Duration::from_millis(2));
    let mut sim = load_urdf_world_with_runtime(
        HINGE,
        "hinge.urdf",
        "default",
        &NoResources,
        selected,
        WorldRuntimeOptions::default(),
    )
    .unwrap();
    let initial_parent = state(&sim, "default::hinged_robot::parent");
    let initial_child = state(&sim, "default::hinged_robot::child");
    assert_eq!(initial_parent.1, [0.; 3]);
    assert_eq!(initial_child.1, [0., 0., 2.]);
    let joint = sim
        .world()
        .iter_entities()
        .find_map(|e| e.get::<JointDefinition>())
        .unwrap();
    assert_eq!(joint.0.parent, "parent");
    assert_eq!(joint.0.child, "child");
    assert_eq!(joint.0.kind, sdformat::JointKind::Revolute);
    assert_eq!(joint.0.pose.relative_to, "parent");
    assert_eq!(joint.0.axis.as_ref().unwrap().xyz, [1., 0., 0.]);
    assert_eq!(
        sim.world().resource::<WorldPhysics>().step_override,
        selected.step
    );
    sim.step_exact(3).unwrap();
    assert_eq!(sim.elapsed(), Duration::from_millis(6));
    let parent = state(&sim, "default::hinged_robot::parent");
    let child = state(&sim, "default::hinged_robot::child");
    assert!(parent.1[2] < initial_parent.1[2]);
    assert!((child.1[2] - parent.1[2] - 2.).abs() < 1e-10);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(state(&sim, "default::hinged_robot::parent"), initial_parent);
    assert_eq!(state(&sim, "default::hinged_robot::child"), initial_child);
    sim.step_exact(3).unwrap();
    assert_eq!(state(&sim, "default::hinged_robot::parent"), parent);
    assert_eq!(state(&sim, "default::hinged_robot::child"), child);
}

#[test]
fn existing_backend_and_runtime_guards_apply_after_conversion() {
    assert!(matches!(
        load_urdf_world(
            HINGE,
            "hinge.urdf",
            "default",
            &NoResources,
            options(PhysicsEngine::Tpe)
        ),
        Err(LoadError::Unsupported {
            feature: "TPE joints",
            ..
        })
    ));
    for (extra, expected) in [
        ("<limit effort='0' velocity='0'/>", "joint limits"),
        ("<dynamics damping='0.1' friction='0.2'/>", "joint dynamics"),
    ] {
        let xml = HINGE.replace("</joint>", &format!("{extra}</joint>"));
        assert!(
            matches!(load_urdf_world(&xml, "guard.urdf", "default", &NoResources,
            options(PhysicsEngine::Rapier)), Err(LoadError::Unsupported { feature, .. }) if feature == expected)
        );
    }
    assert!(matches!(
        load_urdf_world_with_runtime(
            BODY,
            "body.urdf",
            "default",
            &NoResources,
            options(PhysicsEngine::Rapier),
            WorldRuntimeOptions {
                stiff_static_contacts: true,
                ..Default::default()
            }
        ),
        Err(LoadError::Unsupported {
            feature: "stiff static contacts require local multi-fidelity physics",
            ..
        })
    ));
    assert!(matches!(
        load_urdf_world(
            BODY,
            "body.urdf",
            "default",
            &NoResources,
            options(PhysicsEngine::GpuBatch)
        ),
        Err(LoadError::Unsupported {
            feature: "URDF loading supports CPU physics engines only",
            ..
        })
    ));
}

/// A mast fixed on a base, with an arm hinged to each.
#[test]
fn a_robot_with_branches_and_a_fixed_joint_loads_and_moves_as_one() {
    let link = |name: &str| {
        format!(
            "<link name='{name}'><inertial><mass value='1'/><inertia ixx='0.1' iyy='0.1' izz='0.1' \
             ixy='0' ixz='0' iyz='0'/></inertial><collision><geometry><sphere radius='0.1'/>\
             </geometry></collision></link>"
        )
    };
    let joint = |kind: &str, parent: &str, child: &str, xyz: &str| {
        format!(
            "<joint name='{child}_joint' type='{kind}'><parent link='{parent}'/>\
             <child link='{child}'/><origin xyz='{xyz}'/><axis xyz='0 0 1'/></joint>"
        )
    };
    let xml = [
        "<robot name='tree'>".to_owned(),
        ["base", "mast", "low", "high"].map(link).concat(),
        joint("fixed", "base", "mast", "0 0 1"),
        joint("continuous", "base", "low", "1 0 0"),
        joint("continuous", "mast", "high", "0 1 0.5"),
        "</robot>".to_owned(),
    ]
    .concat();
    let options = options(PhysicsEngine::MultiFidelity);
    let mut sim = load_urdf_world(&xml, "tree.urdf", "default", &NoResources, options).unwrap();
    let names = |sim: &Simulation, kind: EntityKind| {
        let mut names: Vec<_> = sim
            .world()
            .iter_entities()
            .filter(|e| e.get::<EntityKind>() == Some(&kind))
            .map(|e| e.get::<Name>().unwrap().0.clone())
            .collect();
        names.sort();
        names
    };
    // The mast is part of the base, and what hangs on it stays where it was.
    assert_eq!(
        names(&sim, EntityKind::Link),
        ["base", "high", "low"].map(|name| format!("default::tree::{name}"))
    );
    assert_eq!(
        names(&sim, EntityKind::Joint),
        ["high_joint", "low_joint"].map(|name| format!("default::tree::{name}"))
    );
    let high = |sim: &Simulation| state(sim, "default::tree::high").1;
    assert_eq!(high(&sim), [0.0, 1.0, 1.5]);
    assert_eq!(state(&sim, "default::tree::low").1, [1.0, 0.0, 0.0]);
    sim.step_exact(100).unwrap();
    let fallen = high(&sim);
    assert!(
        (fallen[2] - 1.5 + 0.5 * 9.8 * 0.01).abs() < 1e-3,
        "{fallen:?}"
    );
    assert!((fallen[1] - 1.0).abs() < 1e-3, "{fallen:?}");
}

struct NoIo(AtomicUsize);
impl ResourceResolver for NoIo {
    fn resolve(&self, _: &str, _: &str) -> Result<Resource, String> {
        self.0.fetch_add(1, Ordering::Relaxed);
        Err("URDF must not resolve resources".into())
    }
}

#[test]
fn malformed_extensions_topology_and_resource_references_fail_without_io() {
    let resolver = NoIo(AtomicUsize::new(0));
    let cases = [
        BODY.replace("value=\"1\"", "value=\"NaN\""),
        BODY.replace("</robot>", "<include><uri>model://other</uri></include></robot>"),
        BODY.replace("</robot>", "<plugin name='custom' filename='custom'/></robot>"),
        HINGE.replace("type=\"continuous\"", "type=\"hinge\""),
        HINGE.replace("link=\"child\"", "link=\"missing\""),
        "<!DOCTYPE robot [<!ENTITY file SYSTEM 'file:///must-not-read'>]><robot name='r'>&file;</robot>".into(),
    ];
    let not_local = "must be a local SDF file";
    for (uri, expected) in [
        ("file:///must-not-read", not_local),
        ("package://robot/shape.stl", "no resource path has"),
        ("https://example.invalid/shape.stl", not_local),
    ] {
        let mesh = format!("<mesh filename='{uri}'/>");
        let xml = BODY.replace("<sphere radius=\"0.2\"/>", &mesh);
        let options = options(PhysicsEngine::Rapier);
        let refused = load_urdf_world(&xml, "invalid.urdf", "default", &resolver, options);
        let why = refused.err().expect("a mesh of no local file").to_string();
        assert!(why.contains(expected), "{why}");
    }
    for xml in cases {
        assert!(
            matches!(load_urdf_world(&xml, "invalid.urdf", "default", &resolver,
            options(PhysicsEngine::Rapier)), Err(LoadError::Sdf(d)) if d.source.uri == "invalid.urdf")
        );
    }
    let escaped = load_urdf_world(
        BODY,
        "body.urdf",
        "lab & \"north\"",
        &resolver,
        options(PhysicsEngine::Rapier),
    )
    .unwrap();
    assert_eq!(
        state(&escaped, "lab & \"north\"::body_robot::body").1,
        [0.; 3]
    );
    assert!(
        matches!(load_urdf_world(BODY, "body.urdf", "bad::scope", &resolver,
        options(PhysicsEngine::Rapier)), Err(LoadError::Sdf(d))
        if d.source.uri == "generated:urdf-to-sdf:body.urdf")
    );
    assert_eq!(resolver.0.load(Ordering::Relaxed), 0);
}

#[test]
fn explicit_conversion_does_not_change_ordinary_sdf_admission() {
    assert!(
        matches!(load_world_with_sdf_step(BODY, "body.urdf", "default", &NoResources,
        PhysicsEngine::Rapier), Err(LoadError::Sdf(d)) if d.code == ErrorCode::Xml)
    );
    assert!(
        matches!(load_urdf_world("<sdf version='1.12'><world name='default'/></sdf>",
        "world.sdf", "default", &NoResources, options(PhysicsEngine::Rapier)),
        Err(LoadError::Sdf(d)) if d.code == ErrorCode::Xml)
    );
}
