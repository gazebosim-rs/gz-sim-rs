// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! R6 consumer controls, held until the qualified producer revision is pinned.
use glam::{DQuat, DVec3, EulerRot};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    EntityKind, JointDefinition, JointSample, LoadError, Name, PhysicsEngine, Velocity,
    WorldLoadOptions, WorldPose, load_urdf_world, load_world_with_sdf_step, remove_model,
    reset_loaded_world,
};
use sdformat::{NoResources, Resource, ResourceResolver};
use std::{
    sync::atomic::{AtomicUsize, Ordering},
    time::Duration,
};

const TREE: &str = include_str!("fixtures/r6_tree.urdf");
fn options(engine: PhysicsEngine) -> WorldLoadOptions<'static> {
    WorldLoadOptions {
        engine,
        step: Some(Duration::from_millis(2)),
        noise_seed: [0; 32],
        gpu_worker: None,
    }
}
fn transform(xyz: [f64; 3], rpy: [f64; 3]) -> (DVec3, DQuat) {
    (
        DVec3::from_array(xyz),
        DQuat::from_euler(EulerRot::ZYX, rpy[2], rpy[1], rpy[0]),
    )
}
fn compose(a: (DVec3, DQuat), b: (DVec3, DQuat)) -> (DVec3, DQuat) {
    (a.0 + a.1 * b.0, a.1 * b.1)
}
fn entity(sim: &Simulation, name: &str) -> bevy_ecs::entity::Entity {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap()
        .id()
}
fn pose(sim: &Simulation, name: &str, expected: (DVec3, DQuat)) {
    let actual = sim.world().get::<WorldPose>(entity(sim, name)).unwrap();
    assert!(
        DVec3::from_array(actual.translation).distance(expected.0) < 1e-12,
        "{name}: {actual:?}"
    );
    let q = DQuat::from_array(actual.rotation);
    assert!(
        (q - expected.1).length() < 1e-12 || (q + expected.1).length() < 1e-12,
        "{name}: {actual:?}"
    );
}
fn links(sim: &Simulation) -> Vec<(String, u64, WorldPose, Velocity)> {
    let mut values: Vec<_> = sim
        .world()
        .iter_entities()
        .filter(|e| e.get::<EntityKind>() == Some(&EntityKind::Link))
        .map(|e| {
            (
                e.get::<Name>().unwrap().0.clone(),
                e.get::<EntityId>().unwrap().get(),
                *e.get::<WorldPose>().unwrap(),
                *e.get::<Velocity>().unwrap(),
            )
        })
        .collect();
    values.sort_by(|a, b| a.0.cmp(&b.0));
    values
}
fn same(a: &[(String, u64, WorldPose, Velocity)], b: &[(String, u64, WorldPose, Velocity)]) {
    assert_eq!(a.len(), b.len());
    for (a, b) in a.iter().zip(b) {
        assert_eq!((&a.0, a.1), (&b.0, b.1));
        for (x, y) in
            a.2.translation
                .into_iter()
                .chain(a.2.rotation)
                .chain(a.3.linear)
                .chain(a.3.angular)
                .zip(
                    b.2.translation
                        .into_iter()
                        .chain(b.2.rotation)
                        .chain(b.3.linear)
                        .chain(b.3.angular),
                )
        {
            assert!((x - y).abs() < 1e-11, "{a:?} vs {b:?}");
        }
    }
}

#[test]
fn root_last_branched_tree_keeps_composed_frames_motion_and_loaded_reset() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let mut sim =
            load_urdf_world(TREE, "tree.urdf", "lab", &NoResources, options(engine)).unwrap();
        let mid = transform([1., 2., 3.], [0.3, -0.2, 0.4]);
        let tip = compose(mid, transform([-0.4, 0.5, 0.7], [-0.5, 0.6, -0.1]));
        pose(&sim, "lab::tree::base", transform([0.; 3], [0.; 3]));
        pose(&sim, "lab::tree::mid", mid);
        pose(&sim, "lab::tree::tip", tip);
        pose(
            &sim,
            "lab::tree::side",
            transform([2., -1., 0.2], [0.2, 0.1, -0.3]),
        );
        pose(
            &sim,
            "lab::tree::tip::tip_fixed_joint_lump__marker_visual",
            compose(tip, transform([0.2, -0.1, 0.3], [0.1, 0.2, -0.3])),
        );
        let definitions: Vec<_> = sim
            .world()
            .iter_entities()
            .filter_map(|e| e.get::<JointDefinition>())
            .collect();
        assert_eq!(definitions.len(), 3);
        for joint in &definitions {
            assert_eq!(joint.0.pose.relative_to, joint.0.parent);
        }
        let branch = definitions.iter().find(|j| j.0.name == "branch").unwrap();
        assert!(
            DVec3::from_array(branch.0.axis.as_ref().unwrap().xyz)
                .distance(DVec3::new(0., 0.6, 0.8))
                < 1e-12
        );
        let initial = links(&sim);
        assert_eq!(initial.len(), 4);
        sim.step_exact(3).unwrap();
        assert_eq!(sim.elapsed(), Duration::from_millis(6));
        let advanced = links(&sim);
        for (before, after) in initial.iter().zip(&advanced) {
            assert!(after.2.translation[2] < before.2.translation[2]);
            assert!((after.3.linear[2] + 0.0588).abs() < 1e-9);
            assert!(after.3.angular.iter().all(|x| x.is_finite()));
        }
        assert_eq!(
            sim.world()
                .iter_entities()
                .filter_map(|e| e.get::<JointSample>())
                .filter(|s| s.time == Duration::from_millis(6)
                    && s.epoch == 0
                    && s.state.position.is_finite()
                    && s.state.velocity.is_finite())
                .count(),
            3
        );
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        same(&links(&sim), &initial);
        sim.step_exact(3).unwrap();
        same(&links(&sim), &advanced);
        let model = sim
            .world()
            .get::<EntityId>(entity(&sim, "lab::tree"))
            .unwrap()
            .get();
        remove_model(&mut sim, model).unwrap();
        assert!(links(&sim).is_empty());
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        same(&links(&sim), &initial);
    }
}

struct NoIo(AtomicUsize);
impl ResourceResolver for NoIo {
    fn resolve(&self, _: &str, _: &str) -> Result<Resource, String> {
        self.0.fetch_add(1, Ordering::Relaxed);
        Err("URDF IO forbidden".into())
    }
}
#[test]
fn supported_tree_conversion_does_not_broaden_existing_backend_or_metadata_admission() {
    let resolver = NoIo(AtomicUsize::new(0));
    for (engine, feature) in [
        (PhysicsEngine::Tpe, "TPE joints"),
        (
            PhysicsEngine::GpuBatch,
            "URDF loading supports CPU physics engines only",
        ),
    ] {
        assert!(
            matches!(load_urdf_world(TREE,"tree.urdf","lab",&resolver,options(engine)),Err(LoadError::Unsupported{feature:f,..}) if f==feature)
        );
    }
    for (extra, feature) in [
        ("<limit effort='1' velocity='2'/>", "joint limits"),
        ("<dynamics damping='0.1'/>", "joint dynamics"),
    ] {
        let xml = TREE.replacen("</joint>", &format!("{extra}</joint>"), 1);
        assert!(
            matches!(load_urdf_world(&xml,"tree.urdf","lab",&resolver,options(PhysicsEngine::Rapier)),Err(LoadError::Unsupported{feature:f,..}) if f==feature)
        );
    }
    assert!(matches!(
        load_world_with_sdf_step(TREE, "tree.urdf", "lab", &resolver, PhysicsEngine::Rapier),
        Err(LoadError::Sdf(_))
    ));
    assert_eq!(resolver.0.load(Ordering::Relaxed), 0);
}

#[test]
fn maximum_continuous_chain_constructs_every_body_and_restores_all_public_ids() {
    let mut xml = String::from("<robot name='chain'>");
    for n in (0..32).rev() {
        xml += &format!(
            "<link name='l{n}'><inertial><mass value='1'/><inertia ixx='1' ixy='0' ixz='0' iyy='1' iyz='0' izz='1'/></inertial><collision><geometry><sphere radius='0.1'/></geometry></collision></link>"
        );
    }
    for n in (1..32).rev() {
        xml += &format!(
            "<joint name='j{n}' type='continuous'><parent link='l{}'/><child link='l{n}'/><origin xyz='0 0 2'/></joint>",
            n - 1
        );
    }
    xml += "</robot>";
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        let mut sim =
            load_urdf_world(&xml, "maximum.urdf", "lab", &NoResources, options(engine)).unwrap();
        let initial = links(&sim);
        assert_eq!(initial.len(), 32);
        assert_eq!(
            sim.world()
                .iter_entities()
                .filter(|e| e.contains::<JointDefinition>())
                .count(),
            31
        );
        pose(&sim, "lab::chain::l31", transform([0., 0., 62.], [0.; 3]));
        sim.step_exact(1).unwrap();
        assert_eq!(
            sim.world()
                .iter_entities()
                .filter_map(|e| e.get::<JointSample>())
                .filter(|s| s.time == Duration::from_millis(2)
                    && s.state.position.is_finite()
                    && s.state.velocity.is_finite())
                .count(),
            31
        );
        reset_loaded_world(&mut sim, |_| ()).unwrap();
        same(&links(&sim), &initial);
    }
}
