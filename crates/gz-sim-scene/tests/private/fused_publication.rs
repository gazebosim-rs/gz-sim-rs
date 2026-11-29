// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use bevy_ecs::change_detection::DetectChanges;
use std::{collections::BTreeMap, fmt::Write};

fn make_world(count: usize, ground: bool, fused: bool) -> Simulation {
    let mut xml =
        String::from("<sdf version='1.12'><world name='fixture'><gravity>0 0 -9.81</gravity>");
    for i in 0..count {
        let x = 2 * i;
        write!(xml,"<model name='m{i}'><pose>{x} 0 0.13 0.1 0.2 0.3</pose><link name='b'><pose>0 0 0.03 0.2 0.1 0</pose><inertial><pose>0.02 -0.03 0.04 0 0 0</pose><mass>0.7</mass><inertia><ixx>0.01</ixx><iyy>0.02</iyy><izz>0.02</izz></inertia></inertial><collision name='c'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision><visual name='v'><pose>0.2 0.1 0 0 0.2 0</pose><geometry><sphere><radius>0.1</radius></sphere></geometry></visual></link></model>").unwrap();
    }
    if ground {
        xml.push_str("<model name='floor'><static>true</static><link name='b'><collision name='c'><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision></link></model>");
    }
    xml.push_str("</world></sdf>");
    load_world_with_runtime(
        &xml,
        "fused.sdf",
        "fixture",
        &sdformat::NoResources,
        WorldLoadOptions {
            engine: PhysicsEngine::MultiFidelity,
            step: Some(Duration::from_millis(10)),
            noise_seed: [0; 32],
            distributed_worker: None,
        },
        WorldRuntimeOptions {
            fused_fleet_publication: fused,
            ..Default::default()
        },
    )
    .unwrap()
}

type Observation = (Vec<u64>, Vec<bool>);

fn observe(sim: &Simulation) -> BTreeMap<u64, Observation> {
    sim.world()
        .iter_entities()
        .filter_map(|e| {
            let id = e.get::<EntityId>()?.get();
            let mut bits = Vec::new();
            let mut changes = Vec::new();
            if let Some(p) = e.get_ref::<WorldPose>() {
                bits.extend(
                    p.translation
                        .into_iter()
                        .chain(p.rotation)
                        .map(f64::to_bits),
                );
                changes.push(p.is_changed());
            }
            if let Some(l) = e.get_ref::<LocalPose>() {
                bits.extend(
                    l.0.translation
                        .into_iter()
                        .chain(l.0.rotation)
                        .map(f64::to_bits),
                );
                changes.push(l.is_changed());
            }
            if let Some(v) = e.get_ref::<Velocity>() {
                bits.extend(v.linear.into_iter().chain(v.angular).map(f64::to_bits));
                changes.push(v.is_changed());
            }
            Some((id, (bits, changes)))
        })
        .collect()
}

fn advance(sims: &mut [Simulation; 2], matched: bool) {
    for sim in &mut *sims {
        sim.world_mut().clear_trackers();
        sim.step_exact(1).unwrap();
    }
    assert_eq!(sims[1].world().resource::<Published>().0, matched);
    assert_eq!(observe(&sims[0]), observe(&sims[1]));
}

#[test]
fn loose_links_and_static_contacts_match_the_ordinary_world() {
    for (count, ground, matched) in [(0, true, false), (4, true, false), (4, false, true)] {
        let mut sims = [
            make_world(count, ground, false),
            make_world(count, ground, true),
        ];
        for _ in 0..60 {
            advance(&mut sims, matched);
        }
    }
}

fn entity(sim: &Simulation, name: &str) -> Entity {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap()
        .id()
}

#[test]
fn reparent_split_tables_edit_and_restore_recompute_all_public_rows() {
    #[derive(Component)]
    struct Split;
    let mut sims = [make_world(12, false, false), make_world(12, false, true)];
    advance(&mut sims, true);
    let lookup = |sim: &Simulation| {
        (
            entity(sim, "fixture"),
            entity(sim, "fixture::m10"),
            entity(sim, "fixture::m2"),
            entity(sim, "fixture::m10::b"),
        )
    };
    let mut extras = Vec::new();
    for sim in &mut sims {
        let (root, model, other, link) = lookup(sim);
        sim.world_mut().entity_mut(model).insert(ChildOf(other));
        let stale = WorldPose {
            translation: [f64::NAN; 3],
            rotation: [f64::NAN; 4],
        };
        sim.world_mut().entity_mut(link).insert((
            LocalPose(stale),
            stale,
            Velocity {
                linear: [f64::NAN; 3],
                angular: [f64::NAN; 3],
            },
        ));
        extras.push((root, model, other, link));
    }
    advance(&mut sims, false);
    for (sim, &(root, model, _, _)) in sims.iter_mut().zip(&extras) {
        sim.world_mut()
            .entity_mut(model)
            .insert((ChildOf(root), Split));
    }
    advance(&mut sims, false);
    for (sim, &(_, model, _, link)) in sims.iter_mut().zip(&extras) {
        sim.world_mut().entity_mut(model).remove::<Split>();
        sim.world_mut().entity_mut(link).insert(Split);
    }
    advance(&mut sims, false);
    for (sim, &(_, _, _, link)) in sims.iter_mut().zip(&extras) {
        sim.world_mut().entity_mut(link).remove::<Split>();
    }
    advance(&mut sims, true);
    for (sim, &(_, _, other, link)) in sims.iter_mut().zip(&extras) {
        sim.world_mut().entity_mut(link).insert(ChildOf(other));
    }
    advance(&mut sims, false);
    let mut roots = Vec::new();
    for (sim, &(_, model, _, link)) in sims.iter_mut().zip(&extras) {
        sim.world_mut().entity_mut(link).insert(ChildOf(model));
        roots.push(
            sim.world_mut()
                .spawn(WorldPose {
                    translation: [7.; 3],
                    rotation: [0., 0., 0., 1.],
                })
                .id(),
        );
    }
    advance(&mut sims, false);
    for (sim, root) in sims.iter_mut().zip(roots) {
        sim.world_mut().despawn(root);
        let changed_anchor = entity(sim, "fixture::m8");
        let substitute = sim
            .world()
            .get::<EntityId>(entity(sim, "fixture::m9::b"))
            .unwrap()
            .get();
        sim.world_mut()
            .get_mut::<ModelAnchor>(changed_anchor)
            .unwrap()
            .link = substitute;
    }
    advance(&mut sims, false);
}

#[test]
fn parallel_partial_match_republishes_late_rows_and_preserves_change_detection() {
    let mut sims = [
        make_world(8193, false, false),
        make_world(8193, false, true),
    ];
    advance(&mut sims, true);
    for sim in &mut sims {
        let link = entity(sim, "fixture::m8100::b");
        let wrong = entity(sim, "fixture::m11");
        sim.world_mut().entity_mut(link).insert(ChildOf(wrong));
    }
    advance(&mut sims, false);
}
