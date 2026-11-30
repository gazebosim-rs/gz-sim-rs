// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::MotionColumns;
use std::collections::BTreeMap;

#[derive(Component)]
#[component(storage = "SparseSet")]
struct Hidden;

#[derive(Component)]
struct Tag;

fn pose(n: f64) -> WorldPose {
    WorldPose {
        translation: [n, -0.0, f64::from_bits(1)],
        rotation: [0.1, 0.2, -0.5, 0.8],
    }
}
fn pose_bits(p: &WorldPose) -> [u64; 7] {
    let [x, y, z] = p.translation;
    let [qx, qy, qz, qw] = p.rotation;
    [x, y, z, qx, qy, qz, qw].map(f64::to_bits)
}
fn velocity_bits(v: &Velocity) -> [u64; 6] {
    let [x, y, z] = v.linear;
    let [a, b, c] = v.angular;
    [x, y, z, a, b, c].map(f64::to_bits)
}

#[derive(Default, Debug, PartialEq, Eq)]
struct Rows {
    poses: BTreeMap<Entity, (u64, [u64; 7], [u64; 7])>,
    twists: BTreeMap<Entity, [u64; 6]>,
}

fn check(reader: &mut MotionColumns, world: &mut World) -> (Rows, usize) {
    let mut reference = Rows::default();
    for (e, id, w, l) in world
        .query::<(Entity, &EntityId, &WorldPose, &LocalPose)>()
        .iter(world)
    {
        reference
            .poses
            .insert(e, (id.get(), pose_bits(w), pose_bits(&l.0)));
    }
    for (e, v) in world.query::<(Entity, &Velocity)>().iter(world) {
        reference.twists.insert(e, velocity_bits(v));
    }
    let mut actual = Rows::default();
    let mut widest = 0;
    reader.visit_poses(world, |es, ids, ws, ls| {
        assert_eq!(
            (es.len(), ids.len(), ws.len()),
            (ls.len(), ls.len(), ls.len())
        );
        widest = widest.max(es.len());
        for i in 0..es.len() {
            assert!(
                actual
                    .poses
                    .insert(
                        es[i],
                        (ids[i].get(), pose_bits(&ws[i]), pose_bits(&ls[i].0))
                    )
                    .is_none()
            );
        }
    });
    reader.visit_velocities(world, |es, vs| {
        assert_eq!(es.len(), vs.len());
        for (e, v) in es.iter().zip(vs) {
            assert!(actual.twists.insert(*e, velocity_bits(v)).is_none());
        }
    });
    assert_eq!(reference, actual);
    let mut scalar = motion_read::Scalar::new(world);
    assert_eq!(motion_read::bulk(reader, world), scalar.read(world));
    (actual, widest)
}

#[test]
fn edits_fragmentation_reparenting_and_sparse_filters_keep_identity_and_bits() {
    for sparse in [false, true] {
        let mut world = World::new();
        if sparse {
            world.register_disabling_component::<Hidden>();
        }
        let mut reader = MotionColumns::new(&mut world);
        assert_eq!(check(&mut reader, &mut world).0, Rows::default());
        let mut entities = Vec::new();
        let v = Velocity {
            linear: [1.0, -0.0, f64::from_bits(1)],
            angular: [0.1, 0.2, 0.3],
        };
        for i in 0..64 {
            let e = world
                .spawn((pose(i as f64), LocalPose(pose(i as f64 + 0.5)), v))
                .id();
            gz_sim_core::assign_id(&mut world, e).unwrap();
            if i % 3 == 0 {
                world.entity_mut(e).insert(Tag);
            }
            if i % 5 == 0 {
                world.entity_mut(e).insert(Hidden);
            }
            entities.push(e);
        }
        let velocity_only = world.spawn(v).id();
        let no_local = world.spawn((pose(65.), v)).id();
        gz_sim_core::assign_id(&mut world, no_local).unwrap();
        let unindexed = world.spawn((pose(-2.), LocalPose(pose(1.)), v)).id();
        let (rows, chunk) = check(&mut reader, &mut world);
        assert_eq!(rows.poses.len(), if sparse { 51 } else { 64 });
        assert!(rows.twists.contains_key(&velocity_only));
        assert!(rows.twists.contains_key(&unindexed));
        assert!(!rows.poses.contains_key(&no_local));
        assert_eq!(chunk == 1, sparse);
        let e = entities[1];
        let parent = entities[2];
        world
            .entity_mut(e)
            .insert((ChildOf(parent), Tag, LocalPose(pose(-0.0))));
        world.entity_mut(e).get_mut::<WorldPose>().unwrap().rotation[0] =
            f64::from_bits(0x7ff8000000000015);
        let change = world
            .entity(e)
            .get_ref::<WorldPose>()
            .unwrap()
            .last_changed();
        let old_id = rows.poses[&e].0;
        let (moved, _) = check(&mut reader, &mut world);
        assert_eq!(
            world
                .entity(e)
                .get_ref::<WorldPose>()
                .unwrap()
                .last_changed(),
            change
        );
        assert_eq!(moved.poses[&e].0, old_id);
        assert_ne!(rows.poses[&e], moved.poses[&e]);
        world.entity_mut(e).remove::<Velocity>();
        world.despawn(no_local);
        world
            .entity_mut(entities[3])
            .insert(bevy_ecs::entity_disabling::Disabled);
        let replacement = world.spawn((pose(42.), LocalPose(pose(40.)), v)).id();
        let new_id = gz_sim_core::assign_id(&mut world, replacement).unwrap();
        let (final_rows, _) = check(&mut reader, &mut world);
        assert_eq!(final_rows.poses[&replacement].0, new_id);
        assert!(!final_rows.poses.contains_key(&entities[3]));
        assert!(!final_rows.twists.contains_key(&e));
        assert!(!final_rows.twists.contains_key(&no_local));
    }
}

#[test]
fn live_warehouse_rows_match_after_paused_removal_and_loaded_reset() {
    let mut sim = fleet::grid_scene(974, false, 32, true, true).unwrap();
    let mut reader = MotionColumns::new(sim.world_mut());
    sim.step_exact(1).unwrap();
    let (initial, _) = check(&mut reader, sim.world_mut());
    let model = sim
        .world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == "default::deck_1"))
        .unwrap()
        .get::<EntityId>()
        .unwrap()
        .get();
    sim.set_paused(true);
    let before = sim.elapsed();
    let removed = gz_sim_scene::remove_model(&mut sim, model).unwrap();
    sim.tick().unwrap();
    assert_eq!(before, sim.elapsed());
    let (retired, _) = check(&mut reader, sim.world_mut());
    assert!(
        removed
            .iter()
            .all(|id| retired.poses.values().all(|v| &v.0 != id))
    );
    gz_sim_scene::reset_loaded_world(&mut sim, |_| ()).unwrap();
    sim.step_exact(1).unwrap();
    let (restored, _) = check(&mut reader, sim.world_mut());
    let ordered = |data: Rows| {
        data.poses
            .into_values()
            .map(|(id, w, l)| (id, (w, l)))
            .collect::<BTreeMap<_, _>>()
    };
    assert_eq!(ordered(initial), ordered(restored));
}

#[test]
fn published_attached_pose_tracks_edited_parent_and_local_offset() {
    let mut sim = fleet::grid_scene(32, false, 8, true, true).unwrap();
    let named = |name: &str| {
        sim.world()
            .iter_entities()
            .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
            .unwrap()
            .id()
    };
    let visual = named("default::deck_1::body::visual");
    let owner = named("default::deck_7::body");
    let original = named("default::deck_1::body");
    let mut reader = MotionColumns::new(sim.world_mut());
    let offset = [0.375, 0.25, -0.125];
    sim.world_mut()
        .get_mut::<LocalPose>(visual)
        .unwrap()
        .0
        .translation = offset;
    for parent in [owner, original] {
        sim.world_mut().entity_mut(visual).insert(ChildOf(parent));
        sim.step_exact(1).unwrap();
        let parent_pos = sim.world().get::<WorldPose>(parent).unwrap().translation;
        let expected =
            std::array::from_fn::<_, 3, _>(|axis| (parent_pos[axis] + offset[axis]).to_bits());
        let (rows, _) = check(&mut reader, sim.world_mut());
        assert_eq!(rows.poses[&visual].1[..3], expected);
        assert_eq!(rows.poses[&visual].2[..3], offset.map(f64::to_bits));
    }
}

/// On each advancing clock both readers consume the same world. Alternating
/// their order gives both modes the first and second pass over the same cache.
#[test]
#[ignore = "100,000-deck release benchmark"]
fn compare_reader_cost_on_the_same_live_world() {
    let mut sim = fleet::grid_scene(100_000, false, 317, true, true).unwrap();
    sim.world_mut().insert_resource(GateReadings {
        swept: true,
        ..Default::default()
    });
    sim.add_systems(Phase::Publish, sample_gates);
    let mut scalar = motion_read::Scalar::new(sim.world_mut());
    let mut columns = MotionColumns::new(sim.world_mut());
    let mut samples = Vec::new();
    fn timed<T>(work: impl FnOnce() -> T) -> (T, u64) {
        let start = Instant::now();
        let result = work();
        (result, start.elapsed().as_nanos() as u64)
    }
    for tick in 1..=260 {
        sim.step_exact(1).unwrap();
        let world = sim.world();
        let (ordinary, bulk) = if tick % 2 == 0 {
            let ordinary = timed(|| scalar.read(world));
            (ordinary, timed(|| motion_read::bulk(&mut columns, world)))
        } else {
            let bulk = timed(|| motion_read::bulk(&mut columns, world));
            (timed(|| scalar.read(world)), bulk)
        };
        assert_eq!(ordinary.0, bulk.0);
        if tick > 20 {
            samples.push([tick, ordinary.1, bulk.1]);
        }
    }
    println!(
        "{}",
        json!({"columns":["tick","ordinary_ns","bulk_ns"],"ordinary_first":"even tick","samples":samples})
    );
}
