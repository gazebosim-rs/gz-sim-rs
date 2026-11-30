// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use gz_sim_scene::MotionColumns;

#[derive(Default, PartialEq, Eq, Debug, serde::Serialize)]
pub(super) struct MotionSum {
    pose_rows: usize,
    twist_rows: usize,
    pose_entities: u64,
    public_ids: u64,
    absolute: u64,
    local: u64,
    twist_entities: u64,
    twists: u64,
}

fn pose_bits(p: &WorldPose) -> u64 {
    p.translation
        .iter()
        .chain(&p.rotation)
        .fold(0u64, |a, v| a.wrapping_add(v.to_bits()))
}

fn twist_bits(v: &Velocity) -> u64 {
    v.linear
        .iter()
        .chain(&v.angular)
        .fold(0u64, |a, v| a.wrapping_add(v.to_bits()))
}

// Observe every bit of every value in both benchmark modes. Independent column
// sums let the compiler vectorize the borrowed contiguous slices.
pub(super) fn bulk(reader: &mut MotionColumns, world: &World) -> MotionSum {
    let mut s = MotionSum::default();
    reader.visit_poses(world, |ents, ids, abs, local| {
        s.pose_rows += ents.len();
        for e in ents {
            s.pose_entities = s.pose_entities.wrapping_add(e.to_bits());
        }
        for id in ids {
            s.public_ids = s.public_ids.wrapping_add(id.get());
        }
        for p in abs {
            s.absolute = s.absolute.wrapping_add(pose_bits(p));
        }
        for p in local {
            s.local = s.local.wrapping_add(pose_bits(&p.0));
        }
    });
    reader.visit_velocities(world, |ents, vs| {
        s.twist_rows += ents.len();
        for e in ents {
            s.twist_entities = s.twist_entities.wrapping_add(e.to_bits());
        }
        for v in vs {
            s.twists = s.twists.wrapping_add(twist_bits(v));
        }
    });
    s
}

type PoseRows = QueryState<(
    Entity,
    &'static EntityId,
    &'static WorldPose,
    &'static LocalPose,
)>;
pub(super) struct Scalar {
    poses: PoseRows,
    twists: QueryState<(Entity, &'static Velocity)>,
}
impl Scalar {
    pub(super) fn new(world: &mut World) -> Self {
        Self {
            poses: world.query(),
            twists: world.query(),
        }
    }
    pub(super) fn read(&mut self, world: &World) -> MotionSum {
        let mut s = MotionSum::default();
        for (e, id, p, l) in self.poses.iter(world) {
            s.pose_rows += 1;
            s.pose_entities = s.pose_entities.wrapping_add(e.to_bits());
            s.public_ids = s.public_ids.wrapping_add(id.get());
            s.absolute = s.absolute.wrapping_add(pose_bits(p));
            s.local = s.local.wrapping_add(pose_bits(&l.0));
        }
        for (e, v) in self.twists.iter(world) {
            s.twist_rows += 1;
            s.twist_entities = s.twist_entities.wrapping_add(e.to_bits());
            s.twists = s.twists.wrapping_add(twist_bits(v));
        }
        s
    }
}
