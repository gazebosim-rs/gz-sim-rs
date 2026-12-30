// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! `/world/<name>/set_pose` and `/world/<name>/set_pose_vector`, upstream's
//! UserCommands services. Unlike upstream, a reply says whether the pose was set.
use crate::{Error, Input, Server, world_io::ControlRequest};
use bevy_ecs::hierarchy::ChildOf;
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Pose, PoseV},
    prost::Message,
};
use gz_sim_scene::{EntityKind, LocalName, ModelState, WorldPose};
use std::collections::BTreeMap;

impl Server {
    pub(super) fn poll_set_pose(&mut self) -> Result<(), Error> {
        for _ in 0..self.command_budget.get() {
            let Some(request) = ControlRequest::next(&self.pose_requests)? else {
                break;
            };
            let payload = request.payload.as_slice();
            let poses = if request.service == 0 {
                Pose::decode(payload).map(|pose| vec![pose])
            } else {
                PoseV::decode(payload).map(|poses| poses.pose)
            };
            let set = poses.is_ok_and(|poses| self.set_poses(&poses));
            if !set {
                self.counters.pose_requests_rejected += 1;
            }
            crate::removals::respond(&self.world_io, request, set, &mut self.counters);
        }
        Ok(())
    }

    /// As upstream, the poses before one that cannot be set stay set.
    fn set_poses(&mut self, poses: &[Pose]) -> bool {
        if poses.is_empty() {
            return true;
        }
        let models = targets(&self.simulation, poses);
        self.admit_world_edit().is_ok()
            && poses
                .iter()
                .zip(models)
                .all(|(pose, model)| model.is_some_and(|model| self.set_pose(model, pose)))
    }

    /// Put a model at `pose`, in a world that admits edits.
    fn set_pose(&mut self, model: u64, pose: &Pose) -> bool {
        world_pose(pose)
            .is_some_and(|pose| self.place_model(model, pose.translation, pose.rotation))
    }

    /// Put a model at a pose, moving as it moves now, in a world that admits edits.
    pub(super) fn place_model(
        &mut self,
        model: u64,
        position: [f64; 3],
        orientation: [f64; 4],
    ) -> bool {
        // Its carrier would take it back on the next step.
        if gz_sim_scene::payload_carrier(&self.simulation, model).is_some() {
            return false;
        }
        let Ok(now) = gz_sim_scene::model_state(&self.simulation, model) else {
            return false;
        };
        let state = ModelState {
            translation: position,
            rotation: orientation,
            ..now
        };
        if gz_sim_scene::set_model_state(&mut self.simulation, model, state).is_err() {
            return false;
        }
        self.counters.poses_set += 1;
        let input = Input::SetPose {
            model,
            position,
            orientation,
        };
        crate::inputs::record(&mut self.simulation, input);
        true
    }
}

/// A pose of a message, unless its orientation has no direction.
pub(super) fn world_pose(pose: &Pose) -> Option<WorldPose> {
    let rotation = match &pose.orientation {
        Some(q) => {
            let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
            if !norm.is_finite() || norm == 0.0 {
                return None;
            }
            [q.x, q.y, q.z, q.w].map(|value| value / norm)
        }
        None => [0.0, 0.0, 0.0, 1.0],
    };
    Some(WorldPose {
        translation: pose.position.as_ref().map_or([0.0; 3], |p| [p.x, p.y, p.z]),
        rotation,
    })
}

/// The models `poses` name: by id if they have one, or else by name in the world.
fn targets(sim: &Simulation, poses: &[Pose]) -> Vec<Option<u64>> {
    let world = sim.world();
    let mut named = BTreeMap::new();
    if poses.iter().any(|pose| pose.id == 0) {
        for entity in world.iter_entities() {
            if entity.get::<EntityKind>() == Some(&EntityKind::Model)
                && let Some(parent) = entity.get::<ChildOf>()
                && world.get::<EntityKind>(parent.parent()) == Some(&EntityKind::World)
                && let Some(name) = entity.get::<LocalName>()
            {
                let id = entity.get::<EntityId>().map(|id| id.get());
                // A name that two models have is no target.
                let same = named.entry(name.0.as_str());
                same.and_modify(|id| *id = None).or_insert(id);
            }
        }
    }
    let target = |pose: &Pose| match pose.id {
        0 => *named.get(pose.name.as_str())?,
        id => Some(id.into()),
    };
    poses.iter().map(target).collect()
}

#[cfg(test)]
#[path = "../tests/private/set_pose.rs"]
mod tests;
