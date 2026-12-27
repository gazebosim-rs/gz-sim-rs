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
use gz_sim_scene::{EntityKind, LocalName, ModelState};
use std::{collections::BTreeMap, sync::mpsc};

/// A request, and the poses it asks for unless it is malformed.
type Asked = (ControlRequest, Option<Vec<Pose>>);

pub(super) struct PoseRequests {
    single: mpsc::Receiver<ControlRequest>,
    vector: mpsc::Receiver<ControlRequest>,
}

impl PoseRequests {
    pub(super) fn new([single, vector]: [mpsc::Receiver<ControlRequest>; 2]) -> Self {
        Self { single, vector }
    }

    fn next(&self) -> Result<Option<Asked>, Error> {
        if let Some(request) = ControlRequest::next(&self.single)? {
            let pose = Pose::decode(request.payload.as_slice()).ok();
            return Ok(Some((request, pose.map(|pose| vec![pose]))));
        }
        Ok(ControlRequest::next(&self.vector)?.map(|request| {
            let poses = PoseV::decode(request.payload.as_slice()).ok();
            (request, poses.map(|poses| poses.pose))
        }))
    }
}

impl Server {
    pub(super) fn poll_set_pose(&mut self) -> Result<(), Error> {
        for _ in 0..self.command_budget.get() {
            let Some((request, poses)) = self.pose_requests.next()? else {
                break;
            };
            let set = poses.is_some_and(|poses| self.set_poses(&poses));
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
        let position = pose.position.as_ref().map_or([0.0; 3], |p| [p.x, p.y, p.z]);
        let rotation = pose
            .orientation
            .as_ref()
            .map_or(Some([0.0, 0.0, 0.0, 1.0]), |q| {
                let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
                (norm.is_finite() && norm > 0.0).then(|| [q.x, q.y, q.z, q.w].map(|v| v / norm))
            });
        let Some(rotation) = rotation else {
            return false;
        };
        self.place_model(model, position, rotation)
    }

    /// Put a model at a pose, moving as it moves now, in a world that admits edits.
    pub(super) fn place_model(
        &mut self,
        model: u64,
        position: [f64; 3],
        orientation: [f64; 4],
    ) -> bool {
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
