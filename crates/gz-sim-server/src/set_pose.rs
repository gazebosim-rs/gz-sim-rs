// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! `/world/<name>/set_pose` and `/world/<name>/set_pose_vector`, upstream's
//! UserCommands services. Unlike upstream, a reply says whether the pose was set.
use crate::Input;
use crate::{Error, Server, world_io::ControlRequest};
use bevy_ecs::hierarchy::ChildOf;
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{Pose, PoseV},
    prost::Message,
};
use gz_sim_scene::{EntityKind, LocalName, ModelState};
use std::sync::mpsc;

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
        match self.single.try_recv() {
            Ok(request) => {
                let pose = Pose::decode(request.payload.as_slice()).ok();
                return Ok(Some((request, pose.map(|pose| vec![pose]))));
            }
            Err(mpsc::TryRecvError::Disconnected) => return Err(Error::WorldClosed),
            Err(mpsc::TryRecvError::Empty) => {}
        }
        match self.vector.try_recv() {
            Ok(request) => {
                let poses = PoseV::decode(request.payload.as_slice()).ok();
                Ok(Some((request, poses.map(|poses| poses.pose))))
            }
            Err(mpsc::TryRecvError::Disconnected) => Err(Error::WorldClosed),
            Err(mpsc::TryRecvError::Empty) => Ok(None),
        }
    }
}

impl Server {
    pub(super) fn poll_set_pose(&mut self) -> Result<(), Error> {
        for _ in 0..self.command_budget.get() {
            let Some((request, poses)) = self.pose_requests.next()? else {
                break;
            };
            // As upstream, the poses before one that cannot be set stay set.
            let set = poses.is_some_and(|poses| poses.iter().all(|pose| self.set_pose(pose)));
            if !set {
                self.counters.pose_requests_rejected += 1;
            }
            if self.world_io.reply_boolean(request, set).is_err() {
                self.counters.response_failures += 1;
            }
        }
        Ok(())
    }

    /// Put the model `pose` names there.
    fn set_pose(&mut self, pose: &Pose) -> bool {
        let Some(model) = target(&self.simulation, pose) else {
            return false;
        };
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

    /// Put a model at a pose, moving as it moves now.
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
        if self.set_model_state(model, state).is_err() {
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

/// The model `pose` names: by id if it has one, or else by its name in the world.
fn target(sim: &Simulation, pose: &Pose) -> Option<u64> {
    if pose.id != 0 {
        return Some(pose.id.into());
    }
    let world = sim.world();
    let mut named = world.iter_entities().filter(|entity| {
        entity.get::<EntityKind>() == Some(&EntityKind::Model)
            && entity.get::<LocalName>().is_some_and(|n| n.0 == pose.name)
            && entity.get::<ChildOf>().is_some_and(|parent| {
                world.get::<EntityKind>(parent.parent()) == Some(&EntityKind::World)
            })
    });
    let model = named.next()?;
    named
        .next()
        .is_none()
        .then_some(model.get::<EntityId>()?.get())
}

#[cfg(test)]
#[path = "../tests/private/set_pose.rs"]
mod tests;
