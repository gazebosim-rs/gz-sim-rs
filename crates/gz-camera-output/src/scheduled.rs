// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use crate::{
    CameraOutput, CameraOutputConfig, CameraOutputError, CameraRateError, CameraRateInfo,
    CameraWriterScope, Progress, TriggeredKind,
};
use bevy_ecs::{entity::Entity, hierarchy::ChildOf};
use gz_render_scene::SnapshotError;
use gz_sim_core::{EntityId, Simulation, UpdateInfo};
use gz_sim_scene::{CameraSensor, EntityKind, LocalName, Name, SensorSchedule};
use std::time::Duration;
use zenoh::Session;

/// Application-owned cadence for the existing single-camera capture path.
///
/// All methods, including preparation, requests, pumping and retirement, belong
/// outside the simulation's critical step. They can resolve local Zenoh state,
/// spawn a supervisor or retire a process; this is not a real-time interface.
/// No ECS callback is installed. The caller prepares after load, then drops and
/// reconstructs this owner after reset, replacement or removal. A camera-free
/// world returns `None`, allocating no camera owner or declarations. The supplied
/// writer scope and session remain caller-owned shared infrastructure.
pub struct ScheduledCameraOutput {
    output: CameraOutput,
    schedule: SensorSchedule,
    epoch: u64,
    last_attempt: Option<Duration>,
    active: bool,
    authored_rate_hz: f64,
    effective_rate_hz: f64,
    rate_ancestry: Option<Vec<RateNode>>,
}

// Captured only for the RGB/depth rate APIs. Missing or malformed ancestry must not
// change any retained constructor, request or pump admission behavior.
struct RateNode {
    entity: Entity,
    id: u64,
    kind: EntityKind,
    local: String,
    scoped: String,
    parent: Option<Entity>,
}

fn rate_ancestry(sim: &Simulation, start: Entity) -> Option<Vec<RateNode>> {
    let world = sim.world();
    let mut entity = start;
    let mut nodes: Vec<RateNode> = Vec::new();
    // Every iteration visits a distinct live entity. This bounds malformed
    // hierarchies without introducing a new maximum legal nesting depth.
    for _ in 0..world.entities().len() {
        if nodes.iter().any(|node| node.entity == entity) {
            return None;
        }
        let id = world.get::<EntityId>(entity)?.get();
        let kind = *world.get::<EntityKind>(entity)?;
        let local = world.get::<LocalName>(entity)?.0.clone();
        let scoped = world.get::<Name>(entity)?.0.clone();
        let parent = world.get::<ChildOf>(entity).map(ChildOf::parent);
        if gz_sim_core::entity_by_id(world, id) != Some(entity)
            || local.is_empty()
            || local.contains("::")
            || nodes
                .last()
                .is_some_and(|child| child.scoped != format!("{scoped}::{}", child.local))
        {
            return None;
        }
        match (nodes.len(), kind) {
            (0, EntityKind::Sensor) | (1, EntityKind::Link) => {}
            (depth, EntityKind::Model) if depth >= 2 => {}
            (depth, EntityKind::World) if depth >= 3 && parent.is_none() && scoped == local => {
                nodes.push(RateNode {
                    entity,
                    id,
                    kind,
                    local,
                    scoped,
                    parent,
                });
                return Some(nodes);
            }
            _ => return None,
        }
        nodes.push(RateNode {
            entity,
            id,
            kind,
            local,
            scoped,
            parent,
        });
        entity = parent?;
    }
    None
}

impl ScheduledCameraOutput {
    /// Find zero or one loaded camera before any worker or publication setup.
    /// Multiple cameras are explicitly outside this bounded application path.
    pub fn prepare(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        config: CameraOutputConfig,
    ) -> Result<Option<Self>, CameraOutputError> {
        let mut cameras = sim
            .world()
            .iter_entities()
            .filter(|entity| entity.contains::<CameraSensor>());
        let Some(camera) = cameras.next() else {
            return Ok(None);
        };
        if cameras.next().is_some() {
            return Err(CameraOutputError::MultipleCameras);
        }
        let id = camera
            .get::<EntityId>()
            .ok_or(SnapshotError::MissingCamera(0))?
            .get();
        // Preserve legacy rate-error precedence before owned-ID extraction.
        let _ = SensorSchedule::new(
            camera
                .get::<CameraSensor>()
                .expect("selected camera")
                .0
                .update_rate,
        )?;
        Self::prepare_selected(sim, session, scope, id, config).map(Some)
    }

    /// Explicit single triggered RGB path. Legacy preparation keeps its original
    /// refusal and never owns a trigger subscription.
    pub(crate) fn prepare_triggered_rgb(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        config: CameraOutputConfig,
        trigger_key: String,
    ) -> Result<Option<Self>, CameraOutputError> {
        Self::prepare_triggered_mode(sim, session, scope, config, trigger_key, TriggeredKind::Rgb)
    }

    /// Explicit depth selection; legacy and RGB preparation keep their domains.
    pub(crate) fn prepare_triggered_depth(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        config: CameraOutputConfig,
        trigger_key: String,
    ) -> Result<Option<Self>, CameraOutputError> {
        Self::prepare_triggered_mode(
            sim,
            session,
            scope,
            config,
            trigger_key,
            TriggeredKind::Depth,
        )
    }

    fn prepare_triggered_mode(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        config: CameraOutputConfig,
        trigger_key: String,
        kind: TriggeredKind,
    ) -> Result<Option<Self>, CameraOutputError> {
        let mut cameras = sim
            .world()
            .iter_entities()
            .filter(|entity| entity.contains::<CameraSensor>());
        let Some(camera) = cameras.next() else {
            return Ok(None);
        };
        if cameras.next().is_some() {
            return Err(CameraOutputError::MultipleCameras);
        }
        let id = camera
            .get::<EntityId>()
            .ok_or(SnapshotError::MissingCamera(0))?
            .get();
        Self::prepare_selected_mode(sim, session, scope, id, config, Some((kind, trigger_key)))
            .map(Some)
    }

    /// A selected owner for the bounded application composition; legacy prepare
    /// still enforces its original zero/single contract before reaching here.
    pub(crate) fn prepare_selected(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        id: u64,
        config: CameraOutputConfig,
    ) -> Result<Self, CameraOutputError> {
        Self::prepare_selected_mode(sim, session, scope, id, config, None)
    }

    fn prepare_selected_mode(
        sim: &Simulation,
        session: &Session,
        scope: &CameraWriterScope,
        id: u64,
        config: CameraOutputConfig,
        selected_trigger: Option<(TriggeredKind, String)>,
    ) -> Result<Self, CameraOutputError> {
        let entity =
            gz_sim_core::entity_by_id(sim.world(), id).ok_or(SnapshotError::MissingCamera(id))?;
        let camera = sim
            .world()
            .get::<CameraSensor>(entity)
            .ok_or(SnapshotError::MissingCamera(id))?;
        let authored_rate_hz = camera.0.update_rate;
        let schedule = SensorSchedule::new(authored_rate_hz)?;
        let rate_ancestry = if selected_trigger.is_none()
            && camera
                .0
                .effective_type()
                .is_some_and(|kind| matches!(kind.as_str(), "camera" | "depth_camera"))
        {
            rate_ancestry(sim, entity)
        } else {
            None
        };
        let output = if let Some((kind, key)) = selected_trigger {
            match kind {
                TriggeredKind::Rgb => {
                    CameraOutput::new_triggered_rgb(sim, session, scope, id, config, key)?
                }
                TriggeredKind::Depth => {
                    CameraOutput::new_triggered_depth(sim, session, scope, id, config, key)?
                }
            }
        } else {
            CameraOutput::new(sim, session, scope, id, config)?
        };
        Ok(Self {
            output,
            schedule,
            epoch: sim.epoch(),
            last_attempt: None,
            active: true,
            authored_rate_hz,
            effective_rate_hz: authored_rate_hz,
            rate_ancestry,
        })
    }

    /// Read an existing periodic RGB owner's cadence without querying demand,
    /// advancing physics, publishing or altering worker/lifetime state.
    pub fn update_rate(&self, sim: &Simulation) -> Result<CameraRateInfo, CameraRateError> {
        self.rate_for_mode(sim, "camera")
    }

    /// Read an existing periodic depth owner's cadence without querying demand,
    /// advancing physics, publishing or altering worker/lifetime state.
    /// Stale identity, ancestry or epoch, a faulted simulation or closed session
    /// returns `OwnerInvalid`; otherwise RGB/triggered owners return `UnsupportedMode`.
    pub fn depth_update_rate(&self, sim: &Simulation) -> Result<CameraRateInfo, CameraRateError> {
        self.rate_for_mode(sim, "depth_camera")
    }

    fn rate_for_mode(
        &self,
        sim: &Simulation,
        mode: &str,
    ) -> Result<CameraRateInfo, CameraRateError> {
        if !self.binding_valid(sim) || self.output.session.is_closed() {
            return Err(CameraRateError::OwnerInvalid);
        }
        if self.output.trigger.is_some()
            || !self
                .output
                .bound_sensor
                .0
                .effective_type()
                .is_some_and(|kind| kind.as_str() == mode)
        {
            return Err(CameraRateError::UnsupportedMode);
        }
        let nodes = self
            .rate_ancestry
            .as_ref()
            .ok_or(CameraRateError::OwnerInvalid)?;
        let world = sim.world();
        if !nodes.iter().all(|node| {
            gz_sim_core::entity_by_id(world, node.id) == Some(node.entity)
                && world.get::<EntityKind>(node.entity) == Some(&node.kind)
                && world
                    .get::<LocalName>(node.entity)
                    .is_some_and(|n| n.0 == node.local)
                && world
                    .get::<Name>(node.entity)
                    .is_some_and(|n| n.0 == node.scoped)
                && world.get::<ChildOf>(node.entity).map(ChildOf::parent) == node.parent
        }) {
            return Err(CameraRateError::OwnerInvalid);
        }
        Ok(CameraRateInfo {
            authored_rate_hz: self.authored_rate_hz,
            effective_rate_hz: self.effective_rate_hz,
        })
    }

    /// Native direct SetUpdateRate semantics, without the separate service's
    /// authored-rate ceiling. Only cadence changes; the pending deadline,
    /// acquisition, last attempt, sequence, reservations and worker stay intact.
    pub fn set_update_rate(
        &mut self,
        sim: &Simulation,
        requested_hz: f64,
    ) -> Result<CameraRateInfo, CameraRateError> {
        self.set_rate_for_mode(sim, requested_hz, "camera")
    }

    /// Change an existing periodic depth owner's cadence with native direct
    /// SetUpdateRate semantics. Negative requests become zero, with no authored
    /// ceiling. Signed zero and NaN remain continuous; positive infinity uses a
    /// one-nanosecond period. The pending deadline, in-flight frame and owner state
    /// stay intact. Clock validation precedes binding, mode and period validation;
    /// every failure leaves the owner unchanged.
    pub fn set_depth_update_rate(
        &mut self,
        sim: &Simulation,
        requested_hz: f64,
    ) -> Result<CameraRateInfo, CameraRateError> {
        self.set_rate_for_mode(sim, requested_hz, "depth_camera")
    }

    fn set_rate_for_mode(
        &mut self,
        sim: &Simulation,
        requested_hz: f64,
        mode: &str,
    ) -> Result<CameraRateInfo, CameraRateError> {
        sim.validate_steps(0)?;
        self.rate_for_mode(sim, mode)?;
        let effective_rate_hz = if requested_hz < 0.0 {
            0.0
        } else {
            requested_hz
        };
        let mut schedule = self.schedule.clone();
        schedule
            .change_runtime_rate(effective_rate_hz)
            .map_err(|_| CameraRateError::InvalidPeriod)?;
        self.schedule = schedule;
        self.effective_rate_hz = effective_rate_hz;
        Ok(CameraRateInfo {
            authored_rate_hz: self.authored_rate_hz,
            effective_rate_hz,
        })
    }

    /// Local application admission gate, initially true. This does not implement
    /// SDF always_on, triggering or the native Manager interface.
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Disable new samples and cancel any buffered acquisition. A live worker
    /// then requires explicit `retire`, even while inactive; it is never hidden
    /// behind an idle result. Re-enabling preserves the sampling phase.
    pub fn set_active(&mut self, active: bool) {
        self.active = active;
        if !active {
            self.output.acquisition = None;
            self.output.retiring |= self.output.client.is_some();
        }
    }

    pub(crate) fn client_diagnostics(
        &self,
    ) -> Option<(Option<u32>, gz_render_client::ClientLifetime)> {
        self.output
            .client
            .as_ref()
            .map(|client| (client.worker_pid(), client.diagnostic_lifetime()))
    }

    pub(crate) fn trigger_pending_observation(&self) -> Option<bool> {
        self.output
            .trigger
            .as_ref()
            .map(|_| self.output.trigger_pending())
    }

    pub(crate) fn demand(&self) -> Result<(bool, bool), CameraOutputError> {
        self.output.demand()
    }

    pub(crate) fn binding_valid(&self, sim: &Simulation) -> bool {
        self.epoch == sim.epoch() && self.output.binding_valid(sim)
    }

    fn validate_binding(&mut self, sim: &Simulation) -> Result<(), CameraOutputError> {
        if !self.binding_valid(sim) {
            self.output.disable_trigger();
            self.output.invalidated = true;
            self.output.acquisition = None;
            self.output.retiring |= self.output.client.is_some();
            return Err(CameraOutputError::OwnerInvalid);
        }
        Ok(())
    }

    /// Attempt at most one sample from a committed advancing step. `None` means
    /// inactive, paused, already attempted at this timestamp or not yet due.
    /// Explicit steps while configured paused remain eligible: their committed
    /// UpdateInfo has nonzero dt and paused=false.
    ///
    /// No-demand, Busy and retirement checks precede admission. Once demand is
    /// observed, an eligible attempt consumes one period even on error, as the
    /// native Sensor clock advances after its virtual Update returns false.
    /// This also prevents repeated camera-info output after partial failure.
    /// A missed interval produces one current sample, never a catch-up backlog.
    pub fn request_due(&mut self, sim: &Simulation) -> Result<Option<Progress>, CameraOutputError> {
        self.validate_binding(sim)?;
        if self.output.retiring {
            return Err(CameraOutputError::RetireRequired);
        }
        let time = sim.world().resource::<UpdateInfo>();
        if self.output.trigger.is_some() {
            if !self.active
                || time.paused
                || time.dt.is_zero()
                || self.last_attempt == Some(sim.elapsed())
                || self
                    .output
                    .trigger
                    .as_ref()
                    .is_some_and(|trigger| trigger.last_attempt == Some(sim.elapsed()))
                || self.output.acquisition.is_some()
                || !self.output.trigger_pending()
            {
                return Ok(None);
            }
            self.schedule.take_sample(sim.elapsed(), true)?;
            self.last_attempt = Some(sim.elapsed());
            return self.output.request(sim).map(Some);
        }
        if !self.active
            || time.paused
            || time.dt.is_zero()
            || self.last_attempt == Some(sim.elapsed())
            || !self.schedule.is_direct_update_due(sim.elapsed())
        {
            return Ok(None);
        }
        if self.output.acquisition.is_some() {
            return Err(CameraOutputError::Busy);
        }
        let observed = self.demand()?;
        self.request_observed(sim, observed)
    }

    fn request_observed(
        &mut self,
        sim: &Simulation,
        (image, info): (bool, bool),
    ) -> Result<Option<Progress>, CameraOutputError> {
        if !image {
            if self.output.client.is_some() {
                self.output.retiring = true;
                return Ok(Some(Progress::RetireRequired));
            }
            if !info {
                return Ok(Some(Progress::NoDemand));
            }
        }
        self.schedule.take_sample(sim.elapsed(), false)?;
        self.last_attempt = Some(sim.elapsed());
        self.output.request(sim).map(Some)
    }

    /// Advance the existing bounded IPC state machine. A paused simulation can
    /// complete its preceding acquisition; reset/removal/replacement cannot
    /// publish that buffered frame. This performs no new sampling admission.
    pub fn pump(&mut self, sim: &Simulation) -> Result<Progress, CameraOutputError> {
        self.validate_binding(sim)?;
        self.output.pump(sim)
    }

    pub(crate) fn retire_owner(&mut self) {
        self.output.disable_trigger();
        self.retire();
    }

    /// Join the existing client outside stepping. Invalidated owners still must
    /// be dropped and prepared again; retirement does not rebind scene identity.
    pub fn retire(&mut self) {
        self.output.retire();
    }
}

#[cfg(test)]
#[path = "../tests/private/scheduled.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/m116_triggered_rgb.rs"]
mod triggered_rgb_tests;

#[cfg(test)]
#[path = "../tests/private/m117_triggered_depth.rs"]
mod triggered_depth_tests;

#[cfg(test)]
#[path = "../tests/private/m118_camera_rate.rs"]
mod camera_rate_tests;

#[cfg(test)]
#[path = "../tests/private/m119_depth_rate.rs"]
mod depth_rate_tests;
