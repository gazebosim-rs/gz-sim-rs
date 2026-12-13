// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::synchronized::SynchronizedRgbdOutput;
use crate::synchronized::synchronized_rgbd_ids;

pub(super) struct RgbdRuntime {
    bindings: [CameraBinding; 2],
    output: SynchronizedRgbdOutput,
    session: Session,
    owns_session: bool,
}
impl RgbdRuntime {
    pub(super) fn install(
        sim: &Simulation,
        prepared: [PreparedCamera; 2],
        session: Session,
        owns_session: bool,
    ) -> Result<Self, CameraOutputError> {
        let [rgb, depth] = prepared;
        let ids = [rgb.binding.id, depth.binding.id];
        let scope = CameraWriterScope::new(NonZeroUsize::new(2).expect("two camera writers"));
        let output =
            SynchronizedRgbdOutput::new(sim, &session, &scope, ids, [rgb.config, depth.config])?;
        Ok(Self {
            bindings: [rgb.binding, depth.binding],
            output,
            session,
            owns_session,
        })
    }
}
impl Drop for RgbdRuntime {
    fn drop(&mut self) {
        self.output.retire();
        if self.owns_session {
            let _ = self.session.close().wait();
        }
    }
}
pub(super) fn prepare(
    sim: &Simulation,
    options: &ServerOptions,
    settings: &CameraServerOptions,
) -> Result<[PreparedCamera; 2], CameraServerError> {
    let ids = synchronized_rgbd_ids(sim).map_err(CameraOutputError::Snapshot)?;
    let mut prepared = prepare_mixed_pair(sim, options, settings)?;
    prepared.sort_by_key(|p| p.kind == CameraKind::Depth);
    if [prepared[0].binding.id, prepared[1].binding.id] != ids {
        return Err(CameraOutputError::OwnerInvalid.into());
    }
    crate::synchronized::preflight(sim, ids, [&prepared[0].config, &prepared[1].config])?;
    prepared
        .try_into()
        .map_err(|_| CameraOutputError::MixedCameraCount.into())
}

impl CameraServer {
    /// Opt-in synchronized pair on the caller-configured separate camera peer.
    pub fn new_synchronized_rgbd_pair(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        Self::new_rgbd(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            camera_options,
            false,
        )
    }
    /// Opt-in synchronized pair sharing the world's peer without owning its lifetime.
    pub fn new_synchronized_rgbd_pair_with_server_session(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        Self::new_rgbd(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            camera_options,
            true,
        )
    }
    fn new_rgbd(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
        shared: bool,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare(&simulation, &options, camera_options)?;
        let ids = [prepared[0].binding.id, prepared[1].binding.id];
        let epoch = simulation.epoch();
        let server = Server::with_external_mixed_camera_outputs(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            ids,
        )?;
        let session = if shared {
            server.zenoh_session()
        } else {
            zenoh::open(camera_options.zenoh.clone())
                .wait()
                .map_err(CameraOutputError::Zenoh)?
        };
        let rgbd = Some(RgbdRuntime::install(
            server.simulation(),
            prepared,
            session,
            !shared,
        )?);
        Ok(Self {
            rgbd,
            rgbd_ids: Some(ids),
            runtime: None,
            pair: None,
            pair_ids: None,
            pair_sensor_kinds: None,
            pair_kind: PairKind::Mixed,
            server,
            prepared_epoch: epoch,
            shared_server_session: shared,
        })
    }
    pub(super) fn require_not_rgbd(&self) -> Result<(), CameraServerError> {
        if self.rgbd_ids.is_some() {
            Err(CameraOutputError::SynchronizedMode.into())
        } else {
            Ok(())
        }
    }
    fn current_rgbd(&mut self) -> Result<bool, CameraServerError> {
        let Some(runtime) = &self.rgbd else {
            return Ok(false);
        };
        let sim = self.server.simulation();
        let removed = runtime.bindings.iter().any(|b| {
            entity_by_id(sim.world(), b.id).is_none()
                && sim.world().get_entity(b.nodes[0].entity).is_err()
        });
        if removed {
            self.rgbd = None;
            return Ok(false);
        }
        if runtime.bindings.iter().all(|b| b.current(sim)) && runtime.output.binding_valid(sim) {
            return Ok(true);
        }
        self.rgbd = None;
        Err(CameraOutputError::OwnerInvalid.into())
    }
    /// One shared cohort pump and admission outside the critical physics step.
    pub fn capture_synchronized_rgbd(&mut self) -> Result<CameraFrameProgress, CameraServerError> {
        if self.rgbd_ids.is_none() {
            return Err(CameraOutputError::SynchronizedMode.into());
        }
        self.require_running()?;
        self.require_prepared()?;
        if !self.current_rgbd()? {
            return Ok(CameraFrameProgress {
                pumped: None,
                requested: None,
            });
        }
        let runtime = self.rgbd.as_mut().expect("validated RGBD runtime");
        let sim = self.server.simulation();
        let pumped = match runtime.output.pump(sim) {
            Ok(p) => p,
            Err(e) => {
                runtime.output.retire();
                return Err(e.into());
            }
        };
        if pumped == Progress::RetireRequired {
            runtime.output.retire();
        }
        let requested = match runtime.output.request_due(sim) {
            Ok(p) => p,
            // Backpressure does not abandon the preceding admitted cohort.
            Err(CameraOutputError::Busy) => return Err(CameraOutputError::Busy.into()),
            Err(e) => {
                runtime.output.retire();
                return Err(e.into());
            }
        };
        if requested == Some(Progress::RetireRequired) {
            runtime.output.retire();
        }
        Ok(CameraFrameProgress {
            pumped: Some(pumped),
            requested,
        })
    }
    /// Pump one shared transition without sampling or advancing physics.
    pub fn pump_synchronized_rgbd(&mut self) -> Result<Option<Progress>, CameraServerError> {
        if self.rgbd_ids.is_none() {
            return Err(CameraOutputError::SynchronizedMode.into());
        }
        self.require_running()?;
        self.require_prepared()?;
        if !self.current_rgbd()? {
            return Ok(None);
        }
        let runtime = self.rgbd.as_mut().expect("validated RGBD runtime");
        match runtime.output.pump(self.server.simulation()) {
            Ok(p) => {
                if p == Progress::RetireRequired {
                    runtime.output.retire();
                }
                Ok(Some(p))
            }
            Err(e) => {
                runtime.output.retire();
                Err(e.into())
            }
        }
    }
    /// Advisory demand in RGB/depth order; no worker operation or retirement.
    pub fn synchronized_rgbd_demand(&self) -> Result<Option<[(bool, bool); 2]>, CameraServerError> {
        if self.rgbd_ids.is_none() {
            return Ok(None);
        }
        if self.server.is_shutdown() {
            return Err(gz_sim_server::Error::WorldClosed.into());
        }
        if self.server.io_preparation_required() {
            return Err(gz_sim_server::Error::IoPreparationRequired.into());
        }
        let Some(runtime) = &self.rgbd else {
            return Ok(None);
        };
        if !runtime
            .bindings
            .iter()
            .all(|b| b.current(self.server.simulation()))
        {
            return Err(CameraOutputError::OwnerInvalid.into());
        }
        runtime
            .output
            .demand(self.server.simulation())
            .map(Some)
            .map_err(Into::into)
    }
    /// Nonowning diagnostics for the one actual RGBD client; no exit/reap inference.
    pub fn synchronized_rgbd_worker_diagnostics(
        &self,
    ) -> Option<(Option<u32>, gz_render_client::ClientLifetime)> {
        self.rgbd.as_ref()?.output.diagnostics()
    }
}

#[cfg(test)]
#[path = "../../tests/private/synchronized_application.rs"]
mod tests;
