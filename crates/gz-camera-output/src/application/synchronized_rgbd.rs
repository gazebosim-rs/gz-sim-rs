// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::synchronized::synchronized_rgbd_ids;
use crate::synchronized::{SynchronizedRgbdOutput, XyzCloudConfig};

const XYZ_BLOCK_WAIT: &str = "transport/link/tx/queue/congestion_control/block/wait_before_close";

// This is upstream's finite queue wait, not an end-to-end put/delivery deadline.
pub(super) fn xyz_cloud_peer_config(
    config: &zenoh::Config,
) -> Result<zenoh::Config, CameraServerError> {
    let value = config
        .get_json(XYZ_BLOCK_WAIT)
        .map_err(|_| CameraServerError::XyzCloudPeerConfiguration)?;
    // Zenoh 1.8's upstream default is 5,000,000 microseconds. An unset/null
    // value has that same meaning; neither is retained for this cloud peer.
    if value.trim() != "null" && !matches!(value.trim().parse::<u64>(), Ok(100_000 | 5_000_000)) {
        return Err(CameraServerError::XyzCloudPeerConfiguration);
    }
    let mut prepared = config.clone();
    prepared
        .insert_json5(XYZ_BLOCK_WAIT, "100000")
        .map_err(|_| CameraServerError::XyzCloudPeerConfiguration)?;
    Ok(prepared)
}

pub(super) struct RgbdRuntime {
    bindings: [CameraBinding; 2],
    pub(super) output: SynchronizedRgbdOutput,
    session: Session,
    owns_session: bool,
}
impl RgbdRuntime {
    pub(super) fn install(
        sim: &Simulation,
        prepared: [PreparedCamera; 2],
        session: Session,
        owns_session: bool,
        cloud: Option<XyzCloudConfig>,
    ) -> Result<Self, CameraOutputError> {
        let [rgb, depth] = prepared;
        let ids = [rgb.binding.id, depth.binding.id];
        let scope = CameraWriterScope::new(NonZeroUsize::new(2).expect("two camera writers"));
        let output = if let Some(cloud) = cloud {
            SynchronizedRgbdOutput::new_with_xyz_cloud(
                sim,
                &session,
                &scope,
                ids,
                [rgb.config, depth.config],
                Some(cloud),
            )?
        } else {
            SynchronizedRgbdOutput::new(sim, &session, &scope, ids, [rgb.config, depth.config])?
        };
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
    cloud: Option<&XyzCloudConfig>,
) -> Result<[PreparedCamera; 2], CameraServerError> {
    let ids = synchronized_rgbd_ids(sim).map_err(CameraOutputError::Snapshot)?;
    let mut prepared = prepare_mixed_pair(sim, options, settings)?;
    prepared.sort_by_key(|p| p.kind == CameraKind::Depth);
    if [prepared[0].binding.id, prepared[1].binding.id] != ids {
        return Err(CameraOutputError::OwnerInvalid.into());
    }
    if cloud.is_some() {
        crate::synchronized::preflight_with_xyz_cloud(
            sim,
            ids,
            [&prepared[0].config, &prepared[1].config],
            cloud,
        )?;
    } else {
        crate::synchronized::preflight(sim, ids, [&prepared[0].config, &prepared[1].config])?;
    }
    prepared
        .try_into()
        .map_err(|_| CameraOutputError::MixedCameraCount.into())
}

pub(super) fn resolve_xyz_cloud(
    options: &ServerOptions,
    settings: &XyzCloudOptions,
) -> Result<XyzCloudConfig, CameraServerError> {
    if !settings.topic.starts_with('/')
        || as_valid_topic(&settings.topic) != settings.topic
        || settings.topic.contains('*')
    {
        return Err(SetupError::InvalidName.into());
    }
    let key = options.topic_key(&settings.topic)?;
    if key.contains('*') {
        return Err(SetupError::InvalidName.into());
    }
    // Every admitted organized cloud contains these bytes before protobuf headers.
    // Full metadata/envelope size is checked against the restored pair in preflight.
    let minimum = 64 * 64 * 3 * std::mem::size_of::<f32>();
    if settings.max_message_bytes.get() < minimum {
        return Err(CameraOutputError::PublicationTooLarge {
            size: minimum,
            limit: settings.max_message_bytes.get(),
        }
        .into());
    }
    Ok(XyzCloudConfig {
        key,
        max_message_bytes: settings.max_message_bytes,
    })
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
            (false, None),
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
            (true, None),
        )
    }
    /// Opt-in organized XYZ output sharing this one camera family's capture.
    pub fn new_synchronized_rgbd_pair_with_xyz_cloud(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
        cloud_options: &XyzCloudOptions,
    ) -> Result<Self, CameraServerError> {
        Self::new_rgbd(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            camera_options,
            (false, Some(cloud_options)),
        )
    }
    /// The cloud family borrows the world peer without owning its lifetime.
    pub fn new_synchronized_rgbd_pair_with_xyz_cloud_and_server_session(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
        cloud_options: &XyzCloudOptions,
    ) -> Result<Self, CameraServerError> {
        Self::new_rgbd(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            camera_options,
            (true, Some(cloud_options)),
        )
    }
    fn new_rgbd(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
        mode: (bool, Option<&XyzCloudOptions>),
    ) -> Result<Self, CameraServerError> {
        let (shared, cloud_options) = mode;
        options.validate()?;
        let cloud_peer = if cloud_options.is_some() && !shared {
            Some(xyz_cloud_peer_config(&camera_options.zenoh)?)
        } else {
            None
        };
        let cloud = cloud_options
            .map(|c| resolve_xyz_cloud(&options, c))
            .transpose()?;
        let prepared = prepare(&simulation, &options, camera_options, cloud.as_ref())?;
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
            zenoh::open(cloud_peer.unwrap_or_else(|| camera_options.zenoh.clone()))
                .wait()
                .map_err(CameraOutputError::Zenoh)?
        };
        let rgbd = Some(RgbdRuntime::install(
            server.simulation(),
            prepared,
            session,
            !shared,
            cloud,
        )?);
        Ok(Self {
            rgbd,
            rgbd_ids: Some(ids),
            xyz_cloud_mode: cloud_options.is_some(),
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
    /// Borrow cloud settings only for preparation, never storing them for an absent family.
    pub fn prepare_io_with_xyz_cloud(
        &mut self,
        camera_options: &CameraServerOptions,
        cloud_options: &XyzCloudOptions,
    ) -> Result<(), CameraServerError> {
        if !self.xyz_cloud_mode {
            return Err(CameraOutputError::XyzCloudMode.into());
        }
        self.prepare_io_inner(camera_options, Some(cloud_options))
    }
    /// Commit one world tick after cloud-aware reset preparation; no GPU operation.
    pub fn tick_with_xyz_cloud(
        &mut self,
        camera_options: &CameraServerOptions,
        cloud_options: &XyzCloudOptions,
    ) -> Result<UpdateInfo, CameraServerError> {
        self.prepare_io_with_xyz_cloud(camera_options, cloud_options)?;
        self.tick_prepared()
    }
    /// Advisory match only, preserving existing closed/unprepared/binding errors.
    pub fn synchronized_xyz_cloud_demand(&self) -> Result<Option<bool>, CameraServerError> {
        if !self.xyz_cloud_mode {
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
            .cloud_demand(self.server.simulation())
            .map_err(Into::into)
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

#[cfg(test)]
#[path = "../../tests/private/synchronized_xyz_application.rs"]
mod xyz_tests;
