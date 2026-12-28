// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Concrete programmatic camera application; the ordinary Server stays headless.
use crate::created;
use crate::{
    CameraOutputConfig, CameraOutputError, CameraWriterScope, Progress, ScheduledCameraOutput,
};
use bevy_ecs::{entity::Entity, hierarchy::ChildOf};
use gz_render_client::TrustedWorker;
use gz_render_scene::{SnapshotError, extract_camera};
use gz_sim_core::{EntityId, Simulation, UpdateInfo, entity_by_id};
use gz_sim_proto::prost::Name as ProtoName;
use gz_sim_scene::{CameraSensor, EntityKind, LocalName, Name, RenderingSensorsConfiguration};
use gz_sim_server::{Server, ServerOptions, SetupError, as_valid_topic};
use std::{
    collections::{BTreeMap, BTreeSet},
    num::NonZeroUsize,
    path::PathBuf,
};
use zenoh::{Session, Wait};

mod synchronized_rgbd;
use crate::synchronized::CloudFormat;
use synchronized_rgbd::{CloudSettingsRef, RgbdRuntime};

/// Caller-owned operator settings, borrowed only for initial/reset preparation.
/// No settings, Session or writer scope is retained for an absent camera family.
pub struct CameraServerOptions {
    pub worker_path: PathBuf,
    pub origin: [f64; 3],
    /// Explicit upstream configuration for the camera's separate direct Session.
    pub zenoh: zenoh::Config,
}

/// Caller-owned opt-in settings, borrowed at initial and reset preparation.
/// An absent family retains only its fixed mode and original sensor IDs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XyzCloudOptions {
    pub topic: String,
    pub max_message_bytes: NonZeroUsize,
}

/// Explicit six-field XYZ+RGB settings, borrowed only for initial/reset preparation.
/// Existing XYZ-only options and their serialized layout remain unchanged.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XyzRgbCloudOptions {
    pub topic: String,
    pub max_message_bytes: NonZeroUsize,
}

#[derive(Debug, thiserror::Error)]
pub enum CameraServerError {
    #[error(transparent)]
    Server(#[from] gz_sim_server::Error),
    #[error(transparent)]
    Camera(#[from] CameraOutputError),
    #[error(transparent)]
    Topic(#[from] SetupError),
    #[error("dedicated XYZ cloud peer requires a 100000 microsecond Block queue wait")]
    XyzCloudPeerConfiguration,
}

/// Both observations come from the existing bounded output state machine.
#[derive(Debug)]
pub struct CameraStep {
    pub info: UpdateInfo,
    pub pumped: Option<Progress>,
    pub requested: Option<Progress>,
}

/// One bounded camera visit; a per-owner error does not skip its peer.
#[derive(Debug)]
pub struct CameraCapture {
    pub sensor_id: u64,
    pub result: Result<CameraFrameProgress, CameraServerError>,
}
#[derive(Debug)]
pub struct CameraFrameProgress {
    pub pumped: Option<Progress>,
    pub requested: Option<Progress>,
}

struct CameraNode {
    entity: Entity,
    id: u64,
    kind: EntityKind,
    local: String,
    scoped: String,
    parent: Option<Entity>,
}
struct CameraBinding {
    id: u64,
    nodes: Vec<CameraNode>,
}
impl CameraBinding {
    fn current(&self, sim: &Simulation) -> bool {
        let world = sim.world();
        self.nodes.iter().all(|node| {
            entity_by_id(world, node.id) == Some(node.entity)
                && world.get::<EntityKind>(node.entity) == Some(&node.kind)
                && world
                    .get::<LocalName>(node.entity)
                    .is_some_and(|n| n.0 == node.local)
                && world
                    .get::<Name>(node.entity)
                    .is_some_and(|n| n.0 == node.scoped)
                && world.get::<ChildOf>(node.entity).map(ChildOf::parent) == node.parent
        }) && self.nodes.last().is_some_and(|node| {
            world
                .get::<RenderingSensorsConfiguration>(node.entity)
                .is_some()
        })
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CameraKind {
    Rgb,
    Depth,
    /// Color and depth images of one render.
    Rgbd,
}
struct PreparedCamera {
    kind: CameraKind,
    binding: CameraBinding,
    config: CameraOutputConfig,
}
struct CameraRuntime {
    binding: CameraBinding,
    output: ScheduledCameraOutput,
    session: Session,
    owns_session: bool,
}
impl Drop for CameraRuntime {
    fn drop(&mut self) {
        self.output.retire();
        // Teardown may wait, including native final drops. This owner never
        // enters the Bevy schedule or Server's critical tick.
        if self.owns_session {
            let _ = self.session.close().wait();
        }
    }
}

struct PairOutput {
    binding: CameraBinding,
    output: ScheduledCameraOutput,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PairKind {
    Rgb,
    Depth,
    Mixed,
    /// Any number of cameras, of any kinds.
    Any,
}

/// Each camera with a subscriber runs its own renderer process.
const MAX_CAMERAS: usize = 16;

struct CameraPair {
    outputs: BTreeMap<u64, PairOutput>,
    session: Session,
    owns_session: bool,
}
impl Drop for PairOutput {
    fn drop(&mut self) {
        self.output.retire();
    }
}
impl Drop for CameraPair {
    fn drop(&mut self) {
        // Drop/retire every output before the one family-owned Session closes.
        // The workers exit together: one after another would take the sum of their times.
        for owner in self.outputs.values_mut() {
            owner.output.begin_retire();
        }
        self.outputs.clear();
        if self.owns_session {
            let _ = self.session.close().wait();
        }
    }
}

/// Programmatic single-camera application over the existing Server.
///
/// Preparation, update, pump, shutdown and Drop all belong outside the critical
/// step. A full update may have committed physics before returning a camera
/// error, including Busy. No error causes an implicit repeated acquisition.
/// Raw Server access retains its explicit headless/critical-step contracts.
/// Dynamic sensor registration and camera set_rate are absent.
pub struct CameraServer {
    rgbd: Option<RgbdRuntime>,
    rgbd_ids: Option<[u64; 2]>,
    xyz_cloud_mode: bool,
    xyz_cloud_format: CloudFormat,
    // Drop camera IO before the world Server even on constructor/error unwind.
    runtime: Option<CameraRuntime>,
    pair: Option<CameraPair>,
    pair_ids: Option<Vec<u64>>,
    pair_sensor_kinds: Option<Vec<CameraKind>>,
    // Intent outlives the live subset; reset must rebuild the same family.
    pair_kind: PairKind,
    server: Server,
    prepared_epoch: u64,
    shared_server_session: bool,
}
impl CameraServer {
    /// Prepare the selected camera family on the world's existing Zenoh session.
    ///
    /// This is the installed application's path for up to 16
    /// cameras of any kind.
    /// It validates the complete family before opening world IO, then shares
    /// that actual peer instead of guessing a dialable listener or opening an
    /// isolated outgoing peer. `camera_options.zenoh` remains the separate-peer
    /// configuration of the three existing constructors and is unused here.
    pub fn new_with_server_session(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let several = simulation.world().iter_entities().any(|entity| {
            entity.get::<EntityKind>() == Some(&EntityKind::World)
                && entity.contains::<RenderingSensorsConfiguration>()
        }) && simulation
            .world()
            .iter_entities()
            .filter(|entity| entity.contains::<CameraSensor>())
            .nth(1)
            .is_some();
        let epoch = simulation.epoch();
        if several {
            let prepared = prepare_pair_kind(&simulation, &options, camera_options, PairKind::Any)?;
            let (ids, kinds) = identities(&prepared);
            let server = Server::with_external_cameras(
                simulation,
                world,
                options,
                server_zenoh,
                command_budget,
                &ids,
            )?;
            let pair = install_pair_with_session(
                server.simulation(),
                prepared,
                server.zenoh_session(),
                false,
            )?;
            return Ok(Self {
                runtime: None,
                pair: Some(pair),
                pair_ids: Some(ids),
                pair_sensor_kinds: Some(kinds),
                rgbd: None,
                rgbd_ids: None,
                xyz_cloud_mode: false,
                xyz_cloud_format: CloudFormat::Xyz,
                pair_kind: PairKind::Any,
                server: created::checked(server, camera_options.origin),
                prepared_epoch: epoch,
                shared_server_session: true,
            });
        }
        let prepared = prepare_camera(&simulation, &options, camera_options)?;
        let server = match prepared.as_ref() {
            Some(prepared) => Server::with_external_camera_output(
                simulation,
                world,
                options,
                server_zenoh,
                command_budget,
                prepared.binding.id,
            ),
            None => {
                Server::with_zenoh_config(simulation, world, options, server_zenoh, command_budget)
            }
        }?;
        let runtime = prepared
            .map(|prepared| {
                install_camera_with_session(
                    server.simulation(),
                    prepared,
                    server.zenoh_session(),
                    false,
                )
            })
            .transpose()?;
        Ok(Self {
            runtime,
            pair: None,
            pair_ids: None,
            pair_sensor_kinds: None,
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Rgb,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: true,
        })
    }

    pub fn new(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare_camera(&simulation, &options, camera_options)?;
        let epoch = simulation.epoch();
        let runtime = prepared
            .map(|prepared| install_camera(&simulation, prepared, camera_options))
            .transpose()?;
        let server = match runtime.as_ref() {
            Some(runtime) => Server::with_external_camera_output(
                simulation,
                world,
                options,
                server_zenoh,
                command_budget,
                runtime.binding.id,
            ),
            None => {
                Server::with_zenoh_config(simulation, world, options, server_zenoh, command_budget)
            }
        }?;
        Ok(Self {
            runtime,
            pair: None,
            pair_ids: None,
            pair_sensor_kinds: None,
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Rgb,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: false,
        })
    }

    /// Explicit pair admission; the legacy constructor retains zero/single semantics.
    pub fn new_pair(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare_pair_kind(&simulation, &options, camera_options, PairKind::Rgb)?;
        let ids = [prepared[0].binding.id, prepared[1].binding.id];
        let epoch = simulation.epoch();
        let pair = install_pair(&simulation, prepared, camera_options)?;
        let server = Server::with_external_camera_outputs(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            ids,
        )?;
        Ok(Self {
            runtime: None,
            pair: Some(pair),
            pair_ids: Some(ids.to_vec()),
            pair_sensor_kinds: Some(vec![CameraKind::Rgb; 2]),
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Rgb,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: false,
        })
    }

    /// Exactly two homogeneous depth owners. The existing RGB-pair and scalar
    /// constructors retain their own strict admission and error boundaries.
    pub fn new_depth_pair(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare_pair_kind(&simulation, &options, camera_options, PairKind::Depth)?;
        let ids = [prepared[0].binding.id, prepared[1].binding.id];
        let epoch = simulation.epoch();
        let pair = install_pair(&simulation, prepared, camera_options)?;
        let server = Server::with_external_depth_camera_outputs(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            ids,
        )?;
        Ok(Self {
            runtime: None,
            pair: Some(pair),
            pair_ids: Some(ids.to_vec()),
            pair_sensor_kinds: Some(vec![CameraKind::Depth; 2]),
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Depth,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: false,
        })
    }

    /// Exactly one RGB and one depth camera, on a separate caller-configured
    /// camera peer. The legacy constructors keep their homogeneous contracts.
    pub fn new_mixed_pair(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare_pair_kind(&simulation, &options, camera_options, PairKind::Mixed)?;
        let ids = [prepared[0].binding.id, prepared[1].binding.id];
        let kinds = [prepared[0].kind, prepared[1].kind];
        let epoch = simulation.epoch();
        let pair = install_pair(&simulation, prepared, camera_options)?;
        let server = Server::with_external_mixed_camera_outputs(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            ids,
        )?;
        Ok(Self {
            runtime: None,
            pair: Some(pair),
            pair_ids: Some(ids.to_vec()),
            pair_sensor_kinds: Some(kinds.to_vec()),
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Mixed,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: false,
        })
    }

    /// Explicit mixed pair on the world's existing peer. All camera preflight
    /// precedes world IO; retiring outputs never closes that shared session.
    pub fn new_mixed_pair_with_server_session(
        simulation: Simulation,
        world: &str,
        options: ServerOptions,
        server_zenoh: zenoh::Config,
        command_budget: NonZeroUsize,
        camera_options: &CameraServerOptions,
    ) -> Result<Self, CameraServerError> {
        options.validate()?;
        let prepared = prepare_pair_kind(&simulation, &options, camera_options, PairKind::Mixed)?;
        let ids = [prepared[0].binding.id, prepared[1].binding.id];
        let kinds = [prepared[0].kind, prepared[1].kind];
        let epoch = simulation.epoch();
        let server = Server::with_external_mixed_camera_outputs(
            simulation,
            world,
            options,
            server_zenoh,
            command_budget,
            ids,
        )?;
        let pair = install_pair_with_session(
            server.simulation(),
            prepared,
            server.zenoh_session(),
            false,
        )?;
        Ok(Self {
            runtime: None,
            pair: Some(pair),
            pair_ids: Some(ids.to_vec()),
            pair_sensor_kinds: Some(kinds.to_vec()),
            rgbd: None,
            rgbd_ids: None,
            xyz_cloud_mode: false,
            xyz_cloud_format: CloudFormat::Xyz,
            pair_kind: PairKind::Mixed,
            server: created::checked(server, camera_options.origin),
            prepared_epoch: epoch,
            shared_server_session: true,
        })
    }

    fn require_scalar(&self) -> Result<(), CameraServerError> {
        self.require_not_rgbd()?;
        if self.pair_ids.is_some() {
            return Err(CameraOutputError::PairMode.into());
        }
        Ok(())
    }

    /// Visit each owner once after whole-set validation, even if its peer is Busy.
    /// Output errors never imply that an already committed tick may be repeated.
    pub fn capture_all(&mut self) -> Result<Vec<CameraCapture>, CameraServerError> {
        self.require_not_rgbd()?;
        self.require_running()?;
        self.require_prepared()?;
        if self.pair_ids.is_none() {
            if !self.current_camera()? {
                return Ok(Vec::new());
            }
            let id = self
                .runtime
                .as_ref()
                .expect("validated single camera")
                .binding
                .id;
            return Ok(vec![CameraCapture {
                sensor_id: id,
                result: self
                    .output_frame()
                    .map(|(pumped, requested)| CameraFrameProgress { pumped, requested }),
            }]);
        }
        self.current_pair()?;
        let sim = self.server.simulation();
        let Some(pair) = self.pair.as_mut() else {
            return Ok(Vec::new());
        };
        // Cameras that lost their subscribers retire together.
        let mut pumps = Vec::with_capacity(pair.outputs.len());
        for owner in pair.outputs.values_mut() {
            let pumped = owner.output.pump(sim);
            if matches!(pumped, Ok(Progress::RetireRequired)) {
                owner.output.begin_retire();
            }
            pumps.push(pumped);
        }
        let mut rows = Vec::with_capacity(pumps.len());
        for ((&sensor_id, owner), pumped) in pair.outputs.iter_mut().zip(pumps) {
            let result = (|| -> Result<CameraFrameProgress, CameraServerError> {
                let pumped = pumped?;
                if pumped == Progress::RetireRequired {
                    owner.output.retire();
                }
                let requested = owner.output.request_due(sim)?;
                if requested == Some(Progress::RetireRequired) {
                    owner.output.retire();
                }
                Ok(CameraFrameProgress {
                    pumped: Some(pumped),
                    requested,
                })
            })();
            rows.push(CameraCapture { sensor_id, result });
        }
        Ok(rows)
    }

    /// Nonowning observation only: does not start, pump or retire any worker.
    /// Lifetime retirement alone does not establish OS absence, reap or exit code.
    pub fn camera_worker_diagnostics(
        &self,
        id: u64,
    ) -> Option<(Option<u32>, gz_render_client::ClientLifetime)> {
        if self.pair_ids.is_some() {
            self.pair
                .as_ref()?
                .outputs
                .get(&id)?
                .output
                .client_diagnostics()
        } else {
            self.runtime
                .as_ref()
                .filter(|owner| owner.binding.id == id)?
                .output
                .client_diagnostics()
        }
    }

    pub fn pump_camera(&mut self, id: u64) -> Result<Option<Progress>, CameraServerError> {
        self.require_not_rgbd()?;
        self.require_running()?;
        self.require_prepared()?;
        if let Some(ids) = &self.pair_ids {
            if !ids.contains(&id) {
                return Err(missing(id).into());
            }
            self.current_pair()?;
            let Some(owner) = self
                .pair
                .as_mut()
                .and_then(|pair| pair.outputs.get_mut(&id))
            else {
                return Ok(None);
            };
            let progress = owner.output.pump(self.server.simulation())?;
            if progress == Progress::RetireRequired {
                owner.output.retire();
            }
            Ok(Some(progress))
        } else {
            if self
                .runtime
                .as_ref()
                .is_some_and(|runtime| runtime.binding.id != id)
            {
                return Err(missing(id).into());
            }
            self.pump()
        }
    }

    pub fn camera_demand_for(
        &mut self,
        id: u64,
    ) -> Result<Option<(bool, bool)>, CameraServerError> {
        self.require_not_rgbd()?;
        self.require_running()?;
        self.require_prepared()?;
        if let Some(ids) = &self.pair_ids {
            if !ids.contains(&id) {
                return Err(missing(id).into());
            }
            self.current_pair()?;
            self.pair
                .as_ref()
                .and_then(|pair| pair.outputs.get(&id))
                .map(|owner| owner.output.demand().map_err(CameraServerError::from))
                .transpose()
        } else {
            if self
                .runtime
                .as_ref()
                .is_some_and(|runtime| runtime.binding.id != id)
            {
                return Err(missing(id).into());
            }
            self.camera_demand()
        }
    }

    fn current_pair(&mut self) -> Result<(), CameraServerError> {
        let sim = self.server.simulation();
        let validation = (|| -> Result<Vec<u64>, CameraServerError> {
            if sim.is_faulted() {
                return Err(CameraOutputError::OwnerInvalid.into());
            }
            if self
                .pair
                .as_ref()
                .is_some_and(|pair| pair.session.is_closed())
            {
                return Err(CameraOutputError::SessionClosed.into());
            }
            let mut current = BTreeSet::new();
            for node in sim
                .world()
                .iter_entities()
                .filter(|node| node.contains::<CameraSensor>())
            {
                let id = node
                    .get::<EntityId>()
                    .ok_or(CameraOutputError::OwnerInvalid)?
                    .get();
                if entity_by_id(sim.world(), id) != Some(node.id())
                    || !current.insert(id)
                    || !self
                        .pair
                        .as_ref()
                        .is_some_and(|pair| pair.outputs.contains_key(&id))
                {
                    return Err(CameraOutputError::OwnerInvalid.into());
                }
            }
            let mut removed = Vec::new();
            if let Some(pair) = &self.pair {
                for (&id, owner) in &pair.outputs {
                    if entity_by_id(sim.world(), id).is_none()
                        && sim
                            .world()
                            .get_entity(owner.binding.nodes[0].entity)
                            .is_err()
                    {
                        removed.push(id);
                    } else if !owner.binding.current(sim) || !owner.output.binding_valid(sim) {
                        return Err(CameraOutputError::OwnerInvalid.into());
                    }
                }
            }
            Ok(removed)
        })();
        match validation {
            Ok(removed) => {
                if let Some(pair) = &mut self.pair {
                    for id in removed {
                        pair.outputs.remove(&id);
                    }
                    if pair.outputs.is_empty() {
                        self.pair = None;
                    }
                }
                Ok(())
            }
            Err(error) => {
                self.pair = None;
                Err(error)
            }
        }
    }

    pub fn server(&self) -> &Server {
        &self.server
    }
    pub fn server_mut(&mut self) -> &mut Server {
        &mut self.server
    }

    /// Whether this application currently owns configured camera IO, not whether
    /// an image subscriber or rendering worker exists.
    pub fn has_camera_output(&self) -> bool {
        self.runtime.is_some() || self.pair.is_some() || self.rgbd.is_some()
    }

    /// Commit reset preparation and rebuild only at its actual epoch boundary.
    /// A committed preparation error retires old output before returning it.
    pub fn prepare_io(&mut self, options: &CameraServerOptions) -> Result<(), CameraServerError> {
        if self.xyz_cloud_mode {
            return Err(CameraOutputError::XyzCloudMode.into());
        }
        self.prepare_io_inner(options, None)
    }

    fn prepare_io_inner(
        &mut self,
        options: &CameraServerOptions,
        cloud_options: Option<CloudSettingsRef<'_>>,
    ) -> Result<(), CameraServerError> {
        if self.xyz_cloud_mode != cloud_options.is_some()
            || cloud_options.is_some_and(|settings| settings.format != self.xyz_cloud_format)
        {
            return Err(CameraOutputError::XyzCloudMode.into());
        }
        self.require_running()?;
        // Raw topic/known lower budget checks precede a possibly committed reset.
        // Full five-key/envelope admission uses the actually restored scene below.
        let cloud = cloud_options
            .map(|settings| {
                synchronized_rgbd::resolve_cloud(
                    self.server.simulation(),
                    self.server.options(),
                    settings,
                )
            })
            .transpose()?;
        let cloud_peer = if self.xyz_cloud_mode && !self.shared_server_session {
            Some(synchronized_rgbd::xyz_cloud_peer_config(&options.zenoh)?)
        } else {
            None
        };
        if self.xyz_cloud_mode
            && !self.server.io_preparation_required()
            && self.server.simulation().epoch() == self.prepared_epoch
            && self.rgbd.as_ref().is_some_and(|runtime| {
                runtime.output.xyz_cloud_config() != cloud.as_ref()
                    || runtime.output.xyz_cloud_format()
                        != cloud_options.map(|settings| settings.format)
            })
        {
            return Err(CameraOutputError::CloudSettingsMismatch.into());
        }
        let result = self.server.prepare_io();
        let epoch = self.server.simulation().epoch();
        if let Err(error) = result {
            if epoch != self.prepared_epoch || matches!(error, gz_sim_server::Error::WorldClosed) {
                self.runtime = None;
                self.pair = None;
                self.rgbd = None;
            }
            return Err(error.into());
        }
        if epoch != self.prepared_epoch {
            self.runtime = None;
            self.pair = None;
            self.rgbd = None;
            if let Some(ids) = self.rgbd_ids {
                let prepared = synchronized_rgbd::prepare(
                    self.server.simulation(),
                    self.server.options(),
                    options,
                    cloud.as_ref(),
                    self.xyz_cloud_format,
                )?;
                if [prepared[0].binding.id, prepared[1].binding.id] != ids {
                    return Err(CameraOutputError::OwnerInvalid.into());
                }
                let session = if self.shared_server_session {
                    self.server.zenoh_session()
                } else {
                    zenoh::open(cloud_peer.unwrap_or_else(|| options.zenoh.clone()))
                        .wait()
                        .map_err(CameraOutputError::Zenoh)?
                };
                self.rgbd = Some(RgbdRuntime::install(
                    self.server.simulation(),
                    prepared,
                    session,
                    !self.shared_server_session,
                    cloud,
                    self.xyz_cloud_format,
                )?);
                self.prepared_epoch = epoch;
                return Ok(());
            }
            // Do not advance the epoch cache until preparation really succeeds.
            // The returned error is never converted into a repeated update here.
            if self.pair_ids.is_some() {
                let prepared = prepare_pair_kind(
                    self.server.simulation(),
                    self.server.options(),
                    options,
                    self.pair_kind,
                )?;
                let (ids, kinds) = identities(&prepared);
                if Some(ids) != self.pair_ids || Some(kinds) != self.pair_sensor_kinds {
                    return Err(CameraOutputError::OwnerInvalid.into());
                }
                self.pair = Some(if self.shared_server_session {
                    install_pair_with_session(
                        self.server.simulation(),
                        prepared,
                        self.server.zenoh_session(),
                        false,
                    )?
                } else {
                    install_pair(self.server.simulation(), prepared, options)?
                });
            } else {
                let prepared =
                    prepare_camera(self.server.simulation(), self.server.options(), options)?;
                self.runtime = prepared
                    .map(|prepared| {
                        if self.shared_server_session {
                            install_camera_with_session(
                                self.server.simulation(),
                                prepared,
                                self.server.zenoh_session(),
                                false,
                            )
                        } else {
                            install_camera(self.server.simulation(), prepared, options)
                        }
                    })
                    .transpose()?;
            }
            self.prepared_epoch = epoch;
        }
        Ok(())
    }

    /// Prepare and commit exactly one simulation tick, without a GPU/IPC step.
    /// Call capture outside critical stepping. Keeping these operations separate
    /// lets a caller report output backpressure without repeating committed physics.
    pub fn tick(&mut self, options: &CameraServerOptions) -> Result<UpdateInfo, CameraServerError> {
        self.prepare_io(options)?;
        self.tick_prepared()
    }

    fn tick_prepared(&mut self) -> Result<UpdateInfo, CameraServerError> {
        match self.server.tick() {
            Ok(info) => Ok(info),
            Err(error) => {
                self.runtime = None;
                self.pair = None;
                self.rgbd = None;
                Err(error.into())
            }
        }
    }

    /// Pump/admit the current frame outside critical stepping, without a tick.
    /// Busy leaves the already committed simulation state intact; it is an
    /// explicit output backpressure result, not permission to repeat a tick.
    pub fn capture(&mut self) -> Result<(Option<Progress>, Option<Progress>), CameraServerError> {
        self.require_scalar()?;
        self.require_running()?;
        self.require_prepared()?;
        if self.runtime.is_some() {
            self.output_frame()
        } else {
            Ok((None, None))
        }
    }

    pub fn update(
        &mut self,
        options: &CameraServerOptions,
    ) -> Result<CameraStep, CameraServerError> {
        self.require_scalar()?;
        let info = self.tick(options)?;
        let (pumped, requested) = self.capture()?;
        Ok(CameraStep {
            info,
            pumped,
            requested,
        })
    }

    fn output_frame(&mut self) -> Result<(Option<Progress>, Option<Progress>), CameraServerError> {
        if !self.current_camera()? {
            return Ok((None, None));
        }
        let sim = self.server.simulation();
        let runtime = self.runtime.as_mut().expect("checked active runtime");
        let pumped = runtime.output.pump(sim)?;
        if pumped == Progress::RetireRequired {
            runtime.output.retire();
        }
        let requested = runtime.output.request_due(sim)?;
        if requested == Some(Progress::RetireRequired) {
            runtime.output.retire();
        }
        Ok((Some(pumped), requested))
    }

    /// Advance one existing IPC transition without advancing physics or admitting
    /// another sample. Normal removal cancels output; replacement errors remain.
    /// Explicit Server shutdown retires camera IO before returning WorldClosed.
    pub fn pump(&mut self) -> Result<Option<Progress>, CameraServerError> {
        self.require_scalar()?;
        self.require_running()?;
        self.require_prepared()?;
        if !self.current_camera()? {
            return Ok(None);
        }
        let sim = self.server.simulation();
        let runtime = self.runtime.as_mut().expect("checked active runtime");
        let result = runtime.output.pump(sim)?;
        if result == Progress::RetireRequired {
            runtime.output.retire();
        }
        Ok(Some(result))
    }

    /// Observe image/info interest on this owner's actual declarations without
    /// admitting a sample, consuming cadence or starting a worker. These local
    /// routing snapshots are advisory, not remote receipt acknowledgements.
    /// Like pump, this may retire invalid/closed output and belongs outside tick.
    pub fn camera_demand(&mut self) -> Result<Option<(bool, bool)>, CameraServerError> {
        self.require_scalar()?;
        self.require_running()?;
        self.require_prepared()?;
        if !self.current_camera()? {
            return Ok(None);
        }
        Ok(Some(
            self.runtime
                .as_ref()
                .expect("checked active runtime")
                .output
                .demand()?,
        ))
    }

    fn current_camera(&mut self) -> Result<bool, CameraServerError> {
        let Some(runtime) = self.runtime.as_ref() else {
            return Ok(false);
        };
        let sim = self.server.simulation();
        if runtime.binding.current(sim) && runtime.output.binding_valid(sim) {
            return Ok(true);
        }
        let removed = entity_by_id(sim.world(), runtime.binding.id)
            .is_none_or(|entity| !sim.world().entity(entity).contains::<CameraSensor>());
        self.runtime = None;
        self.pair = None;
        self.rgbd = None;
        if removed {
            Ok(false)
        } else {
            Err(CameraOutputError::OwnerInvalid.into())
        }
    }

    fn require_prepared(&mut self) -> Result<(), CameraServerError> {
        if self.server.io_preparation_required() {
            self.runtime = None;
            self.pair = None;
            self.rgbd = None;
            return Err(gz_sim_server::Error::IoPreparationRequired.into());
        }
        Ok(())
    }

    fn require_running(&mut self) -> Result<(), CameraServerError> {
        if self.server.is_shutdown() {
            self.runtime = None;
            self.pair = None;
            self.rgbd = None;
            return Err(gz_sim_server::Error::WorldClosed.into());
        }
        Ok(())
    }

    pub fn shutdown(&mut self) {
        self.runtime = None;
        self.pair = None;
        self.rgbd = None;
        self.server.shutdown();
    }

    /// Retire camera IO and return the existing headless Server.
    pub fn into_server(self) -> Server {
        let Self {
            runtime,
            pair,
            rgbd,
            server,
            ..
        } = self;
        drop(runtime);
        drop(pair);
        drop(rgbd);
        server
    }

    /// Retire camera IO before returning the existing preserved Scene API.
    pub fn into_simulation(self) -> Simulation {
        let Self {
            runtime,
            pair,
            rgbd,
            server,
            ..
        } = self;
        drop(runtime);
        drop(pair);
        drop(rgbd);
        server.into_simulation()
    }
}

fn missing(id: u64) -> CameraOutputError {
    SnapshotError::MissingCamera(id).into()
}

fn prepare_camera(
    sim: &Simulation,
    options: &ServerOptions,
    settings: &CameraServerOptions,
) -> Result<Option<PreparedCamera>, CameraServerError> {
    let world = sim.world();
    let mut configured = world.iter_entities().filter(|entity| {
        entity.get::<EntityKind>() == Some(&EntityKind::World)
            && entity.contains::<RenderingSensorsConfiguration>()
    });
    let Some(root) = configured.next() else {
        return Ok(None);
    };
    if configured.next().is_some() {
        return Err(missing(0).into());
    }
    let mut cameras = world
        .iter_entities()
        .filter(|entity| entity.contains::<CameraSensor>());
    let Some(camera) = cameras.next() else {
        return Ok(None);
    };
    if cameras.next().is_some() {
        return Err(CameraOutputError::MultipleCameras.into());
    }
    prepare_selected_camera(sim, options, settings, camera.id(), root.id()).map(Some)
}

fn prepare_selected_camera(
    sim: &Simulation,
    options: &ServerOptions,
    settings: &CameraServerOptions,
    camera_entity: Entity,
    root: Entity,
) -> Result<PreparedCamera, CameraServerError> {
    let world = sim.world();
    let camera = world.entity(camera_entity);
    let id = camera.get::<EntityId>().ok_or_else(|| missing(0))?.get();
    let metadata = camera.get::<CameraSensor>().ok_or_else(|| missing(id))?;
    let mut nodes = Vec::new();
    let mut entity = camera.id();
    loop {
        if nodes.iter().any(|node: &CameraNode| node.entity == entity) {
            return Err(missing(id).into());
        }
        let kind = *world.get::<EntityKind>(entity).ok_or_else(|| missing(id))?;
        let local = world
            .get::<LocalName>(entity)
            .ok_or_else(|| missing(id))?
            .0
            .clone();
        let scoped = world
            .get::<Name>(entity)
            .ok_or_else(|| missing(id))?
            .0
            .clone();
        let node_id = world
            .get::<EntityId>(entity)
            .ok_or_else(|| missing(id))?
            .get();
        let parent = world.get::<ChildOf>(entity).map(ChildOf::parent);
        if local.is_empty() || local.contains("::") || entity_by_id(world, node_id) != Some(entity)
        {
            return Err(missing(id).into());
        }
        match (nodes.len(), kind) {
            (0, EntityKind::Sensor) | (1, EntityKind::Link) => {}
            (depth, EntityKind::Model) if depth >= 2 => {}
            (depth, EntityKind::World) if depth >= 3 && entity == root && parent.is_none() => {}
            _ => return Err(missing(id).into()),
        }
        nodes.push(CameraNode {
            entity,
            id: node_id,
            kind,
            local,
            scoped,
            parent,
        });
        if kind == EntityKind::World {
            break;
        }
        entity = parent.ok_or_else(|| missing(id))?;
    }
    let mut scope = String::new();
    let mut typed = String::new();
    for node in nodes.iter().rev() {
        if !scope.is_empty() {
            scope.push_str("::");
        }
        scope.push_str(&node.local);
        if scope != node.scoped {
            return Err(missing(id).into());
        }
        let prefix = match node.kind {
            EntityKind::World => "world",
            EntityKind::Model => "model",
            EntityKind::Link => "link",
            EntityKind::Sensor => "sensor",
            _ => unreachable!(),
        };
        typed.push_str(&format!("/{prefix}/{}", node.local));
    }
    let kind = match metadata.0.effective_type().map(|kind| kind.as_str()) {
        Some("depth_camera") => CameraKind::Depth,
        Some("rgbd_camera") => CameraKind::Rgbd,
        _ => CameraKind::Rgb,
    };
    // An RGBD camera's topic is the parent of those of its images.
    let rgbd = kind == CameraKind::Rgbd;
    if !rgbd {
        typed.push_str("/image");
    }
    let named = !metadata.0.topic.is_empty();
    let topic = as_valid_topic(if named { &metadata.0.topic } else { &typed });
    if topic.is_empty() || rgbd && topic.ends_with('/') {
        return Err(SetupError::InvalidName.into());
    }
    let (image, depth) = if rgbd {
        (
            format!("{topic}/image"),
            Some(format!("{topic}/depth_image")),
        )
    } else {
        (topic, None)
    };
    let camera = metadata.0.camera().ok_or_else(|| missing(id))?;
    let mut info = as_valid_topic(&camera.camera_info_topic);
    if info.is_empty() {
        let mut parts: Vec<_> = image.split('/').collect();
        parts.pop();
        info = parts
            .into_iter()
            .filter(|part| !part.is_empty())
            .map(|part| format!("/{part}"))
            .collect();
        info.push_str("/camera_info");
    }
    let config = CameraOutputConfig {
        origin: settings.origin,
        frame_id: String::new(),
        image_key: options.topic_key(&image)?,
        depth_key: depth.map(|topic| options.topic_key(&topic)).transpose()?,
        info_key: options.topic_key(&info)?,
        worker_path: settings.worker_path.clone(),
        max_message_bytes: NonZeroUsize::new(options.max_message_bytes)
            .ok_or(SetupError::InvalidConfig)?,
    }
    .with_loaded_frame_id(sim, id)?;
    if config.frame_id.is_empty() {
        return Err(CameraOutputError::InvalidFrameId.into());
    }
    if config.image_key == config.info_key || config.depth_key.as_ref() == Some(&config.info_key) {
        return Err(CameraOutputError::DuplicateTopics.into());
    }
    TrustedWorker::from_operator_config(config.worker_path.clone())
        .map_err(CameraOutputError::Client)?;
    extract_camera(sim, id, 1, config.origin).map_err(CameraOutputError::Snapshot)?;
    Ok(PreparedCamera {
        kind,
        binding: CameraBinding { id, nodes },
        config,
    })
}

fn prepare_pair_kind(
    sim: &Simulation,
    options: &ServerOptions,
    settings: &CameraServerOptions,
    kind: PairKind,
) -> Result<Vec<PreparedCamera>, CameraServerError> {
    let world = sim.world();
    let roots: Vec<_> = world
        .iter_entities()
        .filter(|node| {
            node.get::<EntityKind>() == Some(&EntityKind::World)
                && node.contains::<RenderingSensorsConfiguration>()
        })
        .take(2)
        .map(|node| node.id())
        .collect();
    let cameras: Vec<_> = world
        .iter_entities()
        .filter(|node| node.contains::<CameraSensor>())
        .take(MAX_CAMERAS + 1)
        .map(|node| node.id())
        .collect();
    let pair = roots.len() == 1 && cameras.len() == 2;
    let refused = match kind {
        PairKind::Rgb | PairKind::Depth => (!pair).then_some(CameraOutputError::PairCameraCount),
        PairKind::Mixed => (!pair).then_some(CameraOutputError::MixedCameraCount),
        PairKind::Any => {
            (cameras.len() > MAX_CAMERAS).then_some(CameraOutputError::TooManyCameras(MAX_CAMERAS))
        }
    };
    if let Some(error) = refused {
        return Err(error.into());
    }
    let &[root] = roots.as_slice() else {
        return Err(missing(0).into());
    };
    // Validate the complete set before any worker-path admission or owner preparation.
    for &entity in &cameras {
        let sensor = world.get::<CameraSensor>(entity).expect("selected camera");
        if !gz_sim_scene::supports_camera_sensor(&sensor.0) {
            let id = world
                .get::<gz_sim_core::EntityId>(entity)
                .ok_or(CameraOutputError::OwnerInvalid)?
                .get();
            return Err(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(id)).into());
        }
    }
    let mut keys = BTreeSet::new();
    let mut ids = BTreeSet::new();
    let mut result = Vec::with_capacity(cameras.len());
    for entity in cameras {
        let prepared = prepare_selected_camera(sim, options, settings, entity, root)?;
        let id = prepared.binding.id;
        gz_sim_scene::SensorSchedule::new(
            world
                .get::<CameraSensor>(entity)
                .expect("selected camera")
                .0
                .update_rate,
        )
        .map_err(CameraOutputError::Schedule)?;
        if !ids.insert(id) {
            return Err(CameraOutputError::OwnerInvalid.into());
        }
        let admitted = match kind {
            PairKind::Rgb => prepared.kind == CameraKind::Rgb,
            PairKind::Depth => prepared.kind == CameraKind::Depth,
            PairKind::Mixed if prepared.kind == CameraKind::Rgbd => {
                return Err(CameraOutputError::MixedCameraKinds.into());
            }
            PairKind::Mixed | PairKind::Any => true,
        };
        if !admitted {
            return Err(CameraOutputError::Snapshot(SnapshotError::InvalidCamera(id)).into());
        }
        let config = &prepared.config;
        let image = gz_sim_proto::msgs::Image::full_name();
        let info = gz_sim_proto::msgs::CameraInfo::full_name();
        for (key, message) in [(&config.image_key, &image), (&config.info_key, &info)]
            .into_iter()
            .chain(config.depth_key.as_ref().map(|key| (key, &image)))
        {
            crate::publication_token(
                key,
                "00000000000000000000000000000001",
                "preflight",
                message,
            )?;
            if !keys.insert(key.clone()) {
                return Err(CameraOutputError::SharedTopic(key.clone()).into());
            }
        }
        result.push(prepared);
    }
    if kind == PairKind::Mixed && result[0].kind == result[1].kind {
        return Err(CameraOutputError::MixedCameraKinds.into());
    }
    result.sort_by_key(|camera| camera.binding.id);
    Ok(result)
}

fn identities(prepared: &[PreparedCamera]) -> (Vec<u64>, Vec<CameraKind>) {
    prepared
        .iter()
        .map(|camera| (camera.binding.id, camera.kind))
        .unzip()
}

fn install_pair(
    sim: &Simulation,
    prepared: Vec<PreparedCamera>,
    settings: &CameraServerOptions,
) -> Result<CameraPair, CameraOutputError> {
    let session = zenoh::open(settings.zenoh.clone()).wait()?;
    install_pair_with_session(sim, prepared, session, true)
}

fn install_pair_with_session(
    sim: &Simulation,
    prepared: Vec<PreparedCamera>,
    session: Session,
    owns_session: bool,
) -> Result<CameraPair, CameraOutputError> {
    let mut pair = CameraPair {
        outputs: BTreeMap::new(),
        session,
        owns_session,
    };
    let count = NonZeroUsize::new(prepared.len()).ok_or(CameraOutputError::OwnerInvalid)?;
    let scope = CameraWriterScope::new(count);
    for prepared in prepared {
        let id = prepared.binding.id;
        let output = ScheduledCameraOutput::prepare_selected(
            sim,
            &pair.session,
            &scope,
            id,
            prepared.config,
        )?;
        pair.outputs.insert(
            id,
            PairOutput {
                binding: prepared.binding,
                output,
            },
        );
    }
    Ok(pair)
}

fn install_camera(
    sim: &Simulation,
    prepared: PreparedCamera,
    settings: &CameraServerOptions,
) -> Result<CameraRuntime, CameraOutputError> {
    let session = zenoh::open(settings.zenoh.clone()).wait()?;
    install_camera_with_session(sim, prepared, session, true)
}

fn install_camera_with_session(
    sim: &Simulation,
    prepared: PreparedCamera,
    session: Session,
    owns_session: bool,
) -> Result<CameraRuntime, CameraOutputError> {
    let scope = CameraWriterScope::new(NonZeroUsize::new(1).expect("one camera"));
    let output = ScheduledCameraOutput::prepare(sim, &session, &scope, prepared.config)?
        .ok_or(CameraOutputError::OwnerInvalid)?;
    Ok(CameraRuntime {
        binding: prepared.binding,
        output,
        session,
        owns_session,
    })
}

#[cfg(test)]
#[path = "../tests/private/application.rs"]
mod tests;
