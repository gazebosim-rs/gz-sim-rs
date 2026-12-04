// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use crate::{
    config::world_name,
    owner::{Error, Owner},
};
use gz_sim_core::{EntityId, UpdateInfo, entity_by_id};
use gz_sim_scene::{EntityKind, Name};
use gz_sim_server::{Server, ServerOptions};
use std::{num::NonZeroUsize, time::Duration};

pub(crate) fn network() -> Result<zenoh::Config, Error> {
    let mut network = zenoh::Config::default();
    for (key, value) in [
        ("mode", "\"peer\""),
        ("listen/endpoints", "[]"),
        ("connect/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        network
            .insert_json5(key, value)
            .map_err(|error| Error::runtime(error.to_string()))?;
    }
    Ok(network)
}

pub(crate) struct ServerOwner(pub(crate) Owner<Option<Server>>);

impl ServerOwner {
    /// Called detached: all construction arguments and resulting ownership are Rust-only.
    pub(crate) fn new(xml: String) -> Result<Self, Error> {
        let name = world_name(&xml)?;
        let mut simulation = gz_sim_scene::load_world_with_sdf_step(
            &xml,
            "python-sdf-string",
            &name,
            &sdformat::NoResources,
            gz_sim_scene::PhysicsEngine::Rapier,
        )
        .map_err(|error| Error::value(error.to_string()))?;
        simulation.set_paused(false);
        let options = ServerOptions {
            partition: format!("python-sdf-string-{}", uuid::Uuid::new_v4()),
            ..ServerOptions::default()
        };
        let server = Server::with_zenoh_config(
            simulation,
            &name,
            options,
            network()?,
            NonZeroUsize::new(1).expect("one is nonzero"),
        )
        .map_err(|error| Error::runtime(error.to_string()))?;
        Ok(Self(Owner::new(Some(server))))
    }

    pub(crate) fn run(&self, blocking: bool, iterations: u64, paused: bool) -> Result<bool, Error> {
        self.0.check_thread()?;
        if !blocking || iterations != 1 || paused {
            return Err(Error::value("only run(True, 1, False) is supported"));
        }
        let mut guard = self.0.get()?;
        let server = guard
            .as_mut()
            .ok_or_else(|| Error::runtime("server is closed"))?;
        let before = *server.simulation().world().resource::<UpdateInfo>();
        let expected = before
            .iteration
            .checked_add(1)
            .ok_or_else(|| Error::runtime("iteration overflow"))?;
        server
            .prepare_run(Duration::from_secs(3))
            .map_err(|error| Error::runtime(error.to_string()))?;
        server
            .prepare_io()
            .map_err(|error| Error::runtime(error.to_string()))?;
        let after = server
            .tick()
            .map_err(|error| Error::runtime(error.to_string()))?;
        if after.paused || after.iteration != expected || after.sim_time <= before.sim_time {
            return Err(Error::runtime(
                "server did not commit exactly one advancing iteration",
            ));
        }
        Ok(true)
    }

    pub(crate) fn has_entity(&self, name: &str, runner: u64) -> Result<bool, Error> {
        self.0.check_thread()?;
        if runner != 0 {
            return Err(Error::value("only runner 0 is supported"));
        }
        let guard = self.0.get()?;
        let server = guard
            .as_ref()
            .ok_or_else(|| Error::runtime("server is closed"))?;
        let world = server.simulation().world();
        Ok(world.iter_entities().any(|entity| {
            entity.get::<EntityKind>() == Some(&EntityKind::World)
                && entity.get::<Name>().is_some_and(|value| value.0 == name)
                && entity
                    .get::<EntityId>()
                    .is_some_and(|id| entity_by_id(world, id.get()) == Some(entity.id()))
        }))
    }

    pub(crate) fn ensure_open(&self) -> Result<(), Error> {
        if self.0.get()?.is_none() {
            return Err(Error::runtime("server is closed"));
        }
        Ok(())
    }

    pub(crate) fn close(&self) -> Result<(), Error> {
        if let Some(mut server) = self.0.get()?.take() {
            server.shutdown();
            // Server and its real IO ownership drop here, while detached.
        }
        Ok(())
    }
}
