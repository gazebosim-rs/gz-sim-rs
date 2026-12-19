// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! SDF plugins an embedding application implements itself (D36).
//!
//! Claimed records are removed from the parsed document before any built-in
//! admission runs, so every scope treats them alike, and are kept in a
//! [`ClaimedPlugins`] resource for the application's systems to read.

use bevy_ecs::prelude::Resource;
use std::collections::BTreeSet;

/// Exact `(name, filename)` pairs, matched the same way as built-in systems.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PluginClaims(BTreeSet<(String, String)>);

/// The `gz::sim::systems::` names and `gz-sim-` libraries belong to built-ins.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("plugin {name} ({filename}) uses a reserved built-in system name")]
pub struct ReservedPluginName {
    pub name: String,
    pub filename: String,
}

impl PluginClaims {
    pub fn claim(
        &mut self,
        name: impl Into<String>,
        filename: impl Into<String>,
    ) -> Result<(), ReservedPluginName> {
        let (name, filename) = (name.into(), filename.into());
        if name.starts_with("gz::sim::systems::") || filename.starts_with("gz-sim-") {
            return Err(ReservedPluginName { name, filename });
        }
        self.0.insert((name, filename));
        Ok(())
    }

    fn matches(&self, plugin: &sdformat::Plugin) -> bool {
        self.0
            .contains(&(plugin.name.clone(), plugin.filename.clone()))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PluginScope {
    World,
    Model,
    Link,
    Visual,
    Sensor,
}

#[derive(Debug, Clone)]
pub struct ClaimedPlugin {
    pub scope: PluginScope,
    /// Scoped name of the owning element, the same text as its `Name` component.
    pub owner: String,
    pub plugin: sdformat::Plugin,
}

/// Claimed records of the loaded SDF in document order. It describes the
/// document: an owner may since have been removed, and spawned models add none.
#[derive(Resource, Debug, Clone, Default)]
pub struct ClaimedPlugins(pub Vec<ClaimedPlugin>);

pub(crate) fn take(world: &mut sdformat::World, claims: &PluginClaims) -> ClaimedPlugins {
    let mut taken = Vec::new();
    split(
        &mut world.plugins,
        claims,
        PluginScope::World,
        &world.name,
        &mut taken,
    );
    for model in &mut world.models {
        take_model(model, claims, &mut taken);
    }
    ClaimedPlugins(taken)
}

fn take_model(model: &mut sdformat::Model, claims: &PluginClaims, taken: &mut Vec<ClaimedPlugin>) {
    let owner = model.scoped_name.clone();
    split(
        &mut model.plugins,
        claims,
        PluginScope::Model,
        &owner,
        taken,
    );
    for link in &mut model.links {
        let owner = link.scoped_name.clone();
        split(&mut link.plugins, claims, PluginScope::Link, &owner, taken);
        for visual in &mut link.visuals {
            let owner = format!("{}::{}", link.scoped_name, visual.name);
            split(
                &mut visual.plugins,
                claims,
                PluginScope::Visual,
                &owner,
                taken,
            );
        }
        for sensor in &mut link.sensors {
            let owner = format!("{}::{}", link.scoped_name, sensor.name);
            split(
                &mut sensor.plugins,
                claims,
                PluginScope::Sensor,
                &owner,
                taken,
            );
        }
    }
    for joint in &mut model.joints {
        for sensor in &mut joint.sensors {
            let owner = format!("{}::{}::{}", model.scoped_name, joint.name, sensor.name);
            split(
                &mut sensor.plugins,
                claims,
                PluginScope::Sensor,
                &owner,
                taken,
            );
        }
    }
    for nested in &mut model.models {
        take_model(nested, claims, taken);
    }
}

fn split(
    plugins: &mut Vec<sdformat::Plugin>,
    claims: &PluginClaims,
    scope: PluginScope,
    owner: &str,
    taken: &mut Vec<ClaimedPlugin>,
) {
    let (claimed, kept) = std::mem::take(plugins)
        .into_iter()
        .partition(|plugin| claims.matches(plugin));
    *plugins = kept;
    taken.extend(claimed.into_iter().map(|plugin| ClaimedPlugin {
        scope,
        owner: owner.to_owned(),
        plugin,
    }));
}
