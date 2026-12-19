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
#[error("plugin {name} ({filename}) uses a reserved built-in system name or filename")]
pub struct ReservedPluginName {
    pub name: String,
    pub filename: String,
}

impl PluginClaims {
    /// Claim one pair. Claiming it again has no further effect.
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
            .iter()
            .any(|(name, filename)| *name == plugin.name && *filename == plugin.filename)
    }
}

/// The kind of SDF element that held a claimed plugin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PluginScope {
    World,
    Model,
    Link,
    Visual,
    /// A sensor on a link.
    Sensor,
    /// A sensor on a joint.
    JointSensor,
}

/// One claimed `<plugin>` and the element that held it.
#[derive(Debug, Clone)]
pub struct ClaimedPlugin {
    pub scope: PluginScope,
    /// Scoped name of the owning element, the same text as its `Name` component.
    pub owner: String,
    pub plugin: sdformat::Plugin,
}

/// Claimed records of the loaded SDF: world records first, then for each model
/// its own, each link's (link, visuals, sensors), its joint sensors and its
/// nested models. It describes the loaded document, so an owner may since have
/// been removed. Runtime spawn does not admit claimed plugins.
#[derive(Resource, Debug, Clone, Default)]
pub struct ClaimedPlugins(pub Vec<ClaimedPlugin>);

pub(crate) fn take(world: &mut sdformat::World, claims: &PluginClaims) -> ClaimedPlugins {
    let mut taker = Taker {
        claims,
        taken: Vec::new(),
    };
    taker.split(&mut world.plugins, PluginScope::World, || {
        world.name.clone()
    });
    for model in &mut world.models {
        taker.model(model);
    }
    ClaimedPlugins(taker.taken)
}

struct Taker<'a> {
    claims: &'a PluginClaims,
    taken: Vec<ClaimedPlugin>,
}

impl Taker<'_> {
    fn model(&mut self, model: &mut sdformat::Model) {
        let scope = &model.scoped_name;
        self.split(&mut model.plugins, PluginScope::Model, || scope.clone());
        for link in &mut model.links {
            let parent = &link.scoped_name;
            self.split(&mut link.plugins, PluginScope::Link, || parent.clone());
            for visual in &mut link.visuals {
                let name = &visual.name;
                self.split(&mut visual.plugins, PluginScope::Visual, || {
                    format!("{parent}::{name}")
                });
            }
            for sensor in &mut link.sensors {
                let name = &sensor.name;
                self.split(&mut sensor.plugins, PluginScope::Sensor, || {
                    format!("{parent}::{name}")
                });
            }
        }
        for joint in &mut model.joints {
            for sensor in &mut joint.sensors {
                let (joint, name) = (&joint.name, &sensor.name);
                self.split(&mut sensor.plugins, PluginScope::JointSensor, || {
                    format!("{scope}::{joint}::{name}")
                });
            }
        }
        for nested in &mut model.models {
            self.model(nested);
        }
    }

    // The owner is named only when something is claimed.
    fn split(
        &mut self,
        plugins: &mut Vec<sdformat::Plugin>,
        scope: PluginScope,
        owner: impl FnOnce() -> String,
    ) {
        let claimed: Vec<_> = plugins
            .extract_if(.., |plugin| self.claims.matches(plugin))
            .collect();
        if claimed.is_empty() {
            return;
        }
        let owner = owner();
        self.taken
            .extend(claimed.into_iter().map(|plugin| ClaimedPlugin {
                scope,
                owner: owner.clone(),
                plugin,
            }));
    }
}
