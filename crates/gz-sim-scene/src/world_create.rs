// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Models that a running world gets from SDF.
use super::{
    EntityKind, LoadError, LocalName, PhysicsBackend, PhysicsEngine, SdfDefaultFriction,
    WorldEditError, WorldLoadOptions, WorldPose, WorldRuntimeOptions, load_parsed_world,
    world_spawn::{prepare_one_link, spawn_named_model},
};
use bevy_ecs::hierarchy::ChildOf;
use gz_assets::LocalResources;
use gz_sim_core::Simulation;
use sdformat::{Resource, ResourceResolver};
use std::{collections::BTreeSet, time::Duration};

/// Where [`create_model`] finds an SDF document with one model.
#[derive(Clone, Copy, Debug)]
pub enum ModelSource<'a> {
    Sdf(&'a str),
    /// For the resolver, as the URI of an `<include>`.
    Uri(&'a str),
}

#[derive(Debug, thiserror::Error)]
pub enum CreateError {
    #[error(transparent)]
    Load(Box<LoadError>),
    #[error(transparent)]
    Edit(#[from] WorldEditError),
    #[error(
        "only a model of one link with one collision at its origin, and without joints, sensors \
         and plugins, can be created"
    )]
    Parts,
    #[error("a model named {0} exists")]
    Taken(String),
    #[error("{0:?} cannot name a model")]
    Name(String),
}

impl From<LoadError> for CreateError {
    fn from(error: LoadError) -> Self {
        Self::Load(Box::new(error))
    }
}

/// The world in which a model is loaded before the running world gets it.
const WORLD: &str =
    "<sdf version='1.12'><world name='create'><include><uri>model</uri></include></world></sdf>";

/// Finds what a created model names.
pub trait ModelResources: ResourceResolver {
    /// Point the meshes of these models to local files, as [`LocalResources::locate_meshes`].
    fn locate_meshes(&self, _models: &mut [sdformat::Model]) {}
}

impl ModelResources for sdformat::NoResources {}

impl ModelResources for LocalResources {
    fn locate_meshes(&self, models: &mut [sdformat::Model]) {
        self.locate_meshes(models);
    }
}

struct Requested<'a> {
    model: ModelSource<'a>,
    resolver: &'a dyn ModelResources,
}

impl ResourceResolver for Requested<'_> {
    fn resolve(&self, uri: &str, parent: &str) -> Result<Resource, String> {
        match self.model {
            _ if parent != "create" => self.resolver.resolve(uri, parent),
            ModelSource::Uri(uri) => self.resolver.resolve(uri, parent),
            ModelSource::Sdf(xml) => Ok(Resource {
                canonical_uri: "model".into(),
                xml: xml.into(),
            }),
        }
    }
}

/// Add a model to a running world, between its steps. The result is the id of the model.
///
/// `name` and `pose` replace those of the document. `rename` numbers a name that another model
/// has, as Gazebo's `allow_renaming`. The model must have one link with one collision, and
/// without joints, sensors and plugins; a collision that is not a mesh must be at the origin of
/// its link. A reset removes the model.
pub fn create_model(
    sim: &mut Simulation,
    model: ModelSource<'_>,
    name: Option<&str>,
    rename: bool,
    pose: Option<WorldPose>,
    resolver: &dyn ModelResources,
) -> Result<u64, CreateError> {
    let world = sim.world();
    let backend = world.get_resource::<PhysicsBackend>();
    let engine = match backend.map(|backend| backend.engine()) {
        Some("rapier") => PhysicsEngine::Rapier,
        Some("multifidelity") => PhysicsEngine::MultiFidelity,
        _ => return Err(WorldEditError::UnsupportedModel.into()),
    };
    let runtime = WorldRuntimeOptions {
        sdf_default_friction: world.contains_resource::<SdfDefaultFriction>(),
        ..Default::default()
    };
    let options = WorldLoadOptions {
        engine,
        step: Some(Duration::from_millis(1)),
        ..Default::default()
    };
    let requested = Requested { model, resolver };
    let mut sdf = sdformat::load_str(WORLD, "create", &requested).map_err(LoadError::from)?;
    resolver.locate_meshes(&mut sdf.worlds[0].models);
    // This admits what any world does, before the running one changes.
    let (alone, sdf) = load_parsed_world(sdf, "create", options, runtime, None, false)?;
    let [model] = &sdf.worlds[0].models[..] else {
        return Err(CreateError::Parts);
    };
    let template = match prepare_one_link(&alone, &sdf, model) {
        Err(WorldEditError::UnsupportedModel) => return Err(CreateError::Parts),
        template => template?.moved_to(sim)?,
    };
    let name = free_name(sim, name.unwrap_or(&model.name), rename)?;
    let pose = match pose {
        Some(pose) => pose,
        None => sdf
            .pose_of(&model.scoped_name, "create")
            .map_err(LoadError::from)?
            .into(),
    };
    Ok(spawn_named_model(sim, &template, Some(&name), pose)?)
}

/// Whether models from templates are named so, by their ids.
fn is_reserved(name: &str) -> bool {
    let id = name.strip_prefix("runtime_");
    id.is_some_and(|id| id.bytes().all(|byte| byte.is_ascii_digit()))
}

fn free_name(sim: &Simulation, name: &str, rename: bool) -> Result<String, CreateError> {
    if name.is_empty()
        || name.contains("::")
        || name.chars().any(char::is_control)
        || is_reserved(name)
    {
        return Err(CreateError::Name(name.into()));
    }
    let world = sim.world();
    let taken: BTreeSet<_> = world
        .iter_entities()
        .filter(|entity| {
            entity.get::<ChildOf>().is_some_and(|parent| {
                world.get::<EntityKind>(parent.parent()) == Some(&EntityKind::World)
            })
        })
        .filter_map(|entity| Some(entity.get::<LocalName>()?.0.as_str()))
        .collect();
    if !taken.contains(name) {
        return Ok(name.into());
    }
    if !rename {
        return Err(CreateError::Taken(name.into()));
    }
    Ok((0..)
        .map(|number| format!("{name}_{number}"))
        .find(|name| !taken.contains(name.as_str()) && !is_reserved(name))
        .expect("more numbers than models"))
}
