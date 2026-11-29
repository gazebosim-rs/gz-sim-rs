// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use crate::{Error, ServerOptions, all_publication_keys_from_base, options};
use bevy_ecs::{entity::Entity, hierarchy::ChildOf};
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{CameraSensor, EntityKind, LocalName, Name, PendingResetRemoval};
use std::{collections::BTreeSet, sync::Arc};

#[derive(Clone, Copy)]
enum TriggeredKind {
    Rgb,
    Depth,
}

impl TriggeredKind {
    fn supports(self, sensor: &CameraSensor) -> bool {
        match self {
            Self::Rgb => gz_sim_scene::supports_triggered_rgb_camera_sensor(&sensor.0),
            Self::Depth => gz_sim_scene::supports_triggered_depth_camera_sensor(&sensor.0),
        }
    }

    fn endpoints(
        self,
        metadata: &CameraSensor,
        default_image: &str,
        config: &ServerOptions,
    ) -> Result<[String; 3], Error> {
        match self {
            Self::Rgb => endpoints(metadata, default_image, config),
            Self::Depth => endpoints_for(self, metadata, default_image, config),
        }
    }
}

fn typed_image_topic(sim: &Simulation, camera: Entity) -> Result<String, Error> {
    let mut nodes = Vec::new();
    let mut entity = camera;
    loop {
        if nodes.iter().any(|(previous, _, _)| *previous == entity) {
            return Err(Error::CameraIdentity);
        }
        let node = sim
            .world()
            .get_entity(entity)
            .map_err(|_| Error::CameraIdentity)?;
        let kind = *node.get::<EntityKind>().ok_or(Error::CameraIdentity)?;
        let local = &node.get::<LocalName>().ok_or(Error::CameraIdentity)?.0;
        let scoped = &node.get::<Name>().ok_or(Error::CameraIdentity)?.0;
        let id = node.get::<EntityId>().ok_or(Error::CameraIdentity)?.get();
        let parent = node.get::<ChildOf>().map(ChildOf::parent);
        if local.is_empty() || local.contains("::") || entity_by_id(sim.world(), id) != Some(entity)
        {
            return Err(Error::CameraIdentity);
        }
        match (nodes.len(), kind) {
            (0, EntityKind::Sensor) | (1, EntityKind::Link) => {}
            (depth, EntityKind::Model) if depth >= 2 => {}
            (depth, EntityKind::World) if depth >= 3 && parent.is_none() => {}
            _ => return Err(Error::CameraIdentity),
        }
        nodes.push((entity, (kind, local.clone()), scoped.clone()));
        if kind == EntityKind::World {
            break;
        }
        entity = parent.ok_or(Error::CameraIdentity)?;
    }
    let mut scope = String::new();
    let mut typed = String::new();
    for (_, (kind, local), scoped) in nodes.iter().rev() {
        if !scope.is_empty() {
            scope.push_str("::");
        }
        scope.push_str(local);
        if &scope != scoped {
            return Err(Error::CameraIdentity);
        }
        let prefix = match kind {
            EntityKind::World => "world",
            EntityKind::Model => "model",
            EntityKind::Link => "link",
            EntityKind::Sensor => "sensor",
            _ => return Err(Error::CameraIdentity),
        };
        typed.push_str(&format!("/{prefix}/{local}"));
    }
    typed.push_str("/image");
    Ok(typed)
}

fn endpoints(
    metadata: &CameraSensor,
    default_image: &str,
    config: &ServerOptions,
) -> Result<[String; 3], Error> {
    endpoints_for(TriggeredKind::Rgb, metadata, default_image, config)
}

fn endpoints_for(
    kind: TriggeredKind,
    metadata: &CameraSensor,
    default_image: &str,
    config: &ServerOptions,
) -> Result<[String; 3], Error> {
    if !kind.supports(metadata) {
        return Err(Error::CameraIdentity);
    }
    let camera = metadata.0.camera().ok_or(Error::CameraIdentity)?;
    let image = options::as_valid_topic(if metadata.0.topic.is_empty() {
        default_image
    } else {
        &metadata.0.topic
    });
    if image.is_empty() {
        return Err(crate::SetupError::InvalidName.into());
    }
    let mut info = options::as_valid_topic(&camera.camera_info_topic);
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
    let trigger = if camera.trigger_topic.is_empty() {
        options::as_valid_topic(&format!("{image}/trigger"))
    } else {
        camera.trigger_topic.clone()
    };
    Ok([
        config.topic_key(&image)?,
        config.topic_key(&info)?,
        config.topic_key(&trigger)?,
    ])
}

/// Validate one selected triggered-RGB role without opening IO or advertising
/// endpoints. Names are in image, camera-info, trigger order and must match the
/// authored metadata after its single normalization/remap/qualification path.
/// An absent loaded original retains its three keys; a replacement cannot take
/// its role. Existing constructors and camera-free worlds do not call this API.
pub fn validate_triggered_rgb_camera_endpoints(
    sim: &Simulation,
    world_name: &str,
    config: &ServerOptions,
    camera_id: u64,
    keys: [&str; 3],
) -> Result<(), Error> {
    validate_endpoints(TriggeredKind::Rgb, sim, world_name, config, camera_id, keys)
}

/// Validate one explicitly selected triggered-depth role and its image,
/// CameraInfo and trigger keys before IO. Removed loaded originals retain their
/// keys for reset; RGB and legacy admission domains remain unchanged.
pub fn validate_triggered_depth_camera_endpoints(
    sim: &Simulation,
    world_name: &str,
    config: &ServerOptions,
    camera_id: u64,
    keys: [&str; 3],
) -> Result<(), Error> {
    validate_endpoints(
        TriggeredKind::Depth,
        sim,
        world_name,
        config,
        camera_id,
        keys,
    )
}

fn validate_endpoints(
    kind: TriggeredKind,
    sim: &Simulation,
    world_name: &str,
    config: &ServerOptions,
    camera_id: u64,
    keys: [&str; 3],
) -> Result<(), Error> {
    config.validate()?;
    let world_name = options::as_valid_topic(world_name);
    if world_name.is_empty() {
        return Err(crate::SetupError::InvalidName.into());
    }
    let initial = match gz_sim_scene::initial_camera_output_identities(sim) {
        Ok(values) => Some(values.take(2).collect::<Vec<_>>()),
        Err(gz_sim_scene::SceneResetError::MissingInitialState) => None,
        Err(error) => return Err(error.into()),
    };
    if initial.as_ref().is_some_and(|values| values.len() != 1) {
        return Err(Error::CameraIdentity);
    }
    let original = initial.as_ref().and_then(|values| values.first());
    if original.is_some_and(|saved| saved.id != camera_id || saved.kind != EntityKind::Sensor) {
        return Err(Error::CameraIdentity);
    }
    let mut current = None;
    let mut pending = false;
    for entity in sim
        .world()
        .iter_entities()
        .filter(|entity| entity.contains::<CameraSensor>())
    {
        let metadata = entity.get::<CameraSensor>().ok_or(Error::CameraIdentity)?;
        let id = entity.get::<EntityId>().ok_or(Error::CameraIdentity)?.get();
        if id != camera_id
            || entity_by_id(sim.world(), id) != Some(entity.id())
            || entity.get::<EntityKind>() != Some(&EntityKind::Sensor)
            || !kind.supports(metadata)
            || original.is_some_and(|saved| !Arc::ptr_eq(&metadata.0, &saved.sensor.0))
        {
            return Err(Error::CameraIdentity);
        }
        if let Some(saved) = original {
            let name = entity.get::<Name>().ok_or(Error::CameraIdentity)?;
            if name.0.as_str() != saved.scoped_name
                || typed_image_topic(sim, entity.id())? != saved.default_image_topic
            {
                return Err(Error::CameraIdentity);
            }
        }
        if entity.contains::<PendingResetRemoval>() {
            if original.is_none() || pending {
                return Err(Error::CameraIdentity);
            }
            pending = true;
        } else if current.replace(entity).is_some() {
            return Err(Error::CameraIdentity);
        }
    }
    if pending && current.is_some() {
        return Err(Error::CameraIdentity);
    }
    let expected = if let Some(saved) = original {
        if current.is_none() && !pending && entity_by_id(sim.world(), camera_id).is_some() {
            return Err(Error::CameraIdentity);
        }
        kind.endpoints(saved.sensor, &saved.default_image_topic, config)?
    } else if let Some(entity) = current {
        let metadata = entity.get::<CameraSensor>().ok_or(Error::CameraIdentity)?;
        kind.endpoints(metadata, &typed_image_topic(sim, entity.id())?, config)?
    } else {
        return Err(Error::CameraIdentity);
    };
    if expected.iter().map(String::as_str).ne(keys)
        || keys.into_iter().collect::<BTreeSet<_>>().len() != 3
    {
        return Err(Error::CameraTopics);
    }
    let base = ["clock", "control", "pose/info", "remove", "remove/blocking"]
        .into_iter()
        .map(|suffix| config.topic_key(&format!("/world/{world_name}/{suffix}")))
        .collect::<Result<BTreeSet<_>, _>>()?;
    let peers = all_publication_keys_from_base(sim, config, None, base)?;
    if keys.into_iter().any(|key| peers.contains(key)) {
        return Err(Error::CameraTopics);
    }
    Ok(())
}

#[cfg(test)]
#[path = "../tests/private/triggered_camera.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/m117_triggered_depth.rs"]
mod depth_tests;
