// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;

pub(super) fn is_physics_plugin(plugin: &sdformat::Plugin) -> bool {
    plugin.name == "gz::sim::systems::Physics" && plugin.filename == "gz-sim-physics-system"
}

pub(super) fn is_scene_broadcaster(plugin: &sdformat::Plugin) -> bool {
    plugin.name == "gz::sim::systems::SceneBroadcaster"
        && plugin.filename == "gz-sim-scene-broadcaster-system"
}

pub(super) fn content<'a, 'input>(
    node: roxmltree::Node<'a, 'input>,
) -> impl Iterator<Item = roxmltree::Node<'a, 'input>> {
    node.children().filter(|node| {
        !(node.is_comment()
            || node.is_text()
                && node
                    .text()
                    .unwrap_or_default()
                    .trim_matches([' ', '\t', '\r', '\n'])
                    .is_empty())
    })
}

/// The only child of `parent`, if it is a bare `<tag>` element.
fn sole_child<'a, 'input>(
    parent: roxmltree::Node<'a, 'input>,
    tag: &str,
) -> Option<roxmltree::Node<'a, 'input>> {
    let mut payload = content(parent);
    let child = payload.next()?;
    (payload.next().is_none()
        && child.has_tag_name(tag)
        && child.attributes().len() == 0
        && child.namespaces().next().is_none())
    .then_some(child)
}

/// The trimmed text of `node` when it holds one ordinary XML text node.
fn plain_text<'a>(xml: &str, node: roxmltree::Node<'a, '_>) -> Option<&'a str> {
    // Do not concatenate CDATA/comments into a different value than native
    // TinyXML's first lexical text node.
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(&xml[node.range()]);
    let plain = matches!(reader.read_event(), Ok(Event::Start(_)))
        && matches!(reader.read_event(), Ok(Event::Text(_)))
        && matches!(reader.read_event(), Ok(Event::End(_)))
        && matches!(reader.read_event(), Ok(Event::Eof));
    plain.then(|| {
        node.text()
            .unwrap_or_default()
            .trim_matches([' ', '\t', '\r', '\n'])
    })
}

fn engine_metadata(xml: &str, root: roxmltree::Node<'_, '_>) -> bool {
    if content(root).next().is_none() {
        return true;
    }
    sole_child(root, "engine")
        .and_then(|engine| sole_child(engine, "filename"))
        .and_then(|filename| plain_text(xml, filename))
        .is_some_and(|filename| {
            matches!(
                filename,
                "gz-physics-dartsim-plugin" | "gz-physics-mujoco-plugin" | "gz-physics-tpe-plugin"
            )
        })
}

/// Upstream's default engine is the only one admitted: naming it changes nothing.
fn render_engine_metadata(xml: &str, root: roxmltree::Node<'_, '_>) -> bool {
    content(root).next().is_none()
        || sole_child(root, "render_engine").and_then(|engine| plain_text(xml, engine))
            == Some("ogre2")
}

/// Upstream world systems admitted as metadata: name, library, duplicate and
/// configuration error labels.
const WORLD_SYSTEMS: [(&str, &str, &str, &str); 10] = [
    (
        "gz::sim::systems::Physics",
        "gz-sim-physics-system",
        "duplicate Physics configuration",
        "Physics system configuration",
    ),
    (
        "gz::sim::systems::SceneBroadcaster",
        "gz-sim-scene-broadcaster-system",
        "duplicate SceneBroadcaster configuration",
        "SceneBroadcaster system configuration",
    ),
    (
        "gz::sim::systems::Sensors",
        "gz-sim-sensors-system",
        "duplicate Sensors configuration",
        "Sensors system configuration",
    ),
    (
        "gz::sim::systems::Altimeter",
        "gz-sim-altimeter-system",
        "duplicate Altimeter configuration",
        "Altimeter system configuration",
    ),
    (
        "gz::sim::systems::AirPressure",
        "gz-sim-air-pressure-system",
        "duplicate AirPressure configuration",
        "AirPressure system configuration",
    ),
    (
        "gz::sim::systems::AirSpeed",
        "gz-sim-air-speed-system",
        "duplicate AirSpeed configuration",
        "AirSpeed system configuration",
    ),
    (
        "gz::sim::systems::LogicalCamera",
        "gz-sim-logical-camera-system",
        "duplicate LogicalCamera configuration",
        "LogicalCamera system configuration",
    ),
    (
        "gz::sim::systems::Magnetometer",
        "gz-sim-magnetometer-system",
        "duplicate Magnetometer configuration",
        "Magnetometer system configuration",
    ),
    // IMU sensors run without it; the world-control services do not depend on it.
    (
        "gz::sim::systems::Imu",
        "gz-sim-imu-system",
        "duplicate Imu configuration",
        "Imu system configuration",
    ),
    (
        "gz::sim::systems::UserCommands",
        "gz-sim-user-commands-system",
        "duplicate UserCommands configuration",
        "UserCommands system configuration",
    ),
];
const PHYSICS: usize = 0;
const SENSORS: usize = 2;

fn camera_targets(models: &[sdformat::Model], targets: &mut Vec<[u32; 2]>) {
    for model in models {
        for sensor in model.links.iter().flat_map(|link| &link.sensors) {
            if let Some(camera) = sensor.camera() {
                targets.push([camera.image_width, camera.image_height]);
            }
        }
        camera_targets(&model.models, targets);
    }
}

/// Move the `Sensors` systems of models to the world, which they serve wherever they
/// are declared; robots described in URDF cannot declare them there. All
/// configurations admitted are the same, so one is enough. Others stay, to be refused.
pub(super) fn lift_sensors(world: &mut sdformat::World) {
    fn take(model: &mut sdformat::Model, lifted: &mut Option<sdformat::Plugin>) {
        let sensors = model
            .plugins
            .extract_if(.., |p| is_system(p, SENSORS) && is_admitted(p, SENSORS));
        *lifted = sensors.last().or(lifted.take());
        for nested in &mut model.models {
            take(nested, lifted);
        }
    }
    let mut lifted = None;
    for model in &mut world.models {
        take(model, &mut lifted);
    }
    if !world.plugins.iter().any(|p| is_system(p, SENSORS)) {
        world.plugins.extend(lifted);
    }
}

fn is_system(plugin: &sdformat::Plugin, system: usize) -> bool {
    let (name, filename, ..) = WORLD_SYSTEMS[system];
    plugin.name == name && plugin.filename == filename
}

/// Whether the plugin, which is this system, has a configuration that is supported.
fn is_admitted(plugin: &sdformat::Plugin, system: usize) -> bool {
    let Ok(document) = roxmltree::Document::parse(&plugin.xml) else {
        return false;
    };
    let root = document.root_element();
    let attribute = |name| {
        root.attribute(name)
            .map(|s| s.trim_matches([' ', '\t', '\r', '\n']))
    };
    root.tag_name().name() == "plugin"
        && root.namespaces().next().is_none()
        && root
            .attributes()
            .all(|a| a.namespace().is_none() && matches!(a.name(), "name" | "filename"))
        && attribute("name") == Some(plugin.name.as_str())
        && attribute("filename") == Some(plugin.filename.as_str())
        && match system {
            PHYSICS => engine_metadata(&plugin.xml, root),
            SENSORS => render_engine_metadata(&plugin.xml, root),
            _ => content(root).next().is_none(),
        }
}

pub(super) fn validate(world: &sdformat::World) -> Result<bool, LoadError> {
    let mut targets = Vec::new();
    camera_targets(&world.models, &mut targets);
    require(
        targets.len() <= 1 || targets.iter().all(|target| *target == [64, 64]),
        &world.name,
        "paired cameras require 64 by 64 targets",
    )?;
    let mut seen = [false; WORLD_SYSTEMS.len()];
    crate::grasp_fleet_sdf::models(world)?;
    for plugin in &world.plugins {
        if crate::grasp_fleet_sdf::is_plugin(plugin)
            || crate::joint_posture::is_plugin(plugin)
            || crate::scheduled_link_force::is_plugin(plugin)
        {
            continue;
        }
        #[cfg(feature = "gpu-batch")]
        if crate::gpu_scene::is_plugin(plugin) {
            continue;
        }
        // The caller preflights this configuration through its closed typed parser.
        if crate::mounted_guide::is_plugin(plugin)
            || crate::continuous_collision::is_plugin(plugin)
            || crate::damped_sole::is_plugin(plugin)
            || crate::apply_link_wrench::is_plugin(plugin)
            || crate::deformable::is_plugin(plugin)
            || crate::free_rotation::is_plugin(plugin)
            || crate::contact_promotion_sdf::is_plugin(plugin)
            || crate::primary_contact::sdf::is_plugin(plugin)
        {
            continue;
        }
        let Some(system) = (0..WORLD_SYSTEMS.len()).find(|system| is_system(plugin, *system))
        else {
            return Err(LoadError::Unsupported {
                entity: world.name.clone(),
                feature: "world plugins",
            });
        };
        let (_, _, duplicate, configuration) = WORLD_SYSTEMS[system];
        require(!seen[system], &world.name, duplicate)?;
        seen[system] = true;
        require(is_admitted(plugin, system), &world.name, configuration)?;
        // The selected backend is already installed once by load_world_configured.
        // Legacy metadata does not create a second system or load a library.
    }
    Ok(seen[SENSORS])
}

#[cfg(test)]
#[path = "../tests/private/world_systems.rs"]
mod tests;
