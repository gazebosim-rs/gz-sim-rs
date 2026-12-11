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

fn engine_metadata(xml: &str, root: roxmltree::Node<'_, '_>) -> bool {
    let mut payload = content(root);
    let Some(engine) = payload.next() else {
        return true;
    };
    if payload.next().is_some()
        || !engine.has_tag_name("engine")
        || engine.attributes().len() != 0
        || engine.namespaces().next().is_some()
    {
        return false;
    }
    let mut payload = content(engine);
    let Some(filename) = payload.next() else {
        return false;
    };
    if payload.next().is_some()
        || !filename.has_tag_name("filename")
        || filename.attributes().len() != 0
        || filename.namespaces().next().is_some()
    {
        return false;
    }
    // Admit one ordinary XML text node; do not concatenate CDATA/comments into
    // a different filename than native TinyXML's first lexical text node.
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(&xml[filename.range()]);
    let plain = matches!(reader.read_event(), Ok(Event::Start(_)))
        && matches!(reader.read_event(), Ok(Event::Text(_)))
        && matches!(reader.read_event(), Ok(Event::End(_)))
        && matches!(reader.read_event(), Ok(Event::Eof));
    plain
        && matches!(
            filename
                .text()
                .unwrap_or_default()
                .trim_matches([' ', '\t', '\r', '\n']),
            "gz-physics-dartsim-plugin" | "gz-physics-mujoco-plugin" | "gz-physics-tpe-plugin"
        )
}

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

pub(super) fn validate(world: &sdformat::World) -> Result<bool, LoadError> {
    let mut targets = Vec::new();
    camera_targets(&world.models, &mut targets);
    require(
        targets.len() <= 1 || targets.iter().all(|target| *target == [64, 64]),
        &world.name,
        "paired cameras require 64 by 64 targets",
    )?;
    let (
        mut physics,
        mut sensors,
        mut altimeter,
        mut air_pressure,
        mut magnetometer,
        mut air_speed,
        mut logical_camera,
        mut broadcaster,
    ) = (false, false, false, false, false, false, false, false);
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
        let is_physics = is_physics_plugin(plugin);
        let is_sensors = plugin.name == "gz::sim::systems::Sensors"
            && plugin.filename == "gz-sim-sensors-system";
        let is_altimeter = plugin.name == "gz::sim::systems::Altimeter"
            && plugin.filename == "gz-sim-altimeter-system";
        let is_air_pressure = plugin.name == "gz::sim::systems::AirPressure"
            && plugin.filename == "gz-sim-air-pressure-system";
        let is_air_speed = plugin.name == "gz::sim::systems::AirSpeed"
            && plugin.filename == "gz-sim-air-speed-system";
        let is_logical_camera = plugin.name == "gz::sim::systems::LogicalCamera"
            && plugin.filename == "gz-sim-logical-camera-system";
        let is_magnetometer = plugin.name == "gz::sim::systems::Magnetometer"
            && plugin.filename == "gz-sim-magnetometer-system";
        require(
            is_physics
                || is_scene_broadcaster(plugin)
                || is_sensors
                || is_altimeter
                || is_air_pressure
                || is_magnetometer
                || is_air_speed
                || is_logical_camera,
            &world.name,
            "world plugins",
        )?;
        let (seen, feature) = if is_physics {
            (&mut physics, "duplicate Physics configuration")
        } else if is_scene_broadcaster(plugin) {
            (&mut broadcaster, "duplicate SceneBroadcaster configuration")
        } else if is_sensors {
            (&mut sensors, "duplicate Sensors configuration")
        } else if is_altimeter {
            (&mut altimeter, "duplicate Altimeter configuration")
        } else if is_air_pressure {
            (&mut air_pressure, "duplicate AirPressure configuration")
        } else if is_air_speed {
            (&mut air_speed, "duplicate AirSpeed configuration")
        } else if is_logical_camera {
            (&mut logical_camera, "duplicate LogicalCamera configuration")
        } else {
            (&mut magnetometer, "duplicate Magnetometer configuration")
        };
        require(!*seen, &world.name, feature)?;
        *seen = true;
        let invalid = || LoadError::Unsupported {
            entity: world.name.clone(),
            feature: if is_physics {
                "Physics system configuration"
            } else if is_scene_broadcaster(plugin) {
                "SceneBroadcaster system configuration"
            } else if is_sensors {
                "Sensors system configuration"
            } else if is_altimeter {
                "Altimeter system configuration"
            } else if is_air_pressure {
                "AirPressure system configuration"
            } else if is_air_speed {
                "AirSpeed system configuration"
            } else if is_logical_camera {
                "LogicalCamera system configuration"
            } else {
                "Magnetometer system configuration"
            },
        };
        let document = roxmltree::Document::parse(&plugin.xml).map_err(|_| invalid())?;
        let root = document.root_element();
        if root.tag_name().name() != "plugin"
            || root.namespaces().next().is_some()
            || root
                .attributes()
                .any(|a| a.namespace().is_some() || !matches!(a.name(), "name" | "filename"))
            || root
                .attribute("name")
                .map(|s| s.trim_matches([' ', '\t', '\r', '\n']))
                != Some(plugin.name.as_str())
            || root
                .attribute("filename")
                .map(|s| s.trim_matches([' ', '\t', '\r', '\n']))
                != Some(plugin.filename.as_str())
            || if is_physics {
                !engine_metadata(&plugin.xml, root)
            } else {
                content(root).next().is_some()
            }
        {
            return Err(invalid());
        }
        // The selected backend is already installed once by load_world_configured.
        // Legacy metadata does not create a second system or load a library.
    }
    Ok(sensors)
}

#[cfg(test)]
#[path = "../tests/private/world_systems.rs"]
mod tests;
