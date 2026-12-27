// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Admission of newly retained SDF metadata before any simulation is created.

use crate::{LoadError, require};

#[cfg(test)]
pub(super) fn validate(
    world: &sdformat::World,
    magnetic_consumer: bool,
    air_speed_consumer: bool,
) -> Result<(), LoadError> {
    validate_for_engine(world, magnetic_consumer, air_speed_consumer, false, false)
}

pub(super) fn validate_for_engine(
    world: &sdformat::World,
    magnetic_consumer: bool,
    air_speed_consumer: bool,
    allow_local_robot: bool,
    force_torque_consumer: bool,
) -> Result<(), LoadError> {
    let name = &world.name;
    require(world.joints.is_empty(), name, "world joints")?;
    require(world.extensions.is_empty(), name, "world extensions")?;
    // Only the caller's complete typed AirSpeed preflight admits nonzero wind.
    // This is sensor-relative airflow; model/link wind forces remain refused.
    require(
        world
            .wind_linear_velocity
            .iter()
            .all(|value| value.is_finite())
            && (air_speed_consumer || world.wind_linear_velocity == [0.0; 3]),
        name,
        "world wind",
    )?;
    // The caller's complete typed magnetometer preflight runs before Simulation
    // creation. Only that admitted consumer may enable a nondefault finite field.
    require(
        world.magnetic_field.iter().all(|value| value.is_finite())
            && (magnetic_consumer || world.magnetic_field == [5.5645e-6, 22.8758e-6, -42.3884e-6]),
        name,
        "world magnetic field",
    )?;
    let atmosphere = &world.atmosphere;
    let default_atmosphere = sdformat::Atmosphere::default();
    require(
        atmosphere.atmosphere_type == default_atmosphere.atmosphere_type
            && atmosphere.temperature_kelvin == default_atmosphere.temperature_kelvin
            && atmosphere.temperature_gradient == default_atmosphere.temperature_gradient
            && atmosphere.pressure == default_atmosphere.pressure
            && atmosphere.source.is_none()
            && atmosphere.xml.is_none(),
        name,
        "world atmosphere",
    )?;
    for model in &world.models {
        validate_model(model, allow_local_robot, force_torque_consumer)?;
    }
    Ok(())
}

fn validate_model(
    model: &sdformat::Model,
    allow_local_robot: bool,
    force_torque_consumer: bool,
) -> Result<(), LoadError> {
    let name = &model.scoped_name;
    require(!model.enable_wind, name, "model wind")?;
    require(model.raw_namespace.is_none(), name, "model namespace")?;
    require(model.extensions.is_empty(), name, "model extensions")?;
    for link in &model.links {
        let name = &link.scoped_name;
        require(link.lights.is_empty(), name, "link lights")?;
        require(link.particle_emitters.is_empty(), name, "particle emitters")?;
        require(link.projectors.is_empty(), name, "projectors")?;
        for collision in &link.collisions {
            require(
                crate::bounceless(&collision.surface),
                name,
                "collision bounce metadata",
            )?;
            require(
                collision
                    .density
                    .is_none_or(|density| density.is_finite() && density > 0.0),
                name,
                "collision density",
            )?;
            require(
                collision.laser_retro.is_none_or(f64::is_finite),
                name,
                "collision laser intensity",
            )?;
            require(
                !matches!(collision.geometry, sdformat::Geometry::Empty),
                name,
                "collision geometry",
            )?;
        }
        for sensor in &link.sensors {
            validate_sensor(sensor, name)?;
        }
    }
    for joint in &model.joints {
        let name = format!("{}::{}", model.scoped_name, joint.name);
        require(
            joint.kind != sdformat::JointKind::Gearbox
                && (allow_local_robot || joint.kind != sdformat::JointKind::Screw)
                && (allow_local_robot || joint.kind != sdformat::JointKind::Ball),
            &name,
            "joints (unsupported type)",
        )?;
        require(joint.physics_xml.is_none(), &name, "joint physics metadata")?;
        for axis in [joint.axis.as_ref(), joint.axis2.as_ref()]
            .into_iter()
            .flatten()
        {
            require(axis.mimic.is_none(), &name, "joint mimic")?;
        }
        require(
            joint.sensors.is_empty()
                || force_torque_consumer
                    && joint.sensors.iter().all(|s| s.force_torque().is_some()),
            &name,
            "joint sensors",
        )?;
    }
    for child in &model.models {
        validate_model(child, allow_local_robot, force_torque_consumer)?;
    }
    Ok(())
}

fn validate_sensor(sensor: &sdformat::Sensor, parent: &str) -> Result<(), LoadError> {
    let name = format!("{parent}::{}", sensor.name);
    require(!sensor.visualize, &name, "sensor visualization")?;
    require(sensor.plugins.is_empty(), &name, "sensor plugins")?;
    require(sensor.extensions.is_empty(), &name, "sensor extensions")?;
    require(
        sensor.imu().is_some()
            // The loader runs strict ContactSensor preflight before this guard.
            || sensor.contact().is_some()
            || sensor.altimeter().is_some()
            || sensor.air_pressure().is_some()
            || sensor.air_speed().is_some()
            || sensor.magnetometer().is_some()
            || crate::supports_camera_sensor(sensor)
            // The loader runs strict LogicalCamera preflight before this guard.
            || matches!(sensor.effective_type(), Some(
                sdformat::SensorType::Lidar | sdformat::SensorType::LogicalCamera
            )),
        &name,
        "non-IMU sensors",
    )
}

#[cfg(test)]
#[path = "../tests/private/producer_guard.rs"]
mod tests;

#[cfg(test)]
#[path = "../tests/private/world_light_guard.rs"]
mod world_light_tests;
