// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use super::*;
use sdformat::{
    AxisMimic, ExtensionMetadata, Light, ParticleEmitter, Plugin, Projector, Sensor, SensorConfig,
};

type Edit = (&'static str, fn(&mut sdformat::World));

fn world() -> sdformat::World {
    let xml = "<sdf version='1.12'><world name='default'><model name='robot'><link name='body'><collision name='c'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision><sensor name='imu' type='imu'><imu/></sensor></link><joint name='hinge' type='revolute'><parent>world</parent><child>body</child><axis><xyz>0 0 1</xyz></axis></joint></model></world></sdf>";
    sdformat::load_str(xml, "guard", &sdformat::NoResources)
        .unwrap()
        .worlds
        .remove(0)
}
fn extension(source: sdformat::Source) -> ExtensionMetadata {
    ExtensionMetadata {
        tag: "vendor".into(),
        attributes: vec![],
        xml: "<vendor/>".into(),
        source,
    }
}
fn failure(world: &sdformat::World, feature: &str) {
    let error = validate(world, false, false).unwrap_err();
    assert!(matches!(error, LoadError::Unsupported { feature: actual, .. } if actual == feature));
}
#[test]
fn altimeter_preflight_admits_typed_family_and_preserves_metadata_refusals() {
    let altimeter_world = || {
        sdformat::load_str(
            include_str!("../fixtures/m13_altimeter.sdf"),
            "altimeter-preflight",
            &sdformat::NoResources,
        )
        .expect("typed altimeter fixture")
        .worlds
        .remove(0)
    };
    assert!(validate(&altimeter_world(), false, false).is_ok());
    for config in [
        SensorConfig::Unconfigured,
        SensorConfig::NavSat(Box::default()),
    ] {
        let mut value = altimeter_world();
        value.models[0].links[0].sensors[0].config = config;
        failure(&value, "non-IMU sensors");
    }
    // AirSpeed is now a retained family. The generic envelope admits its typed
    // configuration, while its full preflight still refuses a stale kind tag.
    let source = sdformat::load_str(
        include_str!("../fixtures/m13_altimeter.sdf"),
        "altimeter-kind-drift",
        &sdformat::NoResources,
    )
    .unwrap();
    let mut drifted = altimeter_world();
    let name = format!(
        "{}::{}",
        drifted.models[0].links[0].scoped_name, drifted.models[0].links[0].sensors[0].name
    );
    drifted.models[0].links[0].sensors[0].config = SensorConfig::AirSpeed(Box::default());
    assert!(validate(&drifted, false, false).is_ok());
    assert!(
        matches!(crate::air_speed::preflight(&source, &drifted, crate::PhysicsEngine::Rapier),
        Err(LoadError::Unsupported { entity, feature: "Rapier ideal air_speed" }) if entity == name)
    );
    let cases: [Edit; 3] = [
        ("sensor visualization", |w| {
            w.models[0].links[0].sensors[0].visualize = true
        }),
        ("sensor plugins", |w| {
            w.models[0].links[0].sensors[0].plugins.push(Plugin {
                name: "p".into(),
                filename: "p.so".into(),
                xml: "<plugin/>".into(),
            })
        }),
        ("sensor extensions", |w| {
            let s = &mut w.models[0].links[0].sensors[0];
            s.extensions.push(extension(s.source.clone()));
        }),
    ];
    for (expected, edit) in cases {
        let mut value = altimeter_world();
        edit(&mut value);
        failure(&value, expected);
    }
}
#[test]
fn pressure_preflight_admits_typed_family_and_rejects_nondefault_atmosphere() {
    let pressure_world = || {
        sdformat::load_str(
            include_str!("../fixtures/m15_air_pressure.sdf"),
            "pressure-preflight",
            &sdformat::NoResources,
        )
        .unwrap()
        .worlds
        .remove(0)
    };
    assert!(validate(&pressure_world(), false, false).is_ok());
    let mut stated = pressure_world();
    stated.atmosphere.source = Some(stated.source.clone());
    stated.atmosphere.xml = Some("<atmosphere type='adiabatic'/>".into());
    assert!(validate(&stated, false, false).is_ok());
    let cases: [Edit; 4] = [
        ("world atmosphere", |world| {
            world.atmosphere.temperature_kelvin = f64::NAN
        }),
        ("world atmosphere", |world| {
            world.atmosphere.pressure = 100000.0
        }),
        ("world atmosphere", |world| {
            world.atmosphere.temperature_kelvin = 280.0
        }),
        ("world atmosphere", |world| {
            world.atmosphere.temperature_gradient = 0.0
        }),
    ];
    for (expected, edit) in cases {
        let mut value = pressure_world();
        edit(&mut value);
        failure(&value, expected);
    }
}

#[test]
fn world_admission_keeps_native_defaults_and_rejects_unconsumed_fields() {
    assert!(validate(&world(), false, false).is_ok());
    let cases: [Edit; 6] = [
        ("world lights", |w| w.lights.push(Light::default())),
        ("world joints", |w| {
            w.joints.push(w.models[0].joints[0].clone())
        }),
        ("world extensions", |w| {
            w.extensions.push(extension(w.source.clone()))
        }),
        ("world wind", |w| w.wind_linear_velocity[0] = 1.0),
        ("world magnetic field", |w| w.magnetic_field[0] = 0.0),
        ("world atmosphere", |w| w.atmosphere.pressure = 100000.0),
    ];
    for (expected, edit) in cases {
        let mut value = world();
        edit(&mut value);
        if expected == "world lights" {
            super::world_light_tests::assert_world_light_metadata(&value);
        } else {
            failure(&value, expected);
        }
    }
}
#[test]
fn model_link_and_sensor_metadata_are_checked_recursively() {
    let cases: [Edit; 12] = [
        ("model wind", |w| w.models[0].enable_wind = true),
        ("model namespace", |w| {
            w.models[0].raw_namespace = Some("robot".into())
        }),
        ("model namespace", |w| {
            w.models[0].raw_namespace = Some(String::new())
        }),
        ("model extensions", |w| {
            let m = &mut w.models[0];
            m.extensions.push(extension(m.source.clone()));
        }),
        ("link lights", |w| {
            w.models[0].links[0].lights.push(Light::default())
        }),
        ("particle emitters", |w| {
            w.models[0].links[0]
                .particle_emitters
                .push(ParticleEmitter::default())
        }),
        ("projectors", |w| {
            w.models[0].links[0].projectors.push(Projector::default())
        }),
        ("collision density", |w| {
            w.models[0].links[0].collisions[0].density = Some(1000.0)
        }),
        ("collision geometry", |w| {
            w.models[0].links[0].collisions[0].geometry = sdformat::Geometry::Empty
        }),
        ("sensor visualization", |w| {
            w.models[0].links[0].sensors[0].visualize = true
        }),
        ("sensor plugins", |w| {
            w.models[0].links[0].sensors[0].plugins.push(Plugin {
                name: "p".into(),
                filename: "p.so".into(),
                xml: "<plugin/>".into(),
            })
        }),
        ("sensor extensions", |w| {
            let s = &mut w.models[0].links[0].sensors[0];
            s.extensions.push(extension(s.source.clone()));
        }),
    ];
    for (expected, edit) in cases {
        let mut value = world();
        edit(&mut value);
        if expected == "collision density" {
            assert_explicit_density_metadata(&value);
        } else {
            failure(&value, expected);
        }
    }
    let mut value = world();
    value.models[0].links[0].sensors[0].config = SensorConfig::Camera(Box::default());
    failure(&value, "non-IMU sensors");
    let mut value = world();
    let child = value.models[0].clone();
    value.models[0].models.push(child);
    value.models[0].models[0].enable_wind = true;
    failure(&value, "model wind");
}
#[test]
fn joint_metadata_and_joint_sensor_envelopes_are_not_silently_dropped() {
    for kind in [
        sdformat::JointKind::Ball,
        sdformat::JointKind::Gearbox,
        sdformat::JointKind::Screw,
    ] {
        let mut value = world();
        value.models[0].joints[0].kind = kind;
        failure(&value, "joints (unsupported type)");
    }
    let mut value = world();
    value.models[0].joints[0].physics_xml = Some("<physics/>".into());
    failure(&value, "joint physics metadata");
    let mut value = world();
    value.models[0].joints[0].axis.as_mut().unwrap().mimic = Some(AxisMimic {
        joint: "leader".into(),
        axis: "axis".into(),
        multiplier: 1.0,
        offset: 0.0,
        reference: 0.0,
    });
    failure(&value, "joint mimic");
    let mut value = world();
    let sensor = Sensor {
        name: "s".into(),
        config: SensorConfig::Imu(Box::default()),
        ..Sensor::default()
    };
    value.models[0].joints[0].sensors.push(sensor);
    failure(&value, "joint sensors");
}

fn assert_explicit_density_metadata(value: &sdformat::World) {
    let before = format!("{value:?}");
    validate(value, false, false).unwrap();
    assert_eq!(format!("{value:?}"), before);
    let link = &value.models[0].links[0];
    assert_eq!(link.collisions[0].density, Some(1000.0));
    assert_eq!(link.collisions[0].source.uri, "guard");
    assert_eq!(link.inertial.mass, 1.0);
    assert_eq!(link.inertial.inertia, [1., 1., 1., 0., 0., 0.]);
    assert_eq!(link.inertial.pose, sdformat::Pose::default());
}

#[test]
fn explicit_density_guard_refuses_invalid_constructed_values() {
    for density in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut value = world();
        value.models[0].links[0].collisions[0].density = Some(density);
        failure(&value, "collision density");
    }
}

#[test]
fn collision_laser_intensity_must_be_finite() {
    for (retro, admitted) in [
        (Some(0.0), true),
        (Some(-1.0), true),
        (Some(f64::NAN), false),
        (Some(f64::INFINITY), false),
    ] {
        let mut value = world();
        value.models[0].links[0].collisions[0].laser_retro = retro;
        if admitted {
            validate(&value, false, false).unwrap();
        } else {
            failure(&value, "collision laser intensity");
        }
    }
}

#[test]
fn finite_wind_requires_air_speed_admission_and_never_bypasses_nonfinite_refusal() {
    for wind in [[1.0, -2.0, 0.5], [-0.0, 1.0, -0.0]] {
        let mut value = world();
        value.wind_linear_velocity = wind;
        failure(&value, "world wind");
        assert!(validate(&value, true, false).is_err());
        assert!(validate(&value, false, true).is_ok());
    }
    for wind in [
        [f64::NAN, 0.0, 0.0],
        [0.0, f64::INFINITY, 0.0],
        [0.0, 0.0, f64::NEG_INFINITY],
    ] {
        let mut value = world();
        value.wind_linear_velocity = wind;
        failure(&value, "world wind");
        assert!(matches!(
            validate(&value, true, true),
            Err(LoadError::Unsupported {
                feature: "world wind",
                ..
            })
        ));
    }
}

#[test]
fn contact_preflight_and_generic_guard_admit_the_real_fixture_without_dropping_producers() {
    let xml = include_str!("../fixtures/r2_contact.sdf");
    let source = sdformat::load_str(xml, "contact-guard", &sdformat::NoResources).unwrap();
    let original = &source.worlds[0];
    let fresh_world = || {
        sdformat::load_str(xml, "contact-guard", &sdformat::NoResources)
            .expect("same contact fixture")
            .worlds
            .remove(0)
    };
    assert!(
        crate::contact_sensor::preflight(&source, original, crate::PhysicsEngine::Rapier).is_ok()
    );
    assert!(validate(original, false, false).is_ok());
    assert!(
        crate::load_world_with_sdf_step(
            xml,
            "contact-guard",
            "default",
            &sdformat::NoResources,
            crate::PhysicsEngine::Rapier
        )
        .is_ok()
    );
    for case in 0..3 {
        let mut world = fresh_world();
        let sensor = &mut world.models[1].links[0].sensors[0];
        match case {
            0 => sensor.visualize = true,
            1 => sensor.plugins.push(Plugin {
                name: "p".into(),
                filename: "p.so".into(),
                xml: "<plugin/>".into(),
            }),
            _ => sensor.extensions.push(extension(sensor.source.clone())),
        }
        failure(
            &world,
            [
                "sensor visualization",
                "sensor plugins",
                "sensor extensions",
            ][case],
        );
    }
    let mut world = fresh_world();
    world.models[1].links[0].sensors[0].kind = "imu".into();
    assert!(
        crate::contact_sensor::preflight(&source, &world, crate::PhysicsEngine::Rapier).is_err()
    );
}

#[test]
fn typed_default_source_less_bounce_is_not_generic_surface_or_isotropic_friction() {
    let mut value = world();
    let collision = &mut value.models[0].links[0].collisions[0];
    collision.surface.friction.ode.source = Some(collision.source.clone());
    assert!(crate::local_isotropic_friction(&collision.surface).is_some());
    collision.surface.bounce = Some(sdformat::Bounce::default());
    assert!(collision.surface.source.is_none());
    assert!(crate::local_isotropic_friction(&collision.surface).is_some());
    assert!(validate(&value, false, false).is_ok());
    for coefficient in [0.4, f64::NAN] {
        let surface = &mut value.models[0].links[0].collisions[0].surface;
        surface.bounce.as_mut().unwrap().restitution_coefficient = coefficient;
        assert!(crate::local_isotropic_friction(surface).is_none());
        failure(&value, "collision bounce metadata");
    }
}
