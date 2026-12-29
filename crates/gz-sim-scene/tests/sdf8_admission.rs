// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_scene::{
    CameraSensor, EntityKind, LoadError, Name, PhysicsEngine, WorldPose, load_world_with_sdf_step,
    reset_loaded_world,
};
use sdformat::{NoResources, Resource, ResourceResolver};
use std::{sync::Arc, time::Duration};
#[path = "support/collision_density.rs"]
mod density;
#[path = "support/world_light.rs"]
mod light;

fn world(
    extra: &str,
    model_attributes: &str,
    model_extra: &str,
    link_extra: &str,
    collision_extra: &str,
    sensor: &str,
) -> String {
    format!(
        "<sdf version='1.12'><world name='default'>{extra}<model name='robot' {model_attributes}><static>true</static>{model_extra}<link name='body'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry>{collision_extra}</collision>{link_extra}{sensor}</link></model></world></sdf>"
    )
}
fn rejected(xml: &str, feature: &'static str) {
    let result = load_world_with_sdf_step(xml, "sdf8", "default", &NoResources, PhysicsEngine::Tpe);
    assert!(
        matches!(&result, Err(LoadError::Unsupported { feature: actual, .. }) if *actual == feature),
        "expected unsupported {feature:?}; actual error: {:?}; loaded: {}; XML: {xml}",
        result.as_ref().err(),
        result.is_ok(),
    );
}
#[test]
fn newly_parsed_runtime_effects_are_rejected_before_scene_creation() {
    for (extra, expected) in [
        ("<light name='lamp' type='point'/>", "world lights"),
        (
            "<wind><linear_velocity>1 0 0</linear_velocity></wind>",
            "world wind",
        ),
        (
            "<magnetic_field>0 0 0</magnetic_field>",
            "world magnetic field",
        ),
        (
            "<atmosphere type='adiabatic'><pressure>100000</pressure></atmosphere>",
            "world atmosphere",
        ),
        (
            "<vendor_extension>payload</vendor_extension>",
            "world extensions",
        ),
    ] {
        let xml = world(extra, "", "", "", "", "");
        if expected == "world lights" {
            light::assert_static_world_light(&xml, "sdf8");
        } else {
            rejected(&xml, expected);
        }
    }
    rejected(
        &world("", "namespace='robot'", "", "", "", ""),
        "model namespace",
    );
    rejected(
        &world("", "", "<enable_wind>true</enable_wind>", "", "", ""),
        "model wind",
    );
    rejected(
        &world("", "", "<vendor_extension/>", "", "", ""),
        "model extensions",
    );
    rejected(
        &world("", "", "", "<light name='lamp' type='point'/>", "", ""),
        "link lights",
    );
    density::assert_static_density(
        &world("", "", "", "", "<density>1000</density>", ""),
        "sdf8",
    );
    rejected(
        &world(
            "",
            "",
            "",
            "",
            "",
            "<sensor name='imu' type='imu'><imu/><visualize>true</visualize></sensor>",
        ),
        "sensor visualization",
    );
    rejected(
        &world(
            "",
            "",
            "",
            "",
            "",
            "<sensor name='imu' type='imu'><imu/><plugin name='p' filename='p.so'/></sensor>",
        ),
        "sensor plugins",
    );
    let camera_xml = world(
        "",
        "",
        "",
        "",
        "",
        "<sensor name='camera' type='camera'><camera><image/><clip/></camera></sensor>",
    );
    let mut sim = load_world_with_sdf_step(
        &camera_xml,
        "sdf8",
        "default",
        &NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    let metadata = |sim: &gz_sim_core::Simulation| {
        let cameras: Vec<_> = sim
            .world()
            .iter_entities()
            .filter(|entity| entity.contains::<CameraSensor>())
            .collect();
        assert_eq!(cameras.len(), 1);
        let entity = &cameras[0];
        assert_eq!(
            entity.get::<Name>().unwrap().0,
            "default::robot::body::camera"
        );
        assert_eq!(entity.get::<EntityKind>(), Some(&EntityKind::Sensor));
        entity.get::<CameraSensor>().unwrap().0.clone()
    };
    let original = metadata(&sim);
    assert_eq!(original.name, "camera");
    assert_eq!(original.kind, "camera");
    assert_eq!(
        original.effective_type(),
        Some(sdformat::SensorType::Camera)
    );
    assert_eq!(original.pose, sdformat::Pose::default());
    assert_eq!(original.update_rate, 0.0);
    assert!(!original.always_on && !original.visualize && !original.enable_metrics);
    assert!(original.plugins.is_empty() && original.extensions.is_empty());
    assert!(original.topic.is_empty() && original.frame_id.is_empty());
    assert_eq!(original.gz_frame_id, None);
    assert_eq!(
        original.configuration_xml,
        "<camera><image/><clip/></camera>"
    );
    assert_eq!(original.source.uri, "sdf8");
    let camera = original.camera().unwrap();
    assert_eq!((camera.image_width, camera.image_height), (320, 240));
    assert_eq!(camera.pixel_format, sdformat::CameraPixelFormat::RgbInt8);
    assert_eq!(camera.anti_aliasing, 4);
    assert_eq!(
        (camera.horizontal_fov, camera.near_clip, camera.far_clip),
        (1.047, 0.1, 100.0)
    );
    let expected = sdformat::Camera {
        name: "__default__".into(),
        lens: sdformat::CameraLens {
            has_intrinsics: false,
            has_projection: false,
            ..Default::default()
        },
        source: camera.source.clone(),
        ..Default::default()
    };
    assert_eq!(camera.source.as_ref().unwrap().uri, "sdf8");
    assert_eq!(camera, &expected);
    let step = sim.step_duration();
    sim.step_exact(2).unwrap();
    assert_eq!(sim.elapsed(), step * 2);
    assert!(Arc::ptr_eq(&original, &metadata(&sim)));
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(sim.elapsed(), Duration::ZERO);
    assert!(Arc::ptr_eq(&original, &metadata(&sim)));
    rejected(
        &camera_xml.replace(
            "<image/>",
            "<image><width>4097</width><height>241</height></image>",
        ),
        "non-IMU sensors",
    );
}
#[test]
fn native_default_world_values_remain_admitted_and_resettable() {
    let xml = world(
        "<wind><linear_velocity>0 0 0</linear_velocity></wind><magnetic_field>0.0000055645 0.0000228758 -0.0000423884</magnetic_field>",
        "",
        "<enable_wind>false</enable_wind>",
        "",
        "",
        "",
    );
    let inert_visualization = world(
        "",
        "",
        "",
        "",
        "",
        "<sensor name='imu' type='imu'><visualize>false</visualize><imu/></sensor>",
    );
    assert!(
        load_world_with_sdf_step(
            &inert_visualization,
            "inert-visualization",
            "default",
            &NoResources,
            PhysicsEngine::Tpe
        )
        .is_ok()
    );
    let empty_namespace = world("", "namespace=''", "", "", "", "");
    assert!(
        load_world_with_sdf_step(
            &empty_namespace,
            "empty-namespace",
            "default",
            &NoResources,
            PhysicsEngine::Tpe
        )
        .is_ok()
    );
    let mut sim = load_world_with_sdf_step(
        &xml,
        "defaults",
        "default",
        &NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap();
    sim.step_exact(2).unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    sim.step_exact(1).unwrap();
}
struct MergedResource {
    link_extra: &'static str,
}
impl ResourceResolver for MergedResource {
    fn resolve(&self, uri: &str, _: &str) -> Result<Resource, String> {
        assert_eq!(uri, "model://part");
        Ok(Resource {
            canonical_uri: "file:///part.sdf".into(),
            xml: format!(
                "<sdf version='1.12'><model name='part' namespace='ignored'><enable_wind>true</enable_wind><link name='imported'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>{}</link></model></sdf>",
                self.link_extra
            ),
        })
    }
}
#[test]
fn merged_children_are_checked_without_rejecting_provenance() {
    let xml = "<sdf version='1.12'><world name='default'><model name='robot'><static>true</static><link name='body'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link><include merge='true'><uri>model://part</uri></include></model></world></sdf>";
    let mut sim = load_world_with_sdf_step(
        xml,
        "merged",
        "default",
        &MergedResource { link_extra: "" },
        PhysicsEngine::Rapier,
    )
    .unwrap();
    assert!(sim.world().iter_entities().any(|e| {
        e.get::<Name>()
            .is_some_and(|n| n.0 == "default::robot::imported")
    }));
    sim.step_exact(1).unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    let result = load_world_with_sdf_step(
        xml,
        "merged",
        "default",
        &MergedResource {
            link_extra: "<light name='lamp' type='point'/>",
        },
        PhysicsEngine::Rapier,
    );
    assert!(matches!(
        result,
        Err(LoadError::Unsupported {
            feature: "link lights",
            ..
        })
    ));
    let result = load_world_with_sdf_step(
        xml,
        "merged",
        "default",
        &MergedResource {
            link_extra: "<enable_wind>true</enable_wind>",
        },
        PhysicsEngine::Rapier,
    );
    assert!(matches!(
        result,
        Err(LoadError::Unsupported {
            feature: "link wind",
            ..
        })
    ));
}

fn link(name: &str) -> String {
    format!(
        "<link name='{name}'><collision name='shape'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision></link>"
    )
}

#[test]
fn newly_parsed_world_and_joint_constraints_fail_before_runtime() {
    let empty_collision = world("", "", "", "", "", "").replace(
        "<geometry><sphere><radius>0.5</radius></sphere></geometry>",
        "",
    );
    rejected(&empty_collision, "collision geometry");
    let world_joint = "<joint name='joint' type='revolute'><parent>world</parent><child>robot::body</child><axis><xyz>0 0 1</xyz></axis></joint>";
    rejected(&world(world_joint, "", "", "", "", ""), "world joints");
    let base = format!("{}{}", link("a"), link("b"));
    let leader = "<joint name='leader' type='revolute'><parent>world</parent><child>a</child><axis><xyz>0 0 1</xyz></axis></joint>";
    let follower = "<joint name='follower' type='revolute'><parent>world</parent><child>b</child><axis><xyz>0 0 1</xyz><mimic joint='leader' axis='axis'/></axis></joint>";
    let xml = format!(
        "<sdf version='1.12'><world name='default'><model name='robot'>{base}{leader}{follower}</model></world></sdf>"
    );
    rejected(&xml, "joint mimic");
    let ball = "<joint name='hinge' type='ball'><parent>world</parent><child>a</child></joint>";
    let xml = format!(
        "<sdf version='1.12'><world name='default'><model name='robot'>{base}{ball}</model></world></sdf>"
    );
    rejected(&xml, "joints (unsupported type)");
    let physics = "<joint name='hinge' type='revolute'><parent>world</parent><child>a</child><axis><xyz>0 0 1</xyz></axis><physics><ode><cfm>0.1</cfm></ode></physics></joint>";
    let xml = format!(
        "<sdf version='1.12'><world name='default'><model name='robot'>{base}{physics}</model></world></sdf>"
    );
    rejected(&xml, "joint physics metadata");
}

#[test]
fn the_axis_of_a_fixed_joint_is_ignored() {
    let xml = format!(
        "<sdf version='1.12'><world name='default'><model name='robot'>{}{}<joint name='mount'\
         type='fixed'><parent>a</parent><child>b</child><axis><xyz>0 0 1</xyz></axis></joint>\
         </model></world></sdf>",
        link("a"),
        link("b")
    );
    let engine = PhysicsEngine::MultiFidelity;
    let mut sim = load_world_with_sdf_step(&xml, "sdf8", "default", &NoResources, engine).unwrap();
    sim.step_exact(1).unwrap();

    let mimic = xml
        .replace(
            "</model>",
            &format!(
                "{}<joint name='hinge' type='revolute'><parent>b</parent><child>c</child>\
                 <axis><xyz>0 0 1</xyz></axis></joint></model>",
                link("c")
            ),
        )
        .replacen(
            "</xyz>",
            "</xyz><mimic joint='hinge' axis='axis'><multiplier>1</multiplier></mimic>",
            1,
        );
    let refused = load_world_with_sdf_step(&mimic, "sdf8", "default", &NoResources, engine);
    let refused = refused.err().unwrap().to_string();
    assert!(refused.contains("joint mimic"), "{refused}");
}

#[test]
fn joint_physics_that_states_only_defaults_changes_nothing() {
    let load = |physics: &str| {
        let xml = format!(
            "<sdf version='1.12'><world name='default'><model name='robot'><link name='link'>\
             <pose>1 0 0 0 0 0</pose><collision name='c'><geometry><sphere><radius>0.1</radius>\
             </sphere></geometry></collision></link><joint name='hinge' type='revolute'>\
             <pose>-1 0 0 0 0 0</pose><parent>world</parent><child>link</child>\
             <axis><xyz>0 1 0</xyz></axis>{physics}</joint></model></world></sdf>"
        );
        let engine = PhysicsEngine::MultiFidelity;
        load_world_with_sdf_step(&xml, "sdf8", "default", &NoResources, engine)
    };
    let gains = "<cfm>0</cfm><erp>0.20000000000000001</erp>";
    let all = format!(
        "<physics><simbody><must_be_loop_joint>false</must_be_loop_joint></simbody><ode>\
         <cfm_damping>0</cfm_damping><implicit_spring_damper>false</implicit_spring_damper>\
         <fudge_factor>0</fudge_factor>{gains}<bounce>0</bounce><max_force>0.0</max_force>\
         <velocity>0</velocity><limit>{gains}</limit><suspension>{gains}</suspension></ode>\
         <provide_feedback>false</provide_feedback></physics>"
    );
    let swung = |physics| {
        let mut sim = load(physics).unwrap();
        sim.step_exact(100).unwrap();
        let mut links = sim.world_mut().query::<(&Name, &WorldPose)>();
        let link = links.iter(sim.world()).find(|(n, _)| n.0.ends_with("link"));
        link.unwrap().1.translation
    };
    let plain = swung("");
    assert!(plain[2] < -0.01);
    for physics in ["<physics/>", "<physics><ode/></physics>", &all] {
        assert_eq!(swung(physics), plain, "{physics}");
    }

    for (default, other) in [
        ("<max_force>0.0<", "<max_force>1<"),
        ("<limit><cfm>0<", "<limit><cfm>0.1<"),
        (
            "<suspension><cfm>0</cfm><erp>0.20000000000000001<",
            "<suspension><cfm>0</cfm><erp>0.8<",
        ),
        ("feedback>false<", "feedback>true<"),
        ("<ode>", "<ode unknown='1'>"),
        ("<limit>", "<limit><bounce>0</bounce>"),
        ("<max_force>0.0<", "<max_force>0<!-- -->.1<"),
    ] {
        assert!(all.contains(default));
        let refused = load(&all.replace(default, other)).err().unwrap();
        assert!(
            refused.to_string().contains("joint physics metadata"),
            "{other}: {refused}"
        );
    }
}

#[test]
fn producer_camera_lens_presence_survives_default_valued_explicit_fields() {
    fn camera(lens: &str) -> sdformat::Camera {
        let sensor = format!(
            "<sensor name='camera' type='camera'><camera><image><width>64</width><height>64</height><format>R8G8B8</format></image><clip><near>0.1</near><far>10</far></clip>{lens}</camera></sensor>"
        );
        let source = world("", "", "", "", "", &sensor);
        let mut sdf = sdformat::load_str(&source, "camera-presence", &NoResources).unwrap();
        let sensor = sdf.worlds[0].models[0].links[0].sensors.remove(0);
        let sdformat::SensorConfig::Camera(camera) = sensor.config else {
            panic!("camera config")
        };
        *camera
    }
    let omitted = camera("");
    assert!(!omitted.lens.has_intrinsics);
    assert!(!omitted.lens.has_projection);
    let explicit = camera(
        "<lens><intrinsics><fx>277</fx><fy>277</fy><cx>160</cx><cy>120</cy><s>0</s></intrinsics><projection><p_fx>277</p_fx><p_fy>277</p_fy><p_cx>160</p_cx><p_cy>120</p_cy><tx>0</tx><ty>0</ty></projection></lens>",
    );
    assert!(explicit.lens.has_intrinsics);
    assert!(explicit.lens.has_projection);
    assert_eq!(omitted.lens.intrinsics, explicit.lens.intrinsics);
    assert_eq!(omitted.lens.projection, explicit.lens.projection);
}

#[test]
fn revolute_pitch_is_preserved_as_metadata_across_step_and_reset() {
    use gz_sim_scene::JointDefinition;
    let xml = include_str!("fixtures/pendulum.sdf").replace(
        "</joint>",
        "<screw_thread_pitch>0.4</screw_thread_pitch></joint>",
    );
    let mut sim = load_world_with_sdf_step(
        &xml,
        "joint-pitch",
        "default",
        &NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let value = |sim: &gz_sim_core::Simulation| {
        let joint = sim
            .world()
            .iter_entities()
            .find(|e| {
                e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::robot::hinge")
            })
            .unwrap();
        let definition = joint.get::<JointDefinition>().unwrap();
        assert_eq!(definition.0.kind, sdformat::JointKind::Revolute);
        assert_eq!(definition.0.screw_thread_pitch, 0.4);
        assert!((definition.0.legacy_thread_pitch() - (-15.707963267948966)).abs() < 1e-14);
    };
    value(&sim);
    sim.step_exact(2).unwrap();
    value(&sim);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    value(&sim);
}
