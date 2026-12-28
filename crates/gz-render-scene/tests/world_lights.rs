// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_render_protocol::{LightKind, Lighting, Reach, Request};
use gz_render_scene::{SnapshotError, extract, extract_camera};
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    CameraSensor, EntityKind, PhysicsEngine, WorldLight, load_world_with_sdf_step,
    reset_loaded_world,
};
use sdformat::NoResources;

fn scene(xml: &str) -> Simulation {
    load_world_with_sdf_step(
        xml,
        "render-light.sdf",
        "default",
        &NoResources,
        PhysicsEngine::Tpe,
    )
    .unwrap()
}
#[test]
fn every_loaded_light_type_and_disabled_light_refuses_rendering() {
    for kind in ["point", "spot", "directional"] {
        for on in ["true", "false"] {
            let xml = format!(
                "<sdf version='1.12'><world name='default'><light name='lamp' type='{kind}'><light_on>{on}</light_on></light></world></sdf>"
            );
            let sim = scene(&xml);
            let counts = sim.scheduled_system_counts();
            assert_eq!(
                extract(&sim, 1, [0.; 3]),
                Err(SnapshotError::UnsupportedLighting)
            );
            assert_eq!(sim.scheduled_system_counts(), counts);
            assert_eq!(
                extract(&sim, 0, [0.; 3]),
                Err(SnapshotError::InvalidRequest)
            );
        }
    }
}
#[test]
fn light_identity_or_metadata_remains_fail_closed_across_removal_and_reset() {
    let mut sim = scene(
        "<sdf version='1.12'><world name='default'><light name='lamp' type='point'/></world></sdf>",
    );
    let light = sim
        .world()
        .iter_entities()
        .find(|entity| entity.contains::<WorldLight>())
        .unwrap()
        .id();
    let metadata = sim
        .world_mut()
        .entity_mut(light)
        .take::<WorldLight>()
        .unwrap();
    assert_eq!(
        extract(&sim, 1, [0.; 3]),
        Err(SnapshotError::UnsupportedLighting)
    );
    sim.world_mut()
        .entity_mut(light)
        .remove::<EntityKind>()
        .insert(metadata);
    assert_eq!(
        extract(&sim, 2, [0.; 3]),
        Err(SnapshotError::UnsupportedLighting)
    );
    sim.world_mut().entity_mut(light).despawn();
    assert!(extract(&sim, 3, [0.; 3]).is_ok());
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(
        extract(&sim, 4, [0.; 3]),
        Err(SnapshotError::UnsupportedLighting)
    );
}
/// The camera of a world with `elements` in it.
fn camera_scene(elements: &str) -> (Simulation, u64) {
    let base = include_str!("../../gz-sim-scene/tests/fixtures/camera-binding.sdf");
    let sim = scene(&base.replace("</world>", &format!("{elements}</world>")));
    let camera = sim
        .world()
        .iter_entities()
        .find(|e| e.contains::<CameraSensor>())
        .unwrap();
    let id = camera.get::<EntityId>().unwrap().get();
    (sim, id)
}

fn camera_lighting(elements: &str) -> Result<Option<Box<Lighting>>, SnapshotError> {
    let (sim, id) = camera_scene(elements);
    Ok(match extract_camera(&sim, id, 1, [0.; 3])? {
        Request::CalibratedShapeSnapshot { lighting, .. } => lighting,
        _ => None,
    })
}

fn light(kind: &str, elements: &str) -> String {
    format!(
        "<light name='{kind}' type='{kind}'><pose>1 2 3 0 0 1.5707963267948966</pose>{elements}</light>"
    )
}

#[test]
fn a_camera_sees_the_lights_the_scene_and_the_materials_of_its_world() {
    let reach = "<attenuation><range>7</range><linear>0.2</linear><constant>1</constant><quadratic>0.03</quadratic></attenuation>";
    let world = [
        "<scene><ambient>0.1 0.2 0.3 1</ambient><background>0.4 0.5 0.6 1</background></scene>",
        "<model name='shapes'><static>true</static><link name='link'>",
        "<collision name='shape'><geometry><box><size>1 1 1</size></box></geometry></collision>",
        "<visual name='plain'><geometry><box><size>1 1 1</size></box></geometry><material><ambient>1 0 0 1</ambient></material></visual>",
        "<visual name='bright'><cast_shadows>false</cast_shadows><geometry><box><size>1 1 1</size></box></geometry>",
        "<material><diffuse>0 1 0 1</diffuse><specular>0.1 0 0 1</specular><emissive>0 0.2 0 1</emissive></material></visual>",
        "</link></model>",
    ]
    .concat()
        + &light("directional", "<cast_shadows>true</cast_shadows><intensity>0.5</intensity><diffuse>1 0.5 0 1</diffuse><specular>0.2 0.4 0.6 1</specular><direction>2 0 0</direction>")
        + &light("point", reach)
        + &light("spot", &format!("{reach}<direction>0 0 -1</direction><spot><inner_angle>0.3</inner_angle><outer_angle>0.8</outer_angle><falloff>2</falloff></spot>"))
        + &light("point", "<light_on>false</light_on>").replace("name='point'", "name='off'");
    let lighting = camera_lighting(&world).unwrap().unwrap();
    assert_eq!(lighting.ambient, [0.1, 0.2, 0.3]);
    assert_eq!(lighting.background, [0.4, 0.5, 0.6]);

    let [sun, point, spot] = &lighting.lights[..] else {
        panic!("{:?}", lighting.lights)
    };
    assert_eq!(sun.diffuse, [0.5, 0.25, 0.0]);
    assert_eq!(sun.specular, [0.1, 0.2, 0.3]);
    let LightKind::Directional {
        direction: [x, y, z],
        casts_shadows: true,
    } = sun.kind
    else {
        panic!("{sun:?}")
    };
    // The light is turned to the left.
    assert!(x.abs() < 1e-9 && (y - 1.0).abs() < 1e-9 && z.abs() < 1e-9);
    let reach = Reach {
        range: 7.0,
        linear: 0.2,
        quadratic: 0.03,
    };
    let position = [1.0, 2.0, 3.0];
    assert_eq!(point.kind, LightKind::Point { position, reach });
    assert_eq!(
        spot.kind,
        LightKind::Spot {
            position,
            reach,
            direction: [0.0, 0.0, -1.0],
            inner_angle: 0.3,
            outer_angle: 0.8,
            falloff: 2.0,
        }
    );

    let [surface] = &lighting.surfaces[..] else {
        panic!("{:?}", lighting.surfaces)
    };
    assert_eq!(surface.specular, [0.1, 0.0, 0.0]);
    assert_eq!(surface.emissive, [0.0, 0.2, 0.0]);
    assert!(!surface.casts_shadows);
}

#[test]
fn a_camera_refuses_lights_it_cannot_show() {
    let shadows = "<cast_shadows>true</cast_shadows>";
    for kind in ["point", "spot"] {
        assert!(camera_lighting(&light(kind, "")).unwrap().is_some());
        assert_eq!(
            camera_lighting(&light(kind, shadows)),
            Err(SnapshotError::UnsupportedLighting)
        );
    }
    let lamps = |count| -> String {
        (0..count)
            .map(|index| {
                light("point", "").replace("name='point'", &format!("name='lamp_{index}'"))
            })
            .collect()
    };
    let lighting = camera_lighting(&lamps(16)).unwrap().unwrap();
    assert_eq!(lighting.lights.len(), 16);
    assert_eq!(
        camera_lighting(&lamps(17)),
        Err(SnapshotError::UnsupportedLighting)
    );

    let visual = "<model name='shapes'><static>true</static><link name='link'><collision name='shape'><geometry><box><size>1 1 1</size></box></geometry></collision><visual name='bright'><geometry><box><size>1 1 1</size></box></geometry><material><emissive>0 0.2 0 1</emissive></material></visual></link></model>";
    assert!(matches!(
        camera_lighting(visual),
        Err(SnapshotError::UnsupportedMaterial(_))
    ));
}

#[test]
fn a_depth_camera_needs_no_lights() {
    let (mut sim, id) = camera_scene(&light("point", "<cast_shadows>true</cast_shadows>"));
    let entity = gz_sim_core::entity_by_id(sim.world(), id).unwrap();
    let mut sensor = sim.world_mut().get_mut::<CameraSensor>(entity).unwrap();
    std::sync::Arc::make_mut(&mut sensor.0).kind = "depth_camera".to_owned();
    assert!(matches!(
        extract_camera(&sim, id, 1, [0.; 3]),
        Ok(Request::CalibratedDepthSnapshot { .. })
    ));
}

#[test]
fn orphan_native_light_visual_identity_is_not_renderable_geometry() {
    let mut sim = scene("<sdf version='1.12'><world name='default'/></sdf>");
    sim.world_mut().spawn(EntityKind::LightVisual);
    assert_eq!(
        extract(&sim, 1, [0.; 3]),
        Err(SnapshotError::UnsupportedLighting)
    );
}
