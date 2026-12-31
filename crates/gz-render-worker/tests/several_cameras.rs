// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Several cameras of both kinds and of different sizes, each with its renderer.
#[path = "../../gz-camera-output/tests/support/isolated_camera.rs"]
mod mesh_plane_isolation;
use gz_camera_output::{CameraOutputError, CameraServer, CameraServerError, CameraServerOptions};
use gz_render_scene::SnapshotError;
use gz_sim_core::{EntityId, Simulation};
use gz_sim_proto::{
    msgs::{CameraInfo, Image, PixelFormatType, WorldControl, WorldReset},
    prost::Message,
};
use gz_sim_scene::{CameraSensor, PhysicsEngine, load_world_with_sdf_step};
use gz_sim_server::ServerOptions;
use std::{
    num::NonZeroUsize,
    time::{Duration, Instant},
};
use zenoh::Wait;

fn zenoh_config(endpoint: Option<&str>) -> zenoh::Config {
    let listen = if endpoint.is_none() {
        vec!["tcp/127.0.0.1:0"]
    } else {
        vec![]
    };
    zenoh::Config::from_json5(
        &serde_json::json!({
            "mode": "peer",
            "listen": {"endpoints": listen},
            "connect": {"endpoints": endpoint.into_iter().collect::<Vec<_>>(), "timeout_ms": 2000},
            "scouting": {"multicast": {"enabled": false}, "gossip": {"enabled": false}},
            "transport": {"shared_memory": {"enabled": false}},
        })
        .to_string(),
    )
    .unwrap()
}

/// A world of cameras, each two metres before a wall of its own color.
fn world(cameras: &[(&str, [u32; 2])]) -> String {
    let mut models = String::new();
    for (index, (kind, [width, height])) in cameras.iter().enumerate() {
        let y = index as f64 * 100.0;
        let mut color = [0; 3];
        color[index % 3] = 1;
        let [r, g, b] = color;
        // An RGBD camera's topic is the parent of those of its images.
        let image = if *kind == "rgbd_camera" { "" } else { "/image" };
        models.push_str(&format!(
            r#"<model name="rig_{index}"><static>true</static><pose>0 {y} 1 0 0 0</pose>
            <link name="body">
            <collision name="shape"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision>
            <sensor name="camera" type="{kind}"><update_rate>10</update_rate>
            <topic>/rig_{index}{image}</topic>
            <camera><camera_info_topic>/rig_{index}/info</camera_info_topic>
            <horizontal_fov>1.5</horizontal_fov>
            <image><width>{width}</width><height>{height}</height><format>R8G8B8</format><anti_aliasing>4</anti_aliasing></image>
            <clip><near>0.1</near><far>10</far></clip></camera></sensor></link></model>
            <model name="wall_{index}"><static>true</static><pose>2.5 {y} 1 0 0 0</pose>
            <link name="body">
            <collision name="shape"><geometry><box><size>1 20 20</size></box></geometry></collision>
            <visual name="surface"><geometry><box><size>1 20 20</size></box></geometry>
            <material><diffuse>{r} {g} {b} 1</diffuse></material></visual></link></model>"#
        ));
    }
    format!(
        r#"<sdf version="1.12"><world name="default"><gravity>0 0 0</gravity>
        <physics name="step" type="ode"><max_step_size>0.001</max_step_size></physics>
        <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system"/>
        {models}</world></sdf>"#
    )
}

fn application(
    source: &str,
    endpoint: &str,
) -> Result<(CameraServer, CameraServerOptions), CameraServerError> {
    serve(load(source), endpoint)
}

fn load(source: &str) -> Simulation {
    let mut sim = load_world_with_sdf_step(
        source,
        "file:///several.sdf",
        "default",
        &sdformat::NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    sim.set_paused(false);
    sim
}

fn serve(
    sim: Simulation,
    endpoint: &str,
) -> Result<(CameraServer, CameraServerOptions), CameraServerError> {
    let settings = CameraServerOptions {
        worker_path: env!("CARGO_BIN_EXE_gz-render-worker").into(),
        origin: [0.0; 3],
        zenoh: zenoh_config(Some(endpoint)),
    };
    let options = ServerOptions {
        partition: format!("several-cameras-{}", std::process::id()),
        ..Default::default()
    };
    CameraServer::new_with_server_session(
        sim,
        "default",
        options,
        zenoh_config(Some(endpoint)),
        NonZeroUsize::new(8).unwrap(),
        &settings,
    )
    .map(|app| (app, settings))
}

fn observer() -> (zenoh::Session, String) {
    let session = zenoh::open(zenoh_config(None)).wait().unwrap();
    let endpoint = session.info().locators().wait().remove(0).to_string();
    (session, endpoint)
}

const CAMERAS: [(&str, [u32; 2]); 4] = [
    ("camera", [101, 67]),
    ("depth_camera", [320, 200]),
    ("camera", [64, 64]),
    ("rgbd_camera", [64, 64]),
];

#[test]
fn every_camera_publishes_its_own_view_also_after_a_reset() {
    let (session, endpoint) = observer();
    let (mut app, settings) = application(&world(&CAMERAS), &endpoint).unwrap();
    let images: Vec<_> = (0..CAMERAS.len())
        .map(|index| {
            let key = app
                .server()
                .options()
                .topic_key(&format!("/rig_{index}/image"));
            session.declare_subscriber(key.unwrap()).wait().unwrap()
        })
        .collect();
    let mut cameras = app
        .server()
        .simulation()
        .world()
        .iter_entities()
        .filter(|entity| entity.contains::<CameraSensor>())
        .map(|entity| entity.get::<EntityId>().unwrap().get())
        .collect::<Vec<_>>();
    cameras.sort_unstable();
    assert_eq!(cameras.len(), CAMERAS.len());

    for epoch in 0..2 {
        let until = Instant::now() + Duration::from_secs(10);
        while cameras
            .iter()
            .any(|&id| app.camera_demand_for(id).unwrap() != Some((true, false)))
        {
            assert!(Instant::now() < until, "a subscriber was not matched");
            std::thread::yield_now();
        }
        // As an application runs them: every camera each step, busy or not. A
        // loaded machine may drop an image, and the next one comes.
        let mut received = vec![None; CAMERAS.len()];
        let until = Instant::now() + Duration::from_secs(60);
        while received.contains(&None) {
            assert!(Instant::now() < until, "epoch {epoch}: an image is missing");
            app.tick(&settings).unwrap();
            let rows = app.capture_all().unwrap();
            assert_eq!(
                rows.iter().map(|row| row.sensor_id).collect::<Vec<_>>(),
                cameras
            );
            for row in rows {
                match row.result {
                    Ok(_) | Err(CameraServerError::Camera(CameraOutputError::Busy)) => {}
                    Err(error) => panic!("camera {}: {error}", row.sensor_id),
                }
            }
            for (received, images) in received.iter_mut().zip(&images) {
                if let Some(sample) = images.try_recv().unwrap() {
                    *received = Some(sample.payload().to_bytes().into_owned());
                }
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        for (index, (image, (kind, size))) in received.into_iter().zip(CAMERAS).enumerate() {
            let image = Image::decode(image.unwrap().as_slice()).unwrap();
            assert_eq!(
                [image.width, image.height],
                size,
                "epoch {epoch} camera {index}"
            );
            let center = (size[1] / 2 * size[0] + size[0] / 2) as usize;
            if kind != "depth_camera" {
                assert_eq!(image.pixel_format_type, PixelFormatType::RgbInt8 as i32);
                let pixel = &image.data[center * 3..][..3];
                let brightest = (0..3).max_by_key(|&channel| pixel[channel]).unwrap();
                assert_eq!(brightest, index % 3, "{pixel:?}");
            } else {
                assert_eq!(image.pixel_format_type, PixelFormatType::RFloat32 as i32);
                let depth = f32::from_le_bytes(image.data[center * 4..][..4].try_into().unwrap());
                assert!((depth - 2.0).abs() < 1e-4, "{depth}");
            }
        }
        if epoch == 0 {
            assert!(app.server_mut().apply_local_control(WorldControl {
                reset: Some(WorldReset {
                    all: true,
                    ..Default::default()
                }),
                ..Default::default()
            }));
            app.prepare_io(&settings).unwrap();
            assert!(app.tick(&settings).unwrap().sim_time.is_zero());
        }
    }
}

#[test]
fn sixteen_cameras_load_and_one_more_is_refused() {
    let (_session, endpoint) = observer();
    let cameras = |count| world(&vec![("camera", [64, 64]); count]);
    let (mut app, _) = application(&cameras(16), &endpoint).unwrap();
    assert_eq!(app.capture_all().unwrap().len(), 16);
    drop(app);
    assert!(matches!(
        application(&cameras(17), &endpoint),
        Err(CameraServerError::Camera(
            CameraOutputError::TooManyCameras(16)
        ))
    ));
}

#[test]
fn two_cameras_cannot_share_a_topic() {
    let (_session, endpoint) = observer();
    let source = world(&CAMERAS).replace("/rig_2/image", "/rig_0/info");
    assert!(matches!(
        application(&source, &endpoint),
        Err(CameraServerError::Camera(CameraOutputError::SharedTopic(_)))
    ));
    // The depth image that the RGBD camera adds counts too.
    let source = world(&CAMERAS).replace("/rig_2/image", "/rig_3/depth_image");
    assert!(matches!(
        application(&source, &endpoint),
        Err(CameraServerError::Camera(CameraOutputError::SharedTopic(_)))
    ));
}

#[test]
fn an_rgbd_topic_that_cannot_be_a_parent_is_refused() {
    let (_session, endpoint) = observer();
    let source = |topic: &str| world(&[("rgbd_camera", [64, 64])]).replace("/rig_0<", topic);
    for topic in ["/rig_0/<", "/<", "~<"] {
        assert!(
            matches!(
                application(&source(topic), &endpoint),
                Err(CameraServerError::Topic(
                    gz_sim_server::SetupError::InvalidName
                ))
            ),
            "{topic}"
        );
    }
    assert!(application(&source("rig 0<"), &endpoint).is_ok());
}

#[test]
fn an_rgbd_camera_publishes_both_images_of_one_render() {
    let (session, endpoint) = observer();
    let cameras = [("camera", [64, 64]), ("rgbd_camera", [320, 200])];
    let source = world(&cameras).replace(
        "<camera_info_topic>/rig_1/info</camera_info_topic>",
        "<camera_info_topic></camera_info_topic>",
    );
    let (mut app, settings) = application(&source, &endpoint).unwrap();
    let subscribe = |app: &CameraServer, topic: &str| {
        let key = app.server().options().topic_key(topic).unwrap();
        session.declare_subscriber(key).wait().unwrap()
    };
    let mut color = Some(subscribe(&app, "/rig_1/image"));
    let depth = subscribe(&app, "/rig_1/depth_image");
    let info = subscribe(&app, "/rig_1/camera_info");
    let decode = |sample: zenoh::sample::Sample| {
        Image::decode(sample.payload().to_bytes().as_ref()).unwrap()
    };
    let stamp = |image: &Image| image.header.as_ref().unwrap().stamp;
    let (mut colors, mut depths) = (Vec::new(), Vec::new());
    // Both images of one render, then depth alone.
    for both in [true, false] {
        if !both {
            color = None;
            depths.clear();
        }
        let until = Instant::now() + Duration::from_secs(60);
        loop {
            assert!(Instant::now() < until, "both={both}: an image is missing");
            app.tick(&settings).unwrap();
            for row in app.capture_all().unwrap() {
                match row.result {
                    Ok(_) | Err(CameraServerError::Camera(CameraOutputError::Busy)) => {}
                    Err(error) => panic!("camera {}: {error}", row.sensor_id),
                }
            }
            if let Some(color) = &color {
                colors.extend(color.try_iter().map(decode));
            }
            depths.extend(depth.try_iter().map(decode));
            let done = if both {
                depths
                    .iter()
                    .any(|depth| colors.iter().any(|color| stamp(color) == stamp(depth)))
            } else {
                depths.len() >= 3
            };
            if done {
                break;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
    }
    let center = 100 * 320 + 160;
    for image in colors.iter().chain(&depths) {
        assert_eq!([image.width, image.height], [320, 200]);
    }
    let pixel = &colors[0].data[center * 3..][..3];
    assert!(pixel[1] > pixel[0] && pixel[1] > pixel[2], "{pixel:?}");
    let metres = f32::from_le_bytes(depths[0].data[center * 4..][..4].try_into().unwrap());
    assert!((metres - 2.0).abs() < 1e-4, "{metres}");
    let info = info.recv_timeout(Duration::from_secs(5)).unwrap().unwrap();
    let info = CameraInfo::decode(info.payload().to_bytes().as_ref()).unwrap();
    assert_eq!([info.width, info.height], [320, 200]);
}

#[test]
fn a_skewed_rgbd_camera_is_refused() {
    let (_session, endpoint) = observer();
    let cameras = [("rgbd_camera", [64, 64])];
    let source = world(&cameras).replace(
        "<clip>",
        "<lens><intrinsics><fx>50</fx><fy>50</fy><cx>32</cx><cy>32</cy><s>1</s></intrinsics></lens><clip>",
    );
    assert_ne!(source, world(&cameras));
    assert!(matches!(
        application(&source, &endpoint),
        Err(CameraServerError::Camera(CameraOutputError::Snapshot(
            SnapshotError::InvalidCamera(_)
        )))
    ));
}

/// The first color and depth image of an RGBD camera that looks at `visuals`.
fn rgbd_view(visuals: &str) -> Result<[Vec<u8>; 2], CameraServerError> {
    rgbd_view_in(visuals, "")
}

/// The same, with `elements` in the world.
fn rgbd_view_in(visuals: &str, elements: &str) -> Result<[Vec<u8>; 2], CameraServerError> {
    let mut source = world(&[("rgbd_camera", [320, 200])]);
    // Into the link of the wall.
    let wall = source.find("<visual").unwrap();
    source.insert_str(wall, visuals);
    let tilted =
        r#"<frame name="tilted"><pose relative_to="body">-1 -0.3 0.1 0.4 0.3 0.2</pose></frame>"#;
    let link = source[..wall].rfind("<link").unwrap();
    source.insert_str(link, tilted);
    rgbd_images(load(
        &source.replace("</world>", &format!("{elements}</world>")),
    ))
}

/// The first color and depth image of the only camera in `sim`.
fn rgbd_images(sim: Simulation) -> Result<[Vec<u8>; 2], CameraServerError> {
    images(sim, ["image", "depth_image"])
}

/// The first image of the only camera in `sim` on each of these topics.
fn images<const N: usize>(
    sim: Simulation,
    names: [&str; N],
) -> Result<[Vec<u8>; N], CameraServerError> {
    let (session, endpoint) = observer();
    let (mut app, settings) = serve(sim, &endpoint)?;
    let images = names.map(|name| {
        let topic = format!("/rig_0/{name}");
        let key = app.server().options().topic_key(&topic).unwrap();
        session.declare_subscriber(key).wait().unwrap()
    });
    let mut received = [const { None }; N];
    let until = Instant::now() + Duration::from_secs(60);
    while received.contains(&None) {
        assert!(Instant::now() < until, "an image is missing");
        app.tick(&settings)?;
        for row in app.capture_all()? {
            match row.result {
                Ok(_) | Err(CameraServerError::Camera(CameraOutputError::Busy)) => {}
                Err(error) => return Err(error),
            }
        }
        for (received, images) in received.iter_mut().zip(&images) {
            if let Some(sample) = images.try_recv().unwrap() {
                let image = Image::decode(sample.payload().to_bytes().as_ref()).unwrap();
                *received = Some(image.data);
            }
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    Ok(received.map(Option::unwrap))
}

/// A green visual in the tilted frame of [`rgbd_view`].
fn visual(pose: &str, geometry: &str) -> String {
    format!(
        r#"<visual name="shape"><pose relative_to="tilted" rotation_format="quat_xyzw">{pose}</pose>
        <geometry>{geometry}</geometry><material><diffuse>0 1 0 1</diffuse></material></visual>"#
    )
}

fn depths(bytes: &[u8]) -> Vec<f32> {
    let words = bytes.as_chunks().0.iter();
    words.map(|word| f32::from_le_bytes(*word)).collect()
}

#[test]
fn an_rgbd_camera_clips_its_depth_image_alone() {
    // A box 1.4 m away, before the wall at 2 m.
    let shape = "<visual name='near'><pose relative_to='body'>-1.05 0 0 0 0 0</pose><geometry><box><size>0.1 0.4 0.4</size></box></geometry><material><diffuse>0 1 0 1</diffuse></material></visual>";
    let scene = |kind, clip: [Option<f64>; 2]| {
        let source = world(&[(kind, [320, 200])]);
        let wall = source.find("<visual").unwrap();
        let source = source[..wall].to_owned() + shape + &source[wall..];
        let [near, far] = clip;
        let limit = |name, value: Option<f64>| {
            value.map_or(String::new(), |value| format!("<{name}>{value}</{name}>"))
        };
        let clip = limit("near", near) + &limit("far", far);
        load(&source.replace(
            "</camera>",
            &format!("<depth_camera><clip>{clip}</clip></depth_camera></camera>"),
        ))
    };
    let view = |clip| {
        let [color, depth] = rgbd_images(scene("rgbd_camera", clip)).unwrap();
        (color, depths(&depth))
    };
    let (color, whole) = view([None, None]);
    let boxed = whole.iter().filter(|depth| **depth < 1.5).count();
    assert!(boxed > 500 && boxed < whole.len() / 2, "{boxed}");
    assert!(whole.iter().all(|depth| depth.is_finite()));
    for clip in [
        [Some(1.5), None],
        [None, Some(1.5)],
        [Some(0.5), Some(1.5)],
        [Some(0.5), Some(6.0)],
        // What is out of both is beyond the far one.
        [Some(1.5), Some(0.5)],
    ] {
        let (clipped_color, clipped) = view(clip);
        assert!(clipped_color == color, "{clip:?}");
        for (depth, clipped) in whole.iter().zip(clipped) {
            let expected = match f64::from(*depth) {
                depth if clip[1].is_some_and(|far| depth > far) => f32::INFINITY,
                depth if clip[0].is_some_and(|near| depth < near) => f32::NEG_INFINITY,
                _ => *depth,
            };
            assert_eq!(clipped, expected, "{clip:?}");
        }
    }
    // The clip is of RGBD cameras only, as upstream.
    let [depth] = images(scene("depth_camera", [Some(1.5), Some(1.6)]), ["image"]).unwrap();
    assert!(depths(&depth) == whole);
}

#[test]
fn a_camera_shows_the_last_of_many_visuals() {
    let shape = "<box><size>0.4 0.6 0.8</size></box>";
    let last = visual("0.1 0.5 0.2 0 0 0 1", shape);
    // They are behind the camera.
    let hidden = |index: usize| {
        visual(&format!("{} 0 0 0 0 0 1", -10 - index as i64), shape)
            .replace("shape", &format!("shape_{index}"))
    };
    let many: String = (0..1000).map(hidden).collect();
    assert!(rgbd_view(&(many + &last)).unwrap() == rgbd_view(&last).unwrap());
}

#[test]
fn the_lights_of_the_world_shade_its_images() {
    let view = |light: &str| {
        let scene =
            "<scene><ambient>0.1 0.1 0.1 1</ambient><background>0 0 1 1</background></scene>";
        let [color, _] = rgbd_view_in("", &format!("{scene}{light}</light>")).unwrap();
        // The red wall in the center of the image, and at its left edge.
        [160, 0].map(|column| {
            let [red, green, blue] = color[3 * (100 * 320 + column)..][..3] else {
                unreachable!()
            };
            assert_eq!([green, blue], [0; 2]);
            red
        })
    };
    let common = "<diffuse>0.8 0.8 0.8 1</diffuse><cast_shadows>";
    let sun = |direction: &str| {
        view(&format!(
            "<light name='sun' type='directional'>{common}true</cast_shadows><direction>{direction}</direction>"
        ))
    };
    // What the ambient light alone gives the wall.
    let dark = 50;
    let lit = sun("1 0 0");
    assert!(lit.iter().all(|red| *red > 200), "{lit:?}");
    assert_eq!(sun("-1 0 0"), [dark; 2]);

    let reach = "false</cast_shadows><pose>1 0 1 0 0 0</pose><attenuation><range>10</range><linear>0</linear><constant>1</constant><quadratic>0</quadratic></attenuation>";
    let [center, edge] = view(&format!("<light name='bulb' type='point'>{common}{reach}"));
    assert!(center > edge + 20 && edge > dark + 20, "{center} {edge}");
    let [center, edge] = view(&format!(
        "<light name='torch' type='spot'>{common}{reach}<direction>1 0 0</direction><spot><inner_angle>0.2</inner_angle><outer_angle>0.6</outer_angle><falloff>1</falloff></spot>"
    ));
    assert!(center > dark + 100, "{center}");
    assert_eq!(edge, dark);
}

#[test]
fn a_plane_shows_its_rectangle_from_the_front_only() {
    let normal = glam::DVec3::new(-2.0, 1.0, 1.0);
    let plane = |normal: glam::DVec3| {
        let [x, y, z] = normal.to_array();
        let geometry = format!("<plane><normal>{x} {y} {z}</normal><size>0.9 0.3</size></plane>");
        rgbd_view(&visual("0.1 0.2 0 0 0 0 1", &geometry)).unwrap()
    };
    let [x, y, z, w] =
        glam::DQuat::from_rotation_arc(glam::DVec3::Z, normal.normalize()).to_array();
    let sheet = rgbd_view(&visual(
        &format!("0.1 0.2 0 {x} {y} {z} {w}"),
        "<box><size>0.9 0.3 0.00001</size></box>",
    ))
    .unwrap();
    let [color, depth] = plane(normal);
    assert!(color == sheet[0], "the colors differ");
    let depth = depths(&depth);
    let nearer = depth.iter().filter(|depth| **depth < 1.9).count();
    assert!(nearer > 1000, "{nearer} pixels show the plane");
    for (plane, expected) in depth.iter().zip(depths(&sheet[1])) {
        assert!((plane - expected).abs() < 1e-4, "{plane} {expected}");
    }
    assert!(plane(-normal) == rgbd_view("").unwrap(), "the back shows");
}

#[test]
fn a_mesh_looks_like_the_box_it_describes() {
    // A box of 0.4 by 0.6 by 0.8 m around (0.1, 0.5, 0.2), at a tenth of its size.
    let mut obj = String::new();
    for corner in 0..8 {
        let at = |axis: u32, center: f64, half: f64| {
            10.0 * (center + if corner >> axis & 1 == 1 { half } else { -half })
        };
        obj.push_str(&format!(
            "v {} {} {}\n",
            at(0, 0.1, 0.2),
            at(1, 0.5, 0.3),
            at(2, 0.2, 0.4)
        ));
    }
    for [a, b, c, d] in [
        [1, 3, 4, 2],
        [5, 6, 8, 7],
        [1, 2, 6, 5],
        [3, 7, 8, 4],
        [1, 5, 7, 3],
        [2, 4, 8, 6],
    ] {
        obj.push_str(&format!("f {a} {b} {c}\nf {a} {c} {d}\n"));
    }
    let folder = tempfile::tempdir().unwrap();
    std::fs::write(folder.path().join("box.obj"), obj).unwrap();
    let mesh = |file: &str, scale: &str| {
        let uri = format!("file://{}/{file}", folder.path().display());
        visual(
            "0 0 0 0 0 0 1",
            &format!("<mesh><uri>{uri}</uri><scale>{scale}</scale></mesh>"),
        )
    };
    // The same file again, a third as wide and twice as high.
    let small = mesh("box.obj", "0.1 0.03 0.2").replace("shape", "small");
    let both = mesh("box.obj", "0.1 0.1 0.1") + &small;
    let [color, depth] = rgbd_view(&both).unwrap();
    let boxes = visual("0.1 0.5 0.2 0 0 0 1", "<box><size>0.4 0.6 0.8</size></box>")
        + &visual(
            "0.1 0.15 0.4 0 0 0 1",
            "<box><size>0.4 0.18 1.6</size></box>",
        )
        .replace("shape", "small");
    let [box_color, box_depth] = rgbd_view(&boxes).unwrap();
    assert!(color == box_color, "the colors differ");
    let depth = depths(&depth);
    let nearer = depth.iter().filter(|depth| **depth < 1.9).count();
    assert!(nearer > 1000, "{nearer} pixels show the shape");
    for (mesh, expected) in depth.iter().zip(depths(&box_depth)) {
        assert!((mesh - expected).abs() < 1e-4, "{mesh} {expected}");
    }

    let error = rgbd_view(&mesh("missing.obj", "1 1 1"))
        .unwrap_err()
        .to_string();
    assert!(error.contains("missing.obj"), "{error}");
}

// Independent analytic oracle in the authored camera frame. The common WORLD
// translation and yaw cancel; neither mesh-loader nor renderer math is used.
fn mesh_plane_ray(row: usize, column: usize) -> (f64, [u8; 3]) {
    let y = -(column as f64 + 0.5 - 32.0) / 32.0;
    let z = -(row as f64 + 0.5 - 32.0) / 32.0;
    let face = |x: f64, angle: f64| {
        let (s, c) = angle.sin_cos();
        let depth = x * c / (c + s * y);
        (depth, -s * (depth - x) + c * depth * y, depth * z)
    };
    let (mesh, mesh_y, mesh_z) = face(2.0, 0.15);
    // The scaled OBJ has YZ corners (-0.6,-0.4), (0,0.7), (0.6,-0.4).
    let triangle = mesh_z >= -0.4 && mesh_z <= 0.7 - (11.0 / 6.0) * mesh_y.abs();
    let (plane, plane_y, plane_z) = face(4.0, 0.2);
    // Plane normal -X maps its size3 axis to Z and size4 axis to Y.
    let rectangle = plane_y.abs() <= 2.0 && plane_z.abs() <= 1.5;
    if triangle && (!rectangle || mesh < plane) {
        (mesh, [0, 255, 0])
    } else if rectangle {
        (plane, [255, 0, 0])
    } else {
        // Retained unlit clear color, independently pinned by direct_worker and
        // explicit_intrinsics; WorldScene colors apply only to lit snapshots.
        (f64::INFINITY, [43, 44, 47])
    }
}

fn mesh_plane_worker_retired(pid: u32, lifetime: &gz_render_client::ClientLifetime) {
    let until = Instant::now() + Duration::from_secs(5);
    while std::path::Path::new(&format!("/proc/{pid}")).exists() || !lifetime.is_retired() {
        assert!(
            Instant::now() < until,
            "mesh/plane worker {pid} was not reaped"
        );
        std::thread::yield_now();
    }
}

#[test]
fn loaded_mesh_plane_images_match_authored_rays_after_reset_and_retire_workers() {
    if mesh_plane_isolation::child(
        "loaded_mesh_plane_images_match_authored_rays_after_reset_and_retire_workers",
        180,
    ) {
        return;
    }
    let folder = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    let source = include_str!("../../../examples/mesh_plane_camera.sdf");
    let uri = format!("file://{}", folder.join("mesh_plane_camera.sdf").display());
    // Interior pixels of the mesh, exposed plane and empty background. Avoid
    // silhouette samples, where RGB multisampling intentionally differs.
    let pixels = [(32, 32), (28, 32), (24, 24), (40, 40), (4, 4)];
    assert_eq!(mesh_plane_ray(32, 32).1, [0, 255, 0]);
    assert_eq!(mesh_plane_ray(24, 24).1, [255, 0, 0]);
    assert!(mesh_plane_ray(4, 4).0.is_infinite());
    for kind in ["camera", "depth_camera", "rgbd_camera"] {
        let source = source.replace("type=\"rgbd_camera\"", &format!("type=\"{kind}\""));
        let source = if kind == "rgbd_camera" {
            source
        } else {
            source.replace(
                "<topic>/mesh_plane</topic>",
                "<topic>/mesh_plane/image</topic>",
            )
        };
        let sim = load_world_with_sdf_step(
            &source,
            &uri,
            "default",
            &sdformat::NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap();
        let (_observer, endpoint) = observer();
        let (mut app, settings) = serve(sim, &endpoint).unwrap();
        let camera = app
            .server()
            .simulation()
            .world()
            .iter_entities()
            .find(|entity| entity.contains::<CameraSensor>())
            .unwrap()
            .get::<EntityId>()
            .unwrap()
            .get();
        let topics = if kind == "rgbd_camera" {
            vec!["image", "depth_image"]
        } else {
            vec!["image"]
        };
        // Use the server's upstream Zenoh session, as the mixed-camera tests
        // do: both local subscriptions are visible before the first cut.
        // The public demand tuple folds RGB+depth into its first element.
        let session = app.server().zenoh_session();
        let images = topics
            .iter()
            .map(|topic| {
                let key = app
                    .server()
                    .options()
                    .topic_key(&format!("/mesh_plane/{topic}"))
                    .unwrap();
                session.declare_subscriber(key).wait().unwrap()
            })
            .collect::<Vec<_>>();
        let mut previous = Vec::<Vec<u8>>::new();
        for epoch in 0..2 {
            assert_eq!(app.camera_demand_for(camera).unwrap(), Some((true, false)));
            // The scheduler admits only advancing steps. Start the acquisition
            // before pausing, then pump that fixed cut without advancing time.
            // Distinct pre/post-reset stamps detect stale frames independently
            // of the reset sequence counter.
            app.server_mut().apply_local_control(WorldControl {
                pause: false,
                ..Default::default()
            });
            let steps = if epoch == 0 { 11 } else { 1 };
            let mut stamp = Duration::ZERO;
            for _ in 0..steps {
                stamp = app.tick(&settings).unwrap().sim_time;
            }
            assert_eq!(stamp, Duration::from_millis(steps));
            let admitted = app.capture_all().unwrap();
            assert_eq!(admitted.len(), 1);
            assert_eq!(
                admitted[0].result.as_ref().unwrap().requested,
                Some(gz_camera_output::Progress::Pending)
            );
            app.server_mut().apply_local_control(WorldControl {
                pause: true,
                ..Default::default()
            });
            let mut received = vec![None; topics.len()];
            let until = Instant::now() + Duration::from_secs(60);
            while received.contains(&None) {
                assert!(Instant::now() < until, "{kind} epoch{epoch}: image missing");
                app.tick(&settings).unwrap();
                for row in app.capture_all().unwrap() {
                    match row.result {
                        Ok(_) | Err(CameraServerError::Camera(CameraOutputError::Busy)) => {}
                        Err(error) => panic!("{kind}: {error}"),
                    }
                }
                for (received, subscriber) in received.iter_mut().zip(&images) {
                    if received.is_none()
                        && let Some(sample) = subscriber.try_recv().unwrap()
                    {
                        let wire = sample.payload().to_bytes();
                        let image = Image::decode(wire.as_ref()).unwrap();
                        assert_eq!(image.encode_to_vec(), wire.as_ref());
                        *received = Some(image);
                    }
                }
                std::thread::sleep(Duration::from_millis(1));
            }
            let received = received.into_iter().map(Option::unwrap).collect::<Vec<_>>();
            assert_eq!(app.server().simulation().epoch(), epoch);
            for (index, image) in received.iter().enumerate() {
                assert_eq!((image.width, image.height), (64, 64));
                let header = image.header.as_ref().unwrap();
                let time = header.stamp.as_ref().unwrap();
                assert_eq!(
                    (time.sec, time.nsec),
                    (stamp.as_secs() as i64, stamp.subsec_nanos() as i32)
                );
                assert!(
                    header
                        .data
                        .iter()
                        .any(|d| { d.key == "frame_id" && d.value == ["mesh_plane_frame"] })
                );
                assert!(
                    header
                        .data
                        .iter()
                        .any(|d| d.key == "seq" && d.value == ["0"])
                );
                let depth = kind == "depth_camera" || index == 1;
                assert_eq!(image.step, if depth { 256 } else { 192 });
                assert_eq!(image.data.len(), if depth { 16384 } else { 12288 });
                assert_eq!(
                    image.pixel_format_type,
                    if depth {
                        PixelFormatType::RFloat32
                    } else {
                        PixelFormatType::RgbInt8
                    } as i32
                );
                for (row, column) in pixels {
                    let (expected, color) = mesh_plane_ray(row, column);
                    let pixel = row * 64 + column;
                    if depth {
                        let actual = f32::from_le_bytes(
                            image.data[pixel * 4..pixel * 4 + 4].try_into().unwrap(),
                        );
                        if expected.is_infinite() {
                            assert_eq!(actual, f32::INFINITY);
                        } else {
                            assert!(
                                (f64::from(actual) - expected).abs() < 1e-4,
                                "{kind} ({row},{column}): {actual} vs {expected}"
                            );
                        }
                    } else {
                        assert_eq!(
                            &image.data[pixel * 3..pixel * 3 + 3],
                            &color,
                            "{kind} ({row},{column})"
                        );
                    }
                }
                if epoch == 1 {
                    assert_eq!(image.data, previous[index], "reset changed {kind} geometry");
                }
            }
            previous = received.iter().map(|image| image.data.clone()).collect();
            let (pid, lifetime) = app.camera_worker_diagnostics(camera).unwrap();
            let pid = pid.unwrap();
            if epoch == 0 {
                // Start the next due acquisition, then reset before pumping its
                // reply. Even a fast worker must not publish that old cut.
                app.server_mut().apply_local_control(WorldControl {
                    pause: false,
                    ..Default::default()
                });
                for _ in 0..100 {
                    app.tick(&settings).unwrap();
                }
                assert_eq!(
                    app.server().simulation().elapsed(),
                    Duration::from_millis(111)
                );
                // Admission must precede the reset's pause as well; the reply
                // is deliberately never pumped before the epoch changes.
                let pending = app.capture_all().unwrap();
                assert_eq!(pending.len(), 1);
                assert_eq!(
                    pending[0].result.as_ref().unwrap().requested,
                    Some(gz_camera_output::Progress::Pending)
                );
                assert!(app.server_mut().apply_local_control(WorldControl {
                    reset: Some(WorldReset {
                        all: true,
                        ..Default::default()
                    }),
                    pause: true,
                    ..Default::default()
                }));
                app.prepare_io(&settings).unwrap();
                mesh_plane_worker_retired(pid, &lifetime);
                assert!(app.tick(&settings).unwrap().sim_time.is_zero());
                for subscriber in &images {
                    assert!(
                        subscriber.try_recv().unwrap().is_none(),
                        "reset published an old mesh/plane acquisition"
                    );
                }
            } else {
                app.shutdown();
                mesh_plane_worker_retired(pid, &lifetime);
                assert!(app.camera_worker_diagnostics(camera).is_none());
            }
        }
    }
}

#[test]
fn an_obj_mesh_without_a_material_has_those_of_its_file() {
    let root = tempfile::tempdir().unwrap();
    // Before the wall, facing the camera: to the left red, to the right green.
    let obj = "mtllib a.mtl\nv 0 2 -2\nv 0 2 2\nv 0 0 -2\nv 0 0 2\nv 0 -2 -2\nv 0 -2 2\nusemtl red\nf 1 3 4\nf 1 4 2\nusemtl green\nf 3 5 6\nf 3 6 4\n";
    std::fs::write(root.path().join("a.obj"), obj).unwrap();
    let view = |glow: &str, properties: &str, elements: &str| {
        let mtl = format!("newmtl green\nKd 0 0.4 0\n{glow}\nnewmtl red\nKd 0.4 0 0\n");
        std::fs::write(root.path().join("a.mtl"), mtl).unwrap();
        let uri = root.path().join("a.obj");
        let mesh = format!(
            "<visual name='shape'><pose relative_to='body'>-1 0 0 0 0 0</pose>{properties}<geometry><mesh><uri>file://{}</uri><scale>1 0.5 0.5</scale></mesh></geometry></visual>",
            uri.display()
        );
        rgbd_view_in(&mesh, elements).map(|[color, depth]| {
            // The wall, the red, the green and the wall again.
            let row = [2, 100, 220, 317].map(|column| {
                let start = 3 * (100 * 320 + column);
                <[u8; 3]>::try_from(&color[start..start + 3]).unwrap()
            });
            (row, depths(&depth)[100 * 320 + 100])
        })
    };
    let (row, metres) = view("", "", "").unwrap();
    let [wall, red, green, right] = row;
    assert_eq!([wall, right], [[255, 0, 0]; 2]);
    assert!(
        red[0] > 100 && red[0] < 200 && red[1..] == [0; 2],
        "{red:?}"
    );
    assert_eq!(green, [0, red[0], 0]);
    assert!((metres - 1.5).abs() < 1e-4, "{metres}");

    // A material of the scene that glows needs a light too.
    let error = view("Ke 0 0 0.5", "", "").unwrap_err();
    assert!(format!("{error:?}").contains("needs a light"), "{error:?}");
    let sun = |shadows: bool| {
        format!(
            "<light name='sun' type='directional'><cast_shadows>{shadows}</cast_shadows><diffuse>0.8 0.8 0.8 1</diffuse><direction>1 0 0</direction></light>"
        )
    };
    let (lit, _) = view("Ke 0 0 0.5", "", &sun(false)).unwrap();
    let [_, red, green, _] = lit;
    assert!(red[0] > 100 && red[1..] == [0; 2], "{red:?}");
    assert!(green[0] == 0 && green[1] == red[0], "{green:?}");
    // Half as bright, in sRGB.
    assert!(green[2].abs_diff(188) <= 1, "{green:?}");

    // Each material counts as a visual.
    let shape = |index| {
        format!(
            "<visual name='v{index}'><geometry><box><size>1 1 1</size></box></geometry><material><diffuse>1 1 1 1</diffuse></material></visual>"
        )
    };
    let many: String = (0..4090).map(shape).collect();
    let many = |more: usize| {
        let more: String = (5000..5000 + more).map(shape).collect();
        format!(
            "<model name='many'><pose>0 0 -50 0 0 0</pose><static>true</static><link name='l'><collision name='c'><geometry><box><size>1 1 1</size></box></geometry></collision>{many}{more}</link></model>"
        )
    };
    // With the wall and the two of the file.
    assert!(view("", "", &many(3)).is_ok());
    let error = format!("{:?}", view("", "", &many(4)).unwrap_err());
    assert!(error.contains("at most 4096"), "{error}");
}

#[test]
fn a_collada_mesh_without_a_material_has_those_of_its_file() {
    let part = |name: &str, color: &str, points: &str| {
        let effect = format!(
            "<effect id='{name}-e'><profile_COMMON><technique sid='common'><lambert><diffuse><color>{color} 1</color></diffuse></lambert></technique></profile_COMMON></effect>"
        );
        let material =
            format!("<material id='{name}'><instance_effect url='#{name}-e'/></material>");
        let geometry = format!(
            "<geometry id='{name}-g'><mesh><source id='{name}-p'><float_array id='{name}-a' count='12'>{points}</float_array><technique_common><accessor source='#{name}-a' count='4' stride='3'><param name='X' type='float'/><param name='Y' type='float'/><param name='Z' type='float'/></accessor></technique_common></source><vertices id='{name}-v'><input semantic='POSITION' source='#{name}-p'/></vertices><polylist material='s' count='1'><input semantic='VERTEX' source='#{name}-v' offset='0'/><vcount>4</vcount><p>0 1 2 3</p></polylist></mesh></geometry>"
        );
        let node = format!(
            "<node id='{name}-n'><instance_geometry url='#{name}-g'><bind_material><technique_common><instance_material symbol='s' target='#{name}'/></technique_common></bind_material></instance_geometry></node>"
        );
        [effect, material, geometry, node]
    };
    // Before the wall, facing the camera: to the left red, to the right green, in centimetres.
    let [red, green] = [
        part("red", "0.4 0 0", "0 100 -100 0 0 -100 0 0 100 0 100 100"),
        part(
            "green",
            "0 0.4 0",
            "0 0 -100 0 -100 -100 0 -100 100 0 0 100",
        ),
    ];
    let [effects, materials, geometries, nodes] =
        std::array::from_fn(|i| red[i].clone() + &green[i]);
    let dae = format!(
        "<COLLADA xmlns='http://www.collada.org/2005/11/COLLADASchema' version='1.4.1'><asset><unit meter='0.01'/><up_axis>Z_UP</up_axis></asset><library_effects>{effects}</library_effects><library_materials>{materials}</library_materials><library_geometries>{geometries}</library_geometries><library_visual_scenes><visual_scene id='s'>{nodes}</visual_scene></library_visual_scenes><scene><instance_visual_scene url='#s'/></scene></COLLADA>"
    );
    let root = tempfile::tempdir().unwrap();
    let file = root.path().join("a.dae");
    std::fs::write(&file, dae).unwrap();
    let mesh = format!(
        "<visual name='shape'><pose relative_to='body'>-1 0 0 0 0 0</pose><geometry><mesh><uri>file://{}</uri></mesh></geometry></visual>",
        file.display()
    );
    let [color, depth] = rgbd_view_in(&mesh, "").unwrap();
    let [wall, red, green] = [2, 100, 220].map(|column| {
        let start = 3 * (100 * 320 + column);
        <[u8; 3]>::try_from(&color[start..start + 3]).unwrap()
    });
    assert_eq!(wall, [255, 0, 0]);
    assert!(
        red[0] > 100 && red[0] < 200 && red[1..] == [0; 2],
        "{red:?}"
    );
    assert_eq!(green, [0, red[0], 0]);
    let metres = depths(&depth)[100 * 320 + 100];
    assert!((metres - 1.5).abs() < 1e-4, "{metres}");
}
