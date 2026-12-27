// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::Simulation;
use gz_sim_scene::{
    LoadError, Name, PhysicsEngine, VisualGeometry, WorldLoadOptions, WorldPose,
    WorldRuntimeOptions, load_world_with_engine, load_world_with_runtime, reset_loaded_world,
};
use sdformat::NoResources;
use std::{fs, path::PathBuf, time::Duration};
use tempfile::TempDir;

fn surface(temp: &TempDir) {
    // glTF Y-up surface becomes Gazebo Z-up through the loader's admitted basis.
    let positions: [[f32; 3]; 4] = [[-2., 0., -2.], [2., 0., -2.], [2., 0., 2.], [-2., 0., 2.]];
    let mut bytes = Vec::new();
    for p in positions {
        for v in p {
            bytes.extend(v.to_le_bytes());
        }
    }
    bytes.extend([0u8, 2, 1, 0, 3, 2]);
    fs::write(temp.path().join("floor.bin"), bytes).unwrap();
    fs::write(temp.path().join("floor.gltf"),serde_json::json!({
        "asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1}]}],
        "buffers":[{"uri":"floor.bin","byteLength":54}],
        "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":6}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3","min":[-2,0,-2],"max":[2,0,2]},
            {"bufferView":1,"componentType":5121,"count":6,"type":"SCALAR"}]
    }).to_string()).unwrap();
}
fn xml(uri: &str) -> String {
    format!("<sdf version='1.12'><world name='default'><gravity>0 0 -9.81</gravity>
    <model name='ground'><static>true</static><pose>2 3 0.5 0 0 0</pose><link name='body'>
    <collision name='mesh'><pose>0 0 1 0 0 0.4</pose><geometry><mesh><uri>{uri}</uri><scale>2 2 2</scale></mesh></geometry></collision>
    <visual name='mesh'><pose>0 0 1 0 0 0.4</pose><geometry><mesh><uri>{uri}</uri><scale>2 2 2</scale></mesh></geometry></visual>
    </link></model><model name='ball'><pose>2 3 3 0 0 0</pose><link name='body'>
    <inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>
    <collision name='sphere'><geometry><sphere><radius>0.5</radius></sphere></geometry></collision>
    </link></model></world></sdf>")
}
fn load(
    temp: &TempDir,
    xml: &str,
    engine: PhysicsEngine,
) -> Result<Simulation, gz_sim_scene::LoadError> {
    load_world_with_engine(
        xml,
        &format!("file://{}", temp.path().join("world.sdf").display()),
        "default",
        Duration::from_millis(1),
        &NoResources,
        engine,
    )
}
fn position(sim: &Simulation, name: &str) -> [f64; 3] {
    sim.world()
        .iter_entities()
        .find(|e| e.get::<Name>().is_some_and(|n| n.0 == name))
        .unwrap()
        .get::<WorldPose>()
        .unwrap()
        .translation
}
#[test]
fn static_mesh_contact_uses_collision_pose_without_moving_link_frame_and_reset_owns_geometry() {
    for engine in [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity] {
        static_mesh_contact(engine);
    }
}
fn static_mesh_contact(engine: PhysicsEngine) {
    let temp = TempDir::new().unwrap();
    surface(&temp);
    let mut sim = load(&temp, &xml("floor.gltf"), engine).unwrap();
    assert_eq!(position(&sim, "default::ground::body"), [2., 3., 0.5]);
    let visual = sim
        .world()
        .iter_entities()
        .find(|e| {
            e.contains::<VisualGeometry>()
                && e.get::<Name>()
                    .is_some_and(|n| n.0 == "default::ground::body::mesh")
        })
        .unwrap();
    let sdformat::Geometry::Mesh(mesh) = visual.get::<VisualGeometry>().unwrap().0.as_ref() else {
        panic!("expected mesh visual")
    };
    assert_eq!(mesh.uri, "floor.gltf");
    assert_eq!(mesh.scale, [2.; 3]);
    let visual_pose = visual.get::<WorldPose>().unwrap();
    assert_eq!(visual_pose.translation, [2., 3., 1.5]);
    let rotation = visual_pose.rotation;
    assert!((rotation[2] - (0.2_f64).sin()).abs() < 1e-14);
    assert!((rotation[3] - (0.2_f64).cos()).abs() < 1e-14);
    sim.step_exact(1500).unwrap();
    let settled = position(&sim, "default::ball::body");
    assert!((settled[2] - 2.).abs() < 0.01, "{settled:?}");
    assert_eq!(position(&sim, "default::ground::body"), [2., 3., 0.5]);
    fs::remove_file(temp.path().join("floor.gltf")).unwrap();
    fs::remove_file(temp.path().join("floor.bin")).unwrap();
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(position(&sim, "default::ball::body"), [2., 3., 3.]);
    sim.step_exact(1500).unwrap();
    assert_eq!(position(&sim, "default::ball::body"), settled);
}
#[test]
fn a_model_uri_names_a_mesh_on_the_resource_paths() {
    let temp = TempDir::new().unwrap();
    let meshes = temp.path().join("robot/meshes");
    fs::create_dir_all(&meshes).unwrap();
    surface(&temp);
    for file in ["floor.gltf", "floor.bin"] {
        fs::rename(temp.path().join(file), meshes.join(file)).unwrap();
    }
    let xml = xml("model://robot/meshes/floor.gltf");
    let load = |roots: Vec<PathBuf>| {
        let cwd = temp.path().join("robot");
        let resources = gz_assets::LocalResources::new(cwd, roots, 1024).unwrap();
        let options = WorldLoadOptions {
            engine: PhysicsEngine::Rapier,
            ..Default::default()
        };
        let runtime = WorldRuntimeOptions {
            mesh_resources: Some(&resources),
            ..Default::default()
        };
        let source = "file:///elsewhere/world.sdf";
        load_world_with_runtime(&xml, source, "default", &resources, options, runtime)
    };
    let mut sim = load(vec![temp.path().to_owned()]).unwrap();
    sim.step_exact(1500).unwrap();
    let ball = position(&sim, "default::ball::body");
    assert!((ball[2] - 2.).abs() < 0.01, "{ball:?}");
    let mut visuals = sim.world().iter_entities();
    let visual = visuals.find_map(|entity| entity.get::<VisualGeometry>());
    let sdformat::Geometry::Mesh(mesh) = visual.unwrap().0.as_ref() else {
        panic!("expected mesh visual")
    };
    let file = meshes.join("floor.gltf").canonicalize().unwrap();
    assert_eq!(mesh.uri, format!("file://{}", file.display()));
    let error = load(Vec::new()).err().unwrap().to_string();
    let expected = "no resource path has model://robot/meshes/floor.gltf";
    assert!(error.contains(expected), "{error}");
}
#[test]
fn missing_mesh_has_entity_diagnostic_but_unsupported_backend_refuses_before_io() {
    let temp = TempDir::new().unwrap();
    let error = load(&temp, &xml("missing.gltf"), PhysicsEngine::Rapier)
        .err()
        .unwrap();
    assert!(
        matches!(&error,gz_sim_scene::LoadError::Mesh{entity,..} if entity=="default::ground::body")
    );
    assert!(error.to_string().contains("missing.gltf"));
    let error = load(&temp, &xml("missing.gltf"), PhysicsEngine::Tpe)
        .err()
        .unwrap();
    assert!(matches!(
        error,
        gz_sim_scene::LoadError::Unsupported {
            feature: "collision geometry",
            ..
        }
    ));
}
#[test]
fn admitted_dynamic_mesh_demo_falls_and_restores_its_loaded_pose() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .canonicalize()
        .unwrap();
    let xml = include_str!("../../../examples/mvp_mesh_collisions.sdf");
    let mut sim = load_world_with_engine(
        xml,
        &format!("file://{}", root.join("mvp_mesh_collisions.sdf").display()),
        "default",
        Duration::from_millis(5),
        &NoResources,
        PhysicsEngine::Rapier,
    )
    .unwrap();
    let initial = position(&sim, "default::local_mesh::body");
    sim.step_exact(100).unwrap();
    assert!(position(&sim, "default::local_mesh::body")[2] < initial[2] - 0.1);
    reset_loaded_world(&mut sim, |_| ()).unwrap();
    assert_eq!(position(&sim, "default::local_mesh::body"), initial);
}

#[test]
fn multi_link_meshes_exclude_mutual_contacts_but_separate_models_still_collide() {
    let directory = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .canonicalize()
        .unwrap();
    let link = |name: &str| {
        format!(
            "<link name='{name}'><inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial><collision name='mesh'><geometry><mesh><uri>assets/m2/pyramid.gltf</uri></mesh></geometry></collision></link>"
        )
    };
    let grouped = format!(
        "<model name='assembly'>{}{}</model>",
        link("left"),
        link("right")
    );
    let separate = format!(
        "<model name='first'>{}</model><model name='second'>{}</model>",
        link("left"),
        link("right")
    );
    let world = |models: &str| {
        format!(
            "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>{models}</world></sdf>"
        )
    };
    let source = format!("file://{}", directory.join("mesh-groups.sdf").display());
    let load = |models: &str| {
        load_world_with_engine(
            &world(models),
            &source,
            "default",
            Duration::from_millis(1),
            &NoResources,
            PhysicsEngine::Rapier,
        )
        .unwrap()
    };
    let mut grouped = load(&grouped);
    let left = position(&grouped, "default::assembly::left");
    let right = position(&grouped, "default::assembly::right");
    assert_eq!(left, right, "fixture solids must overlap");
    grouped.step_exact(100).unwrap();
    assert_eq!(position(&grouped, "default::assembly::left"), left);
    assert_eq!(position(&grouped, "default::assembly::right"), right);
    reset_loaded_world(&mut grouped, |_| ()).unwrap();
    grouped.step_exact(100).unwrap();
    assert_eq!(position(&grouped, "default::assembly::left"), left);
    assert_eq!(position(&grouped, "default::assembly::right"), right);
    let mut separate = load(&separate);
    assert_eq!(position(&separate, "default::first::left"), left);
    assert_eq!(position(&separate, "default::second::right"), right);
    separate.step_exact(100).unwrap();
    let a = position(&separate, "default::first::left");
    let b = position(&separate, "default::second::right");
    let separation = a
        .into_iter()
        .zip(b)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt();
    assert!(
        separation > 0.01,
        "independent mesh bodies must retain contacts: {a:?}, {b:?}"
    );
}

/// A channel along Y, 1 m wide and high, with a slot 0.8 m wide and 0.9 m deep.
fn channel(temp: &TempDir) {
    let outline = [
        [-0.5, -0.5],
        [0.5, -0.5],
        [0.5, 0.5],
        [0.4, 0.5],
        [0.4, -0.4],
        [-0.4, -0.4],
        [-0.4, 0.5],
        [-0.5, 0.5],
    ];
    let mut obj = String::new();
    for y in [-0.5, 0.5] {
        for [x, z] in outline {
            obj += &format!("v {x} {y} {z}\n");
        }
    }
    for i in 0..8 {
        let (a, b) = (i + 1, (i + 1) % 8 + 1);
        obj += &format!("f {a} {b} {}\nf {a} {} {}\n", b + 8, b + 8, a + 8);
    }
    fs::write(temp.path().join("channel.obj"), obj).unwrap();
}

/// A ball above a channel, whose link has the collision `more` too.
fn ball_over_channel(fixed: bool, mesh: &str, more: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 -9.8</gravity>\
         <model name='ground'><static>true</static><link name='body'><collision name='c'>\
         <pose>0 0 -0.5 0 0 0</pose><geometry><box><size>9 9 1</size></box></geometry>\
         </collision></link></model>\
         <model name='channel'><static>{fixed}</static><pose>1 0 0.5 0 0 0</pose><link name='body'>\
         <inertial><mass>20</mass><inertia><ixx>3</ixx><iyy>3</iyy><izz>3</izz></inertia>\
         </inertial><collision name='mesh'><pose>0 0 0 0 0 1.5707963267948966</pose><geometry>\
         <mesh {mesh}><uri>channel.obj</uri></mesh></geometry></collision>{more}</link></model>\
         <model name='ball'><pose>1 0 1.3 0 0 0</pose><link name='body'><inertial><mass>1</mass>\
         <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>\
         <collision name='sphere'><geometry><sphere><radius>0.2</radius></sphere></geometry>\
         </collision></link></model></world></sdf>"
    )
}

fn load_multifidelity(
    temp: &TempDir,
    xml: &str,
    convex_hulls: bool,
) -> Result<Simulation, LoadError> {
    let source = format!("file://{}", temp.path().join("world.sdf").display());
    let options = WorldLoadOptions {
        engine: PhysicsEngine::MultiFidelity,
        step: Some(Duration::from_millis(1)),
        ..Default::default()
    };
    let runtime = WorldRuntimeOptions {
        convex_hulls,
        ..Default::default()
    };
    load_world_with_runtime(xml, &source, "default", &NoResources, options, runtime)
}

#[test]
fn a_ball_rests_in_a_static_channel_and_on_the_hull_of_a_moving_one() {
    let temp = TempDir::new().unwrap();
    channel(&temp);
    let hull = "optimization='convex_hull'";
    let post = "<collision name='post'><pose>0 0.45 0.6 0 0 0</pose><geometry><box>\
                <size>0.1 0.1 0.2</size></box></geometry></collision>";
    // The floor of the slot is at 0.1 m and the top of the channel at 1 m.
    for (fixed, mesh, more, option, height) in [
        (true, "", "", false, 0.3),
        (true, "", "", true, 0.3),
        (true, hull, "", false, 1.2),
        (false, hull, "", false, 1.2),
        (false, "", "", true, 1.2),
        (false, hull, post, false, 1.2),
    ] {
        let xml = ball_over_channel(fixed, mesh, more);
        let mut sim = load_multifidelity(&temp, &xml, option).unwrap();
        for _ in 0..2 {
            sim.step_exact(2000).unwrap();
            let ball = position(&sim, "default::ball::body");
            assert!((ball[2] - height).abs() < 2e-3, "{ball:?} {height}");
            let channel = position(&sim, "default::channel::body");
            assert!((channel[2] - 0.5).abs() < 2e-3, "{channel:?}");
            reset_loaded_world(&mut sim, |_| ()).unwrap();
        }
    }
}

#[test]
fn a_moving_mesh_is_a_hull_only_where_the_world_or_the_application_asks() {
    let temp = TempDir::new().unwrap();
    channel(&temp);
    let refusal = |mesh: &str, option| {
        let xml = ball_over_channel(false, mesh, "");
        let error = load_multifidelity(&temp, &xml, option).err().unwrap();
        error.to_string()
    };
    let error = refusal("", false);
    assert!(error.contains("without the convex_hull"), "{error}");
    let error = refusal("optimization='convex_decomposition'", true);
    assert!(error.contains("decomposition is unsupported"), "{error}");
    for corner in ["0 1 0", "0.3 1 0.7"] {
        let flat = format!("v 0 0 0\nv 1 0.1 0.2\nv {corner}\nf 1 2 3\n");
        fs::write(temp.path().join("channel.obj"), flat).unwrap();
        let error = refusal("", true);
        assert!(error.contains("enclose a volume"), "{error}");
    }
}

/// How far a box slides on a mesh floor in a second, under a gravity that leans 0.3 from
/// the vertical. The box itself is rough.
fn slid(temp: &TempDir, floor: &str, mu: f64) -> f64 {
    let friction = |mu: f64| {
        format!("<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>")
    };
    let (rough, floor_friction) = (friction(1.), friction(mu));
    let xml = format!(
        "<sdf version='1.12'><world name='default'><gravity>2.94 0 -9.8</gravity>\
         <model name='ground'><static>true</static><link name='body'><collision name='mesh'>\
         <geometry><mesh><uri>{floor}</uri></mesh></geometry>{floor_friction}</collision></link>\
         </model><model name='box'><pose>-1 0 0.1 0 0 0</pose><link name='body'><inertial>\
         <mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>\
         </inertial><collision name='c'><geometry><box><size>0.2 0.2 0.2</size></box>\
         </geometry>{rough}</collision></link></model></world></sdf>"
    );
    let mut sim = load(temp, &xml, PhysicsEngine::MultiFidelity).unwrap();
    sim.step_exact(1000).unwrap();
    position(&sim, "default::box::body")[0] + 1.
}

#[test]
fn a_mesh_floor_has_the_friction_of_its_surface() {
    let temp = TempDir::new().unwrap();
    surface(&temp);
    assert!(slid(&temp, "floor.gltf", 0.5).abs() < 1e-3);
    let expected = 0.5 * (2.94 - 0.1 * 9.8);
    let distance = slid(&temp, "floor.gltf", 0.1);
    assert!((distance - expected).abs() < 0.02, "{distance} {expected}");
}

#[test]
fn a_box_slides_over_the_edges_within_a_flat_mesh() {
    let temp = TempDir::new().unwrap();
    let mut tiles = String::new();
    for corner in 0..41 * 41 {
        let [x, y] = [corner % 41, corner / 41].map(|v| 0.1 * f64::from(v) - 2.);
        tiles += &format!("v {x} {y} 0\n");
    }
    for tile in 0..40 * 40 {
        let a = tile % 40 + 41 * (tile / 40) + 1;
        let (b, c, d) = (a + 1, a + 42, a + 41);
        tiles += &format!("f {a} {b} {c}\nf {a} {c} {d}\n");
    }
    fs::write(temp.path().join("tiles.obj"), tiles).unwrap();
    let expected = 0.5 * (2.94 - 0.1 * 9.8);
    let distance = slid(&temp, "tiles.obj", 0.1);
    assert!((distance - expected).abs() < 0.02, "{distance} {expected}");
}

#[test]
fn collisions_of_one_mesh_file_keep_their_own_scale_pose_and_requests() {
    let temp = TempDir::new().unwrap();
    channel(&temp);
    let more = |pose: &str, mesh: &str, inner: &str| {
        format!(
            "<collision name='more'><pose>{pose}</pose><geometry><mesh {mesh}>\
             <uri>channel.obj</uri>{inner}</mesh></geometry></collision>"
        )
    };
    let hull = "optimization='convex_hull'";
    // The second hull, half as large, stands on the first, whose top is at 1 m.
    let small = more("0 0 0.75 0 0 0", hull, "<scale>0.5 0.5 0.5</scale>");
    let xml = ball_over_channel(false, hull, &small).replace("1 0 1.3 0", "1 0 1.71 0");
    let mut sim = load_multifidelity(&temp, &xml, false).unwrap();
    sim.step_exact(2000).unwrap();
    let ball = position(&sim, "default::ball::body");
    assert!((ball[2] - 1.7).abs() < 2e-3, "{ball:?}");
    let part = more("0 0 0 0 0 0", "", "<submesh><name>top</name></submesh>");
    let split = more("0 0 0 0 0 0", "optimization='convex_decomposition'", "");
    for (more, expected) in [(part, "submesh"), (split, "decomposition is unsupported")] {
        let xml = ball_over_channel(false, hull, &more);
        let error = load_multifidelity(&temp, &xml, true)
            .err()
            .unwrap()
            .to_string();
        assert!(error.contains(expected), "{error}");
    }
}
