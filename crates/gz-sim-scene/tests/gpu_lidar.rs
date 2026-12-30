// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! A `gpu_lidar` reads what a renderer draws: the front faces of visuals.
use gz_sim_core::{EntityId, Simulation};
use gz_sim_scene::{
    CreateError, LidarPublication, LidarSample, LoadError, ModelSource, Name, PhysicsEngine,
    WorldPose, create_model, load_world_with_sdf_step, prepare_model_template,
    queue_link_world_velocity, reset_loaded_world, spawn_model_template,
};
use sdformat::NoResources;
use std::f64::consts::FRAC_PI_2;

const ENGINES: [PhysicsEngine; 2] = [PhysicsEngine::Rapier, PhysicsEngine::MultiFidelity];
const MISS: f64 = f64::INFINITY;
const ANGLE: f64 = 0.08;

/// Beams at -0.08, 0 and 0.08 radians from the world's origin along +X, 0.3 m to 10 m.
fn world(kind: &str, extra: &str, own: &str, models: &str) -> String {
    format!(
        "<sdf version='1.12'><world name='default'><gravity>0 0 0</gravity>
        <model name='scanner'><static>true</static><link name='body'>
          <collision name='c'><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision>
          {own}<sensor name='laser' type='{kind}'><update_rate>1000</update_rate>
            <lidar><scan><horizontal><samples>3</samples><resolution>1</resolution>
              <min_angle>-{ANGLE}</min_angle><max_angle>{ANGLE}</max_angle></horizontal></scan>
            <range><min>0.3</min><max>10</max><resolution>0.01</resolution></range>{extra}</lidar>
          </sensor></link></model>{models}</world></sdf>"
    )
}

fn visual(name: &str, pose: &str, inside: &str, geometry: &str) -> String {
    format!(
        "<visual name='{name}'><pose>{pose}</pose>{inside}<geometry>{geometry}</geometry></visual>"
    )
}

/// A static model whose collision is out of the beams' way.
fn target(pose: &str, visuals: &str) -> String {
    format!(
        "<model name='target'><static>true</static><pose>{pose}</pose><link name='body'>
        <collision name='c'><geometry><sphere><radius>0.01</radius>
        </sphere></geometry></collision>{visuals}</link></model>"
    )
}

fn load_from(xml: &str, source: &str, engine: PhysicsEngine) -> Result<Simulation, LoadError> {
    load_world_with_sdf_step(xml, source, "default", &NoResources, engine)
}

fn load(xml: &str, engine: PhysicsEngine) -> Simulation {
    load_from(xml, "gpu.sdf", engine).unwrap()
}

fn scan(sim: &mut Simulation) -> (Vec<f64>, Vec<f64>) {
    sim.step_exact(1).unwrap();
    let mut samples = sim.world().iter_entities().filter_map(|entity| {
        let sample = entity.get::<LidarSample>()?;
        Some((sample.ranges.clone(), sample.intensities.clone()))
    });
    samples.next().expect("one scan")
}

fn id(sim: &Simulation, name: &str) -> u64 {
    let mut entities = sim.world().iter_entities();
    let found = entities.find(|e| e.get::<Name>().is_some_and(|n| n.0 == name));
    found.unwrap().get::<EntityId>().unwrap().get()
}

fn assert_ranges(actual: &[f64], expected: [f64; 3], what: &str) {
    let close = actual
        .iter()
        .zip(expected)
        .all(|(&a, b)| a == b || (a - b).abs() < 1e-7);
    assert!(
        close && actual.len() == 3,
        "{what}: {actual:?}, expected {expected:?}"
    );
}

#[test]
fn every_shape_is_met_at_its_front() {
    // Where a beam off the axis meets a circle of radius 0.5 around (5, 0).
    let (sin, cos) = ANGLE.sin_cos();
    let round = 5.0 * cos - (0.25 - 25.0 * sin * sin).sqrt();
    let round = [round, 4.5, round];
    let flat = |x: f64| [x / cos, x, x / cos];
    let cylinder = "<cylinder><radius>0.5</radius><length>2</length></cylinder>";
    let capsule = "<capsule><radius>0.5</radius><length>2</length></capsule>";
    let cone = "<cone><radius>1</radius><length>2</length></cone>";
    let plane = |normal| format!("<plane><normal>{normal}</normal><size>2 0.6</size></plane>");
    // (x - 5)² / 0.09 + y² = 1
    let (a, b, c) = (cos * cos / 0.09 + sin * sin, 5.0 * cos / 0.09, 24.91 / 0.09);
    let oval = (b - (b * b - a * c).sqrt()) / a;
    let across = format!("5 0 0 0 {FRAC_PI_2} 0");
    let ahead = "5 0 0 0 0 0";
    for (pose, geometry, expected) in [
        (ahead, "<box><size>2 4 1</size></box>", flat(4.0)),
        (ahead, "<sphere><radius>0.5</radius></sphere>", round),
        (
            ahead,
            "<ellipsoid><radii>0.3 1 1</radii></ellipsoid>",
            [oval, 4.7, oval],
        ),
        (ahead, cylinder, round),
        (&across, cylinder, flat(4.0)),
        (ahead, capsule, round),
        (&across, capsule, {
            // The cap is a ball around (4, 0).
            let cap = 4.0 * cos - (0.25 - 16.0 * sin * sin).sqrt();
            [cap, 3.5, cap]
        }),
        // Halfway up, and three quarters up, where it is thinner than the outer beams' reach.
        (ahead, cone, round),
        ("5 0 -0.5 0 0 0", cone, [MISS, 4.75, MISS]),
        // It is 0.6 m across, and the outer beams are 0.4 m off its middle there.
        (ahead, &plane("-1 0 0"), [MISS, 5.0, MISS]),
        (ahead, &plane("1 0 0"), [MISS; 3]),
    ] {
        let models = target(pose, &visual("v", "0 0 0 0 0 0", "", geometry));
        for engine in ENGINES {
            let (ranges, intensities) =
                scan(&mut load(&world("gpu_lidar", "", "", &models), engine));
            assert_ranges(&ranges, expected, &format!("{geometry} at {pose}"));
            assert_eq!(intensities, [0.0; 3]);
        }
    }
}

#[test]
fn a_gpu_lidar_sees_visuals_where_a_lidar_meets_collisions() {
    let models = "<model name='wall'><static>true</static><pose>3 0 0 0 0 0</pose>
        <link name='body'><collision name='c'><geometry><box><size>2 9 1</size></box>
        </geometry></collision><visual name='v'><pose>4 0 0 0 0 0</pose><geometry><box>
        <size>2 9 1</size></box></geometry></visual></link></model>";
    // The beams start inside this one, whose faces are drawn only from outside.
    let housing = visual(
        "housing",
        "0 0 0 0 0 0",
        "",
        "<sphere><radius>1</radius></sphere>",
    );
    let publication = |sim: &Simulation| {
        let mut entities = sim.world().iter_entities();
        entities
            .find_map(|entity| entity.get::<LidarPublication>().cloned())
            .unwrap()
    };
    for engine in ENGINES {
        let mut sim = load(&world("lidar", "", &housing, models), engine);
        let ordinary = publication(&sim);
        assert!((scan(&mut sim).0[1] - 2.0).abs() < 1e-12);
        for kind in ["gpu_lidar", "gpu_ray"] {
            let mut sim = load(&world(kind, "", &housing, models), engine);
            assert_eq!(publication(&sim), ordinary);
            assert!((scan(&mut sim).0[1] - 6.0).abs() < 1e-12, "{kind}");
        }
    }
}

#[test]
fn a_visual_nearer_than_the_minimum_reads_negative_infinity() {
    let engine = PhysicsEngine::MultiFidelity;
    let wall = visual("wall", "5 0 0 0 0 0", "", "<box><size>2 9 1</size></box>");
    let read = |x: f64| {
        let near = visual(
            "near",
            &format!("{x} 0 0 0 0 0"),
            "",
            "<box><size>0.02 1 1</size></box>",
        );
        let own = near + &wall;
        scan(&mut load(&world("gpu_lidar", "", &own, ""), engine)).0
    };
    let cos = ANGLE.cos();
    let behind = [4.0 / cos, 4.0, 4.0 / cos];
    assert_ranges(
        &read(0.311),
        [0.301 / cos, 0.301, 0.301 / cos],
        "past the minimum",
    );
    assert_ranges(&read(0.29), [f64::NEG_INFINITY; 3], "before the minimum");
    // Nothing is drawn before the near plane, at 0.3 / √3 m along the axis.
    assert_ranges(&read(0.184), [f64::NEG_INFINITY; 3], "past the near plane");
    assert_ranges(&read(0.182), behind, "before the near plane");
}

#[test]
fn retro_and_visibility_come_from_the_visual() {
    let engine = PhysicsEngine::MultiFidelity;
    let boxed = |name: &str, x: f64, inside: &str| {
        visual(
            name,
            &format!("{x} 0 0 0 0 0"),
            inside,
            "<box><size>2 9 1</size></box>",
        )
    };
    let read = |extra: &str, visuals: String| {
        let xml = world("gpu_lidar", extra, "", &target("0 0 0 0 0 0", &visuals));
        let (ranges, intensities) = scan(&mut load(&xml, engine));
        (ranges[1].round(), intensities)
    };
    for (retro, expected) in [(45.0, 45.0), (-3.0, 0.0), (9000.0, 2000.0)] {
        let inside = format!("<laser_retro>{retro}</laser_retro>");
        let scan = read("", boxed("a", 5.0, &inside));
        assert_eq!(scan, (4.0, vec![expected; 3]));
    }
    let retro = |value: u32| format!("<laser_retro>{value}</laser_retro>");
    let tie = boxed("first", 5.0, &retro(1)) + &boxed("second", 5.0, &retro(2));
    assert_eq!(read("", tie), (4.0, vec![1.0; 3]));

    let flags = |bits: u32| format!("<visibility_flags>{bits}</visibility_flags>");
    let hidden = boxed("near", 3.0, &flags(1)) + &boxed("far", 6.0, &flags(6));
    let mask = |bits: u32| format!("<visibility_mask>{bits}</visibility_mask>");
    assert_eq!(read("", hidden.clone()).0, 2.0);
    assert_eq!(read(&mask(2), hidden.clone()).0, 5.0);
    assert_eq!(read(&mask(8), hidden).0, MISS);
    // The bit of particles selects no visual.
    assert_eq!(read(&mask(0x0010_0000), boxed("a", 5.0, "")).0, MISS);
}

#[test]
fn visuals_are_seen_where_they_move_spawn_and_reset_to() {
    let models = "<model name='box'><pose>5 0 0 0 0 0</pose><link name='body'>
        <inertial><mass>1</mass></inertial>
        <collision name='c'><geometry><sphere><radius>0.1</radius></sphere></geometry></collision>
        <visual name='v'><laser_retro>3</laser_retro><geometry><box><size>1 1 1</size></box>
        </geometry></visual></link></model>";
    let noise = "<noise><type>gaussian</type><mean>0</mean><stddev>0.001</stddev></noise>";
    let xml = world("gpu_lidar", noise, "", models);
    for engine in ENGINES {
        let mut sim = load(&xml, engine);
        let first = scan(&mut sim);
        let noise = (first.0[1] - 4.5).abs();
        assert!(noise > 0.0 && noise < 0.01, "{first:?}");
        let link = id(&sim, "default::box::body");
        queue_link_world_velocity(&mut sim, link, [1.0, 0.0, 0.0], [0.0; 3]).unwrap();
        sim.step_exact(999).unwrap();
        assert!((scan(&mut sim).0[1] - 5.5).abs() < 0.01);

        let sdf = sdformat::load_str(&xml, "gpu.sdf", &NoResources).unwrap();
        let template = prepare_model_template(&sim, &sdf, &sdf.worlds[0].models[1]).unwrap();
        let pose = WorldPose {
            translation: [3.0, 0.0, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
        };
        spawn_model_template(&mut sim, &template, pose).unwrap();
        let (ranges, intensities) = scan(&mut sim);
        assert!((ranges[1] - 2.5).abs() < 0.01, "{ranges:?}");
        assert_eq!(intensities, [3.0; 3]);

        reset_loaded_world(&mut sim, |_| ()).unwrap();
        assert_eq!(scan(&mut sim), first);
    }
}

#[test]
fn a_created_model_is_seen_by_its_visuals() {
    let model = |geometry: &str| {
        let near = "<laser_retro>7</laser_retro>";
        let visuals = visual("far", "2 0 0 0 0 0", "", "<box><size>1 9 1</size></box>")
            + &visual("near", "0 0 0 0 0 0", near, geometry);
        format!(
            "<sdf version='1.12'>{}</sdf>",
            target("5 0 0 0 0 0", &visuals)
        )
    };
    for engine in ENGINES {
        let mut sim = load(&world("gpu_lidar", "", "", ""), engine);
        let mut create = |xml: &str| {
            create_model(
                &mut sim,
                ModelSource::Sdf(xml),
                None,
                false,
                None,
                &NoResources,
            )
        };
        let flat = "<polyline><point>0 0</point><point>1 0</point><point>0 1</point>
            <height>1</height></polyline>";
        let error = create(&model(flat)).unwrap_err();
        assert!(
            matches!(&error, CreateError::Load(load) if matches!(&**load,
                LoadError::Unsupported { entity, .. } if entity.ends_with("near"))),
            "{error}"
        );
        create(&model("<box><size>1 0.1 1</size></box>")).unwrap();
        // Before it reads the visuals.
        let error = create(&model(flat)).unwrap_err();
        assert!(matches!(&error, CreateError::Taken(_)), "{error}");
        let (ranges, intensities) = scan(&mut sim);
        let side = 6.5 / ANGLE.cos();
        assert_ranges(&ranges, [side, 4.5, side], "created");
        assert_eq!(intensities, [0.0, 7.0, 0.0]);
    }
}

#[test]
fn meshes_are_seen_and_those_that_cannot_be_are_refused() {
    let dir = tempfile::tempdir().unwrap();
    // One square that faces -X.
    std::fs::write(
        dir.path().join("sheet.obj"),
        "v 0 -1 -1\nv 0 -1 1\nv 0 1 1\nv 0 1 -1\nf 1 2 3\nf 1 3 4\n",
    )
    .unwrap();
    let source = format!("file://{}", dir.path().join("world.sdf").display());
    let mesh = |file: &str| format!("<mesh><uri>{file}</uri><scale>1 2 1</scale></mesh>");
    let turned = format!("0 0 0 0 0 {}", std::f64::consts::PI);
    let read = |kind: &str, visuals: &str| {
        let xml = world(kind, "", "", &target("5 0 0 0 0 0", visuals));
        load_from(&xml, &source, PhysicsEngine::MultiFidelity)
    };
    let still = "0 0 0 0 0 0";
    let cos = ANGLE.cos();
    let front = visual("a", still, "", &mesh("sheet.obj"));
    let back = visual("b", &turned, "", &mesh("sheet.obj"));
    let ranges = scan(&mut read("gpu_lidar", &front).unwrap()).0;
    assert_ranges(&ranges, [5.0 / cos, 5.0, 5.0 / cos], "front of a sheet");
    let ranges = scan(&mut read("gpu_lidar", &back).unwrap()).0;
    assert_ranges(&ranges, [MISS; 3], "back of a sheet");

    let absent = front + &visual("absent", still, "", &mesh("absent.obj"));
    let error = read("gpu_lidar", &absent).err().unwrap().to_string();
    assert!(
        error.starts_with("default::target::body::absent: mesh visual"),
        "{error}"
    );
    let polyline = visual(
        "flat",
        still,
        "",
        "<polyline><point>0 0</point><point>1 0</point><point>0 1</point><height>1</height>
        </polyline>",
    );
    let error = read("gpu_lidar", &polyline).err().unwrap();
    assert!(
        matches!(&error, LoadError::Unsupported { entity, .. } if entity.ends_with("flat")),
        "{error}"
    );
    // Without one, visuals stay data that nothing reads.
    for visuals in [absent, polyline] {
        assert!(read("lidar", &visuals).is_ok());
    }
}

#[test]
fn dense_scans_of_both_kinds_read_their_own_targets_in_one_step() {
    let sensor = |name: &str, kind: &str| {
        format!(
            "<sensor name='{name}' type='{kind}'><topic>/{name}</topic><lidar><scan><horizontal>
            <samples>1080</samples><min_angle>-0.5</min_angle><max_angle>0.5</max_angle>
            </horizontal></scan><range><min>0</min><max>4</max></range></lidar></sensor>"
        )
    };
    let models = format!(
        "<model name='pair'><static>true</static><pose>0 0 5 0 0 0</pose><link name='body'>
        <collision name='c'><geometry><sphere><radius>0.01</radius></sphere></geometry></collision>
        {}{}</link></model>
        <model name='wall'><static>true</static><pose>3 0 5 0 0 0</pose><link name='body'>
        <collision name='c'><geometry><box><size>2 9 1</size></box></geometry></collision>{}
        </link></model>",
        sensor("collisions", "lidar"),
        sensor("visuals", "gpu_lidar"),
        visual("v", "1.9 0 0 0 0 0", "", "<box><size>2 9 1</size></box>"),
    );
    for engine in ENGINES {
        let mut sim = load(&world("lidar", "", "", &models), engine);
        sim.step_exact(1).unwrap();
        // The outer beams end before the visual.
        for (topic, distance) in [("/collisions", 2.0), ("/visuals", 3.9)] {
            let mut entities = sim.world().iter_entities();
            let sensor = entities
                .find(|e| {
                    e.get::<LidarPublication>()
                        .is_some_and(|p| p.topic == topic)
                })
                .unwrap();
            let ranges = &sensor.get::<LidarSample>().unwrap().ranges;
            assert_eq!(ranges.len(), 1080);
            for (beam, range) in ranges.iter().enumerate() {
                let angle = -0.5 + beam as f64 / 1079.0;
                let expected = distance / angle.cos();
                let expected = if expected > 4.0 { MISS } else { expected };
                assert!(
                    *range == expected || (range - expected).abs() < 1e-9,
                    "{topic} {beam}: {range}, expected {expected}"
                );
            }
        }
    }
}
