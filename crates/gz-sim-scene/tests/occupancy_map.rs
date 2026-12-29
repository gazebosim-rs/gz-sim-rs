// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::Simulation;
use gz_sim_scene::{
    CollisionGeometry, MapSlice, OccupancyMap, OccupancyMapError, PhysicsEngine, WorldPose,
    load_world_with_sdf_step, occupancy_map, prepare_model_template, reset_loaded_world,
    spawn_model_template,
};
use sdformat::{Geometry, NoResources};
use std::sync::Arc;

/// One cell a metre, cut from 0.4 to 0.6 m, with a cell of margin.
const SLICE: MapSlice = MapSlice {
    height: 0.5,
    half_thickness: 0.1,
    resolution: 1.0,
    padding: 1.0,
};

fn world(models: &str) -> Simulation {
    // Planes and prescribed motion load in the one engine, meshes in the other.
    let engine = if models.contains("<plane>") || models.contains("PrescribedMotion") {
        PhysicsEngine::MultiFidelity
    } else {
        PhysicsEngine::Rapier
    };
    let xml = format!("<sdf version='1.12'><world name='w'>{models}</world></sdf>");
    load_world_with_sdf_step(&xml, "file:///map.sdf", "w", &NoResources, engine).unwrap()
}

/// A model that stands still, with one collision at `pose`.
fn fixed(name: &str, pose: &str, geometry: &str) -> String {
    format!(
        "<model name='{name}'><static>true</static><pose>{pose}</pose><link name='l'>\
         <collision name='c'><geometry>{geometry}</geometry></collision></link></model>"
    )
}

/// A mesh of upright sheets from each corner to the next, 1 m tall, and the
/// directory that holds it.
fn walls(corners: &[[i32; 2]]) -> (tempfile::TempDir, String) {
    let directory = tempfile::tempdir().unwrap();
    let mesh = directory.path().join("walls.obj");
    let mut text = String::new();
    for z in [0, 1] {
        for [x, y] in corners {
            text += &format!("v {x} {y} {z}\n");
        }
    }
    let count = corners.len();
    for from in 1..=count {
        let to = from % count + 1;
        let above = [from + count, to + count];
        text += &format!("f {from} {to} {}\n", above[1]);
        text += &format!("f {from} {} {}\n", above[1], above[0]);
    }
    std::fs::write(&mesh, text).unwrap();
    let uri = format!("<mesh><uri>file://{}</uri></mesh>", mesh.display());
    (directory, uri)
}

/// The map as it looks from above, the highest y first.
fn picture(map: &OccupancyMap) -> Vec<String> {
    map.occupied
        .chunks(map.width)
        .rev()
        .map(|row| {
            row.iter()
                .map(|&cell| if cell { '#' } else { '.' })
                .collect()
        })
        .collect()
}

fn cut(models: &str) -> OccupancyMap {
    occupancy_map(&world(models), &SLICE).unwrap()
}

fn refusal(models: &str, slice: MapSlice) -> String {
    occupancy_map(&world(models), &slice)
        .unwrap_err()
        .to_string()
}

const BLOCK: &str = "<box><size>3 2 1</size></box>";

#[test]
fn a_box_fills_the_cells_it_stands_in_and_only_those() {
    let map = cut(&fixed("a", "3.5 6 0.5 0 0 0", BLOCK));
    assert_eq!(map.origin, [1., 4.]);
    assert_eq!(picture(&map), [".....", ".###.", ".###.", "....."]);
}

#[test]
fn the_slab_cuts_only_what_it_reaches() {
    let low = fixed("low", "0 0 0.15 0 0 0", "<box><size>1 1 0.3</size></box>");
    let high = fixed("high", "9 0 2 0 0 0", "<box><size>1 1 1</size></box>");
    let hung = fixed("hung", "4 0 1.05 0 0 0", "<box><size>1 1 1</size></box>");
    let map = cut(&format!("{low}{high}{hung}"));
    assert_eq!(map.origin, [2.5, -1.5]);
    assert_eq!(picture(&map), ["...", ".#.", "..."]);
}

#[test]
fn a_turned_box_leaves_the_corners_of_its_bounds_free() {
    let turned = "0 0 0.5 0 0 0.7853981633974483";
    let map = cut(&fixed("a", turned, "<box><size>7 7 1</size></box>"));
    let picture = picture(&map);
    assert_eq!(picture.len(), 12);
    // The corner of the square points up, a row of padding above it.
    assert_eq!(picture[1], ".....##.....");
    assert_eq!(picture[5], ".##########.");
}

#[test]
fn round_shapes_are_as_wide_as_the_slab_cuts_them() {
    let fine = MapSlice {
        resolution: 0.05,
        half_thickness: 0.0,
        ..SLICE
    };
    let width = |geometry: &str, pose: &str| {
        let map = occupancy_map(&world(&fixed("a", pose, geometry)), &fine).unwrap();
        map.occupied
            .chunks(map.width)
            .map(|row| row.iter().filter(|&&cell| cell).count())
            .max()
    };
    let cylinder = "<cylinder><radius>0.5</radius><length>2</length></cylinder>";
    assert_eq!(width(cylinder, "0 0 0 0 0 0"), Some(20));
    // On its side it is as long as the cylinder.
    assert_eq!(width(cylinder, "0 0 0.5 0 1.5707963267948966 0"), Some(40));
    let sphere = "<sphere><radius>0.5</radius></sphere>";
    assert_eq!(width(sphere, "0 0 0.5 0 0 0"), Some(20));
    // 0.3 m off the middle, a circle of 0.4 m.
    assert_eq!(width(sphere, "0 0 0.8 0 0 0"), Some(16));
    let capsule = "<capsule><radius>0.5</radius><length>1</length></capsule>";
    assert_eq!(width(capsule, "0 0 0.5 0 1.5707963267948966 0"), Some(40));
}

#[test]
fn what_can_move_is_not_on_the_map() {
    let loose = "<model name='loose'><pose>9 0 0.5 0 0 0</pose><link name='l'><collision name='c'>\
                 <geometry><box><size>1 1 1</size></box></geometry></collision></link></model>";
    let still = fixed("a", "0.5 0.5 0.5 0 0 0", "<box><size>1 1 1</size></box>");
    assert_eq!(
        picture(&cut(&format!("{loose}{still}"))),
        ["...", ".#.", "..."]
    );
    let driven = loose.replace(
        "<link name='l'>",
        "<plugin name='gz::sim::systems::PrescribedMotion' \
         filename='gz-sim-prescribed-motion-system'><linear_velocity>1 0 0</linear_velocity>\
         <angular_velocity>0 0 0</angular_velocity></plugin><link name='l'>",
    );
    assert_eq!(
        picture(&cut(&format!("{driven}{still}"))),
        ["...", ".#.", "..."]
    );
}

#[test]
fn a_mesh_is_a_shell_and_a_sheet_on_a_cell_line_is_in_one_cell() {
    // One of them on each cell line.
    let (_directory, uri) = walls(&[[0, 0], [3, 0], [3, 3], [0, 3]]);
    let map = cut(&fixed("a", "0 0 0 0 0 0", &uri));
    assert_eq!(map.origin, [-1., -1.]);
    assert_eq!(picture(&map), [".###.", ".#..#", ".#..#", ".####", "....."]);
}

#[test]
fn a_ground_plane_is_free_and_one_in_the_way_is_refused() {
    let plane = "<plane><normal>0 0 1</normal><size>9 9</size></plane>";
    let block = fixed("a", "0.5 0.5 0.5 0 0 0", "<box><size>1 1 1</size></box>");
    let on = |pose: &str| format!("{block}{}", fixed("ground", pose, plane));
    assert_eq!(picture(&cut(&on("0 0 0 0 0 0"))), ["...", ".#.", "..."]);
    assert_eq!(
        refusal(&on("0 0 0.4 0 0 0"), SLICE),
        "w::ground::l::c: plane reaches the map's height"
    );
}

#[test]
fn a_map_that_cannot_be_made_is_refused() {
    let block = fixed("a", "0 0 0.5 0 0 0", BLOCK);
    let empty = "nothing that stands still reaches the map's height";
    assert_eq!(refusal("", SLICE), empty);
    assert_eq!(
        refusal(
            &block,
            MapSlice {
                height: 5.,
                ..SLICE
            }
        ),
        empty
    );
    let sim = world(&block);
    for slice in [
        MapSlice {
            height: f64::NAN,
            ..SLICE
        },
        MapSlice {
            half_thickness: -0.1,
            ..SLICE
        },
        MapSlice {
            resolution: 0.,
            ..SLICE
        },
        MapSlice {
            padding: -1.,
            ..SLICE
        },
    ] {
        assert!(matches!(
            occupancy_map(&sim, &slice),
            Err(OccupancyMapError::Slice)
        ));
    }
    let huge = MapSlice {
        padding: 1e6,
        ..SLICE
    };
    assert_eq!(refusal(&block, huge), "map would exceed 67108864 cells");
}

#[test]
fn the_files_are_what_a_map_server_reads() {
    let map = cut(&fixed(
        "a",
        "0.5 1.5 0.5 0 0 0",
        "<box><size>1 1 1</size></box>",
    ));
    let mut expected = b"P5\n3 3\n255\n".to_vec();
    expected.extend([254, 254, 254, 254, 0, 254, 254, 254, 254]);
    assert_eq!(map.pgm(), expected);
    assert_eq!(
        map.yaml("map.pgm"),
        "image: map.pgm\nresolution: 1\norigin: [-1, 0, 0]\nnegate: 0\n\
         occupied_thresh: 0.65\nfree_thresh: 0.196\n"
    );
}

#[test]
fn a_shape_without_an_outline_is_refused_by_name() {
    let directory = tempfile::tempdir().unwrap();
    let file = directory.path().join("wall.obj");
    std::fs::write(&file, "v 0 0 0\nv 1 0 0\nv 0 0 1\nf 1 2 3\n").unwrap();
    let uri = format!("<mesh><uri>file://{}</uri></mesh>", file.display());
    let mut sim = world(&fixed("a", "0 0 0 0 0 0", &uri));
    std::fs::remove_file(&file).unwrap();
    let refused = |sim: &Simulation| occupancy_map(sim, &SLICE).unwrap_err().to_string();
    let missing = format!("w::a::l::c: {}", file.display());
    assert!(refused(&sim).starts_with(&missing), "{}", refused(&sim));

    let mut shapes = sim.world_mut().query::<&mut CollisionGeometry>();
    shapes.single_mut(sim.world_mut()).unwrap().0 = Arc::new(Geometry::Empty);
    assert_eq!(
        refused(&sim),
        "w::a::l::c: collision geometry has no map outline"
    );
}

#[test]
fn a_sheet_a_hair_off_a_cell_line_stays_whole() {
    let (_directory, uri) = walls(&[[0, 0], [3, 0]]);
    let fine = MapSlice {
        resolution: 0.05,
        ..SLICE
    };
    for yaw in ["1.5707963", "1.5707963267948966", "1.5708"] {
        let map = occupancy_map(
            &world(&fixed("a", &format!("0 -1.5 0 0 0 {yaw}"), &uri)),
            &fine,
        );
        let map = map.unwrap();
        let rows = map.occupied.chunks(map.width);
        let marked = rows.filter(|row| row.contains(&true)).count();
        assert!((60..=61).contains(&marked), "yaw {yaw}: {marked} rows");
    }
}

#[test]
fn a_long_diagonal_marks_a_line_of_cells() {
    let (_directory, uri) = walls(&[[0, 0], [2000, 2000]]);
    let map = cut(&fixed("a", "0 0 0 0 0 0", &uri));
    for (y, row) in map.occupied.chunks(map.width).enumerate() {
        let marked: Vec<_> = (0..map.width).filter(|&x| row[x]).collect();
        // Its margin is one cell; where it passes a corner it may mark both.
        if (1..=2000).contains(&y) {
            assert!(marked.contains(&y), "row {y}: {marked:?}");
        }
        assert!(
            marked.iter().all(|x| x.abs_diff(y) <= 1),
            "row {y}: {marked:?}"
        );
    }
}

#[test]
fn an_engine_that_cannot_tell_what_moves_is_refused() {
    let xml = format!(
        "<sdf version='1.12'><world name='w'>{}</world></sdf>",
        fixed("a", "0 0 0.5 0 0 0", BLOCK)
    );
    let sim = load_world_with_sdf_step(&xml, "map.sdf", "w", &NoResources, PhysicsEngine::Tpe);
    let refused = occupancy_map(&sim.unwrap(), &SLICE).unwrap_err();
    assert!(matches!(refused, OccupancyMapError::Engine));
}

#[test]
fn a_clone_a_reset_takes_away_is_already_off_the_map() {
    let still = fixed("a", "0.5 0.5 0.5 0 0 0", "<box><size>1 1 1</size></box>");
    let loose = "<model name='loose'><pose>9 0 0.5 0 0 0</pose><link name='l'><inertial><mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial><collision name='c'>\
                 <geometry><box><size>1 1 1</size></box></geometry></collision><visual name='v'><geometry><sphere><radius>1</radius></sphere></geometry></visual></link></model>";
    let xml = format!("<sdf version='1.12'><world name='w'>{still}{loose}</world></sdf>");
    let mut sim = world(&format!("{still}{loose}"));
    let parsed = sdformat::load_str(&xml, "map.sdf", &NoResources).unwrap();
    let template = prepare_model_template(&sim, &parsed, &parsed.worlds[0].models[1]).unwrap();
    let pose = WorldPose {
        translation: [20., 0., 0.5],
        rotation: [0., 0., 0., 1.],
    };
    spawn_model_template(&mut sim, &template, pose).unwrap();
    let mut during = None;
    reset_loaded_world(&mut sim, |sim| {
        during = Some(occupancy_map(sim, &SLICE).unwrap())
    })
    .unwrap();
    assert_eq!(picture(&during.unwrap()), ["...", ".#.", "..."]);
}

#[test]
fn a_slab_without_thickness_cuts_walls_at_any_height() {
    let (_directory, mesh) = walls(&[[0, 0], [3, 0], [3, 3], [0, 3]]);
    let sim = world(&fixed("a", "0 0 0 0 0 0", &mesh));
    let cells = |height: f64, half_thickness: f64| {
        let slice = MapSlice {
            height,
            half_thickness,
            resolution: 0.1,
            ..SLICE
        };
        occupancy_map(&sim, &slice).unwrap().occupied
    };
    let whole = cells(0.5, 0.1);
    assert!(whole.iter().filter(|&&cell| cell).count() > 100);
    for step in 1..100 {
        let height = 0.01 * f64::from(step);
        assert_eq!(cells(height, 0.0), whole, "{height}");
    }
}
