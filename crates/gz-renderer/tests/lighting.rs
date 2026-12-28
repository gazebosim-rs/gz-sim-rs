// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "gpu")]
//! Lit images against the colors of the same scene in Gazebo Harmonic with Ogre 2.
use glam::{DQuat, DVec2, DVec3};
use gz_render_frame::{WorldPose, camera::Calibration};
use gz_renderer::*;
use std::time::{Duration, Instant};

/// Column and row of the sky, the wall high and low, the ground near and far, the ball
/// high, at its highlight and low, and the ground in the shadow of the ball.
const PIXELS: [[usize; 2]; 9] = [
    [300, 20],
    [130, 60],
    [190, 150],
    [100, 230],
    [280, 200],
    [30, 105],
    [39, 108],
    [60, 130],
    [52, 173],
];
const WIDTH: usize = 320;
const COLOR: [f32; 3] = [0.8, 0.2, 0.4];

fn at(x: f64, y: f64, z: f64) -> WorldPose {
    WorldPose {
        translation: DVec3::new(x, y, z),
        rotation: DQuat::IDENTITY,
    }
}

/// A wall and a ball on the ground.
fn scene(lighting: Option<Lighting>) -> PrimitiveSnapshot {
    PrimitiveSnapshot {
        epoch: 1,
        time: Duration::ZERO,
        origin: DVec3::ZERO,
        visuals: vec![
            PrimitiveVisual::Plane(PlaneVisual {
                id: 1,
                pose: at(0.0, 0.0, 0.0),
                size: DVec2::splat(100.0),
                color: COLOR,
            }),
            PrimitiveVisual::Box(BoxVisual {
                id: 2,
                pose: at(5.0, 0.0, 1.5),
                size: DVec3::new(0.2, 2.0, 3.0),
                color: COLOR,
            }),
            PrimitiveVisual::Sphere(SphereVisual {
                id: 3,
                pose: at(4.0, 2.0, 1.0),
                radius: 0.6,
                color: COLOR,
            }),
        ],
        lighting,
    }
}

fn install(renderer: &mut Renderer, scene: &PrimitiveSnapshot) -> Result<(), RenderError> {
    let calibration = Calibration::from_horizontal_fov(WIDTH as u32, 240, 1.2, 0.1, 50.0).unwrap();
    let mut eye = at(0.0, 0.0, 1.5);
    eye.rotation = DQuat::from_rotation_y(0.1);
    renderer.set_calibrated_rgbd_primitive_snapshot(scene, calibration, eye)
}

fn image(renderer: &mut Renderer, scene: &PrimitiveSnapshot) -> Vec<u8> {
    install(renderer, scene).unwrap();
    read(renderer)
}

fn read(renderer: &mut Renderer) -> Vec<u8> {
    let until = Instant::now() + Duration::from_secs(60);
    loop {
        assert!(Instant::now() < until, "no image");
        match renderer.request_rgbd_readback() {
            Ok(()) | Err(RenderError::NotReady | RenderError::Busy) => {}
            Err(error) => panic!("{error}"),
        }
        renderer.update().unwrap();
        if let Some(frame) = renderer.take_rgbd_frame().unwrap() {
            return frame.rgba;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
}

fn pixels(image: &[u8]) -> [[u8; 3]; 9] {
    PIXELS.map(|[column, row]| {
        let start = 4 * (row * WIDTH + column);
        image[start..start + 3].try_into().unwrap()
    })
}

fn assert_near(name: &str, image: &[u8], expected: [[u8; 3]; 9]) {
    let actual = pixels(image);
    let near = actual
        .as_flattened()
        .iter()
        .zip(expected.as_flattened())
        .all(|(actual, expected)| actual.abs_diff(*expected) <= 1);
    assert!(near, "{name}: {actual:?} instead of {expected:?}");
}

const SUN: [f64; 3] = [0.5, 0.1, -0.9];

fn sun(strength: f32, casts_shadows: bool) -> Light {
    Light {
        kind: LightKind::Directional {
            direction: SUN,
            casts_shadows,
        },
        diffuse: [0.8 * strength; 3],
        specular: [0.2 * strength; 3],
    }
}

fn lamp(kind: LightKind) -> Light {
    Light {
        kind,
        ..sun(1.0, false)
    }
}

/// A light with a specular color of 0.2, as [`sun`].
fn directional(diffuse: f32, direction: [f64; 3], casts_shadows: bool) -> Light {
    Light {
        kind: LightKind::Directional {
            direction,
            casts_shadows,
        },
        diffuse: [diffuse; 3],
        specular: [0.2; 3],
    }
}

const REACH: Reach = Reach {
    range: 20.0,
    linear: 0.1,
    quadratic: 0.02,
};

fn spot() -> LightKind {
    LightKind::Spot {
        position: [4.0, 0.5, 5.0],
        reach: REACH,
        direction: [0.0, 0.0, -1.0],
        inner_angle: 0.3,
        outer_angle: 0.8,
        falloff: 1.0,
    }
}

/// The default scene of SDF with `lights`.
fn lit(lights: Vec<Light>) -> Lighting {
    Lighting {
        ambient: [0.4; 3],
        background: [0.7; 3],
        lights,
        surfaces: Vec::new(),
    }
}

const PLAIN: Surface = Surface {
    id: 0,
    specular: [0.0; 3],
    emissive: [0.0; 3],
    roughness: SDF_ROUGHNESS,
    casts_shadows: true,
    visible: true,
};

/// The same for every visual.
fn surfaces(surface: Surface) -> Vec<Surface> {
    let with = |id| Surface {
        id,
        ..surface.clone()
    };
    [1, 2, 3].map(with).into()
}

#[test]
fn lit_images_have_the_colors_of_gazebo() {
    let mut renderer = Renderer::new().unwrap();
    let dim = Lighting {
        ambient: [0.0; 3],
        background: [0.1, 0.2, 0.3],
        ..lit(vec![sun(1.0, false)])
    };
    let shiny = Lighting {
        surfaces: surfaces(Surface {
            specular: [0.8; 3],
            ..PLAIN
        }),
        ..lit(vec![sun(1.0, false)])
    };
    let glowing = Lighting {
        surfaces: surfaces(Surface {
            emissive: [0.1, 0.3, 0.0],
            ..PLAIN
        }),
        ..lit(vec![sun(1.0, false)])
    };
    let position = [3.0, 0.5, 3.0];
    let point = LightKind::Point {
        position,
        reach: REACH,
    };
    let mut narrow = spot();
    if let LightKind::Spot { reach, falloff, .. } = &mut narrow {
        reach.range = 5.2;
        *falloff = 3.0;
    }
    for (name, lighting, expected) in [
        (
            "no light",
            lit(Vec::new()),
            [
                [218, 218, 218],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
            ],
        ),
        (
            "a lamp out of reach",
            lit(vec![lamp(LightKind::Point {
                position,
                reach: Reach {
                    range: 1.0,
                    ..REACH
                },
            })]),
            [
                [218, 218, 218],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
            ],
        ),
        (
            "sun",
            lit(vec![sun(1.0, false)]),
            [
                [218, 218, 218],
                [160, 84, 116],
                [160, 84, 116],
                [196, 104, 143],
                [196, 104, 144],
                [200, 106, 146],
                [196, 104, 143],
                [145, 76, 105],
                [197, 105, 144],
            ],
        ),
        (
            "no ambient light",
            dim,
            [
                [89, 124, 149],
                [137, 71, 99],
                [137, 71, 99],
                [179, 94, 131],
                [179, 95, 131],
                [183, 97, 134],
                [179, 94, 131],
                [118, 60, 85],
                [180, 95, 131],
            ],
        ),
        (
            "shiny",
            shiny,
            [
                [218, 218, 218],
                [160, 84, 117],
                [160, 84, 117],
                [196, 104, 144],
                [196, 104, 144],
                [201, 108, 148],
                [200, 111, 149],
                [145, 76, 105],
                [197, 105, 144],
            ],
        ),
        (
            "half the sun",
            lit(vec![sun(0.5, false)]),
            [
                [218, 218, 218],
                [131, 67, 95],
                [131, 67, 95],
                [155, 81, 113],
                [155, 81, 113],
                [157, 82, 114],
                [155, 81, 113],
                [122, 62, 88],
                [155, 81, 113],
            ],
        ),
        (
            "shadow",
            lit(vec![sun(1.0, true)]),
            [
                [218, 218, 218],
                [160, 84, 116],
                [160, 84, 116],
                [196, 104, 143],
                [196, 104, 144],
                [200, 106, 146],
                [196, 104, 143],
                [145, 76, 105],
                [90, 44, 64],
            ],
        ),
        (
            "glowing",
            glowing,
            [
                [218, 218, 218],
                [179, 167, 116],
                [179, 167, 116],
                [211, 177, 143],
                [211, 177, 144],
                [215, 178, 146],
                [211, 177, 143],
                [167, 164, 105],
                [212, 177, 144],
            ],
        ),
        (
            "point",
            lit(vec![lamp(point)]),
            [
                [218, 218, 218],
                [210, 112, 154],
                [153, 80, 111],
                [193, 102, 141],
                [168, 88, 122],
                [184, 97, 134],
                [194, 103, 142],
                [160, 84, 116],
                [171, 90, 125],
            ],
        ),
        (
            "spot",
            lit(vec![lamp(spot())]),
            [
                [218, 218, 218],
                [112, 57, 80],
                [99, 50, 71],
                [130, 67, 94],
                [90, 44, 64],
                [91, 45, 65],
                [103, 52, 74],
                [96, 48, 69],
                [122, 62, 88],
            ],
        ),
        (
            "two suns with shadows and one without",
            lit(vec![
                directional(0.5, SUN, true),
                directional(0.3, [-0.3, -0.6, -0.8], true),
                directional(0.2, [0.6, -0.3, -1.0], false),
            ]),
            [
                [218, 218, 218],
                [154, 80, 112],
                [154, 80, 112],
                [209, 111, 153],
                [209, 111, 153],
                [194, 103, 142],
                [185, 98, 135],
                [132, 68, 95],
                [159, 83, 116],
            ],
        ),
        (
            "the sun below the ground",
            lit(vec![directional(0.8, [0.5, 0.1, 0.9], true)]),
            [
                [218, 218, 218],
                [160, 84, 116],
                [160, 84, 116],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [154, 80, 112],
                [90, 44, 64],
            ],
        ),
        (
            "narrow",
            lit(vec![lamp(narrow)]),
            [
                [218, 218, 218],
                [92, 46, 66],
                [90, 45, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [90, 44, 64],
                [91, 45, 64],
                [90, 44, 64],
            ],
        ),
    ] {
        let image = image(&mut renderer, &scene(Some(lighting)));
        assert_near(name, &image, expected);
        assert!(image.iter().skip(3).step_by(4).all(|alpha| *alpha == 255));
    }
}

#[test]
fn shadows_fall_as_in_gazebo() {
    let mut renderer = Renderer::new().unwrap();
    let lighting = lit(vec![sun(1.0, true)]);
    let extra = |x, y, z, size| {
        PrimitiveVisual::Box(BoxVisual {
            id: 4,
            pose: at(x, y, z),
            size: DVec3::from_array(size),
            color: COLOR,
        })
    };

    // A roof over all of the scene.
    let mut roof = scene(Some(lighting.clone()));
    roof.visuals.push(extra(0.0, 0.0, 8.0, [200.0, 200.0, 0.2]));
    let roof = image(&mut renderer, &roof);
    assert_near(
        "roof",
        &roof,
        [
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
            [90, 44, 64],
        ],
    );

    // A box that the camera does not see.
    let mut hidden = scene(Some(lighting));
    hidden.visuals.push(extra(2.0, -1.0, 3.0, [1.0; 3]));
    hidden.lighting.as_mut().unwrap().surfaces = vec![Surface {
        id: 4,
        visible: false,
        ..PLAIN
    }];
    let hidden = image(&mut renderer, &hidden);
    assert_near(
        "hidden",
        &hidden,
        [
            [218, 218, 218],
            [160, 84, 116],
            [160, 84, 116],
            [196, 104, 143],
            [196, 104, 144],
            [200, 106, 146],
            [196, 104, 143],
            [145, 76, 105],
            [90, 44, 64],
        ],
    );
    let start = 4 * (190 * WIDTH + 200);
    assert_eq!(
        hidden[start..start + 3],
        [90, 44, 64],
        "no shadow of the box"
    );

    // One in its view, which it then sees.
    let mut between = scene(Some(lit(vec![sun(1.0, true)])));
    between.visuals.push(PrimitiveVisual::Box(BoxVisual {
        id: 4,
        pose: at(2.0, 0.0, 1.5),
        size: DVec3::splat(0.5),
        color: [0.0, 0.0, 1.0],
    }));
    let blue = |image: &[u8]| image.chunks(4).filter(|p| p[2] > p[0].max(p[1])).count();
    for (visible, seen) in [(false, false), (true, true), (false, false)] {
        between.lighting.as_mut().unwrap().surfaces = vec![Surface {
            id: 4,
            visible,
            ..PLAIN
        }];
        assert_eq!(blue(&image(&mut renderer, &between)) > 1000, seen);
        if !seen {
            assert_eq!(blue(&image(&mut renderer, &between)), 0);
        }
    }

    // Ten suns in one place are one that is ten times as bright.
    let tenth = directional(0.08, SUN, true);
    let one = Light {
        specular: [0.0; 3],
        ..directional(0.8, SUN, true)
    };
    let ten = vec![
        Light {
            specular: [0.0; 3],
            ..tenth
        };
        10
    ];
    let one = image(&mut renderer, &scene(Some(lit(vec![one]))));
    let ten = image(&mut renderer, &scene(Some(lit(ten))));
    let far_off = one.iter().zip(&ten).filter(|(a, b)| a.abs_diff(**b) > 1);
    assert_eq!(far_off.count(), 0);

    // Behind the ball far away: 200 m is in the last part of the shadow map.
    let mut far = scene(Some(lit(vec![directional(0.8, [0.0, 1.0, -1.0], true)])));
    far.visuals = vec![
        PrimitiveVisual::Plane(PlaneVisual {
            id: 1,
            pose: at(0.0, 0.0, 0.0),
            size: DVec2::splat(1000.0),
            color: COLOR,
        }),
        extra(200.0, 0.0, 20.0, [20.0; 3]),
    ];
    let calibration = Calibration::from_horizontal_fov(WIDTH as u32, 240, 1.2, 0.1, 500.0).unwrap();
    let mut above = at(200.0, 20.0, 200.0);
    above.rotation = DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2);
    renderer
        .set_calibrated_rgbd_primitive_snapshot(&far, calibration, above)
        .unwrap();
    let far = read(&mut renderer);
    let start = 4 * (120 * WIDTH + 160);
    assert_eq!(far[start..start + 3], [90, 44, 64], "no shadow 200 m away");
}

#[test]
fn a_scene_changes_between_lit_and_plain() {
    let mut renderer = Renderer::new().unwrap();
    let plain = image(&mut renderer, &scene(None));
    let lighting = lit(vec![sun(1.0, true)]);
    let shaded = image(&mut renderer, &scene(Some(lighting.clone())));
    assert_ne!(pixels(&shaded), pixels(&plain));

    // Without the ball, the ground where its shadow was is as lit as the rest.
    let mut fewer = scene(Some(lighting.clone()));
    fewer.visuals.pop();
    let fewer = pixels(&image(&mut renderer, &fewer));
    assert!(fewer[8][0] > pixels(&shaded)[8][0] + 50, "{fewer:?}");
    // The same if it is there and casts none.
    let mut without = lighting.clone();
    without.surfaces = surfaces(Surface {
        casts_shadows: false,
        ..PLAIN
    });
    let without = pixels(&image(&mut renderer, &scene(Some(without))));
    assert_eq!(without[8], fewer[8]);

    // The sun moves, and one ID is another shape.
    let mut moved = scene(Some(lit(vec![directional(0.8, [-0.5, 0.4, -0.9], true)])));
    if let PrimitiveVisual::Sphere(sphere) = moved.visuals.pop().unwrap() {
        moved.visuals.push(PrimitiveVisual::Box(BoxVisual {
            id: sphere.id,
            pose: sphere.pose,
            size: DVec3::ONE,
            color: COLOR,
        }));
    }
    let fresh = image(&mut Renderer::new().unwrap(), &moved);
    assert!(image(&mut renderer, &moved) == fresh);

    assert!(image(&mut renderer, &scene(Some(lighting))) == shaded);
    assert!(image(&mut renderer, &scene(None)) == plain);
}

#[test]
fn a_lit_scene_looks_the_same_far_from_the_world_origin() {
    let mut renderer = Renderer::new().unwrap();
    let lights = vec![sun(0.5, true), lamp(spot())];
    let near = image(&mut renderer, &scene(Some(lit(lights))));
    let offset = DVec3::new(1e6, -2e6, 0.0);
    let mut away = scene(None);
    away.origin = offset;
    for visual in &mut away.visuals {
        let pose = match visual {
            PrimitiveVisual::Plane(plane) => &mut plane.pose,
            PrimitiveVisual::Box(shape) => &mut shape.pose,
            PrimitiveVisual::Sphere(sphere) => &mut sphere.pose,
            _ => unreachable!(),
        };
        pose.translation += offset;
    }
    let mut torch = spot();
    if let LightKind::Spot { position, .. } = &mut torch {
        *position = (DVec3::from(*position) + offset).to_array();
    }
    away.lighting = Some(lit(vec![sun(0.5, true), lamp(torch)]));
    let calibration = Calibration::from_horizontal_fov(WIDTH as u32, 240, 1.2, 0.1, 50.0).unwrap();
    let eye = WorldPose {
        translation: offset + DVec3::new(0.0, 0.0, 1.5),
        rotation: DQuat::from_rotation_y(0.1),
    };
    renderer
        .set_calibrated_rgbd_primitive_snapshot(&away, calibration, eye)
        .unwrap();
    assert!(read(&mut renderer) == near);
}

/// The corners and triangles of a box of 1 m.
fn cube() -> ([[f64; 3]; 8], [[u32; 3]; 12]) {
    let corner = |index: u32| [0, 1, 2].map(|axis| (index >> axis & 1) as f64 - 0.5);
    let faces = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let triangles = std::array::from_fn(|index| {
        let [a, b, c, d] = faces[index / 2];
        [[a, b, c], [a, c, d]][index % 2]
    });
    ([0, 1, 2, 3, 4, 5, 6, 7].map(corner), triangles)
}

/// The scene with a mesh as its wall.
fn mesh_scene(mesh: MeshId, color: [f32; 3], lighting: Option<Lighting>) -> PrimitiveSnapshot {
    let mut scene = scene(lighting);
    scene.visuals[1] = PrimitiveVisual::Mesh(MeshVisual {
        id: 2,
        pose: at(5.0, 0.0, 1.5),
        mesh,
        scale: DVec3::new(0.2, 2.0, 3.0),
        color,
    });
    scene
}

#[test]
fn a_file_without_normals_is_lit_as_its_shape() {
    let mut renderer = Renderer::new().unwrap();
    let lighting = lit(vec![sun(1.0, true)]);
    let boxes = image(&mut renderer, &scene(Some(lighting.clone())));
    let (vertices, triangles) = cube();
    let mesh = renderer.add_mesh(&vertices, &triangles).unwrap();
    let meshes = image(&mut renderer, &mesh_scene(mesh, COLOR, Some(lighting)));
    assert_near("mesh", &meshes, pixels(&boxes));
}

#[test]
fn a_texture_is_lit_as_its_color() {
    let mut renderer = Renderer::new().unwrap();
    let (vertices, triangles) = cube();
    let plain = renderer.add_mesh(&vertices, &triangles).unwrap();
    // The place is in the left half of the image, which repeats.
    let mut textured = |[r, g, b]: [u8; 3]| {
        let image = renderer
            .add_image([2, 1], vec![r, g, b, 255, 9, 9, 9, 255])
            .unwrap();
        let texture = Texture {
            image,
            coordinates: &[[1.25, -0.5]; 8],
        };
        let mesh = renderer.add_textured_mesh(&vertices, &triangles, Some(texture));
        (mesh.unwrap(), [r, g, b])
    };
    let painted = [textured([188, 99, 255]), textured([40, 220, 130])];
    let light = |color: f32| ((color + 0.055) / 1.055).powf(2.4);
    let srgb = |light: f32| 1.055 * light.powf(1.0 / 2.4) - 0.055;
    for (name, lighting) in [
        ("ambient", Some(lit(vec![]))),
        ("sun", Some(lit(vec![sun(1.0, true)]))),
        ("spot", Some(lit(vec![lamp(spot())]))),
        ("unlit", None),
    ] {
        // One after the other, on the same visual.
        for (mesh, texture) in painted {
            let color = std::array::from_fn(|i| {
                let texture = light(f32::from(texture[i]) / 255.0);
                match lighting {
                    Some(_) => COLOR[i] * texture,
                    None => srgb(light(COLOR[i]) * texture),
                }
            });
            let expected = image(&mut renderer, &mesh_scene(plain, color, lighting.clone()));
            let actual = image(&mut renderer, &mesh_scene(mesh, COLOR, lighting.clone()));
            assert_near(name, &actual, pixels(&expected));
        }
    }
}

#[test]
fn lighting_that_cannot_be_shown_is_refused() {
    let mut renderer = Renderer::new().unwrap();
    let mut refuses = |lighting: Lighting| {
        let result = install(&mut renderer, &scene(Some(lighting)));
        assert!(matches!(result, Err(RenderError::InvalidLight)));
    };
    refuses(lit(vec![sun(1.0, false); MAX_LIGHTS + 1]));
    refuses(lit(vec![sun(1.0, true); 11]));
    refuses(lit(vec![sun(-1.0, false)]));
    refuses(lit(vec![lamp(LightKind::Directional {
        direction: [0.0; 3],
        casts_shadows: false,
    })]));
    refuses(lit(vec![lamp(LightKind::Point {
        position: [f64::NAN; 3],
        reach: REACH,
    })]));
    for (range, linear) in [(0.0, 0.1), (20.0, -0.1)] {
        refuses(lit(vec![lamp(LightKind::Point {
            position: [0.0; 3],
            reach: Reach {
                range,
                linear,
                ..REACH
            },
        })]));
    }
    let LightKind::Spot {
        position,
        reach,
        direction,
        falloff,
        ..
    } = spot()
    else {
        unreachable!()
    };
    for (inner_angle, outer_angle) in [(0.8, 0.3), (-0.1, 0.3), (0.3, 3.2)] {
        refuses(lit(vec![lamp(LightKind::Spot {
            position,
            reach,
            direction,
            inner_angle,
            outer_angle,
            falloff,
        })]));
    }
    refuses(Lighting {
        ambient: [f32::NAN; 3],
        ..lit(Vec::new())
    });
    refuses(Lighting {
        surfaces: surfaces(Surface {
            emissive: [-0.1; 3],
            ..PLAIN
        }),
        ..lit(Vec::new())
    });
}

#[test]
fn a_surface_without_roughness_has_the_colors_of_gazebo() {
    let mut renderer = Renderer::new().unwrap();
    // Gazebo shows the material of an OBJ file so. None of these pixels is in the highlight.
    for (roughness, high, low) in [
        (0.0, [207, 151, 182], [207, 151, 182]),
        (0.5, [194, 142, 170], [193, 142, 170]),
    ] {
        let mut scene = scene(Some(Lighting {
            surfaces: vec![Surface {
                id: 2,
                specular: [0.5; 3],
                roughness,
                ..PLAIN
            }],
            ..lit(vec![directional(0.8, [0.9, 0.3, -0.5], false)])
        }));
        let PrimitiveVisual::Box(wall) = &mut scene.visuals[1] else {
            panic!("the wall")
        };
        wall.color = [0.8, 0.4, 0.6];
        let expected = [
            [218, 218, 218],
            high,
            low,
            [159, 83, 116],
            [159, 83, 116],
            [204, 108, 149],
            [206, 109, 151],
            [185, 98, 135],
            [161, 84, 117],
        ];
        assert_near("rough", &image(&mut renderer, &scene), expected);
    }
    // On a sphere the highlight is a few pixels, far brighter than the rest.
    let mut round = scene(Some(Lighting {
        surfaces: vec![Surface {
            id: 9,
            specular: [1.0; 3],
            roughness: 0.0,
            ..PLAIN
        }],
        background: [0.0; 3],
        ..lit(vec![Light {
            specular: [1.0; 3],
            ..sun(1.0, false)
        }])
    }));
    round.visuals = vec![PrimitiveVisual::Sphere(SphereVisual {
        id: 9,
        pose: at(2.0, 0.0, 0.5),
        radius: 0.5,
        color: [0.3, 0.1, 0.1],
    })];
    let sphere = image(&mut renderer, &round);
    let bright = sphere.chunks(4).filter(|p| p[1] > 140).count();
    assert!((1..20).contains(&bright), "{bright}");
    for roughness in [-0.1, 1.1, f32::NAN] {
        let mut scene = scene(Some(lit(Vec::new())));
        scene.lighting.as_mut().unwrap().surfaces = surfaces(Surface { roughness, ..PLAIN });
        let refused = install(&mut renderer, &scene);
        assert!(matches!(refused, Err(RenderError::InvalidLight)));
    }
}
