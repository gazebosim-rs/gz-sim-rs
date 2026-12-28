// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
#![cfg(feature = "gpu")]
//! Lit images against the colors of the same scene in Gazebo Harmonic with Ogre 2.
use glam::{DQuat, DVec2, DVec3};
use gz_render_frame::{WorldPose, camera::Calibration};
use gz_renderer::*;
use std::{
    collections::BTreeMap,
    time::{Duration, Instant},
};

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

fn sun(strength: f32, casts_shadows: bool) -> Light {
    Light {
        kind: LightKind::Directional {
            direction: DVec3::new(0.5, 0.1, -0.9),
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

const REACH: Reach = Reach {
    range: 20.0,
    linear: 0.1,
    quadratic: 0.02,
};

fn spot() -> LightKind {
    LightKind::Spot {
        position: DVec3::new(4.0, 0.5, 5.0),
        reach: REACH,
        direction: DVec3::NEG_Z,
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
        surfaces: BTreeMap::new(),
    }
}

fn surfaces(surface: Surface) -> BTreeMap<u64, Surface> {
    [1, 2, 3].map(|id| (id, surface)).into()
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
            ..Surface::default()
        }),
        ..lit(vec![sun(1.0, false)])
    };
    let glowing = Lighting {
        surfaces: surfaces(Surface {
            emissive: [0.1, 0.3, 0.0],
            ..Surface::default()
        }),
        ..lit(vec![sun(1.0, false)])
    };
    let position = DVec3::new(3.0, 0.5, 3.0);
    let point = LightKind::Point {
        position,
        reach: REACH,
    };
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
    ] {
        let image = image(&mut renderer, &scene(Some(lighting)));
        assert_near(name, &image, expected);
    }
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
        ..Surface::default()
    });
    let without = pixels(&image(&mut renderer, &scene(Some(without))));
    assert_eq!(without[8], fewer[8]);

    assert!(image(&mut renderer, &scene(Some(lighting))) == shaded);
    assert!(image(&mut renderer, &scene(None)) == plain);
}

#[test]
fn a_file_without_normals_is_lit_as_its_shape() {
    let mut renderer = Renderer::new().unwrap();
    let lighting = lit(vec![sun(1.0, true)]);
    let boxes = image(&mut renderer, &scene(Some(lighting.clone())));
    let corner = |index: u32| [0, 1, 2].map(|axis| (index >> axis & 1) as f64 - 0.5);
    let faces = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let vertices = [0, 1, 2, 3, 4, 5, 6, 7].map(corner);
    let triangles = faces.map(|[a, b, c, d]| [[a, b, c], [a, c, d]]);
    let mesh = renderer
        .add_mesh(&vertices, triangles.as_flattened())
        .unwrap();
    let mut scene = scene(Some(lighting));
    scene.visuals[1] = PrimitiveVisual::Mesh(MeshVisual {
        id: 2,
        pose: at(5.0, 0.0, 1.5),
        mesh,
        scale: DVec3::new(0.2, 2.0, 3.0),
        color: COLOR,
    });
    let meshes = image(&mut renderer, &scene);
    assert_near("mesh", &meshes, pixels(&boxes));
}

#[test]
fn lighting_that_cannot_be_shown_is_refused() {
    let mut renderer = Renderer::new().unwrap();
    let mut refuses = |lighting: Lighting| {
        let result = install(&mut renderer, &scene(Some(lighting)));
        assert!(matches!(result, Err(RenderError::InvalidLight)));
    };
    refuses(lit(vec![sun(1.0, false); MAX_LIGHTS + 1]));
    refuses(lit(vec![sun(-1.0, false)]));
    refuses(lit(vec![lamp(LightKind::Directional {
        direction: DVec3::ZERO,
        casts_shadows: false,
    })]));
    refuses(lit(vec![lamp(LightKind::Point {
        position: DVec3::NAN,
        reach: REACH,
    })]));
    for (range, linear) in [(0.0, 0.1), (20.0, -0.1)] {
        refuses(lit(vec![lamp(LightKind::Point {
            position: DVec3::ZERO,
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
    for (inner_angle, outer_angle) in [(0.8, 0.3), (0.3, 0.3), (0.3, 7.0)] {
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
            ..Surface::default()
        }),
        ..lit(Vec::new())
    });
}
