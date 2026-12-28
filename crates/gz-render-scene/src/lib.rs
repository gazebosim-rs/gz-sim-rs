// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! On-demand bounded box snapshots and calibrated RGB/depth primitive snapshots.
//!
//! This is a derived snapshot, not an SDF material or sensor implementation.
//! Supported materials are opaque and untextured. Without lights in the world,
//! only their diffuse color shows.

use glam::{DQuat, DVec3};
use gz_render_frame::camera::{Calibration, CameraConfig};
use gz_render_frame::{WorldPose as RenderWorldPose, to_render_pose};
use gz_render_protocol::{
    Geometry, Light, LightKind, Lighting, MAX_LIGHTS, MAX_SHADOW_LIGHTS, MAX_VISUALS, Reach,
    Request, SDF_ROUGHNESS, ShapeVisual, Stamp, Surface, Visual,
};
use gz_sim_core::{EntityId, Simulation, entity_by_id};
use gz_sim_scene::{
    CameraSensor, EntityKind, VisualGeometry, VisualMaterial, VisualProperties, WorldLight,
    WorldPose, WorldScene, supports_camera_sensor, supports_camera_visibility_bits,
};

#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum SnapshotError {
    #[error("simulation is faulted")]
    Faulted,
    #[error("request ID must be nonzero and origin must be finite")]
    InvalidRequest,
    #[error("visual entity has no valid owned identity")]
    InvalidIdentity,
    #[error("visual {0} is missing required pose, geometry, properties, or material")]
    MissingVisualData(u64),
    #[error("visual {0} has unsupported geometry")]
    UnsupportedGeometry(u64),
    #[error("visual {0} has a mesh that cannot be rendered: {1}")]
    UnsupportedMesh(u64, String),
    #[error("visual {0} has unsupported material or visual properties")]
    UnsupportedMaterial(u64),
    #[error("visual {0} has an invalid or unrepresentable pose or size")]
    InvalidVisual(u64),
    #[error("the world has more than the {MAX_VISUALS} visuals that a camera can render")]
    TooManyVisuals,
    #[error("camera sensor {0} is missing or has invalid identity or pose")]
    MissingCamera(u64),
    #[error("camera sensor {0} has unsupported or invalid calibration")]
    InvalidCamera(u64),
    #[error("light {0} cannot be rendered: {1}")]
    UnsupportedLight(String, &'static str),
    #[error("the ambient light and background of the scene must be finite and not negative")]
    InvalidScene,
    #[error("a snapshot of boxes cannot show the lights of the world")]
    UnsupportedLighting,
}

/// Separately selected CameraInfo intrinsics and effective render projection.
#[derive(Debug, Clone, Copy)]
pub struct CameraCalibrations {
    pub intrinsics: Calibration,
    pub projection: Calibration,
    /// Native CameraInfo translations; they do not alter rendering.
    pub projection_offsets: [f64; 2],
}

/// Select and validate both matrices without IO or simulation mutation.
/// Explicit P replaces the render matrix while leaving K unchanged. Absent
/// fields are ignored; absent P uses the selected K with zero translation.
pub fn camera_calibrations(
    sensor: &sdformat::Sensor,
    sensor_id: u64,
) -> Result<CameraCalibrations, SnapshotError> {
    let invalid = || SnapshotError::InvalidCamera(sensor_id);
    if !supports_camera_sensor(sensor) {
        return Err(invalid());
    }
    let camera = sensor.camera().expect("supported camera metadata");
    let intrinsics = if camera.lens.has_intrinsics {
        let k = &camera.lens.intrinsics;
        Calibration::new(CameraConfig {
            width: camera.image_width,
            height: camera.image_height,
            fx: k.fx,
            fy: k.fy,
            cx: k.cx,
            cy: k.cy,
            skew: k.skew,
            tx: 0.0,
            ty: 0.0,
            near: camera.near_clip,
            far: camera.far_clip,
        })
    } else {
        Calibration::from_horizontal_fov(
            camera.image_width,
            camera.image_height,
            camera.horizontal_fov,
            camera.near_clip,
            camera.far_clip,
        )
    }
    .map_err(|_| invalid())?;
    let projection = if camera.lens.has_projection {
        let p = &camera.lens.projection;
        Calibration::new(CameraConfig {
            fx: p.fx,
            fy: p.fy,
            cx: p.cx,
            cy: p.cy,
            skew: 0.0,
            tx: 0.0,
            ty: 0.0,
            ..intrinsics.config()
        })
        .map_err(|_| invalid())?
    } else {
        intrinsics
    };
    Ok(CameraCalibrations {
        intrinsics,
        projection,
        projection_offsets: if camera.lens.has_projection {
            [camera.lens.projection.tx, camera.lens.projection.ty]
        } else {
            [0.0, 0.0]
        },
    })
}

/// Extract an explicit calibrated request from one canonical camera sensor.
/// This creates no renderer and does not schedule or publish a sensor sample.
/// The request does not apply a `<depth_camera><clip>`: `gz-camera-output` does so to the image.
pub fn extract_camera(
    sim: &Simulation,
    sensor_id: u64,
    request_id: u64,
    origin: [f64; 3],
) -> Result<Request, SnapshotError> {
    let world = sim.world();
    // Only an actual calibrated RGB/depth camera admits curved primitives.
    // Missing cameras retain visual validation's original error ordering;
    // generic extract() below remains box-only.
    let content = entity_by_id(world, sensor_id)
        .and_then(|entity| world.get::<CameraSensor>(entity))
        .map_or(Content::Boxes, |sensor| match sensor.0.effective_type() {
            Some(sdformat::SensorType::Camera | sdformat::SensorType::RgbdCamera) => Content::Color,
            Some(sdformat::SensorType::DepthCamera) => Content::Depth,
            _ => Content::Boxes,
        });
    let visibility_mask = if content != Content::Boxes {
        entity_by_id(world, sensor_id)
            .filter(|entity| world.get::<EntityKind>(*entity) == Some(&EntityKind::Sensor))
            .and_then(|entity| world.get::<CameraSensor>(entity))
            .and_then(|sensor| sensor.0.camera())
            .map(|camera| camera.visibility_mask)
    } else {
        None
    };
    let (stamp, visuals, lighting) =
        extract_visuals(sim, request_id, origin, content, visibility_mask)?;
    let entity = entity_by_id(world, sensor_id).ok_or(SnapshotError::MissingCamera(sensor_id))?;
    let entity = world.entity(entity);
    if entity.get::<EntityKind>() != Some(&EntityKind::Sensor) {
        return Err(SnapshotError::MissingCamera(sensor_id));
    }
    let sensor = entity
        .get::<CameraSensor>()
        .ok_or(SnapshotError::MissingCamera(sensor_id))?;
    if !supports_camera_sensor(&sensor.0) {
        return Err(SnapshotError::InvalidCamera(sensor_id));
    }
    let pose = entity
        .get::<WorldPose>()
        .ok_or(SnapshotError::MissingCamera(sensor_id))?;
    let invalid = || SnapshotError::InvalidCamera(sensor_id);
    let calibrations = camera_calibrations(&sensor.0, sensor_id)?;
    let config = calibrations.projection.config();
    gz_render_frame::camera::to_render_camera_pose(
        RenderWorldPose {
            translation: DVec3::from_array(pose.translation),
            rotation: DQuat::from_array(pose.rotation),
        },
        DVec3::from_array(origin),
    )
    .map_err(|_| invalid())?;
    let camera = Box::new(gz_render_protocol::Camera {
        width: config.width,
        height: config.height,
        fx: config.fx,
        fy: config.fy,
        cx: config.cx,
        cy: config.cy,
        skew: config.skew,
        tx: config.tx,
        ty: config.ty,
        near: config.near,
        far: config.far,
        translation: pose.translation,
        rotation: pose.rotation,
    });
    let curved = visuals
        .iter()
        .any(|visual| !matches!(visual.geometry, Geometry::Box { .. }));
    let request = if sensor.0.effective_type() == Some(sdformat::SensorType::RgbdCamera) {
        Request::CalibratedRgbdShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
            lighting,
        }
    } else if sensor.0.effective_type() == Some(sdformat::SensorType::DepthCamera) {
        if curved {
            Request::CalibratedDepthShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            }
        } else {
            Request::CalibratedDepthSnapshot {
                request_id,
                stamp,
                origin,
                visuals: box_visuals(visuals),
                camera,
            }
        }
    } else if curved || lighting.is_some() {
        Request::CalibratedShapeSnapshot {
            request_id,
            stamp,
            origin,
            visuals,
            camera,
            lighting,
        }
    } else {
        Request::CalibratedSnapshot {
            request_id,
            stamp,
            origin,
            visuals: box_visuals(visuals),
            camera,
        }
    };
    // The renderer has no skewed projection for color and depth at once.
    if matches!(request, Request::CalibratedRgbdShapeSnapshot { .. }) && !request.wire_valid() {
        return Err(invalid());
    }
    debug_assert!(request.wire_valid());
    Ok(request)
}

/// Build one immutable request from committed simulation state. This function
/// registers no systems and starts no renderer, worker, or background task.
pub fn extract(
    sim: &Simulation,
    request_id: u64,
    origin: [f64; 3],
) -> Result<Request, SnapshotError> {
    let (stamp, visuals, _) = extract_visuals(sim, request_id, origin, Content::Boxes, None)?;
    let request = Request::Snapshot {
        request_id,
        stamp,
        origin,
        visuals: box_visuals(visuals),
    };
    debug_assert!(request.wire_valid());
    Ok(request)
}

fn box_visuals(visuals: Vec<ShapeVisual>) -> Vec<Visual> {
    visuals
        .into_iter()
        .map(|visual| {
            let Geometry::Box { size } = visual.geometry else {
                unreachable!("box-only collector")
            };
            Visual {
                id: visual.id,
                translation: visual.translation,
                rotation: visual.rotation,
                size,
                color: visual.color,
            }
        })
        .collect()
}

type Extracted = (Stamp, Vec<ShapeVisual>, Option<Box<Lighting>>);

/// What an image shows of a scene.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Content {
    /// Boxes in their plain color.
    Boxes,
    /// Every shape, whatever its light and the way it reflects it.
    Depth,
    /// Every shape in its plain color, or lit if the world has lights.
    Color,
}

fn rgb([r, g, b, _]: [f32; 4]) -> [f32; 3] {
    [r, g, b]
}

fn valid_colors(colors: &[[f32; 3]]) -> bool {
    let mut values = colors.as_flattened().iter();
    values.all(|value| value.is_finite() && *value >= 0.0)
}

/// The lights of the world, unless it has none or `content` does not show them.
fn extract_lighting(sim: &Simulation, content: Content) -> Result<Option<Lighting>, SnapshotError> {
    let world = sim.world();
    let mut lights = Vec::new();
    for entity in world.iter_entities() {
        let kind = entity.get::<EntityKind>();
        let light = entity.get::<WorldLight>();
        if light.is_none() && kind != Some(&EntityKind::Light) {
            if kind == Some(&EntityKind::LightVisual) && content == Content::Boxes {
                return Err(SnapshotError::UnsupportedLighting);
            }
            continue;
        }
        match (content, light, entity.get::<WorldPose>()) {
            (Content::Depth, ..) => {}
            (Content::Color, Some(light), Some(pose)) => {
                lights.push((entity.get::<EntityId>(), &light.0, pose));
            }
            _ => return Err(SnapshotError::UnsupportedLighting),
        }
    }
    if lights.is_empty() {
        return Ok(None);
    }
    lights.sort_unstable_by_key(|(id, ..)| id.map(|id| id.get()));
    let mut lighting = Lighting {
        ambient: [0.0; 3],
        background: [0.0; 3],
        lights: Vec::new(),
        surfaces: Vec::new(),
    };
    if let Some(WorldScene(scene)) = world.get_resource() {
        lighting.ambient = rgb(scene.ambient);
        lighting.background = rgb(scene.background);
    }
    if !valid_colors(&[lighting.ambient, lighting.background]) {
        return Err(SnapshotError::InvalidScene);
    }
    let mut shadows = 0;
    for (_, light, pose) in lights {
        let refused = |reason| SnapshotError::UnsupportedLight(light.name.clone(), reason);
        if !light.light_on || is_dark(light) {
            continue;
        }
        if lighting.lights.len() == MAX_LIGHTS {
            return Err(refused("the world has more than 16"));
        }
        shadows += usize::from(light.cast_shadows);
        if shadows > MAX_SHADOW_LIGHTS {
            return Err(refused("more than 10 cast shadows"));
        }
        lighting
            .lights
            .push(scene_light(light, pose).map_err(refused)?);
    }
    Ok(Some(lighting))
}

/// Whether Gazebo shows nothing of a light with this range and cone. The range is
/// rendered as an `f32`.
fn is_dark(light: &sdformat::Light) -> bool {
    let (inner, outer) = (light.spot_inner_angle, light.spot_outer_angle);
    match light.light_type {
        sdformat::LightType::Directional => false,
        sdformat::LightType::Point => light.attenuation_range as f32 <= 0.0,
        sdformat::LightType::Spot => {
            light.attenuation_range as f32 <= 0.0
                || outer <= 0.0
                || inner > outer
                || outer > std::f64::consts::PI
        }
    }
}

fn scene_light(light: &sdformat::Light, pose: &WorldPose) -> Result<Light, &'static str> {
    let intensity = light.intensity as f32;
    let color = |color| rgb(color).map(|value| value * intensity);
    let direction = || {
        let direction = DVec3::from(light.direction).try_normalize()?;
        Some((DQuat::from_array(pose.rotation) * direction).to_array())
    };
    let undirected = "it has no direction";
    let position = pose.translation;
    let reach = Reach {
        range: light.attenuation_range,
        linear: light.linear_attenuation_factor,
        quadratic: light.quadratic_attenuation_factor,
    };
    let factors = [
        reach.range,
        reach.linear,
        reach.quadratic,
        light.spot_falloff,
    ];
    if !factors.iter().all(|v| (*v as f32).is_finite() && *v >= 0.0) {
        return Err("its range, attenuation or falloff is negative or too large");
    }
    let casts_shadows = light.cast_shadows;
    let kind = match light.light_type {
        sdformat::LightType::Directional => LightKind::Directional {
            direction: direction().ok_or(undirected)?,
            casts_shadows,
        },
        _ if casts_shadows => return Err("only a directional light can cast shadows"),
        sdformat::LightType::Point => LightKind::Point { position, reach },
        sdformat::LightType::Spot => LightKind::Spot {
            position,
            reach,
            direction: direction().ok_or(undirected)?,
            inner_angle: light.spot_inner_angle,
            outer_angle: light.spot_outer_angle,
            falloff: light.spot_falloff,
        },
    };
    let light = Light {
        kind,
        diffuse: color(light.diffuse),
        specular: color(light.specular),
    };
    if valid_colors(&[light.diffuse, light.specular]) {
        Ok(light)
    } else {
        Err("its color or intensity is negative or not finite")
    }
}

fn extract_visuals(
    sim: &Simulation,
    request_id: u64,
    origin: [f64; 3],
    content: Content,
    visibility_mask: Option<u32>,
) -> Result<Extracted, SnapshotError> {
    if sim.is_faulted() {
        return Err(SnapshotError::Faulted);
    }
    if request_id == 0 || !origin.iter().all(|value| value.is_finite()) {
        return Err(SnapshotError::InvalidRequest);
    }
    let world = sim.world();
    let lighting = extract_lighting(sim, content)?;
    let mut visuals = Vec::new();
    for entity in world.iter_entities() {
        if entity.get::<EntityKind>() != Some(&EntityKind::Visual) {
            continue;
        }
        let id = entity
            .get::<EntityId>()
            .filter(|id| entity_by_id(world, id.get()) == Some(entity.id()))
            .ok_or(SnapshotError::InvalidIdentity)?
            .get();
        let pose = entity
            .get::<WorldPose>()
            .ok_or(SnapshotError::MissingVisualData(id))?;
        let geometry = entity
            .get::<VisualGeometry>()
            .ok_or(SnapshotError::MissingVisualData(id))?;
        let properties = entity
            .get::<VisualProperties>()
            .ok_or(SnapshotError::MissingVisualData(id))?;
        let material = entity.get::<VisualMaterial>().map(|material| &material.0);
        let mut rotation = DQuat::from_array(pose.rotation);
        let mut own_materials = false;
        let (geometry, dimensions) = match geometry.0.as_ref() {
            sdformat::Geometry::Box { size } => (Geometry::Box { size: *size }, *size),
            sdformat::Geometry::Cylinder { radius, length } if content != Content::Boxes => {
                let diameter = 2.0 * radius;
                if [*radius, *length, diameter].iter().any(|value| {
                    !value.is_finite() || !(*value as f32).is_finite() || *value as f32 <= 0.0
                }) {
                    return Err(SnapshotError::InvalidVisual(id));
                }
                (
                    Geometry::Cylinder {
                        radius: *radius,
                        length: *length,
                    },
                    [diameter, *length, diameter],
                )
            }
            sdformat::Geometry::Sphere { radius } if content != Content::Boxes => {
                let diameter = 2.0 * radius;
                if [*radius, diameter].iter().any(|value| {
                    !value.is_finite() || !(*value as f32).is_finite() || *value as f32 <= 0.0
                }) {
                    return Err(SnapshotError::InvalidVisual(id));
                }
                (Geometry::Sphere { radius: *radius }, [diameter; 3])
            }
            sdformat::Geometry::Ellipsoid { radii } if content != Content::Boxes => {
                let dimensions = radii.map(|radius| 2.0 * radius);
                if radii.iter().chain(&dimensions).any(|value| {
                    !value.is_finite() || !(*value as f32).is_finite() || *value as f32 <= 0.0
                }) {
                    return Err(SnapshotError::InvalidVisual(id));
                }
                (Geometry::Ellipsoid { radii: *radii }, dimensions)
            }
            sdformat::Geometry::Plane { normal, size } if content != Content::Boxes => {
                rotation *= gz_assets::mesh::plane_rotation(*normal)
                    .ok_or(SnapshotError::InvalidVisual(id))?;
                (Geometry::Plane { size: *size }, [size[0], size[1], 1.0])
            }
            sdformat::Geometry::Mesh(mesh) if content != Content::Boxes => {
                let path = gz_assets::mesh::local_path(mesh)
                    .map_err(|error| {
                        SnapshotError::UnsupportedMesh(id, format!("{}: {error}", mesh.uri))
                    })?
                    .to_string_lossy()
                    .into_owned();
                let scale = mesh.scale;
                own_materials =
                    material.is_none() && gz_assets::mesh::has_own_materials(path.as_ref());
                let mesh = Geometry::Mesh {
                    path,
                    scale,
                    // A depth image shows none.
                    own_materials: own_materials && content == Content::Color,
                };
                (mesh, scale)
            }
            _ => return Err(SnapshotError::UnsupportedGeometry(id)),
        };
        if material.is_none() && !own_materials {
            return Err(SnapshotError::MissingVisualData(id));
        }
        let black = [0.0, 0.0, 0.0, 1.0];
        let unsupported_visibility = match visibility_mask {
            Some(_) => !supports_camera_visibility_bits(properties.0.visibility_flags),
            None => properties.0.visibility_flags != u32::MAX,
        };
        let unsupported_shading = |material: &sdformat::Material| {
            material.render_order != 0.0
                || !material.lighting
                || material.double_sided
                || material.shader != sdformat::ShaderType::Pixel
                || !material.normal_map.is_empty()
                || material.script.is_some()
                || material.pbr.is_some()
        };
        let unsupported_color = |material: &sdformat::Material| match content {
            Content::Depth => false,
            // As in Gazebo, the ambient color and the shininess change nothing.
            Content::Color => {
                let colors = [material.specular, material.emissive];
                unsupported_shading(material)
                    || lighting.is_none() && material.emissive != black
                    || !valid_colors(&colors.map(rgb))
            }
            Content::Boxes => {
                unsupported_shading(material)
                    || !properties.0.cast_shadows
                    || material.ambient != black
                    || material.specular != black
                    || material.emissive != black
                    || material.shininess != 0.0
            }
        };
        if properties.0.transparency != 0.0
            || unsupported_visibility
            || material.is_some_and(|material| {
                unsupported_color(material)
                    || material.diffuse[3] != 1.0
                    || material.diffuse[..3]
                        .iter()
                        .any(|value| !value.is_finite() || !(0.0..=1.0).contains(value))
            })
        {
            return Err(SnapshotError::UnsupportedMaterial(id));
        }
        if dimensions
            .iter()
            .any(|value| !value.is_finite() || !(*value as f32).is_finite() || *value as f32 <= 0.0)
            || to_render_pose(
                RenderWorldPose {
                    translation: DVec3::from_array(pose.translation),
                    rotation,
                },
                DVec3::from_array(origin),
            )
            .is_err()
        {
            return Err(SnapshotError::InvalidVisual(id));
        }
        if visuals.len() == MAX_VISUALS {
            return Err(SnapshotError::TooManyVisuals);
        }
        let color = |of: fn(&sdformat::Material) -> [f32; 4]| {
            material.map_or([0.0; 3], |material| rgb(of(material)))
        };
        visuals.push((
            ShapeVisual {
                id,
                translation: pose.translation,
                rotation: rotation.to_array(),
                geometry,
                color: color(|material| material.diffuse),
            },
            Surface {
                id,
                specular: color(|material| material.specular),
                emissive: color(|material| material.emissive),
                roughness: SDF_ROUGHNESS,
                casts_shadows: properties.0.cast_shadows,
                visible: visibility_mask
                    .is_none_or(|mask| properties.0.visibility_flags & mask != 0),
            },
        ));
    }
    // The complete world has passed validation and the global bound before
    // camera-specific selection; hidden data cannot bypass either admission.
    // As in Gazebo, what a camera does not see still casts shadows in its images.
    let shadows = lighting.as_ref().is_some_and(|lighting| {
        let casting = |light: &Light| {
            matches!(light.kind, LightKind::Directional { casts_shadows, .. } if casts_shadows)
        };
        lighting.lights.iter().any(casting)
    });
    visuals.retain(|(_, surface)| surface.visible || shadows && surface.casts_shadows);
    visuals.sort_unstable_by_key(|(visual, _)| visual.id);
    let lighting = lighting.map(|mut lighting| {
        let surfaces = visuals.iter().map(|(_, surface)| surface.clone());
        lighting.surfaces = surfaces
            .filter(|surface| {
                surface.specular != [0.0; 3]
                    || surface.emissive != [0.0; 3]
                    || !surface.casts_shadows
                    || !surface.visible
            })
            .collect();
        Box::new(lighting)
    });
    let visuals = visuals.into_iter().map(|(visual, _)| visual).collect();
    let elapsed = sim.elapsed();
    Ok((
        Stamp {
            epoch: sim.epoch(),
            seconds: elapsed.as_secs(),
            nanoseconds: elapsed.subsec_nanos(),
        },
        visuals,
        lighting,
    ))
}
