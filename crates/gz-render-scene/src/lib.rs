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
    Geometry, Light, LightKind, Lighting, MAX_LIGHTS, MAX_VISUALS, Reach, Request, ShapeVisual,
    Stamp, Surface, Visual,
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
    #[error(
        "the renderer does not support the lights of the world: it shows up to 16, and shadows of directional ones only"
    )]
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
                lights.push((entity.get::<EntityId>(), light, pose))
            }
            _ => return Err(SnapshotError::UnsupportedLighting),
        }
    }
    if lights.is_empty() {
        return Ok(None);
    }
    lights.sort_unstable_by_key(|(id, ..)| id.map(|id| id.get()));
    let lights = lights
        .into_iter()
        .filter(|(_, light, _)| light.0.light_on)
        .map(|(_, light, pose)| {
            scene_light(&light.0, pose).ok_or(SnapshotError::UnsupportedLighting)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let scene = world.get_resource::<WorldScene>();
    let scene = scene.map(|scene| scene.0.clone()).unwrap_or_default();
    let lighting = Lighting {
        ambient: rgb(scene.ambient),
        background: rgb(scene.background),
        lights,
        surfaces: Vec::new(),
    };
    if lighting.lights.len() > MAX_LIGHTS || !valid_colors(&[lighting.ambient, lighting.background])
    {
        return Err(SnapshotError::UnsupportedLighting);
    }
    Ok(Some(lighting))
}

fn scene_light(light: &sdformat::Light, pose: &WorldPose) -> Option<Light> {
    let intensity = light.intensity as f32;
    let color = |color| rgb(color).map(|value| value * intensity);
    let direction = || {
        let direction = DVec3::from(light.direction).try_normalize()?;
        Some((DQuat::from_array(pose.rotation) * direction).to_array())
    };
    let position = pose.translation;
    let reach = Reach {
        range: light.attenuation_range,
        linear: light.linear_attenuation_factor,
        quadratic: light.quadratic_attenuation_factor,
    };
    let casts_shadows = light.cast_shadows;
    let kind = match light.light_type {
        sdformat::LightType::Directional => LightKind::Directional {
            direction: direction()?,
            casts_shadows,
        },
        _ if casts_shadows => return None,
        sdformat::LightType::Point => LightKind::Point { position, reach },
        sdformat::LightType::Spot => LightKind::Spot {
            position,
            reach,
            direction: direction()?,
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
    valid_colors(&[light.diffuse, light.specular]).then_some(light)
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
        let material = entity
            .get::<VisualMaterial>()
            .ok_or(SnapshotError::MissingVisualData(id))?;
        let mut rotation = DQuat::from_array(pose.rotation);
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
                (Geometry::Mesh { path, scale }, scale)
            }
            _ => return Err(SnapshotError::UnsupportedGeometry(id)),
        };
        let material = &material.0;
        let black = [0.0, 0.0, 0.0, 1.0];
        let unsupported_visibility = match visibility_mask {
            Some(_) => !supports_camera_visibility_bits(properties.0.visibility_flags),
            None => properties.0.visibility_flags != u32::MAX,
        };
        let unsupported_shading = material.render_order != 0.0
            || !material.lighting
            || material.double_sided
            || material.shader != sdformat::ShaderType::Pixel
            || !material.normal_map.is_empty()
            || material.script.is_some()
            || material.pbr.is_some();
        let unsupported_color = match content {
            Content::Depth => false,
            // As in Gazebo, the ambient color and the shininess change nothing.
            Content::Color => {
                let colors = [material.specular, material.emissive];
                unsupported_shading
                    || lighting.is_none() && material.emissive != black
                    || !valid_colors(&colors.map(rgb))
            }
            Content::Boxes => {
                unsupported_shading
                    || !properties.0.cast_shadows
                    || material.ambient != black
                    || material.specular != black
                    || material.emissive != black
                    || material.shininess != 0.0
            }
        };
        if properties.0.transparency != 0.0
            || unsupported_visibility
            || unsupported_color
            || material.diffuse[3] != 1.0
            || material.diffuse[..3]
                .iter()
                .any(|value| !value.is_finite() || !(0.0..=1.0).contains(value))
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
        visuals.push((
            ShapeVisual {
                id,
                translation: pose.translation,
                rotation: rotation.to_array(),
                geometry,
                color: rgb(material.diffuse),
            },
            properties.0.visibility_flags,
            Surface {
                id,
                specular: rgb(material.specular),
                emissive: rgb(material.emissive),
                casts_shadows: properties.0.cast_shadows,
            },
        ));
    }
    // The complete world has passed validation and the global bound before
    // camera-specific selection; hidden data cannot bypass either admission.
    visuals.retain(|(_, flags, _)| visibility_mask.is_none_or(|mask| *flags & mask != 0));
    visuals.sort_unstable_by_key(|(visual, ..)| visual.id);
    let lighting = lighting.map(|mut lighting| {
        let surfaces = visuals.iter().map(|(.., surface)| surface.clone());
        lighting.surfaces = surfaces
            .filter(|surface| {
                surface.specular != [0.0; 3]
                    || surface.emissive != [0.0; 3]
                    || !surface.casts_shadows
            })
            .collect();
        Box::new(lighting)
    });
    let visuals = visuals.into_iter().map(|(visual, ..)| visual).collect();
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
