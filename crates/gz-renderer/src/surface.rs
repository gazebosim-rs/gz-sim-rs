// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Scenes with lights, which look as Gazebo's Ogre 2 engine shows them.
use super::*;
use bevy::{
    asset::UntypedAssetId,
    light::{CascadeShadowConfigBuilder, NotShadowCaster},
    pbr::{Material, MaterialPlugin},
    reflect::TypePath,
    render::render_resource::{AsBindGroup, ShaderType},
    shader::ShaderRef,
};
use std::f64::consts::TAU;

/// The most lights in a scene.
pub const MAX_LIGHTS: usize = 16;

/// The lights of a scene and what its visuals do with them. Colors are linear.
#[derive(Debug, Clone, Default)]
pub struct Lighting {
    pub ambient: [f32; 3],
    pub background: [f32; 3],
    /// Up to [`MAX_LIGHTS`].
    pub lights: Vec<Light>,
    /// By the ID of a visual. A visual that is missing has the default surface.
    pub surfaces: BTreeMap<u64, Surface>,
}

/// What a surface has besides its diffuse color.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Surface {
    pub specular: [f32; 3],
    pub emissive: [f32; 3],
    pub casts_shadows: bool,
}

impl Default for Surface {
    fn default() -> Self {
        Self {
            specular: [0.0; 3],
            emissive: [0.0; 3],
            casts_shadows: true,
        }
    }
}

/// A light in Gazebo world axes. Colors include its intensity.
#[derive(Debug, Clone, PartialEq)]
pub struct Light {
    pub kind: LightKind,
    pub diffuse: [f32; 3],
    pub specular: [f32; 3],
}

#[derive(Debug, Clone, PartialEq)]
pub enum LightKind {
    Directional {
        direction: DVec3,
        casts_shadows: bool,
    },
    Point {
        position: DVec3,
        reach: Reach,
    },
    Spot {
        position: DVec3,
        reach: Reach,
        direction: DVec3,
        /// Radians from side to side, of the full light and of all light.
        inner_angle: f64,
        outer_angle: f64,
        falloff: f64,
    },
}

/// How light fades with distance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reach {
    pub range: f64,
    pub linear: f64,
    pub quadratic: f64,
}

#[derive(ShaderType, Debug, Clone, Copy, Default, PartialEq)]
struct GpuLight {
    position: Vec3,
    range: f32,
    direction: Vec3,
    has_position: u32,
    diffuse: Vec3,
    linear: f32,
    specular: Vec3,
    quadratic: f32,
    cos_outer: f32,
    cone_scale: f32,
    falloff: f32,
    casts_shadows: u32,
}

#[derive(ShaderType, Debug, Clone, Copy, PartialEq)]
struct GpuSurface {
    diffuse: Vec3,
    light_count: u32,
    specular: Vec3,
    glow: Vec3,
    lights: [GpuLight; MAX_LIGHTS],
}

#[derive(Asset, AsBindGroup, TypePath, Debug, Clone)]
pub(super) struct SurfaceMaterial {
    #[uniform(0)]
    surface: GpuSurface,
}

const SHADER: &str = "embedded://gz_renderer/surface.wesl";

impl Material for SurfaceMaterial {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }
}

pub(super) fn add_plugin(app: &mut App) {
    bevy::asset::embedded_asset!(app, "surface.wesl");
    app.add_plugins(MaterialPlugin::<SurfaceMaterial>::default());
}

/// The lights of `lighting` around `origin`, checked.
pub(super) struct Prepared {
    count: u32,
    lights: [GpuLight; MAX_LIGHTS],
}

pub(super) fn prepare(lighting: &Lighting, origin: DVec3) -> Result<Prepared, RenderError> {
    let color = |color: &[f32; 3]| color.iter().all(|c| c.is_finite() && *c >= 0.0);
    let surfaces = lighting.surfaces.values();
    if lighting.lights.len() > MAX_LIGHTS
        || ![lighting.ambient, lighting.background].iter().all(color)
        || !surfaces
            .flat_map(|s| [s.specular, s.emissive])
            .all(|c| color(&c))
    {
        return Err(RenderError::InvalidLight);
    }
    let mut lights = [GpuLight::default(); MAX_LIGHTS];
    for (to, light) in lights.iter_mut().zip(&lighting.lights) {
        *to = gpu_light(light, origin).ok_or(RenderError::InvalidLight)?;
        let finite = [to.position, to.direction, to.diffuse, to.specular]
            .iter()
            .all(|v| v.is_finite());
        let factors = [to.range, to.linear, to.quadratic, to.cone_scale, to.falloff];
        if !finite || !color(&light.diffuse) || !color(&light.specular) {
            return Err(RenderError::InvalidLight);
        }
        if !factors.iter().all(|v| v.is_finite() && *v >= 0.0) {
            return Err(RenderError::InvalidLight);
        }
    }
    Ok(Prepared {
        count: lighting.lights.len() as u32,
        lights,
    })
}

fn gpu_light(light: &Light, origin: DVec3) -> Option<GpuLight> {
    let place = |position, origin| {
        let pose = WorldPose {
            translation: position,
            rotation: glam::DQuat::IDENTITY,
        };
        Some(to_render_pose(pose, origin).ok()?.translation)
    };
    let along = |direction: DVec3| place(direction.try_normalize()?, DVec3::ZERO);
    let common = GpuLight {
        diffuse: light.diffuse.into(),
        specular: light.specular.into(),
        // Lower than any cosine.
        cos_outer: -2.0,
        cone_scale: 1.0,
        ..default()
    };
    let at = |position, reach: &Reach| {
        if reach.range as f32 <= 0.0 {
            return None;
        }
        Some(GpuLight {
            position: place(position, origin)?,
            has_position: 1,
            range: reach.range as f32,
            linear: reach.linear as f32,
            quadratic: reach.quadratic as f32,
            ..common
        })
    };
    match &light.kind {
        LightKind::Directional {
            direction,
            casts_shadows,
        } => Some(GpuLight {
            direction: along(*direction)?,
            casts_shadows: u32::from(*casts_shadows),
            ..common
        }),
        LightKind::Point { position, reach } => at(*position, reach),
        LightKind::Spot {
            position,
            reach,
            direction,
            inner_angle,
            outer_angle,
            falloff,
        } => {
            if !(0.0 <= *inner_angle && inner_angle < outer_angle && *outer_angle <= TAU) {
                return None;
            }
            let [inner, outer] = [inner_angle, outer_angle].map(|angle| (angle / 2.0).cos());
            Some(GpuLight {
                direction: along(*direction)?,
                cos_outer: outer as f32,
                cone_scale: (1.0 / (inner - outer)) as f32,
                falloff: *falloff as f32,
                ..at(*position, reach)?
            })
        }
    }
}

struct LitVisual {
    entity: Entity,
    material: Handle<SurfaceMaterial>,
    mesh: Handle<Mesh>,
}

/// The entities of a scene with lights.
#[derive(Default)]
pub(super) struct LitScene {
    visuals: BTreeMap<u64, LitVisual>,
    /// Bevy's lights only make the shadow maps.
    shadows: Vec<Entity>,
    casting: Vec<Vec3>,
}

pub(super) struct Shape {
    pub id: u64,
    pub color: [f32; 3],
    pub mesh: Handle<Mesh>,
    pub transform: Transform,
}

impl LitScene {
    pub(super) fn show(
        &mut self,
        world: &mut World,
        lighting: &Lighting,
        prepared: Prepared,
        shapes: Vec<Shape>,
    ) {
        let [r, g, b] = lighting.background;
        world.insert_resource(ClearColor(Color::linear_rgb(r, g, b)));
        self.show_shadows(world, &prepared);
        let mut old = std::mem::take(&mut self.visuals);
        for shape in shapes {
            let extra = lighting
                .surfaces
                .get(&shape.id)
                .copied()
                .unwrap_or_default();
            let diffuse = Vec3::from(shape.color);
            let surface = GpuSurface {
                diffuse,
                light_count: prepared.count,
                specular: extra.specular.into(),
                glow: diffuse * Vec3::from(lighting.ambient) / std::f32::consts::PI
                    + Vec3::from(extra.emissive),
                lights: prepared.lights,
            };
            let mut materials = world.resource_mut::<Assets<SurfaceMaterial>>();
            let visual = match old.remove(&shape.id) {
                Some(mut visual) => {
                    let same = materials
                        .get(&visual.material)
                        .is_some_and(|material| material.surface == surface);
                    if !same && let Some(mut material) = materials.get_mut(&visual.material) {
                        material.surface = surface;
                    }
                    if visual.mesh != shape.mesh {
                        world
                            .entity_mut(visual.entity)
                            .insert(Mesh3d(shape.mesh.clone()));
                        visual.mesh = shape.mesh;
                    }
                    visual
                }
                None => {
                    let material = materials.add(SurfaceMaterial { surface });
                    let entity = world
                        .spawn((Mesh3d(shape.mesh.clone()), MeshMaterial3d(material.clone())))
                        .id();
                    LitVisual {
                        entity,
                        material,
                        mesh: shape.mesh,
                    }
                }
            };
            let mut entity = world.entity_mut(visual.entity);
            entity.insert(shape.transform);
            if extra.casts_shadows {
                entity.remove::<NotShadowCaster>();
            } else {
                entity.insert(NotShadowCaster);
            }
            self.visuals.insert(shape.id, visual);
        }
        for visual in old.into_values() {
            visual.remove(world);
        }
    }

    fn show_shadows(&mut self, world: &mut World, prepared: &Prepared) {
        let lights = prepared.lights.iter();
        let casting: Vec<_> = lights
            .filter(|light| light.casts_shadows != 0)
            .map(|light| light.direction)
            .collect();
        if casting == self.casting {
            return;
        }
        for light in self.shadows.drain(..) {
            world.despawn(light);
        }
        self.shadows.extend(casting.iter().map(|direction| {
            world
                .spawn((
                    DirectionalLight {
                        shadow_maps_enabled: true,
                        ..default()
                    },
                    CascadeShadowConfigBuilder::default().build(),
                    Transform::from_rotation(Quat::from_rotation_arc(Vec3::NEG_Z, *direction)),
                ))
                .id()
        }));
        self.casting = casting;
    }

    pub(super) fn clear(&mut self, world: &mut World) {
        for light in self.shadows.drain(..) {
            world.despawn(light);
        }
        self.casting.clear();
        for visual in std::mem::take(&mut self.visuals).into_values() {
            visual.remove(world);
        }
        world.insert_resource(ClearColor::default());
    }

    /// The entity, mesh and material of each visual.
    pub(super) fn assets(
        &self,
    ) -> impl Iterator<Item = (Entity, &Handle<Mesh>, UntypedAssetId)> + '_ {
        self.visuals
            .values()
            .map(|visual| (visual.entity, &visual.mesh, visual.material.id().untyped()))
    }
}

impl LitVisual {
    fn remove(self, world: &mut World) {
        world.despawn(self.entity);
        world
            .resource_mut::<Assets<SurfaceMaterial>>()
            .remove(self.material.id());
    }
}
