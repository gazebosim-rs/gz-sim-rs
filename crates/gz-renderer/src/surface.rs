// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Scenes with lights, which look as Gazebo's Ogre 2 engine shows them.
use super::*;
use bevy::{
    asset::UntypedAssetId,
    camera::visibility::RenderLayers,
    light::{CascadeShadowConfigBuilder, NotShadowCaster},
    mesh::MeshVertexBufferLayoutRef,
    pbr::{Material, MaterialPipeline, MaterialPipelineKey, MaterialPlugin},
    reflect::TypePath,
    render::render_resource::{
        AsBindGroup, Face, RenderPipelineDescriptor, ShaderType, SpecializedMeshPipelineError,
    },
    shader::ShaderRef,
};
use gz_render_protocol::MAX_SHADOW_LIGHTS;
use std::f64::consts::PI;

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
    roughness: f32,
    emissive: Vec3,
    ambient: Vec3,
    lights: [GpuLight; MAX_LIGHTS],
}

#[derive(Asset, AsBindGroup, TypePath, Debug, Clone)]
pub(super) struct SurfaceMaterial {
    #[uniform(0)]
    surface: GpuSurface,
    /// White without one.
    #[texture(1)]
    #[sampler(2)]
    texture: Option<Handle<Image>>,
}

/// How far from the camera shadows show, as in Gazebo.
const SHADOW_DISTANCE: f32 = 500.0;

const SHADER: &str = "embedded://gz_renderer/surface.wesl";

impl Material for SurfaceMaterial {
    fn fragment_shader() -> ShaderRef {
        SHADER.into()
    }

    fn specialize(
        _: &MaterialPipeline,
        descriptor: &mut RenderPipelineDescriptor,
        _: &MeshVertexBufferLayoutRef,
        _: MaterialPipelineKey<Self>,
    ) -> Result<(), SpecializedMeshPipelineError> {
        // Also of the shadow maps: as in Gazebo, the back of a plane casts none.
        descriptor.primitive.cull_mode = Some(Face::Back);
        Ok(())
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

impl Prepared {
    pub(super) fn casts_shadows(&self) -> bool {
        self.lights.iter().any(|light| light.casts_shadows != 0)
    }
}

pub(super) fn prepare(lighting: &Lighting, origin: DVec3) -> Result<Prepared, RenderError> {
    let color = |color: &[f32; 3]| color.iter().all(|c| c.is_finite() && *c >= 0.0);
    let own = [lighting.ambient, lighting.background];
    let of_surfaces = lighting
        .surfaces
        .iter()
        .flat_map(|s| [s.specular, s.emissive]);
    let of_lights = lighting.lights.iter().flat_map(|l| [l.diffuse, l.specular]);
    let mut lights = [GpuLight::default(); MAX_LIGHTS];
    if lighting.lights.len() > MAX_LIGHTS
        || !own
            .into_iter()
            .chain(of_surfaces)
            .chain(of_lights)
            .all(|c| color(&c))
        || !lighting
            .surfaces
            .iter()
            .all(|surface| (0.0..=1.0).contains(&surface.roughness))
    {
        return Err(RenderError::InvalidLight);
    }
    for (to, light) in lights.iter_mut().zip(&lighting.lights) {
        *to = gpu_light(light, origin).ok_or(RenderError::InvalidLight)?;
        let factors = [to.range, to.linear, to.quadratic, to.falloff];
        if !factors.iter().all(|v| v.is_finite() && *v >= 0.0) {
            return Err(RenderError::InvalidLight);
        }
    }
    let casting = lights.iter().filter(|light| light.casts_shadows != 0);
    if casting.count() > MAX_SHADOW_LIGHTS {
        return Err(RenderError::InvalidLight);
    }
    Ok(Prepared {
        count: lighting.lights.len() as u32,
        lights,
    })
}

fn gpu_light(light: &Light, origin: DVec3) -> Option<GpuLight> {
    let place = |position: DVec3, origin| {
        let pose = WorldPose {
            translation: position,
            rotation: glam::DQuat::IDENTITY,
        };
        Some(to_render_pose(pose, origin).ok()?.translation)
    };
    let along = |direction: [f64; 3]| place(DVec3::from(direction).try_normalize()?, DVec3::ZERO);
    let common = GpuLight {
        diffuse: light.diffuse.into(),
        specular: light.specular.into(),
        // Lower than any cosine.
        cos_outer: -2.0,
        cone_scale: 1.0,
        ..default()
    };
    let at = |position: [f64; 3], reach: &Reach| {
        if reach.range as f32 <= 0.0 {
            return None;
        }
        Some(GpuLight {
            position: place(position.into(), origin)?,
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
            if !(0.0 <= *inner_angle && inner_angle <= outer_angle && *outer_angle <= PI) {
                return None;
            }
            let [inner, outer] = [inner_angle, outer_angle].map(|angle| (angle / 2.0).cos());
            Some(GpuLight {
                direction: along(*direction)?,
                cos_outer: outer as f32,
                // Equal angles give a cone with a hard edge.
                cone_scale: (1.0 / (inner - outer).max(1e-9)) as f32,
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
    pub texture: Option<Handle<Image>>,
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
        let surfaces: BTreeMap<_, _> = lighting.surfaces.iter().map(|s| (s.id, s)).collect();
        for shape in shapes {
            let plain = Surface {
                id: shape.id,
                specular: [0.0; 3],
                emissive: [0.0; 3],
                roughness: SDF_ROUGHNESS,
                casts_shadows: true,
                visible: true,
            };
            let extra = surfaces.get(&shape.id).copied().unwrap_or(&plain);
            let surface = GpuSurface {
                diffuse: shape.color.into(),
                light_count: prepared.count,
                specular: extra.specular.into(),
                roughness: extra.roughness,
                emissive: extra.emissive.into(),
                ambient: Vec3::from(lighting.ambient) / std::f32::consts::PI,
                lights: prepared.lights,
            };
            let mut materials = world.resource_mut::<Assets<SurfaceMaterial>>();
            let visual = match old.remove(&shape.id) {
                Some(mut visual) => {
                    let same = materials
                        .get(&visual.material)
                        .is_some_and(|m| m.surface == surface && m.texture == shape.texture);
                    if !same && let Some(mut material) = materials.get_mut(&visual.material) {
                        material.surface = surface;
                        material.texture = shape.texture;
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
                    let material = materials.add(SurfaceMaterial {
                        surface,
                        texture: shape.texture,
                    });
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
            entity.insert(RenderLayers::layer(usize::from(!extra.visible)));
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
                    CascadeShadowConfigBuilder {
                        maximum_distance: SHADOW_DISTANCE,
                        ..default()
                    }
                    .build(),
                    // The camera sees only the first.
                    RenderLayers::from_layers(&[0, 1]),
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
