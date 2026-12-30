// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Startup-prepared templates: no XML, resource lookup or asset IO during edits.
use super::*;
use gz_sim_core::{entity_by_id, next_entity_id};

enum Collider {
    Primitive(Shape),
    Mesh(gz_assets::mesh::TriangleMesh),
}

struct TemplateVisual {
    source_id: u64,
    name: String,
    pose: WorldPose,
    geometry: Arc<Geometry>,
    properties: sdformat::VisualProperties,
    material: Option<Box<sdformat::Material>>,
    surface: Option<super::visual_rays::Surface>,
}

/// An immutable copy of one admitted loaded model's construction parameters.
/// Prepare at startup from the same resolved SDF used to construct the scene.
/// The source visual ID binds the CLI's immutable resource alias; browser requests
/// never supply a path, URI, model name, collision shape or inertial parameter.
pub struct ModelTemplate {
    owner: bevy_ecs::world::WorldId,
    world_id: u64,
    /// Of the link and the collision.
    names: [String; 2],
    link_pose: WorldPose,
    collider: Collider,
    friction: Option<f64>,
    stays_awake: bool,
    restitution: Option<gz_physics_multifidelity::Restitution>,
    collision_pose: WorldPose,
    collision_geometry: Arc<Geometry>,
    visuals: Vec<TemplateVisual>,
    link_properties: sdformat::LinkProperties,
    laser_retros: Option<super::lidar::LaserRetros>,
    density: Option<f64>,
    mass: Option<f64>,
    inertia: Inertia,
}

impl ModelTemplate {
    /// A template from a world that held only `model`, for the one of `sim`.
    pub(super) fn moved_to(self, sim: &Simulation) -> Result<Self, WorldEditError> {
        let mut worlds = sim
            .world()
            .iter_entities()
            .filter(|entity| entity.get::<EntityKind>() == Some(&EntityKind::World));
        let id = worlds.next().and_then(|world| world.get::<EntityId>());
        Ok(Self {
            owner: sim.world().id(),
            world_id: id.ok_or(WorldEditError::InvalidScene)?.get(),
            ..self
        })
    }
    /// Of a template of [`prepare_model_template`].
    fn visual(&self) -> &TemplateVisual {
        &self.visuals[0]
    }
    pub fn source_visual_id(&self) -> u64 {
        self.visual().source_id
    }
    pub fn visual_mesh(&self) -> Option<&sdformat::Mesh> {
        match self.visual().geometry.as_ref() {
            Geometry::Mesh(mesh) => Some(mesh),
            _ => None,
        }
    }
    /// Project the immutable template's visual before a runtime spawn commits.
    pub fn visual_world_pose(&self, model_pose: WorldPose) -> WorldPose {
        model_pose.compose(self.visual().pose)
    }
}

#[derive(Component)]
#[component(immutable)]
pub(super) struct RuntimeBodyOwner {
    link: u64,
    body: BodyId,
}
impl RuntimeBodyOwner {
    pub(super) fn matches(&self, link: u64, body: BodyId) -> bool {
        self.link == link && self.body == body
    }
}

// Used only by loaded reset: arbitrary runtime physics still refuses. Validate
// the complete owned hierarchy before allowing its nodes through reset preflight.
pub(super) fn reset_nodes(
    world: &World,
) -> Result<std::collections::BTreeSet<Entity>, WorldEditError> {
    let mut result = std::collections::BTreeSet::new();
    for entity in world
        .iter_entities()
        .filter(|entity| entity.contains::<RuntimeBodyOwner>())
    {
        let parent = entity
            .get::<ChildOf>()
            .ok_or(WorldEditError::InvalidScene)?
            .parent();
        let id = world
            .get::<EntityId>(parent)
            .ok_or(WorldEditError::InvalidScene)?
            .get();
        let nodes = super::world_edit::one_link_entities(world, id)?;
        if nodes[1] != entity.id() || nodes.into_iter().any(|node| !result.insert(node)) {
            return Err(WorldEditError::InvalidScene);
        }
    }
    Ok(result)
}

/// Prepare a clone template for a loaded, standalone one-link/one-collision/
/// one-visual model. Existing Scene and native admission remain authoritative.
/// This function is read-only but may decode a declared local glTF collision.
pub fn prepare_model_template(
    sim: &Simulation,
    sdf: &Sdf,
    model: &Model,
) -> Result<ModelTemplate, WorldEditError> {
    let (_, id) = loaded_model(sim.world(), model)?;
    super::world_edit::admitted_entities(sim.world(), id)?;
    let mut template = prepare_one_link(sim, sdf, model)?;
    template.names = ["body", "collision"].map(String::from);
    template.visuals[0].name = "visual".into();
    Ok(template)
}

fn loaded_model<'w>(
    world: &'w World,
    model: &Model,
) -> Result<(EntityRef<'w>, u64), WorldEditError> {
    let root = world.iter_entities().find(|entity| {
        entity
            .get::<Name>()
            .is_some_and(|name| name.0 == model.scoped_name)
    });
    let root = root.ok_or(WorldEditError::UnsupportedModel)?;
    let id = root.get::<EntityId>();
    Ok((root, id.ok_or(WorldEditError::UnsupportedModel)?.get()))
}

/// As [`prepare_model_template`], of a link that may be off the model's origin, with any
/// visuals or none. Such a template is only for [`spawn_named_model`].
pub(super) fn prepare_one_link(
    sim: &Simulation,
    sdf: &Sdf,
    model: &Model,
) -> Result<ModelTemplate, WorldEditError> {
    let unsupported = || WorldEditError::UnsupportedModel;
    let world = sim.world();
    let (root, model_id) = loaded_model(world, model)?;
    // A startup template describes construction, even when its source is fixed
    // or currently supports a loaded contact. Validate the original hierarchy
    // and motion kind without requesting a same-tick native pose replacement.
    let source_link = super::world_edit::one_link_entities(world, model_id)?[1];
    let body = world
        .get::<BodyHandle>(source_link)
        .ok_or(WorldEditError::InvalidScene)?
        .id();
    let backend = world.resource::<PhysicsBackend>();
    if backend.is_kinematic(body) != Some(false)
        || backend.is_dynamic(body) != Some(!model.is_static)
    {
        return Err(unsupported());
    }
    if model.links.len() != 1
        || !model.joints.is_empty()
        || !model.models.is_empty()
        || !model.plugins.iter().all(contact_material::is_plugin)
    {
        return Err(unsupported());
    }
    let link = &model.links[0];
    if link.collisions.len() != 1 || !link.sensors.is_empty() || !link.plugins.is_empty() {
        return Err(unsupported());
    }
    let local_native = backend.downcast_ref::<MultiFidelityBackend>().is_some();
    let restitution = if model.plugins.is_empty() {
        None
    } else if local_native {
        contact_material::parse(model, PhysicsEngine::MultiFidelity)
            .map_err(|_| unsupported())?
            .get(&link.name)
            .and_then(|m| m.restitution)
    } else {
        return Err(unsupported());
    };
    let collision = &link.collisions[0];
    if !super::bounceless(&collision.surface) {
        return Err(unsupported());
    }
    if backend.engine() == "multifidelity"
        && super::explicit_surface(&collision.surface)
        && super::local_isotropic_friction(&collision.surface).is_none()
    {
        return Err(unsupported());
    }
    let collider = match &collision.geometry {
        Geometry::Box { size } => Collider::Primitive(Shape::Box {
            half_extents: size.map(|value| value * 0.5),
        }),
        Geometry::Sphere { radius } => Collider::Primitive(Shape::Sphere { radius: *radius }),
        Geometry::Cylinder { radius, length } => Collider::Primitive(Shape::Cylinder {
            radius: *radius,
            half_height: length * 0.5,
        }),
        Geometry::Capsule { radius, length } => Collider::Primitive(Shape::Capsule {
            radius: *radius,
            half_length: length * 0.5,
        }),
        Geometry::Mesh(_) if world.resource::<PhysicsBackend>().engine() == "multifidelity" => {
            return Err(unsupported());
        }
        Geometry::Mesh(mesh) => Collider::Mesh(
            gz_assets::mesh::load(mesh).map_err(|_| WorldEditError::UnsupportedModel)?,
        ),
        _ => return Err(unsupported()),
    };
    let resolve = |pose: &sdformat::Pose| {
        sdf.resolve_pose(
            pose,
            &model.scoped_name,
            &link.scoped_name,
            &link.scoped_name,
        )
        .map(WorldPose::from)
        .map_err(|_| WorldEditError::InvalidScene)
    };
    let collision_pose = resolve(&collision.pose)?;
    if matches!(collider, Collider::Primitive(_))
        && (collision_pose.translation != [0.0; 3]
            || collision_pose.rotation != [0.0, 0.0, 0.0, 1.0])
    {
        return Err(unsupported());
    }
    let inertial_pose = resolve(&link.inertial.pose)?;
    let shown = world
        .iter_entities()
        .filter(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Visual));
    let shown: std::collections::BTreeMap<_, _> = shown
        .filter_map(|entity| Some((entity.get::<Name>()?.0.as_str(), entity)))
        .collect();
    let visuals = link
        .visuals
        .iter()
        .map(|visual| {
            let name = format!("{}::{}", link.scoped_name, visual.name);
            let source = shown.get(name.as_str()).ok_or_else(unsupported)?;
            let geometry = source.get::<VisualGeometry>().ok_or_else(unsupported)?;
            Ok(TemplateVisual {
                source_id: source.get::<EntityId>().ok_or_else(unsupported)?.get(),
                name: visual.name.clone(),
                pose: resolve(&visual.pose)?,
                geometry: geometry.0.clone(),
                properties: visual.properties.clone(),
                material: visual.material.clone(),
                surface: source.get().cloned(),
            })
        })
        .collect::<Result<_, WorldEditError>>()?;
    let parent = root.get::<ChildOf>().ok_or_else(unsupported)?.parent();
    let world_id = world.get::<EntityId>(parent).ok_or_else(unsupported)?.get();
    Ok(ModelTemplate {
        owner: world.id(),
        world_id,
        names: [link.name.clone(), collision.name.clone()],
        link_pose: world
            .get::<LocalPose>(source_link)
            .ok_or_else(unsupported)?
            .0,
        collider,
        restitution,
        stays_awake: !model.allow_auto_disable && !model.is_static,
        friction: super::surface_coefficient(
            &collision.surface,
            world.contains_resource::<super::SdfDefaultFriction>(),
        ),
        collision_pose,
        collision_geometry: Arc::new(collision.geometry.clone()),
        visuals,
        link_properties: link.properties,
        laser_retros: super::lidar::LaserRetros::of(&link.collisions),
        density: collision.density,
        mass: (!model.is_static).then_some(link.inertial.mass),
        inertia: Inertia {
            center: inertial_pose.translation,
            orientation: inertial_pose.rotation,
            tensor: link.inertial.inertia,
        },
    })
}

// The loaded camera admits only a bounded, flat set of model origins. Check
// runtime structural edits before the native body or public allocator changes.
fn preflight_logical_camera_spawn(
    world: &World,
    parent: Entity,
    new_name: &str,
) -> Result<(), WorldEditError> {
    if !world.contains_resource::<crate::logical_camera::Installed>()
        && !world
            .iter_entities()
            .any(|entity| entity.contains::<crate::logical_camera::LogicalCamera>())
    {
        return Ok(());
    }
    let world_name = &world
        .get::<Name>(parent)
        .ok_or(WorldEditError::InvalidScene)?
        .0;
    let prefix = format!("{world_name}::");
    let mut names = std::collections::BTreeSet::new();
    for entity in world
        .iter_entities()
        .filter(|entity| entity.get::<EntityKind>() == Some(&EntityKind::Model))
    {
        if entity.get::<ChildOf>().map(ChildOf::parent) != Some(parent) {
            return Err(WorldEditError::InvalidScene);
        }
        let id = entity
            .get::<EntityId>()
            .ok_or(WorldEditError::InvalidScene)?
            .get();
        if entity_by_id(world, id) != Some(entity.id()) {
            return Err(WorldEditError::InvalidScene);
        }
        let name = entity
            .get::<Name>()
            .ok_or(WorldEditError::InvalidScene)?
            .0
            .strip_prefix(&prefix)
            .ok_or(WorldEditError::InvalidScene)?;
        if !gz_sensors::logical_camera::valid_name(name) || !names.insert(name) {
            return Err(WorldEditError::InvalidScene);
        }
        if names.len() >= 128 {
            return Err(WorldEditError::UnsupportedModel);
        }
    }
    let name = new_name
        .strip_prefix(&prefix)
        .ok_or(WorldEditError::InvalidScene)?;
    if !gz_sensors::logical_camera::valid_name(name) || !names.insert(name) {
        return Err(WorldEditError::UnsupportedModel);
    }
    Ok(())
}

/// Clone one startup template at a validated model origin. All ordinary errors
/// precede construction. The four public IDs are allocated only after the native
/// adapter accepts the body. An arbitrary external ECS observer that corrupts
/// allocator/hierarchy ownership is a terminal invariant failure, not a refusal.
/// The caller preflights its bounded viewer catalog and declared asset alias.
pub fn spawn_model_template(
    sim: &mut Simulation,
    template: &ModelTemplate,
    pose: WorldPose,
) -> Result<u64, WorldEditError> {
    spawn_named_model(sim, template, None, pose)
}

/// [`spawn_model_template`], with a name of its own unless `name` has one, which no other model
/// of the world may have.
pub(super) fn spawn_named_model(
    sim: &mut Simulation,
    template: &ModelTemplate,
    name: Option<&str>,
    pose: WorldPose,
) -> Result<u64, WorldEditError> {
    if super::damped_sole::installed(sim.world()) {
        return Err(WorldEditError::UnsupportedModel);
    }
    spawn_bound_model(sim, template, name, pose, spawn_template_body)
}

fn spawn_template_body(
    backend: &mut PhysicsBackend,
    template: &ModelTemplate,
    pose: WorldPose,
) -> Result<BodyId, WorldEditError> {
    let rotation = RotationSpec {
        orientation: pose.rotation,
        angular_velocity: [0.0; 3],
    };
    let result = match &template.collider {
        Collider::Primitive(shape) => {
            let spec = BodySpec {
                shape: *shape,
                position: pose.translation,
                velocity: [0.0; 3],
                mass: template.mass,
            };
            if let Some(restitution) = template.restitution {
                backend
                    .downcast_mut::<MultiFidelityBackend>()
                    .ok_or(WorldEditError::InvalidScene)?
                    .spawn_restituting_link(
                        spec,
                        rotation,
                        template.inertia,
                        template.friction.map(IsotropicFriction::new).transpose()?,
                        restitution,
                    )
            } else {
                super::spawn_surface_link(
                    backend,
                    spec,
                    rotation,
                    template.inertia,
                    false,
                    template.friction,
                )
            }
        }
        Collider::Mesh(mesh) => backend.spawn_mesh_link(
            MeshBodySpec {
                vertices: &mesh.vertices,
                triangles: &mesh.triangles,
                collision_position: template.collision_pose.translation,
                collision_orientation: template.collision_pose.rotation,
                position: pose.translation,
                velocity: [0.0; 3],
                mass: template.mass,
            },
            rotation,
            Some(template.inertia),
        ),
    };
    let body = result?;
    if template.stays_awake {
        super::keep_body_awake(backend, body)?;
    }
    Ok(body)
}

fn spawn_bound_model(
    sim: &mut Simulation,
    template: &ModelTemplate,
    name: Option<&str>,
    pose: WorldPose,
    bind: impl FnOnce(&mut PhysicsBackend, &ModelTemplate, WorldPose) -> Result<BodyId, WorldEditError>,
) -> Result<u64, WorldEditError> {
    let world = sim.world();
    let parent = entity_by_id(world, template.world_id).ok_or(WorldEditError::InvalidScene)?;
    if world.id() != template.owner
        || world.get::<EntityKind>(parent) != Some(&EntityKind::World)
        || !initial::matches_physics_owner(world)
    {
        return Err(WorldEditError::InvalidScene);
    }
    let backend = world
        .get_resource::<PhysicsBackend>()
        .ok_or(WorldEditError::InvalidScene)?;
    if !super::world_edit::supports_model_edits(world, backend) {
        return Err(WorldEditError::UnsupportedModel);
    }
    let first = next_entity_id(world)?;
    let last = first
        .checked_add(2 + template.visuals.len() as u64)
        .ok_or(IdentityError::Exhausted)?;
    if last > u32::MAX as u64 {
        return Err(WorldEditError::UnsupportedModel);
    }
    let world_name = &world
        .get::<Name>(parent)
        .ok_or(WorldEditError::InvalidScene)?
        .0;
    let name = match name {
        Some(name) => format!("{world_name}::{name}"),
        None => format!("{world_name}::runtime_{first}"),
    };
    let [link_name, collision_name] = &template.names;
    let visual_names = template.visuals.iter().map(|visual| visual.name.len());
    let longest = visual_names.fold(collision_name.len(), usize::max);
    if name.len() + link_name.len() + longest + 4 > 256
        || world
            .iter_entities()
            .any(|entity| entity.get::<Name>().is_some_and(|other| other.0 == name))
    {
        return Err(WorldEditError::UnsupportedModel);
    }
    preflight_logical_camera_spawn(world, parent, &name)?;
    let local = world
        .get::<WorldPose>(parent)
        .ok_or(WorldEditError::InvalidScene)?
        .inverse()
        .compose(pose);
    let link_world = pose.compose(template.link_pose);
    let collision_world = link_world.compose(template.collision_pose);
    let visual_worlds = template.visuals.iter();
    let visual_worlds: Vec<_> = visual_worlds
        .map(|visual| link_world.compose(visual.pose))
        .collect();
    if [pose, local, link_world, collision_world]
        .into_iter()
        .chain(visual_worlds.iter().copied())
        .any(|pose| !super::world_edit::representable(pose))
    {
        return Err(WorldEditError::InvalidState);
    }
    let body = bind(
        &mut sim.world_mut().resource_mut::<PhysicsBackend>(),
        template,
        link_world,
    )?;
    let world = sim.world_mut();
    let mut node = |parent: Entity, suffix: &str, kind, local, pose| {
        let name = format!("{name}{suffix}");
        let local_name = name.rsplit("::").next().expect("nonempty name").to_owned();
        let entity = world
            .spawn((
                Name(name),
                LocalName(local_name),
                kind,
                LocalPose(local),
                pose,
                ChildOf(parent),
            ))
            .id();
        let id = assign_id(world, entity).expect("exclusive preflighted allocation");
        (entity, id)
    };
    let (model, model_id) = node(parent, "", EntityKind::Model, local, pose);
    let (link, link_id) = node(
        model,
        &format!("::{link_name}"),
        EntityKind::Link,
        template.link_pose,
        link_world,
    );
    let (collision, collision_id) = node(
        link,
        &format!("::{link_name}::{collision_name}"),
        EntityKind::Collision,
        template.collision_pose,
        collision_world,
    );
    let visuals: Vec<_> = (template.visuals.iter().zip(visual_worlds))
        .map(|(visual, pose)| {
            let name = format!("::{link_name}::{}", visual.name);
            node(link, &name, EntityKind::Visual, visual.pose, pose)
        })
        .collect();
    assert!(
        [model_id, link_id, collision_id]
            .into_iter()
            .chain(visuals.iter().map(|(_, id)| *id))
            .eq(first..=last),
        "external observer changed preflighted identity allocation"
    );
    world.entity_mut(model).insert(ModelAnchor {
        link: link_id,
        link_to_model: template.link_pose.inverse(),
    });
    world.entity_mut(link).insert((
        BodyHandle(body),
        RuntimeBodyOwner {
            link: link_id,
            body,
        },
        LinkProperties(template.link_properties),
        Velocity {
            linear: [0.0; 3],
            angular: [0.0; 3],
        },
    ));
    if template.inertia.center != [0.0; 3] {
        world
            .entity_mut(link)
            .insert(LinkCenterOfMass(template.inertia.center));
    }
    if let Some(retros) = &template.laser_retros {
        world.entity_mut(link).insert(retros.clone());
    }
    world.entity_mut(collision).insert((
        AttachedPose,
        CollisionGeometry(template.collision_geometry.clone()),
    ));
    if let Some(density) = template.density {
        world
            .entity_mut(collision)
            .insert(CollisionDensity(density));
    }
    for (visual, (entity, _)) in template.visuals.iter().zip(visuals) {
        world.entity_mut(entity).insert((
            AttachedPose,
            VisualGeometry(visual.geometry.clone()),
            VisualProperties(visual.properties.clone()),
        ));
        if let Some(surface) = &visual.surface {
            world.entity_mut(entity).insert(surface.clone());
        }
        if let Some(material) = &visual.material {
            world
                .entity_mut(entity)
                .insert(VisualMaterial(material.clone()));
        }
    }
    crate::apply_link_wrench::install(sim);
    Ok(model_id)
}
