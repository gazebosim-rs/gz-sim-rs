// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use bevy::{
    asset::RenderAssetUsages,
    camera::{CameraProjection, RenderTarget, SubCameraView},
    core_pipeline::tonemapping::Tonemapping,
    image::Image,
    mesh::{
        Indices, PrimitiveTopology,
        primitives::{CylinderAnchor, CylinderMeshBuilder},
    },
    pbr::{PreparedMaterial, RenderMaterialInstances},
    prelude::*,
    render::{
        RenderApp, RenderPlugin, RenderStartup,
        batching::gpu_preprocessing::{GpuPreprocessingMode, GpuPreprocessingSupport},
        erased_render_asset::ErasedRenderAssets,
        error_handler::{RenderErrorHandler, RenderErrorPolicy},
        mesh::RenderMesh,
        render_asset::RenderAssets,
        render_resource::{CachedPipelineState, PipelineCache, TextureFormat},
        renderer::{RenderAdapter, RenderAdapterInfo, RenderDevice, RenderInstance, RenderQueue},
        settings::RenderCreation,
        texture::GpuImage,
        view::{
            DebandDither,
            screenshot::{Screenshot, ScreenshotCaptured},
        },
    },
    shader::ShaderCacheError,
    window::ExitCondition,
};
use glam::{DVec2, DVec3};
use gz_render_frame::{
    ConversionError, WorldPose,
    camera::{Calibration, CameraConfig, CameraError, to_render_camera_pose},
    to_render_pose,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};

#[path = "depth.rs"]
mod depth;
pub use depth::DepthFrame;
#[path = "rgbd.rs"]
mod rgbd;
pub use rgbd::RgbdFrame;
#[path = "surface.rs"]
mod surface;
#[path = "texture.rs"]
mod texture;
pub use gz_render_protocol::{
    Light, LightKind, Lighting, MAX_LIGHTS, MAX_VISUALS, Reach, SDF_ROUGHNESS, Surface,
};
pub use texture::{ImageId, Texture};

const WIDTH: u32 = 64;
const HEIGHT: u32 = 64;
// Concurrent wgpu Vulkan instance creation crashes with an installed NVIDIA ICD
// even when that ICD has no usable device. Keep our own creation serialized.
static VULKAN_INIT: Mutex<()> = Mutex::new(());

/// A box in world coordinates. Full dimensions are in metres.
#[derive(Debug, Clone)]
pub struct BoxVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub size: DVec3,
    pub color: [f32; 3],
}

/// A centered Gazebo-local Z-axis cylinder, with radius and full length in metres.
#[derive(Debug, Clone)]
pub struct CylinderVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub radius: f64,
    pub length: f64,
    pub color: [f32; 3],
}
/// A centered sphere, with radius in metres and a fixed 32-sector/18-stack mesh.
#[derive(Debug, Clone)]
pub struct SphereVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub radius: f64,
    pub color: [f32; 3],
}
/// A centered ellipsoid with local Gazebo X/Y/Z semiaxes, in metres.
#[derive(Debug, Clone)]
pub struct EllipsoidVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub radii: DVec3,
    pub color: [f32; 3],
}
/// A rectangle around the origin of its pose, which shows from +Z only.
#[derive(Debug, Clone)]
pub struct PlaneVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub size: DVec2,
    pub color: [f32; 3],
}
/// A mesh that [`Renderer::add_mesh`] installed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeshId(usize);
#[derive(Debug, Clone)]
pub struct MeshVisual {
    pub id: u64,
    pub pose: WorldPose,
    pub mesh: MeshId,
    pub scale: DVec3,
    pub color: [f32; 3],
}
#[derive(Debug, Clone)]
pub enum PrimitiveVisual {
    Box(BoxVisual),
    Cylinder(CylinderVisual),
    Sphere(SphereVisual),
    Ellipsoid(EllipsoidVisual),
    Plane(PlaneVisual),
    Mesh(MeshVisual),
}
#[derive(Debug, Clone)]
pub struct PrimitiveSnapshot {
    pub epoch: u64,
    pub time: Duration,
    pub origin: DVec3,
    pub visuals: Vec<PrimitiveVisual>,
    /// Without it, each visual has its plain color everywhere.
    pub lighting: Option<Lighting>,
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum MeshKind {
    Box,
    Cylinder,
    Sphere,
    Plane,
    Loaded(MeshId),
}

/// One explicit directional light, independent of SDF's relative intensity scale.
///
/// Rotation maps local Gazebo axes to world axes. Direction is the local
/// propagation vector; its magnitude has no effect. Color is linear RGB.
/// Illuminance is in lux. This does not establish native radiometric parity.
#[derive(Debug, Clone)]
pub struct DirectionalWorldLight {
    pub id: u64,
    pub rotation: glam::DQuat,
    pub direction: DVec3,
    pub color: [f64; 3],
    pub illuminance_lux: f64,
}

fn derive_light(
    light: &DirectionalWorldLight,
) -> Result<(DirectionalLight, Transform), RenderError> {
    // Reuse the authoritative orientation contract without introducing position.
    to_render_pose(
        WorldPose {
            translation: DVec3::ZERO,
            rotation: light.rotation,
        },
        DVec3::ZERO,
    )?;
    let lux = light.illuminance_lux as f32;
    if light.id == 0
        || !light.direction.is_finite()
        || light.direction == DVec3::ZERO
        || light
            .color
            .iter()
            .any(|c| !c.is_finite() || !(0.0..=1.0).contains(c))
        || !light.illuminance_lux.is_finite()
        || light.illuminance_lux < 0.0
        || !lux.is_finite()
        || (light.illuminance_lux > 0.0 && lux == 0.0)
    {
        return Err(RenderError::InvalidLight);
    }
    // Scale before normalizing so finite very large/small vectors remain valid.
    let local = (light.direction / light.direction.abs().max_element()).normalize();
    let world = light.rotation * local;
    let direction = to_render_pose(
        WorldPose {
            translation: world,
            rotation: glam::DQuat::IDENTITY,
        },
        DVec3::ZERO,
    )?
    .translation
    .normalize();
    Ok((
        DirectionalLight {
            color: Color::linear_rgb(
                light.color[0] as f32,
                light.color[1] as f32,
                light.color[2] as f32,
            ),
            illuminance: lux,
            shadow_maps_enabled: false,
            contact_shadows_enabled: false,
            ..default()
        },
        Transform::from_rotation(Quat::from_rotation_arc(Vec3::NEG_Z, direction)),
    ))
}

/// A complete committed scene snapshot, with world-local IDs and simulation time.
#[derive(Debug, Clone)]
pub struct Snapshot {
    pub epoch: u64,
    pub time: Duration,
    pub origin: DVec3,
    pub visuals: Vec<BoxVisual>,
}

/// Captured RGBA8 sRGB pixels and the snapshot that produced them.
#[derive(Debug)]
pub struct Frame {
    pub epoch: u64,
    pub time: Duration,
    pub rgba: Vec<u8>,
}

#[derive(Debug, thiserror::Error)]
pub enum RenderError {
    #[error("Vulkan initialization lock is poisoned")]
    InitializationPoisoned,
    #[error("no compatible Vulkan adapter: {0}")]
    Adapter(#[from] wgpu::RequestAdapterError),
    #[error("could not create rendering device: {0}")]
    Device(#[from] wgpu::RequestDeviceError),
    #[error("invalid pose: {0}")]
    Pose(#[from] ConversionError),
    #[error("invalid camera: {0}")]
    Camera(#[from] CameraError),
    #[error("snapshot exceeds object limit or has duplicate or zero IDs")]
    InvalidIds,
    #[error("box dimensions and RGB values must be finite and in range")]
    InvalidVisual,
    #[error(
        "mesh is unknown, empty, not finite, or has an index out of range or an unusable texture"
    )]
    InvalidMesh,
    #[error("an image is empty, too large or has the wrong number of bytes")]
    InvalidImage,
    #[error("a light, or the color of a lit surface, is invalid")]
    InvalidLight,
    #[error("this GPU cannot render shadows: its driver has no depth clip control")]
    NoShadows,
    #[error("a readback is already in flight")]
    Busy,
    #[error("the previous snapshot has not reached a renderer update")]
    SnapshotBusy,
    #[error("scene assets or pipelines are not yet ready")]
    NotReady,
    #[error("render device stopped: {0}")]
    RenderStopped(String),
    #[error("shader pipeline failed: {0}")]
    Shader(String),
    #[error("readback completed without pixel data")]
    ReadbackFailed,
    #[error("readback state is poisoned")]
    ReadbackPoisoned,
    #[error("no scene snapshot is installed")]
    NoSnapshot,
    #[error("no calibrated metric-depth snapshot is installed")]
    NoDepthSnapshot,
    #[error("no synchronized RGBD snapshot is installed")]
    NoRgbdSnapshot,
}

#[derive(Debug, Clone)]
struct CalibratedProjection(Calibration);

impl CameraProjection for CalibratedProjection {
    fn get_clip_from_view(&self) -> Mat4 {
        self.0.render_projection()
    }

    fn get_clip_from_view_for_sub(&self, sub: &SubCameraView) -> Mat4 {
        let full = sub.full_size.as_vec2();
        let size = sub.size.as_vec2();
        let scale = full / size;
        let offset = (full - 2.0 * sub.offset - size) / size;
        let crop = Mat4::from_cols(
            Vec4::new(scale.x, 0.0, 0.0, 0.0),
            Vec4::new(0.0, scale.y, 0.0, 0.0),
            Vec4::Z,
            Vec4::new(offset.x, -offset.y, 0.0, 1.0),
        );
        crop * self.get_clip_from_view()
    }

    fn update(&mut self, _width: f32, _height: f32) {
        // The calibrated projection keeps the admitted target's explicit dimensions.
    }

    fn far(&self) -> f32 {
        self.0.config().far as f32
    }

    fn get_frustum_corners(&self, z_near: f32, z_far: f32) -> [bevy::math::Vec3A; 8] {
        self.0
            .frustum_corners(f64::from(z_near), f64::from(z_far))
            .map(|point| bevy::math::Vec3A::new(point.x as f32, point.y as f32, point.z as f32))
    }
}

#[derive(Clone)]
enum StoppedReason {
    Device(String),
    Shader(String),
}
#[derive(Resource, Default)]
struct DeviceFailure(Option<StoppedReason>);

fn permanent_shader_error(error: &ShaderCacheError) -> Option<String> {
    match error {
        ShaderCacheError::ShaderNotLoaded(_) | ShaderCacheError::ShaderImportNotYetAvailable => {
            None
        }
        ShaderCacheError::ProcessShaderError(_) | ShaderCacheError::CreateShaderModule(_) => {
            Some(error.to_string())
        }
    }
}

struct VisualEntity {
    entity: Entity,
    material: Handle<StandardMaterial>,
    mesh: Handle<Mesh>,
}
struct Pending {
    epoch: u64,
    time: Duration,
    valid: bool,
    pixels: Arc<Mutex<Option<Option<Vec<u8>>>>>,
}

/// Whether an update submitted a new frame or is waiting for the previous one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UpdateStatus {
    Advanced,
    Waiting,
}

struct LoadedMesh {
    mesh: Handle<Mesh>,
    texture: Option<Handle<Image>>,
}

/// Owns all renderer state. Drive it outside simulation stepping.
///
/// Legacy targets are 64×64. The default camera looks from (0,0,5) toward the
/// render origin; calibrated RGB snapshots support every [`PrimitiveVisual`].
/// Legacy snapshots support boxes with optional directional illumination. This is not a sensor API.
pub struct Renderer {
    app: App,
    camera: Entity,
    target: Handle<Image>,
    target_dimensions: [u32; 2],
    mesh: Handle<Mesh>,
    plane_mesh: Handle<Mesh>,
    cylinder_mesh: Option<Handle<Mesh>>,
    sphere_mesh: Option<Handle<Mesh>>,
    loaded_meshes: Vec<LoadedMesh>,
    images: Vec<Handle<Image>>,
    visuals: BTreeMap<u64, VisualEntity>,
    lit: surface::LitScene,
    has_shadows: bool,
    light: Option<(u64, Entity)>,
    stamp: Option<(u64, Duration)>,
    pending: Option<Pending>,
    depth_pending: Option<depth::DepthPending>,
    rgbd_pending: Option<rgbd::RgbdPending>,
    rgbd_snapshot: bool,
    depth_calibration: Option<Calibration>,
    ready_last_update: bool,
    ready: bool,
    adapter_info: wgpu::AdapterInfo,
    in_flight: Option<Arc<AtomicBool>>,
    snapshot_dirty: bool,
}

impl Renderer {
    /// Requests a Vulkan adapter and device, returning capability failures.
    pub fn new() -> Result<Self, RenderError> {
        let instance = {
            let _guard = VULKAN_INIT
                .lock()
                .map_err(|_| RenderError::InitializationPoisoned)?;
            wgpu::Instance::new(wgpu::InstanceDescriptor {
                backends: wgpu::Backends::VULKAN,
                ..wgpu::InstanceDescriptor::new_without_display_handle()
            })
        };
        let adapter =
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))?;
        let info = adapter.get_info();
        // Without it, Bevy's shadow maps lose large shapes.
        let shadows = adapter.features() & wgpu::Features::DEPTH_CLIP_CONTROL;
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                required_features: shadows,
                ..default()
            }))?;
        let max_buffer = device.limits().max_buffer_size;
        let render_creation = RenderCreation::manual(
            RenderDevice::from(device),
            RenderQueue::new(queue),
            RenderAdapterInfo::new(info.clone()),
            RenderAdapter::new(adapter),
            RenderInstance::new(instance),
        );
        let mut app = App::new();
        let mut plugins = DefaultPlugins
            .set(WindowPlugin {
                primary_window: None,
                exit_condition: ExitCondition::DontExit,
                ..default()
            })
            // Scalar-math builds can give MeshUniform a smaller native size
            // than its shader layout. Bevy's CPU builder writes shader layout.
            .set(bevy::pbr::PbrPlugin {
                use_gpu_instance_buffer_builder: false,
                ..default()
            })
            .disable::<bevy::log::LogPlugin>()
            .disable::<bevy::app::PanicHandlerPlugin>()
            .disable::<bevy::app::TerminalCtrlCHandlerPlugin>()
            .set(RenderPlugin {
                render_creation,
                synchronous_pipeline_compilation: true,
                ..default()
            });
        // The submission fence assumes render work finishes submission in update().
        if plugins.contains::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>() {
            plugins =
                plugins.disable::<bevy::render::pipelined_rendering::PipelinedRenderingPlugin>();
        }
        app.add_plugins(plugins);
        surface::add_plugin(&mut app);
        app.insert_resource(DeviceFailure::default());
        app.insert_resource(RenderErrorHandler(|error, main, _render| {
            main.resource_mut::<DeviceFailure>().0 =
                Some(StoppedReason::Device(error.description.clone()));
            RenderErrorPolicy::StopRendering
        }));
        app.finish();
        // Bevy would let the buffers of many meshes grow past the limit of the device.
        app.sub_app_mut(RenderApp)
            .insert_resource(bevy::render::mesh::allocator::MeshAllocatorSettings {
                slab_allocator_settings: bevy::render::slab_allocator::SlabAllocatorSettings {
                    max_slab_size: max_buffer,
                    large_threshold: max_buffer / 2,
                    ..default()
                },
                ..default()
            })
            .add_systems(
                RenderStartup,
                (|mut support: ResMut<GpuPreprocessingSupport>| {
                    support.max_supported_mode = GpuPreprocessingMode::None;
                })
                .after(bevy::render::init_gpu_resource::<GpuPreprocessingSupport>),
            );
        app.cleanup();
        let world = app.world_mut();
        let mut image =
            Image::new_target_texture(WIDTH, HEIGHT, TextureFormat::Rgba8UnormSrgb, None);
        image.asset_usage = RenderAssetUsages::RENDER_WORLD;
        let target = world.resource_mut::<Assets<Image>>().add(image);
        let camera = world
            .spawn((
                Camera3d::default(),
                Tonemapping::None,
                DebandDither::Disabled,
                RenderTarget::Image(target.clone().into()),
                Transform::from_xyz(0.0, 0.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
            ))
            .id();
        let mesh = world
            .resource_mut::<Assets<Mesh>>()
            .add(Cuboid::new(1.0, 1.0, 1.0));
        let plane_mesh = world
            .resource_mut::<Assets<Mesh>>()
            .add(Plane3d::new(Vec3::Y, Vec2::splat(0.5)));
        Ok(Self {
            app,
            camera,
            target,
            target_dimensions: [WIDTH, HEIGHT],
            mesh,
            plane_mesh,
            cylinder_mesh: None,
            sphere_mesh: None,
            loaded_meshes: Vec::new(),
            images: Vec::new(),
            visuals: BTreeMap::new(),
            lit: default(),
            has_shadows: !shadows.is_empty(),
            light: None,
            stamp: None,
            pending: None,
            depth_pending: None,
            rgbd_pending: None,
            rgbd_snapshot: false,
            depth_calibration: None,
            ready_last_update: false,
            ready: false,
            adapter_info: info,
            in_flight: None,
            snapshot_dirty: false,
        })
    }

    /// Installs triangles in Gazebo axes for any number of [`MeshVisual`]s. A mesh
    /// lives as long as this renderer.
    pub fn add_mesh(
        &mut self,
        vertices: &[[f64; 3]],
        triangles: &[[u32; 3]],
    ) -> Result<MeshId, RenderError> {
        self.add_textured_mesh(vertices, triangles, None)
    }

    /// Like [`Self::add_mesh`]. The colors of the texture multiply those of a visual.
    pub fn add_textured_mesh(
        &mut self,
        vertices: &[[f64; 3]],
        triangles: &[[u32; 3]],
        texture: Option<Texture>,
    ) -> Result<MeshId, RenderError> {
        self.check_device()?;
        let positions: Vec<_> = vertices
            .iter()
            .map(|&[x, y, z]| [x as f32, z as f32, -y as f32])
            .collect();
        let indices: Vec<_> = triangles.concat();
        if indices.is_empty()
            || !positions
                .as_flattened()
                .iter()
                .all(|value| value.is_finite())
            || indices
                .iter()
                .any(|&index| index as usize >= positions.len())
        {
            return Err(RenderError::InvalidMesh);
        }
        let mut mesh = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        )
        .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
        .with_inserted_indices(Indices::U32(indices));
        let mut image = None;
        if let Some(texture) = texture {
            let mut coordinates = texture.coordinates.as_flattened().iter();
            image = self.image(texture.image).cloned();
            if image.is_none()
                || texture.coordinates.len() != vertices.len()
                || !coordinates.all(|value| value.is_finite())
            {
                return Err(RenderError::InvalidMesh);
            }
            mesh.insert_attribute(Mesh::ATTRIBUTE_UV_0, texture.coordinates.to_vec());
        }
        let mesh = self
            .app
            .world_mut()
            .resource_mut::<Assets<Mesh>>()
            .add(mesh);
        self.loaded_meshes.push(LoadedMesh {
            mesh,
            texture: image,
        });
        Ok(MeshId(self.loaded_meshes.len() - 1))
    }

    /// The validated target dimensions currently installed in this renderer.
    pub fn dimensions(&self) -> [u32; 2] {
        self.target_dimensions
    }

    fn resize_target(&mut self, dimensions: [u32; 2]) {
        if self.target_dimensions == dimensions {
            return;
        }
        let mut image = Image::new_target_texture(
            dimensions[0],
            dimensions[1],
            TextureFormat::Rgba8UnormSrgb,
            None,
        );
        image.asset_usage = RenderAssetUsages::RENDER_WORLD;
        self.target = self
            .app
            .world_mut()
            .resource_mut::<Assets<Image>>()
            .add(image);
        self.app
            .world_mut()
            .entity_mut(self.camera)
            .insert(RenderTarget::Image(self.target.clone().into()));
        self.target_dimensions = dimensions;
    }

    /// Identity and type of the selected adapter, including whether it is CPU based.
    pub fn adapter_info(&self) -> &wgpu::AdapterInfo {
        &self.adapter_info
    }

    /// Atomically replaces the derived scene after validating the entire snapshot.
    /// Install a scene using the legacy fixed camera, even after a calibrated snapshot.
    pub fn set_snapshot(&mut self, snapshot: &Snapshot) -> Result<(), RenderError> {
        self.set_snapshot_with_light(snapshot, None)
    }

    /// Atomically installs one explicit directional light and a fixed-camera scene.
    /// Lux and linear light color are Bevy inputs, not SDF intensity conversion.
    pub fn set_directional_snapshot(
        &mut self,
        snapshot: &Snapshot,
        light: &DirectionalWorldLight,
    ) -> Result<(), RenderError> {
        self.set_snapshot_with_light(snapshot, Some(light))
    }

    fn set_snapshot_with_light(
        &mut self,
        snapshot: &Snapshot,
        light: Option<&DirectionalWorldLight>,
    ) -> Result<(), RenderError> {
        self.set_snapshot_at_size(snapshot, light, [WIDTH, HEIGHT])
    }

    fn set_snapshot_at_size(
        &mut self,
        snapshot: &Snapshot,
        light: Option<&DirectionalWorldLight>,
        dimensions: [u32; 2],
    ) -> Result<(), RenderError> {
        let primitives = PrimitiveSnapshot {
            epoch: snapshot.epoch,
            time: snapshot.time,
            origin: snapshot.origin,
            // Keep the legacy oversized-input refusal bounded before cloning.
            visuals: snapshot
                .visuals
                .iter()
                .take(MAX_VISUALS + 1)
                .cloned()
                .map(PrimitiveVisual::Box)
                .collect(),
            lighting: None,
        };
        self.set_primitive_snapshot_with_light(&primitives, light, dimensions)
    }

    fn set_primitive_snapshot_with_light(
        &mut self,
        snapshot: &PrimitiveSnapshot,
        light: Option<&DirectionalWorldLight>,
        dimensions: [u32; 2],
    ) -> Result<(), RenderError> {
        self.check_device()?;
        let derived_light = light.map(derive_light).transpose()?;
        let lighting = match &snapshot.lighting {
            Some(lighting) => Some((lighting, surface::prepare(lighting, snapshot.origin)?)),
            None => None,
        };
        if !self.has_shadows && lighting.as_ref().is_some_and(|(_, l)| l.casts_shadows()) {
            return Err(RenderError::NoShadows);
        }
        if snapshot.visuals.len() > MAX_VISUALS {
            return Err(RenderError::InvalidIds);
        }
        let mut ids = BTreeSet::new();
        let mut converted = Vec::with_capacity(snapshot.visuals.len());
        for visual in &snapshot.visuals {
            let (id, pose, dimensions, color, kind) = match visual {
                PrimitiveVisual::Box(visual) => (
                    visual.id,
                    visual.pose,
                    visual.size,
                    visual.color,
                    MeshKind::Box,
                ),
                PrimitiveVisual::Cylinder(visual) => {
                    let radius = visual.radius as f32;
                    if !visual.radius.is_finite() || !radius.is_finite() || radius <= 0.0 {
                        return Err(RenderError::InvalidVisual);
                    }
                    (
                        visual.id,
                        visual.pose,
                        DVec3::new(2.0 * visual.radius, 2.0 * visual.radius, visual.length),
                        visual.color,
                        MeshKind::Cylinder,
                    )
                }
                PrimitiveVisual::Sphere(visual) => {
                    let radius = visual.radius as f32;
                    if !visual.radius.is_finite() || !radius.is_finite() || radius <= 0.0 {
                        return Err(RenderError::InvalidVisual);
                    }
                    (
                        visual.id,
                        visual.pose,
                        DVec3::splat(2.0 * visual.radius),
                        visual.color,
                        MeshKind::Sphere,
                    )
                }
                PrimitiveVisual::Ellipsoid(visual) => {
                    let radii = visual.radii.as_vec3();
                    if !visual.radii.is_finite() || !radii.is_finite() || radii.min_element() <= 0.0
                    {
                        return Err(RenderError::InvalidVisual);
                    }
                    (
                        visual.id,
                        visual.pose,
                        2.0 * visual.radii,
                        visual.color,
                        MeshKind::Sphere,
                    )
                }
                PrimitiveVisual::Plane(visual) => (
                    visual.id,
                    visual.pose,
                    visual.size.extend(1.0),
                    visual.color,
                    MeshKind::Plane,
                ),
                PrimitiveVisual::Mesh(visual) => {
                    if visual.mesh.0 >= self.loaded_meshes.len() {
                        return Err(RenderError::InvalidMesh);
                    }
                    (
                        visual.id,
                        visual.pose,
                        visual.scale,
                        visual.color,
                        MeshKind::Loaded(visual.mesh),
                    )
                }
            };
            if id == 0 || !ids.insert(id) {
                return Err(RenderError::InvalidIds);
            }
            let size = dimensions.as_vec3();
            if !dimensions.is_finite()
                || !size.is_finite()
                || size.min_element() <= 0.0
                || color
                    .iter()
                    .any(|c| !c.is_finite() || !(0.0..=1.0).contains(c))
            {
                return Err(RenderError::InvalidVisual);
            }
            let pose = to_render_pose(pose, snapshot.origin)?;
            converted.push((
                id,
                color,
                kind,
                Transform {
                    translation: pose.translation,
                    rotation: pose.rotation,
                    // Gazebo Z already maps to Bevy Y; no additional axis rotation.
                    scale: Vec3::new(size.x, size.z, size.y),
                },
            ));
        }
        if light.is_some_and(|light| ids.contains(&light.id)) {
            return Err(RenderError::InvalidLight);
        }
        if self.snapshot_dirty {
            return Err(RenderError::SnapshotBusy);
        }
        if self.cylinder_mesh.is_none()
            && converted
                .iter()
                .any(|(_, _, kind, _)| *kind == MeshKind::Cylinder)
        {
            let builder = CylinderMeshBuilder {
                caps: true,
                ..CylinderMeshBuilder::new(0.5, 1.0, 32)
                    .segments(1)
                    .anchor(CylinderAnchor::MidPoint)
            };
            self.cylinder_mesh = Some(
                self.app
                    .world_mut()
                    .resource_mut::<Assets<Mesh>>()
                    .add(builder.build()),
            );
        }
        if self.sphere_mesh.is_none()
            && converted
                .iter()
                .any(|(_, _, kind, _)| *kind == MeshKind::Sphere)
        {
            self.sphere_mesh = Some(
                self.app
                    .world_mut()
                    .resource_mut::<Assets<Mesh>>()
                    .add(Sphere::new(0.5).mesh().uv(32, 18)),
            );
        }
        self.rgbd_snapshot = false;
        if self.depth_calibration.take().is_some() {
            self.app
                .world_mut()
                .entity_mut(self.camera)
                .insert((Msaa::default(), Camera3d::default()));
        }
        let was_lit = self.light.is_some();
        let lit = light.is_some();
        self.cancel_readback();
        self.resize_target(dimensions);
        match (light, derived_light) {
            (Some(light), Some(derived)) => {
                if let Some((id, entity)) = self.light {
                    if id == light.id {
                        self.app.world_mut().entity_mut(entity).insert(derived);
                    } else {
                        self.app.world_mut().despawn(entity);
                        self.light = Some((light.id, self.app.world_mut().spawn(derived).id()));
                    }
                } else {
                    self.light = Some((light.id, self.app.world_mut().spawn(derived).id()));
                }
                self.app
                    .world_mut()
                    .entity_mut(self.camera)
                    .insert(AmbientLight {
                        brightness: 0.0,
                        ..default()
                    });
            }
            _ => {
                if let Some((_, entity)) = self.light.take() {
                    self.app.world_mut().despawn(entity);
                    self.app
                        .world_mut()
                        .entity_mut(self.camera)
                        .remove::<AmbientLight>();
                }
            }
        }
        let removed: Vec<_> = self
            .visuals
            .keys()
            .copied()
            .filter(|id| lighting.is_some() || !ids.contains(id))
            .collect();
        for id in removed {
            let old = self.visuals.remove(&id).expect("key was just collected");
            self.app.world_mut().despawn(old.entity);
            self.app
                .world_mut()
                .resource_mut::<Assets<StandardMaterial>>()
                .remove(old.material.id());
        }
        let shapes: Vec<_> = converted
            .into_iter()
            .map(|(id, color, kind, transform)| surface::Shape {
                id,
                color,
                mesh: self.mesh(kind),
                texture: match kind {
                    MeshKind::Loaded(MeshId(index)) => self.loaded_meshes[index].texture.clone(),
                    _ => None,
                },
                transform,
            })
            .collect();
        match lighting {
            Some((lighting, prepared)) => {
                self.lit
                    .show(self.app.world_mut(), lighting, prepared, shapes);
            }
            None => {
                self.lit.clear(self.app.world_mut());
                self.show_plain(shapes, lit, was_lit);
            }
        }
        self.stamp = Some((snapshot.epoch, snapshot.time));
        self.app.world_mut().entity_mut(self.camera).insert((
            Transform::from_xyz(0.0, 0.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
            Projection::Perspective(default()),
        ));
        self.snapshot_dirty = true;
        self.ready_last_update = false;
        self.ready = false;
        Ok(())
    }

    fn show_plain(&mut self, shapes: Vec<surface::Shape>, lit: bool, was_lit: bool) {
        for shape in shapes {
            let surface::Shape {
                id,
                color,
                mesh,
                texture,
                transform,
            } = shape;
            let color = Color::srgb(color[0], color[1], color[2]);
            if let Some(existing) = self.visuals.get_mut(&id) {
                if existing.mesh.id() != mesh.id() {
                    self.app
                        .world_mut()
                        .entity_mut(existing.entity)
                        .insert(Mesh3d(mesh.clone()));
                    existing.mesh = mesh.clone();
                }
                self.app
                    .world_mut()
                    .entity_mut(existing.entity)
                    .insert(transform);
                if let Some(mut material) = self
                    .app
                    .world_mut()
                    .resource_mut::<Assets<StandardMaterial>>()
                    .get_mut(&existing.material)
                {
                    material.base_color = color;
                    material.base_color_texture = texture;
                    if lit || was_lit {
                        material.unlit = !lit;
                        material.reflectance = if lit {
                            0.0
                        } else {
                            StandardMaterial::default().reflectance
                        };
                        material.perceptual_roughness = if lit {
                            1.0
                        } else {
                            StandardMaterial::default().perceptual_roughness
                        };
                    }
                }
            } else {
                let mut material = StandardMaterial {
                    base_color: color,
                    base_color_texture: texture,
                    unlit: true,
                    ..default()
                };
                if lit {
                    material.unlit = false;
                    material.reflectance = 0.0;
                    material.perceptual_roughness = 1.0;
                }
                let material = self
                    .app
                    .world_mut()
                    .resource_mut::<Assets<StandardMaterial>>()
                    .add(material);
                let entity = self
                    .app
                    .world_mut()
                    .spawn((
                        Mesh3d(mesh.clone()),
                        MeshMaterial3d(material.clone()),
                        transform,
                    ))
                    .id();
                self.visuals.insert(
                    id,
                    VisualEntity {
                        entity,
                        material,
                        mesh,
                    },
                );
            }
        }
    }

    /// The mesh of a visual that passed the checks.
    fn mesh(&self, kind: MeshKind) -> Handle<Mesh> {
        match kind {
            MeshKind::Box => self.mesh.clone(),
            MeshKind::Cylinder => self
                .cylinder_mesh
                .as_ref()
                .expect("validated cylinder mesh")
                .clone(),
            MeshKind::Sphere => self
                .sphere_mesh
                .as_ref()
                .expect("validated sphere mesh")
                .clone(),
            MeshKind::Plane => self.plane_mesh.clone(),
            MeshKind::Loaded(MeshId(index)) => self.loaded_meshes[index].mesh.clone(),
        }
    }

    /// Install a calibrated camera with this complete scene snapshot.
    /// The pose is a Gazebo camera world pose, rebased at the snapshot origin.
    pub fn set_calibrated_snapshot(
        &mut self,
        snapshot: &Snapshot,
        calibration: Calibration,
        pose: WorldPose,
    ) -> Result<(), RenderError> {
        self.set_calibrated_snapshot_with_light(snapshot, calibration, pose, None)
    }

    /// Installs a calibrated scene illuminated by one explicit lux-valued light.
    pub fn set_calibrated_directional_snapshot(
        &mut self,
        snapshot: &Snapshot,
        calibration: Calibration,
        pose: WorldPose,
        light: &DirectionalWorldLight,
    ) -> Result<(), RenderError> {
        self.set_calibrated_snapshot_with_light(snapshot, calibration, pose, Some(light))
    }

    fn set_calibrated_snapshot_with_light(
        &mut self,
        snapshot: &Snapshot,
        calibration: Calibration,
        pose: WorldPose,
        light: Option<&DirectionalWorldLight>,
    ) -> Result<(), RenderError> {
        self.check_device()?;
        let config = calibration.config();
        let camera = to_render_camera_pose(pose, snapshot.origin)?;
        self.set_snapshot_at_size(snapshot, light, [config.width, config.height])?;
        self.app.world_mut().entity_mut(self.camera).insert((
            Transform::from_translation(camera.translation).with_rotation(camera.rotation),
            Projection::custom(CalibratedProjection(calibration)),
        ));
        Ok(())
    }

    /// Calibrated unlit RGB snapshot with the same bounded lifecycle as boxes.
    /// This path does not enable metric-depth output.
    pub fn set_calibrated_primitive_snapshot(
        &mut self,
        snapshot: &PrimitiveSnapshot,
        calibration: Calibration,
        pose: WorldPose,
    ) -> Result<(), RenderError> {
        self.check_device()?;
        let config = calibration.config();
        let camera = to_render_camera_pose(pose, snapshot.origin)?;
        self.set_primitive_snapshot_with_light(snapshot, None, [config.width, config.height])?;
        self.app.world_mut().entity_mut(self.camera).insert((
            Transform::from_translation(camera.translation).with_rotation(camera.rotation),
            Projection::custom(CalibratedProjection(calibration)),
        ));
        Ok(())
    }

    /// Install a calibrated, unlit metric-depth scene.
    pub fn set_calibrated_depth_snapshot(
        &mut self,
        snapshot: &Snapshot,
        calibration: Calibration,
        pose: WorldPose,
    ) -> Result<(), RenderError> {
        self.check_device()?;
        self.set_calibrated_snapshot(snapshot, depth::rendered(calibration)?, pose)?;
        self.app.world_mut().entity_mut(self.camera).insert((
            Msaa::Off,
            Camera3d {
                depth_texture_usages: (wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::COPY_SRC)
                    .into(),
                ..default()
            },
        ));
        self.depth_calibration = Some(calibration);
        Ok(())
    }

    /// Install actual primitive meshes for calibrated axial metric depth.
    pub fn set_calibrated_primitive_depth_snapshot(
        &mut self,
        snapshot: &PrimitiveSnapshot,
        calibration: Calibration,
        pose: WorldPose,
    ) -> Result<(), RenderError> {
        self.check_device()?;
        // This installer completes its own ID/color/pose/dimension/f32/busy
        // preflight before committing any assets, entities or cancellation.
        self.set_calibrated_primitive_snapshot(snapshot, depth::rendered(calibration)?, pose)?;
        // RGB installation clears depth mode. Restore it only after success;
        // these component updates cannot introduce another admission failure.
        self.app.world_mut().entity_mut(self.camera).insert((
            Msaa::Off,
            Camera3d {
                depth_texture_usages: (wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::COPY_SRC)
                    .into(),
                ..default()
            },
        ));
        self.depth_calibration = Some(calibration);
        Ok(())
    }

    /// Install the existing primitive depth domain as one coincident RGBD cut.
    /// Invalid paired metadata is refused before the accepted scene is changed.
    pub fn set_calibrated_rgbd_primitive_snapshot(
        &mut self,
        snapshot: &PrimitiveSnapshot,
        calibration: Calibration,
        pose: WorldPose,
    ) -> Result<(), RenderError> {
        let config = calibration.config();
        if config.skew != 0.0 || config.tx != 0.0 || config.ty != 0.0 {
            return Err(RenderError::NoRgbdSnapshot);
        }
        self.set_calibrated_primitive_depth_snapshot(snapshot, calibration, pose)?;
        self.app
            .world_mut()
            .resource_mut::<Assets<Image>>()
            .get_mut(&self.target)
            .expect("renderer owns its target")
            .texture_descriptor
            .usage |= wgpu::TextureUsages::COPY_SRC;
        self.rgbd_snapshot = true;
        Ok(())
    }

    /// Queue both texture copies after the same RenderApp submission. No next-
    /// update Screenshot is used. Both maps occupy the existing one readback slot.
    pub fn request_rgbd_readback(&mut self) -> Result<(), RenderError> {
        self.check_device()?;
        if self.readback_in_flight() {
            return Err(RenderError::Busy);
        }
        if !self.rgbd_snapshot {
            return Err(RenderError::NoRgbdSnapshot);
        }
        let stamp = self.stamp.ok_or(RenderError::NoSnapshot)?;
        let calibration = self.depth_calibration.ok_or(RenderError::NoDepthSnapshot)?;
        if !self.ready || self.snapshot_dirty {
            return Err(RenderError::NotReady);
        }
        let entity = self
            .app
            .world()
            .get::<bevy::render::sync_world::RenderEntity>(self.camera)
            .ok_or(RenderError::NotReady)?
            .id();
        let render = self
            .app
            .get_sub_app(RenderApp)
            .ok_or(RenderError::NotReady)?;
        let color = render
            .world()
            .get_resource::<RenderAssets<GpuImage>>()
            .and_then(|images| images.get(self.target.id()))
            .ok_or(RenderError::NotReady)?
            .texture
            .clone();
        let depth = render
            .world()
            .get::<bevy::render::view::ViewDepthStencilTexture>(entity)
            .ok_or(RenderError::NotReady)?
            .texture()
            .clone();
        let world = self.app.world();
        self.rgbd_pending = Some(rgbd::request(
            world.resource::<RenderDevice>(),
            world.resource::<RenderQueue>(),
            &color,
            &depth,
            stamp,
            calibration,
            world.resource::<ClearColor>().0.to_srgba().to_u8_array(),
        )?);
        let done = Arc::new(AtomicBool::new(false));
        let callback = done.clone();
        world
            .resource::<RenderQueue>()
            .on_submitted_work_done(move || {
                callback.store(true, Ordering::Release);
            });
        self.in_flight = Some(done);
        Ok(())
    }

    /// No plane is returned until both callbacks retire, even after map failure
    /// or cancellation. Device failure remains terminal as on the scalar paths.
    pub fn take_rgbd_frame(&mut self) -> Result<Option<RgbdFrame>, RenderError> {
        self.check_device()?;
        if self.rgbd_pending.is_none() {
            return Ok(None);
        }
        if let Err(error) = self
            .app
            .world()
            .resource::<RenderDevice>()
            .poll(wgpu::PollType::Poll)
        {
            let error = error.to_string();
            self.app.world_mut().resource_mut::<DeviceFailure>().0 =
                Some(StoppedReason::Device(error.clone()));
            self.cancel_readback();
            self.ready = false;
            return Err(RenderError::RenderStopped(error));
        }
        if !self
            .rgbd_pending
            .as_mut()
            .expect("pending was checked")
            .collect()
        {
            return Ok(None);
        }
        self.rgbd_pending
            .take()
            .expect("both maps retired")
            .finish()
    }

    /// Copy the actual stored Bevy depth attachment. Shares the single bounded
    /// readback slot with RGB; it does not run a render or block for the device.
    pub fn request_depth_readback(&mut self) -> Result<(), RenderError> {
        self.check_device()?;
        if self.readback_in_flight() {
            return Err(RenderError::Busy);
        }
        let stamp = self.stamp.ok_or(RenderError::NoSnapshot)?;
        let calibration = self.depth_calibration.ok_or(RenderError::NoDepthSnapshot)?;
        if !self.ready {
            return Err(RenderError::NotReady);
        }
        let entity = self
            .app
            .world()
            .get::<bevy::render::sync_world::RenderEntity>(self.camera)
            .ok_or(RenderError::NotReady)?
            .id();
        let texture = self
            .app
            .get_sub_app(RenderApp)
            .and_then(|render| {
                render
                    .world()
                    .get::<bevy::render::view::ViewDepthStencilTexture>(entity)
            })
            .ok_or(RenderError::NotReady)?
            .texture()
            .clone();
        let world = self.app.world();
        self.depth_pending = Some(depth::request(
            world.resource::<RenderDevice>(),
            world.resource::<RenderQueue>(),
            &texture,
            stamp,
            calibration,
        )?);
        // Extend the same submission fence across the requested depth copy.
        let done = Arc::new(AtomicBool::new(false));
        let callback = done.clone();
        world
            .resource::<RenderQueue>()
            .on_submitted_work_done(move || {
                callback.store(true, Ordering::Release);
            });
        self.in_flight = Some(done);
        Ok(())
    }

    /// Nonblocking delivery; cancelled copies retire without delivering a frame.
    pub fn take_depth_frame(&mut self) -> Result<Option<DepthFrame>, RenderError> {
        self.check_device()?;
        if self.depth_pending.is_none() {
            return Ok(None);
        }
        if let Err(error) = self
            .app
            .world()
            .resource::<RenderDevice>()
            .poll(wgpu::PollType::Poll)
        {
            let error = error.to_string();
            self.app.world_mut().resource_mut::<DeviceFailure>().0 =
                Some(StoppedReason::Device(error.clone()));
            self.cancel_readback();
            self.ready = false;
            return Err(RenderError::RenderStopped(error));
        }
        let completed = self
            .depth_pending
            .as_ref()
            .expect("pending was checked")
            .completed_bytes()?;
        let Some(bytes) = completed else {
            return Ok(None);
        };
        self.depth_pending
            .take()
            .expect("pending was checked")
            .finish(bytes)
    }

    fn check_device(&self) -> Result<(), RenderError> {
        match &self.app.world().resource::<DeviceFailure>().0 {
            Some(StoppedReason::Device(error)) => Err(RenderError::RenderStopped(error.clone())),
            Some(StoppedReason::Shader(error)) => Err(RenderError::Shader(error.clone())),
            None => Ok(()),
        }
    }

    /// Runs one Bevy update. This can perform rendering work and must not run in a physics step.
    /// A reported device failure is terminal; drop this renderer and create another.
    pub fn update(&mut self) -> Result<UpdateStatus, RenderError> {
        self.check_device()?;
        if let Some(done) = &self.in_flight {
            if !done.load(Ordering::Acquire) {
                if let Err(error) = self
                    .app
                    .world()
                    .resource::<RenderDevice>()
                    .poll(wgpu::PollType::Poll)
                {
                    let error = error.to_string();
                    self.app.world_mut().resource_mut::<DeviceFailure>().0 =
                        Some(StoppedReason::Device(error.clone()));
                    self.cancel_readback();
                    self.ready = false;
                    return Err(RenderError::RenderStopped(error));
                }
                if !done.load(Ordering::Acquire) {
                    return Ok(UpdateStatus::Waiting);
                }
            }
            self.in_flight = None;
        }
        self.app.update();
        self.snapshot_dirty = false;
        let done = Arc::new(AtomicBool::new(false));
        let callback = done.clone();
        self.app
            .world()
            .resource::<RenderQueue>()
            .on_submitted_work_done(move || {
                callback.store(true, Ordering::Release);
            });
        self.in_flight = Some(done);
        if let Err(error) = self.check_device() {
            self.cancel_readback();
            self.ready = false;
            return Err(error);
        }
        let failure = self.app.get_sub_app(RenderApp).and_then(|render| {
            render
                .world()
                .get_resource::<PipelineCache>()
                .and_then(|cache| {
                    cache
                        .pipelines()
                        .find_map(|pipeline| match &pipeline.state {
                            CachedPipelineState::Err(error) => permanent_shader_error(error),
                            _ => None,
                        })
                })
        });
        if let Some(error) = failure {
            self.app.world_mut().resource_mut::<DeviceFailure>().0 =
                Some(StoppedReason::Shader(error.clone()));
            self.cancel_readback();
            self.ready = false;
            return Err(RenderError::Shader(error));
        }
        let ready = self.scene_assets_ready();
        self.ready = ready && self.ready_last_update;
        self.ready_last_update = ready;
        Ok(UpdateStatus::Advanced)
    }

    fn scene_assets_ready(&self) -> bool {
        let Some(render) = self.app.get_sub_app(RenderApp) else {
            return false;
        };
        let world = render.world();
        let Some(cache) = world.get_resource::<PipelineCache>() else {
            return false;
        };
        if cache.pipelines().next().is_none()
            || cache
                .pipelines()
                .any(|pipeline| !matches!(pipeline.state, CachedPipelineState::Ok(_)))
        {
            return false;
        }
        let Some(images) = world.get_resource::<RenderAssets<GpuImage>>() else {
            return false;
        };
        let Some(meshes) = world.get_resource::<RenderAssets<RenderMesh>>() else {
            return false;
        };
        let Some(materials) = world.get_resource::<ErasedRenderAssets<PreparedMaterial>>() else {
            return false;
        };
        let Some(instances) = world.get_resource::<RenderMaterialInstances>() else {
            return false;
        };
        images.get(self.target.id()).is_some()
            && self
                .visuals
                .values()
                .map(|visual| (visual.entity, &visual.mesh, visual.material.id().untyped()))
                .chain(self.lit.assets())
                .all(|(entity, mesh, material)| {
                    let Some(visibility) = self.app.world().get::<ViewVisibility>(entity) else {
                        return false;
                    };
                    !visibility.get()
                        || (meshes.get(mesh.id()).is_some()
                            && materials.get(material).is_some()
                            && instances
                                .instances
                                .contains_key(&bevy::render::sync_world::MainEntity::from(entity)))
                })
    }

    /// Request one asynchronous readback. A cancelled request occupies the slot until it retires.
    pub fn request_readback(&mut self) -> Result<(), RenderError> {
        self.check_device()?;
        if self.readback_in_flight() {
            return Err(RenderError::Busy);
        }
        let (epoch, time) = self.stamp.ok_or(RenderError::NoSnapshot)?;
        if !self.ready {
            return Err(RenderError::NotReady);
        }
        let pixels = Arc::new(Mutex::new(None));
        let copy = pixels.clone();
        self.app
            .world_mut()
            .spawn(Screenshot::image(self.target.clone()))
            .observe(move |event: On<ScreenshotCaptured>| {
                if let Ok(mut slot) = copy.lock() {
                    *slot = Some(event.image.data.clone());
                }
            });
        self.pending = Some(Pending {
            epoch,
            time,
            valid: true,
            pixels,
        });
        Ok(())
    }

    /// Whether a readback still occupies the bounded slot, including after cancellation.
    pub fn readback_in_flight(&self) -> bool {
        self.pending.is_some() || self.depth_pending.is_some() || self.rgbd_pending.is_some()
    }

    /// Suppresses delivery of an in-flight frame. The GPU operation may still complete.
    pub fn cancel_readback(&mut self) {
        if let Some(rgbd) = &mut self.rgbd_pending {
            rgbd.cancel();
        }
        if let Some(depth) = &mut self.depth_pending {
            depth.pending.valid = false;
        }
        if let Some(pending) = &mut self.pending {
            pending.valid = false;
        }
    }

    /// Take a completed frame; cancelled frames retire without being delivered.
    pub fn take_frame(&mut self) -> Result<Option<Frame>, RenderError> {
        self.check_device()?;
        let Some(pending) = self.pending.as_ref() else {
            return Ok(None);
        };
        let completed = pending
            .pixels
            .lock()
            .map_err(|_| RenderError::ReadbackPoisoned)?
            .take();
        let Some(pixels) = completed else {
            return Ok(None);
        };
        let pending = self
            .pending
            .take()
            .expect("pending readback was just checked");
        if !pending.valid {
            return Ok(None);
        }
        let rgba = pixels.ok_or(RenderError::ReadbackFailed)?;
        Ok(Some(Frame {
            epoch: pending.epoch,
            time: pending.time,
            rgba,
        }))
    }
}

#[cfg(test)]
#[path = "../tests/private/gpu.rs"]
mod tests;
