// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! The process that renders the images of one camera.
//!
//! `gz-render-worker` is this library's [`run`] as a program. An application that embeds
//! the simulator can build its own from it, and name that in the `CameraServerOptions` of
//! `gz-camera-output`. Build both from one revision.
mod exit_deadline;

use exit_deadline::ExitDeadline;
use glam::{DQuat, DVec3};
use gz_assets::mesh::{Image, Material, Painted};
use gz_render_frame::{
    WorldPose,
    camera::{Calibration, CameraConfig},
};
use gz_render_protocol::{
    Camera, FailureKind, Geometry, Lighting, MAX_VISUALS, PROTOCOL_VERSION, Reply, Request,
    ShapeVisual, Stamp, Surface, Visual, read_request, write_reply,
};
use gz_renderer::{
    BoxVisual, CylinderVisual, DepthFrame, EllipsoidVisual, Frame, ImageId, MeshId, MeshVisual,
    PlaneVisual, PrimitiveSnapshot, PrimitiveVisual, RenderError, Renderer, RgbdFrame, Snapshot,
    SphereVisual, Texture, UpdateStatus,
};
use rustix::process::{Signal, getpid, getppid, set_parent_process_death_signal};
use std::{
    collections::{BTreeMap, btree_map::Entry},
    error::Error,
    io::{self, BufReader, BufWriter, Write},
    path::Path,
    sync::{
        Arc,
        mpsc::{self, RecvTimeoutError},
    },
    time::Duration,
};

// One snapshot ordering/capture state machine covers both wire representations.
enum WorkerVisuals {
    Boxes(Vec<Visual>),
    Shapes(Vec<ShapeVisual>),
}
// All wire snapshot variants use the same ordering and lifecycle boundary.
enum WorkerRequest {
    Snapshot {
        request_id: u64,
        stamp: Stamp,
        origin: [f64; 3],
        visuals: WorkerVisuals,
        camera: Option<Box<Camera>>,
        lighting: Option<Box<Lighting>>,
        kind: CaptureKind,
    },
    Capture {
        request_id: u64,
    },
    Cancel {
        request_id: u64,
    },
    Shutdown,
}
impl From<Request> for WorkerRequest {
    fn from(request: Request) -> Self {
        match request {
            Request::Snapshot {
                request_id,
                stamp,
                origin,
                visuals,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Boxes(visuals),
                camera: None,
                lighting: None,
                kind: CaptureKind::Rgba,
            },
            Request::CalibratedSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Boxes(visuals),
                camera: Some(camera),
                lighting: None,
                kind: CaptureKind::Rgba,
            },
            Request::CalibratedDepthSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Boxes(visuals),
                camera: Some(camera),
                lighting: None,
                kind: CaptureKind::Depth,
            },
            Request::CalibratedShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
                lighting,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Shapes(visuals),
                camera: Some(camera),
                lighting,
                kind: CaptureKind::Rgba,
            },
            Request::CalibratedDepthShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Shapes(visuals),
                camera: Some(camera),
                lighting: None,
                kind: CaptureKind::Depth,
            },
            Request::CalibratedRgbdShapeSnapshot {
                request_id,
                stamp,
                origin,
                visuals,
                camera,
                lighting,
            } => Self::Snapshot {
                request_id,
                stamp,
                origin,
                visuals: WorkerVisuals::Shapes(visuals),
                camera: Some(camera),
                lighting,
                kind: CaptureKind::Rgbd,
            },
            Request::Capture { request_id } => Self::Capture { request_id },
            Request::Cancel { request_id } => Self::Cancel { request_id },
            Request::Shutdown => Self::Shutdown,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Capture {
    request_id: u64,
    cancelled: bool,
}

enum ReadbackOutcome {
    Pending,
    Complete(Reply),
    Failed(Reply),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum CaptureKind {
    #[default]
    Rgba,
    Depth,
    Rgbd,
}

#[derive(Default)]
struct CaptureSlot(Option<Capture>, CaptureKind, [u32; 2]);
impl CaptureSlot {
    fn begin(&mut self, request_id: u64) -> bool {
        if self.0.is_some() {
            return false;
        }
        self.0 = Some(Capture {
            request_id,
            cancelled: false,
        });
        self.1 = CaptureKind::Rgba;
        self.2 = [64, 64];
        true
    }
    fn begin_with_kind(&mut self, request_id: u64, kind: CaptureKind) -> bool {
        if !self.begin(request_id) {
            return false;
        }
        self.1 = kind;
        true
    }
    fn kind(&self) -> CaptureKind {
        self.1
    }
    fn cancel(&mut self, request_id: u64) -> bool {
        match &mut self.0 {
            Some(capture) if capture.request_id == request_id => {
                capture.cancelled = true;
                true
            }
            _ => false,
        }
    }
    fn snapshot_replaced(&mut self) {
        if let Some(capture) = &mut self.0 {
            capture.cancelled = true;
        }
    }
    fn active(&self) -> Option<Capture> {
        self.0
    }
    fn clear(&mut self) {
        self.0 = None;
        self.1 = CaptureKind::Rgba;
    }
    fn readback(
        &mut self,
        result: Result<Option<Frame>, RenderError>,
        in_flight: bool,
    ) -> ReadbackOutcome {
        let capture = self.0.expect("readback requires an active capture");
        let reply = result.map(|frame| {
            frame.map(|frame| {
                if self.2 == [64, 64] {
                    Reply::Frame {
                        request_id: capture.request_id,
                        stamp: Stamp {
                            epoch: frame.epoch,
                            seconds: frame.time.as_secs(),
                            nanoseconds: frame.time.subsec_nanos(),
                        },
                        rgba: frame.rgba,
                    }
                } else {
                    Reply::SizedFrame {
                        request_id: capture.request_id,
                        stamp: Stamp {
                            epoch: frame.epoch,
                            seconds: frame.time.as_secs(),
                            nanoseconds: frame.time.subsec_nanos(),
                        },
                        width: self.2[0],
                        height: self.2[1],
                        rgba: frame.rgba,
                    }
                }
            })
        });
        self.finish_readback(reply, in_flight)
    }
    fn readback_depth(
        &mut self,
        result: Result<Option<DepthFrame>, RenderError>,
        in_flight: bool,
    ) -> ReadbackOutcome {
        let capture = self.0.expect("readback requires an active capture");
        let reply = result.map(|frame| {
            frame.map(|frame| {
                if self.2 == [64, 64] {
                    Reply::DepthFrame {
                        request_id: capture.request_id,
                        stamp: Stamp {
                            epoch: frame.epoch,
                            seconds: frame.time.as_secs(),
                            nanoseconds: frame.time.subsec_nanos(),
                        },
                        metres_le: frame
                            .metres
                            .into_iter()
                            .flat_map(f32::to_le_bytes)
                            .collect(),
                    }
                } else {
                    Reply::SizedDepthFrame {
                        request_id: capture.request_id,
                        stamp: Stamp {
                            epoch: frame.epoch,
                            seconds: frame.time.as_secs(),
                            nanoseconds: frame.time.subsec_nanos(),
                        },
                        width: self.2[0],
                        height: self.2[1],
                        metres_le: frame
                            .metres
                            .into_iter()
                            .flat_map(f32::to_le_bytes)
                            .collect(),
                    }
                }
            })
        });
        self.finish_readback(reply, in_flight)
    }
    fn readback_rgbd(
        &mut self,
        result: Result<Option<RgbdFrame>, RenderError>,
        in_flight: bool,
    ) -> ReadbackOutcome {
        let capture = self.0.expect("readback requires an active capture");
        let reply = result.map(|frame| {
            frame.map(|frame| {
                if capture.cancelled {
                    Reply::Cancelled {
                        request_id: capture.request_id,
                    }
                } else {
                    Reply::RgbdFrame {
                        request_id: capture.request_id,
                        stamp: Stamp {
                            epoch: frame.epoch,
                            seconds: frame.time.as_secs(),
                            nanoseconds: frame.time.subsec_nanos(),
                        },
                        width: self.2[0],
                        height: self.2[1],
                        rgba: frame.rgba,
                        metres_le: frame
                            .metres
                            .into_iter()
                            .flat_map(f32::to_le_bytes)
                            .collect(),
                    }
                }
            })
        });
        self.finish_readback(reply, in_flight)
    }
    fn finish_readback(
        &mut self,
        result: Result<Option<Reply>, RenderError>,
        in_flight: bool,
    ) -> ReadbackOutcome {
        let capture = self.0.expect("readback requires an active capture");
        let outcome = match result {
            Ok(Some(reply)) => ReadbackOutcome::Complete(reply),
            Ok(None) if capture.cancelled && !in_flight => {
                ReadbackOutcome::Complete(Reply::Cancelled {
                    request_id: capture.request_id,
                })
            }
            Ok(None) => return ReadbackOutcome::Pending,
            Err(error) => ReadbackOutcome::Failed(failure(
                FailureKind::Readback,
                Some(capture.request_id),
                error,
            )),
        };
        self.clear();
        outcome
    }
}

enum SnapshotFailure {
    Busy,
    Invalid(String),
}
impl From<RenderError> for SnapshotFailure {
    fn from(error: RenderError) -> Self {
        match error {
            RenderError::SnapshotBusy => Self::Busy,
            other => Self::Invalid(other.to_string()),
        }
    }
}

/// The mesh files read so far, once in one color and once in their own materials.
#[derive(Default)]
struct Meshes {
    files: BTreeMap<(String, bool), Vec<Part>>,
    /// The identities of the further parts of a visual, whose first part has its own.
    further: BTreeMap<(u64, usize), u64>,
}

struct Part {
    mesh: MeshId,
    material: Option<Material>,
}

impl Meshes {
    fn load(&mut self, renderer: &mut Renderer, visuals: &[ShapeVisual]) -> Result<(), String> {
        for visual in visuals {
            let Geometry::Mesh {
                path,
                own_materials,
                ..
            } = &visual.geometry
            else {
                continue;
            };
            let Entry::Vacant(entry) = self.files.entry((path.clone(), *own_materials)) else {
                continue;
            };
            let parts = match own_materials {
                true => painted_parts(renderer, path.as_ref()),
                false => plain_part(renderer, path.as_ref()),
            };
            let parts = parts.map_err(|error| format!("mesh {path}: {error}"))?;
            entry.insert(parts);
        }
        Ok(())
    }

    /// The visuals to render: of a file that shows its own materials, one for each. Their
    /// surfaces replace that of the whole.
    fn visuals(
        &mut self,
        renderer: &mut Renderer,
        shapes: Vec<ShapeVisual>,
        lighting: Option<&mut Lighting>,
    ) -> Result<Vec<PrimitiveVisual>, String> {
        self.load(renderer, &shapes)?;
        let mut surfaces = Vec::new();
        let mut visuals = Vec::with_capacity(shapes.len());
        for shape in shapes {
            let ShapeVisual { id, color, .. } = shape;
            let pose = WorldPose {
                translation: DVec3::from_array(shape.translation),
                rotation: DQuat::from_array(shape.rotation),
            };
            visuals.push(match shape.geometry {
                Geometry::Box { size } => PrimitiveVisual::Box(BoxVisual {
                    id,
                    pose,
                    size: size.into(),
                    color,
                }),
                Geometry::Cylinder { radius, length } => {
                    PrimitiveVisual::Cylinder(CylinderVisual {
                        id,
                        pose,
                        radius,
                        length,
                        color,
                    })
                }
                Geometry::Sphere { radius } => PrimitiveVisual::Sphere(SphereVisual {
                    id,
                    pose,
                    radius,
                    color,
                }),
                Geometry::Ellipsoid { radii } => PrimitiveVisual::Ellipsoid(EllipsoidVisual {
                    id,
                    pose,
                    radii: radii.into(),
                    color,
                }),
                Geometry::Plane { size } => PrimitiveVisual::Plane(PlaneVisual {
                    id,
                    pose,
                    size: size.into(),
                    color,
                }),
                Geometry::Mesh {
                    path,
                    scale,
                    own_materials,
                } => {
                    for (index, part) in self.files[&(path, own_materials)].iter().enumerate() {
                        let part_id = part_id(&mut self.further, id, index);
                        if let Some(material) = part.material {
                            surfaces.push((id, part_id, material));
                        }
                        visuals.push(PrimitiveVisual::Mesh(MeshVisual {
                            id: part_id,
                            pose,
                            mesh: part.mesh,
                            scale: scale.into(),
                            color: part.material.map_or(color, |material| material.diffuse),
                        }));
                    }
                    continue;
                }
            });
        }
        if visuals.len() > MAX_VISUALS {
            return Err(format!(
                "the visuals and the further materials of meshes are {}, and at most {MAX_VISUALS} are supported",
                visuals.len()
            ));
        }
        if surfaces.is_empty() {
            return Ok(visuals);
        }
        let Some(lighting) = lighting else {
            // As for a material of the scene.
            return match surfaces.iter().find(|(_, _, m)| m.emissive != [0.0; 3]) {
                Some((id, ..)) => Err(format!("visual {id} glows, which needs a light")),
                None => Ok(visuals),
            };
        };
        add_surfaces(&mut lighting.surfaces, surfaces);
        Ok(visuals)
    }
}

fn plain_part(renderer: &mut Renderer, path: &Path) -> Result<Vec<Part>, Box<dyn Error>> {
    let mesh = gz_assets::mesh::load_visible(path)?;
    Ok(vec![Part {
        mesh: renderer.add_mesh(&mesh.vertices, &mesh.triangles)?,
        material: None,
    }])
}

fn painted_parts(renderer: &mut Renderer, path: &Path) -> Result<Vec<Part>, Box<dyn Error>> {
    // Parts with the same image share it.
    let mut images: Vec<(Arc<Image>, ImageId)> = Vec::new();
    let mut parts = Vec::new();
    for Painted {
        material,
        mesh,
        texture,
    } in gz_assets::mesh::load_painted(path)?
    {
        let texture = match &texture {
            Some(texture) => {
                let image = &texture.image;
                let known = images.iter().find(|(known, _)| Arc::ptr_eq(known, image));
                let id = match known {
                    Some((_, id)) => *id,
                    None => {
                        let id = renderer.add_image([image.width, image.height], &image.rgba)?;
                        images.push((image.clone(), id));
                        id
                    }
                };
                Some(Texture {
                    image: id,
                    coordinates: &texture.coordinates,
                })
            }
            None => None,
        };
        parts.push(Part {
            mesh: renderer.add_textured_mesh(&mesh.vertices, &mesh.triangles, texture)?,
            material: Some(material),
        });
    }
    Ok(parts)
}

/// The identity of a part of a visual: that of the visual for the first, and one that stays the
/// same for each of the others.
fn part_id(further: &mut BTreeMap<(u64, usize), u64>, visual: u64, index: usize) -> u64 {
    // Those of a scene count up from one.
    let next = u64::MAX - further.len() as u64;
    match index {
        0 => visual,
        _ => *further.entry((visual, index)).or_insert(next),
    }
}

/// Gives each part, as (visual, part, material), its own surface. Whether it shows and casts
/// shadows is up to the visual.
fn add_surfaces(surfaces: &mut Vec<Surface>, parts: Vec<(u64, u64, Material)>) {
    let mut all: BTreeMap<_, _> = surfaces.drain(..).map(|s| (s.id, s)).collect();
    for (visual, id, material) in parts {
        // The first part takes the place of the visual, with the same flags.
        let whole = all.get(&visual);
        let surface = Surface {
            id,
            specular: material.specular,
            emissive: material.emissive,
            roughness: material.roughness,
            casts_shadows: whole.is_none_or(|whole| whole.casts_shadows),
            visible: whole.is_none_or(|whole| whole.visible),
        };
        all.insert(id, surface);
    }
    surfaces.extend(all.into_values());
}

fn snapshot_reply(
    request_id: u64,
    stamp: Stamp,
    result: Result<(), SnapshotFailure>,
    last_accepted_stamp: &mut Option<Stamp>,
    scene_needs_update: &mut bool,
    capture: &mut CaptureSlot,
) -> Reply {
    match result {
        Ok(()) => {
            *last_accepted_stamp = Some(stamp);
            *scene_needs_update = true;
            capture.snapshot_replaced();
            Reply::SnapshotAccepted { request_id }
        }
        Err(SnapshotFailure::Busy) => Reply::SnapshotBusy { request_id },
        Err(SnapshotFailure::Invalid(error)) => {
            failure(FailureKind::InvalidSnapshot, Some(request_id), error)
        }
    }
}

fn send(out: &mut impl Write, reply: Reply) -> io::Result<()> {
    write_reply(out, &reply)?;
    out.flush()
}
fn send_or_exit(out: &mut impl Write, reply: Reply, exit: &ExitDeadline) {
    if let Err(error) = send(out, reply) {
        // Arm before stderr or C/LLVM exit handlers can block. The renderer is
        // process-owned: a broken reply channel cannot wait for its destruction.
        exit.arm();
        let _ = writeln!(io::stderr().lock(), "Error: {error:?}");
        std::process::exit(1);
    }
}

fn failure(kind: FailureKind, request_id: Option<u64>, message: impl ToString) -> Reply {
    let mut message = message.to_string();
    if message.len() > 1024 {
        let mut end = 1024;
        while !message.is_char_boundary(end) {
            end -= 1;
        }
        message.truncate(end);
    }
    Reply::Error {
        kind,
        request_id,
        message,
    }
}
fn update_failure(request_id: Option<u64>, error: RenderError) -> Reply {
    let kind = if matches!(error, RenderError::Shader(_)) {
        FailureKind::Shader
    } else {
        FailureKind::Device
    };
    failure(kind, request_id, error)
}
fn apply_update(
    result: Result<UpdateStatus, RenderError>,
    request_id: Option<u64>,
    scene_needs_update: &mut bool,
) -> Result<(), Reply> {
    match result {
        Ok(UpdateStatus::Advanced) => *scene_needs_update = false,
        Ok(UpdateStatus::Waiting) => {}
        Err(error) => return Err(update_failure(request_id, error)),
    }
    Ok(())
}
/// Renders for the simulator that started this process, as the whole of its `main`. The
/// first argument is the simulator's process ID, and the protocol uses standard input and
/// output, so the program must not write to its output. Ends with the simulator, which
/// kills a program that does not exit soon after this returns.
pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    let parent: i32 = std::env::args()
        .nth(1)
        .ok_or("parent pid required")?
        .parse()?;
    set_parent_process_death_signal(Some(Signal::KILL))?;
    if getppid().map(|pid| pid.as_raw_nonzero().get()) != Some(parent) {
        return Err("parent already gone".into());
    }
    let mut output = BufWriter::new(io::stdout().lock());
    let (tx, rx) = mpsc::sync_channel(1);
    let input_thread = std::thread::Builder::new()
        .name("render-input".into())
        .spawn(move || {
            let mut input = BufReader::new(io::stdin().lock());
            loop {
                match read_request(&mut input) {
                    Ok(Some(request)) => {
                        if tx.send(Ok(request)).is_err() {
                            break;
                        }
                    }
                    Ok(None) => break,
                    Err(error) => {
                        let _ = tx.send(Err(error));
                        break;
                    }
                }
            }
        });
    if let Err(error) = input_thread {
        send(&mut output, failure(FailureKind::Startup, None, error))?;
        return Err("input thread startup failed".into());
    }
    let exit_deadline = match ExitDeadline::new(getpid()) {
        Ok(exit) => exit,
        Err(error) => {
            send(&mut output, failure(FailureKind::Startup, None, error))?;
            return Err("exit deadline thread startup failed".into());
        }
    };
    let mut renderer = match Renderer::new() {
        Ok(renderer) => renderer,
        Err(error) => {
            send_or_exit(
                &mut output,
                failure(FailureKind::Startup, None, error),
                &exit_deadline,
            );
            return Err("renderer startup failed".into());
        }
    };
    send_or_exit(
        &mut output,
        Reply::Ready {
            version: PROTOCOL_VERSION,
        },
        &exit_deadline,
    );
    let mut capture = CaptureSlot::default();
    let mut meshes = Meshes::default();
    let mut scene_needs_update = false;
    let mut snapshot_kind = CaptureKind::Rgba;
    let mut last_snapshot_id = 0_u64;
    let mut last_accepted_stamp: Option<Stamp> = None;
    'worker: loop {
        let request = if capture.active().is_some() || scene_needs_update {
            match rx.recv_timeout(Duration::from_millis(2)) {
                Ok(value) => Some(value),
                Err(RecvTimeoutError::Timeout) => None,
                Err(RecvTimeoutError::Disconnected) => break,
            }
        } else {
            match rx.recv() {
                Ok(value) => Some(value),
                Err(_) => break,
            }
        };
        if let Some(request) = request {
            let request = match request {
                Ok(request) => request,
                Err(_) => {
                    send_or_exit(
                        &mut output,
                        failure(FailureKind::Protocol, None, "invalid protocol message"),
                        &exit_deadline,
                    );
                    return Err("invalid protocol message".into());
                }
            };
            let (reply, skip_update) = 'dispatch: {
                match WorkerRequest::from(request) {
                    WorkerRequest::Snapshot {
                        request_id,
                        stamp,
                        origin,
                        visuals,
                        camera,
                        lighting,
                        kind,
                    } => {
                        if request_id <= last_snapshot_id {
                            break 'dispatch (
                                Some(failure(
                                    FailureKind::StaleRequest,
                                    Some(request_id),
                                    "stale snapshot request",
                                )),
                                true,
                            );
                        }
                        last_snapshot_id = request_id;
                        if last_accepted_stamp.is_some_and(|previous| stamp < previous) {
                            break 'dispatch (
                                Some(failure(
                                    FailureKind::StaleRequest,
                                    Some(request_id),
                                    "stale snapshot time",
                                )),
                                true,
                            );
                        }
                        let (snapshot, primitive_snapshot) = match visuals {
                            WorkerVisuals::Boxes(visuals) => (
                                Some(Snapshot {
                                    epoch: stamp.epoch,
                                    time: Duration::new(stamp.seconds, stamp.nanoseconds),
                                    origin: DVec3::from_array(origin),
                                    visuals: visuals
                                        .into_iter()
                                        .map(|v| BoxVisual {
                                            id: v.id,
                                            pose: WorldPose {
                                                translation: DVec3::from_array(v.translation),
                                                rotation: DQuat::from_array(v.rotation),
                                            },
                                            size: DVec3::from_array(v.size),
                                            color: v.color,
                                        })
                                        .collect(),
                                }),
                                None,
                            ),
                            WorkerVisuals::Shapes(shapes) => {
                                let mut lighting = lighting.map(|lighting| *lighting);
                                let visuals = match meshes.visuals(
                                    &mut renderer,
                                    shapes,
                                    lighting.as_mut(),
                                ) {
                                    Ok(visuals) => visuals,
                                    Err(error) => {
                                        let kind = FailureKind::InvalidSnapshot;
                                        break 'dispatch (
                                            Some(failure(kind, Some(request_id), error)),
                                            false,
                                        );
                                    }
                                };
                                (
                                    None,
                                    Some(PrimitiveSnapshot {
                                        epoch: stamp.epoch,
                                        time: Duration::new(stamp.seconds, stamp.nanoseconds),
                                        origin: DVec3::from_array(origin),
                                        visuals,
                                        lighting,
                                    }),
                                )
                            }
                        };
                        let result = if let Some(camera) = camera {
                            let config = CameraConfig {
                                width: camera.width,
                                height: camera.height,
                                fx: camera.fx,
                                fy: camera.fy,
                                cx: camera.cx,
                                cy: camera.cy,
                                skew: camera.skew,
                                tx: camera.tx,
                                ty: camera.ty,
                                near: camera.near,
                                far: camera.far,
                            };
                            match Calibration::new(config) {
                                Ok(calibration) => {
                                    let pose = WorldPose {
                                        translation: DVec3::from_array(camera.translation),
                                        rotation: DQuat::from_array(camera.rotation),
                                    };
                                    match (&primitive_snapshot, kind) {
                                        (Some(snapshot), CaptureKind::Rgbd) => renderer
                                            .set_calibrated_rgbd_primitive_snapshot(
                                                snapshot,
                                                calibration,
                                                pose,
                                            ),
                                        (None, CaptureKind::Rgbd) => {
                                            Err(RenderError::NoRgbdSnapshot)
                                        }
                                        (Some(snapshot), CaptureKind::Depth) => renderer
                                            .set_calibrated_primitive_depth_snapshot(
                                                snapshot,
                                                calibration,
                                                pose,
                                            ),
                                        (Some(snapshot), CaptureKind::Rgba) => renderer
                                            .set_calibrated_primitive_snapshot(
                                                snapshot,
                                                calibration,
                                                pose,
                                            ),
                                        (None, CaptureKind::Depth) => renderer
                                            .set_calibrated_depth_snapshot(
                                                snapshot.as_ref().expect(
                                                    "legacy depth wire variants contain boxes",
                                                ),
                                                calibration,
                                                pose,
                                            ),
                                        (None, CaptureKind::Rgba) => renderer
                                            .set_calibrated_snapshot(
                                                snapshot.as_ref().expect(
                                                    "legacy RGB wire variants contain boxes",
                                                ),
                                                calibration,
                                                pose,
                                            ),
                                    }
                                    .map_err(SnapshotFailure::from)
                                }
                                Err(error) => Err(SnapshotFailure::Invalid(error.to_string())),
                            }
                        } else {
                            renderer
                                .set_snapshot(
                                    snapshot
                                        .as_ref()
                                        .expect("uncalibrated wire variant contains boxes"),
                                )
                                .map_err(SnapshotFailure::from)
                        };
                        if result.is_ok() {
                            snapshot_kind = kind;
                        }
                        let reply = snapshot_reply(
                            request_id,
                            stamp,
                            result,
                            &mut last_accepted_stamp,
                            &mut scene_needs_update,
                            &mut capture,
                        );
                        (Some(reply), false)
                    }
                    WorkerRequest::Capture { request_id } => {
                        let admitted = capture.begin_with_kind(request_id, snapshot_kind);
                        if admitted {
                            capture.2 = renderer.dimensions();
                        }
                        let reply = (!admitted).then_some(Reply::Busy { request_id });
                        (reply, false)
                    }
                    WorkerRequest::Cancel { request_id } => {
                        let reply = if capture.cancel(request_id) {
                            renderer.cancel_readback();
                            Reply::CancelAccepted { request_id }
                        } else {
                            failure(
                                FailureKind::UnknownCapture,
                                Some(request_id),
                                "unknown capture",
                            )
                        };
                        (Some(reply), false)
                    }
                    WorkerRequest::Shutdown => break 'worker,
                }
            };
            if let Some(reply) = reply {
                send_or_exit(&mut output, reply, &exit_deadline);
            }
            if skip_update {
                continue;
            }
        }
        let active = capture.active();
        if let Some(Capture {
            request_id,
            cancelled: true,
        }) = active
            && !renderer.readback_in_flight()
        {
            send_or_exit(&mut output, Reply::Cancelled { request_id }, &exit_deadline);
            capture.clear();
            continue;
        }
        if (active.is_some() || scene_needs_update)
            && let Err(reply) = apply_update(
                renderer.update(),
                active.map(|capture| capture.request_id),
                &mut scene_needs_update,
            )
        {
            send_or_exit(&mut output, reply, &exit_deadline);
            break;
        }
        if let Some(Capture {
            request_id,
            cancelled,
        }) = active
        {
            if !cancelled && !renderer.readback_in_flight() {
                let requested = match capture.kind() {
                    CaptureKind::Rgba => renderer.request_readback(),
                    CaptureKind::Depth => renderer.request_depth_readback(),
                    CaptureKind::Rgbd => renderer.request_rgbd_readback(),
                };
                match requested {
                    Ok(()) | Err(RenderError::NotReady) => {}
                    Err(error) => {
                        send_or_exit(
                            &mut output,
                            failure(FailureKind::Capture, Some(request_id), error),
                            &exit_deadline,
                        );
                        capture.clear();
                    }
                }
            }
            if renderer.readback_in_flight() {
                // Retirement follows the admitted capture, even after a replacement snapshot.
                let outcome = match capture.kind() {
                    CaptureKind::Rgba => {
                        let result = renderer.take_frame();
                        capture.readback(result, renderer.readback_in_flight())
                    }
                    CaptureKind::Depth => {
                        let result = renderer.take_depth_frame();
                        capture.readback_depth(result, renderer.readback_in_flight())
                    }
                    CaptureKind::Rgbd => {
                        let result = renderer.take_rgbd_frame();
                        capture.readback_rgbd(result, renderer.readback_in_flight())
                    }
                };
                match outcome {
                    ReadbackOutcome::Pending => {}
                    ReadbackOutcome::Complete(reply) => {
                        send_or_exit(&mut output, reply, &exit_deadline)
                    }
                    ReadbackOutcome::Failed(reply) => {
                        send_or_exit(&mut output, reply, &exit_deadline);
                        break;
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "../tests/private/worker.rs"]
mod tests;
