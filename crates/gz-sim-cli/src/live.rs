// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_core::Simulation;
use gz_sim_server::Server;
use signal_hook::{
    consts::{SIGINT, SIGTERM},
    flag,
};
use std::{
    error::Error,
    fs::File,
    io::{self, Write},
    num::NonZeroUsize,
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const POLL_INTERVAL: Duration = Duration::from_millis(10);

struct Termination {
    requested: Arc<AtomicBool>,
}

impl Termination {
    fn install() -> io::Result<Self> {
        let requested = Arc::new(AtomicBool::new(false));
        // The conditional exit runs before the flag is set, so only a second signal
        // forces exit. Actions stay registered through final output; a failure here
        // ends the process, so partial registration needs no rollback.
        for signal in [SIGINT, SIGTERM] {
            flag::register_conditional_shutdown(signal, 128 + signal, requested.clone())?;
            flag::register(signal, requested.clone())?;
        }
        Ok(Self { requested })
    }

    fn requested(&self) -> bool {
        self.requested.load(Ordering::Relaxed)
    }

    fn wait_until(&self, deadline: Instant) {
        while !self.requested() {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                break;
            }
            thread::sleep(remaining.min(POLL_INTERVAL));
        }
    }
}

fn wall_period(step: Duration, factor: f64) -> io::Result<Duration> {
    if !factor.is_finite() || factor < 0.0 {
        return Err(io::Error::other(
            "real_time_factor must be finite and nonnegative",
        ));
    }
    if factor == 0.0 {
        return Ok(Duration::ZERO);
    }
    let seconds = step.as_secs_f64() / factor;
    Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|period| !period.is_zero())
        .ok_or_else(|| io::Error::other("unrepresentable real-time update period"))
}

// The ordinary variant owns no camera settings, session, callbacks or buffers.
enum Runtime {
    Headless(Box<Server>),
    #[cfg(feature = "rgb-camera")]
    Camera {
        application: Box<gz_camera_output::CameraServer>,
        options: Box<gz_camera_output::CameraServerOptions>,
        backpressured: bool,
        mode: CameraOutputMode,
    },
}

impl Runtime {
    fn new(
        simulation: Simulation,
        world: &str,
        camera: CameraSelection,
    ) -> Result<Self, Box<dyn Error>> {
        let options = gz_sim_server::ServerOptions::from_env()?;
        let budget = NonZeroUsize::new(64).expect("nonzero command budget");
        let (worker, mode) = camera.into_parts()?;
        #[cfg(feature = "rgb-camera")]
        if let Some(worker_path) = worker {
            let config = match std::env::var_os("ZENOH_CONFIG") {
                Some(path) => {
                    zenoh::Config::from_file(path).map_err(|error| -> Box<dyn Error> { error })?
                }
                None => zenoh::Config::default(),
            };
            // Camera publications use the world's existing upstream peer. A
            // listener-only configuration must not leave a second camera peer
            // isolated when discovery is disabled.
            let camera_options = gz_camera_output::CameraServerOptions {
                worker_path,
                origin: [0.0; 3],
                zenoh: config.clone(),
            };
            let application = match &mode {
                CameraOutputMode::Scalar => gz_camera_output::CameraServer::new_with_server_session(
                    simulation, world, options, config, budget, &camera_options,
                )?,
                CameraOutputMode::Mixed => gz_camera_output::CameraServer::new_mixed_pair_with_server_session(
                    simulation, world, options, config, budget, &camera_options,
                )?,
                CameraOutputMode::Rgbd => gz_camera_output::CameraServer::new_synchronized_rgbd_pair_with_server_session(
                    simulation, world, options, config, budget, &camera_options,
                )?,
                CameraOutputMode::XyzRgb(cloud) => gz_camera_output::CameraServer::new_synchronized_rgbd_pair_with_xyz_rgb_cloud_and_server_session(
                    simulation, world, options, config, budget, &camera_options, cloud,
                )?,
            };
            return Ok(if application.has_camera_output() {
                Self::Camera {
                    application: Box::new(application),
                    options: Box::new(camera_options),
                    backpressured: false,
                    mode,
                }
            } else {
                Self::Headless(Box::new(application.into_server()))
            });
        }
        #[cfg(not(feature = "rgb-camera"))]
        debug_assert!(
            worker.is_none() && matches!(mode, CameraOutputMode::Scalar),
            "feature checked before loading"
        );
        Ok(Self::Headless(Box::new(Server::new(
            simulation, world, options, budget,
        )?)))
    }

    fn server(&self) -> &Server {
        match self {
            Self::Headless(server) => server,
            #[cfg(feature = "rgb-camera")]
            Self::Camera { application, .. } => application.server(),
        }
    }

    fn server_mut(&mut self) -> &mut Server {
        match self {
            Self::Headless(server) => server,
            #[cfg(feature = "rgb-camera")]
            Self::Camera { application, .. } => application.server_mut(),
        }
    }

    fn tick(&mut self) -> Result<gz_sim_core::UpdateInfo, Box<dyn Error>> {
        match self {
            Self::Headless(server) => {
                server
                    .prepare_io()
                    .map_err(|error| super::with_fault(server.simulation(), error))?;
                server
                    .tick()
                    .map_err(|error| super::with_fault(server.simulation(), error))
            }
            #[cfg(feature = "rgb-camera")]
            Self::Camera {
                application,
                options,
                backpressured,
                mode,
            } => {
                let info = match mode {
                    CameraOutputMode::XyzRgb(cloud) => {
                        application.tick_with_xyz_rgb_cloud(options, cloud)
                    }
                    _ => application.tick(options),
                }
                .map_err(|error| super::with_fault(application.server().simulation(), error))?;
                // A wire reset can be accepted at the end of this committed
                // tick. The next iteration must prepare that reset before any
                // camera operation; capture correctly refuses unprepared IO.
                if application.server().io_preparation_required() {
                    return Ok(info);
                }
                // Physics is already committed. Busy affects output only: never
                // retry tick or request the same acquisition in this iteration.
                let captures =
                    if matches!(mode, CameraOutputMode::Rgbd | CameraOutputMode::XyzRgb(_)) {
                        vec![(None, application.capture_synchronized_rgbd())]
                    } else {
                        application
                            .capture_all()
                            .map_err(|error| {
                                super::with_fault(application.server().simulation(), error)
                            })?
                            .into_iter()
                            .map(|capture| (Some(capture.sensor_id), capture.result))
                            .collect()
                    };
                let mut busy = false;
                let mut failure = None;
                // All owners were visited before these results are interpreted.
                for (camera, capture) in captures {
                    match capture {
                        Ok(_) => {}
                        Err(gz_camera_output::CameraServerError::Camera(
                            gz_camera_output::CameraOutputError::Busy,
                        )) => busy = true,
                        Err(error) => {
                            failure.get_or_insert((camera, error));
                        }
                    }
                }
                if let Some((camera, error)) = failure {
                    let sim = application.server().simulation();
                    let name = camera
                        .and_then(|id| gz_sim_core::entity_by_id(sim.world(), id))
                        .and_then(|entity| sim.world().get::<gz_sim_scene::Name>(entity));
                    return Err(match name {
                        Some(name) => super::with_fault(sim, format!("camera {}: {error}", name.0)),
                        None => super::with_fault(sim, error),
                    });
                }
                if busy && !*backpressured {
                    eprintln!(
                        "camera output backpressure: bounded worker busy; simulation continues"
                    );
                }
                *backpressured = busy;
                Ok(info)
            }
        }
    }

    fn into_simulation(self) -> Simulation {
        match self {
            Self::Headless(server) => (*server).into_simulation(),
            #[cfg(feature = "rgb-camera")]
            Self::Camera { application, .. } => (*application).into_simulation(),
        }
    }
}

/// Playback uses the same termination owner and local viewer IO, without loading
/// SDF or constructing Simulation, Server, Zenoh, physics or sensor resources.
pub fn replay(path: &std::path::Path, port: u16) -> Result<(), Box<dyn Error>> {
    replay_with_http_port(path, port, None)
}

pub fn replay_with_http_port(
    path: &std::path::Path,
    port: u16,
    http_port: Option<u16>,
) -> Result<(), Box<dyn Error>> {
    if let Some(port) = http_port {
        super::web::OriginPolicy::selected(port)?;
    }
    let termination = Termination::install()?;
    match http_port {
        Some(http_port) => {
            super::web::replay_with_http_port(path, port, &termination.requested, http_port)?
        }
        None => super::web::replay(path, port, &termination.requested)?,
    }
    Ok(())
}

pub struct ViewerOptions {
    pub port: Option<u16>,
    pub lifecycle_sdf: Option<sdformat::Sdf>,
    pub recording_path: Option<PathBuf>,
}

#[derive(Default)]
pub struct CameraOptions {
    pub worker: Option<PathBuf>,
    pub mixed_pair: bool,
}

/// Explicit synchronized camera mode. Existing independent camera
/// option literals and entry points retain their behavior.
pub struct SynchronizedCameraOptions {
    pub worker: PathBuf,
    /// Absolute canonical topic for the six-field organized cloud. None keeps
    /// synchronized RGB/depth image and calibration output only.
    pub xyz_rgb_topic: Option<String>,
}

enum CameraSelection {
    Independent(CameraOptions),
    Synchronized(SynchronizedCameraOptions),
}

// This small selection is retained only for an admitted camera runtime. In a
// build without camera support, synchronized intent is refused before world IO.
enum CameraOutputMode {
    Scalar,
    Mixed,
    #[cfg(feature = "rgb-camera")]
    Rgbd,
    #[cfg(feature = "rgb-camera")]
    XyzRgb(Box<gz_camera_output::XyzRgbCloudOptions>),
}

impl CameraSelection {
    fn into_parts(self) -> Result<(Option<PathBuf>, CameraOutputMode), Box<dyn Error>> {
        match self {
            Self::Independent(options) => Ok((
                options.worker,
                if options.mixed_pair {
                    CameraOutputMode::Mixed
                } else {
                    CameraOutputMode::Scalar
                },
            )),
            Self::Synchronized(options) => {
                #[cfg(feature = "rgb-camera")]
                {
                    let mode = options
                        .xyz_rgb_topic
                        .map_or(CameraOutputMode::Rgbd, |topic| {
                            CameraOutputMode::XyzRgb(Box::new(
                                gz_camera_output::XyzRgbCloudOptions {
                                    topic,
                                    max_message_bytes: NonZeroUsize::new(16 * 1024 * 1024)
                                        .expect("fixed bounded cloud envelope"),
                                },
                            ))
                        });
                    Ok((Some(options.worker), mode))
                }
                #[cfg(not(feature = "rgb-camera"))]
                {
                    let _ = options;
                    Err("synchronized cameras require a build with the rgb-camera feature".into())
                }
            }
        }
    }
}

/// Prints each warning at once, as only so many are kept.
struct Reporting(gz_assets::LocalResources);

impl sdformat::ResourceResolver for Reporting {
    fn resolve(&self, uri: &str, parent: &str) -> Result<sdformat::Resource, String> {
        let resource = self.0.resolve(uri, parent);
        for warning in self.0.take_warnings().map_err(|error| error.to_string())? {
            eprintln!("resource warning: {warning:?}");
        }
        resource
    }
}

impl gz_sim_scene::ModelResources for Reporting {
    fn locate_meshes(&self, models: &mut [sdformat::Model]) {
        self.0.locate_meshes(models);
    }
}

/// Files of a world's inputs, one [`gz_sim_server::TimedInput`] a line, and what its inputs
/// may name.
#[derive(Default)]
pub struct InputOptions {
    /// Finds the files that created models name.
    pub resources: Option<gz_assets::LocalResources>,
    /// Write each input that takes effect here, over nothing that exists.
    pub record: Option<PathBuf>,
    /// Apply the inputs in this file, each on the step it names.
    pub replay: Option<PathBuf>,
}

/// Inputs being written, as they take effect.
struct InputRecording {
    file: Option<File>,
    replayed: Option<u64>,
}

impl InputRecording {
    /// Read the inputs to replay and open the file to record to.
    fn start(options: &InputOptions, server: &mut Server) -> Result<Self, Box<dyn Error>> {
        let mut replayed = None;
        if let Some(path) = &options.replay {
            let mut given = 0;
            for (index, line) in std::fs::read_to_string(path)?.lines().enumerate() {
                let input = line
                    .parse()
                    .map_err(|error| format!("{} line {}: {error}", path.display(), index + 1))?;
                server.schedule_input(input);
                given += 1;
            }
            replayed = Some(given);
        }
        let file = options.record.as_ref().map(File::create_new).transpose()?;
        if file.is_some() {
            server.record_inputs();
        }
        Ok(Self { file, replayed })
    }

    fn write(&mut self, server: &mut Server) -> io::Result<()> {
        if let Some(file) = &mut self.file {
            let mut lines = Vec::new();
            for input in server.take_recorded_inputs() {
                writeln!(lines, "{input}")?;
            }
            file.write_all(&lines)?;
        }
        Ok(())
    }

    /// Say how the replay went, since another world refuses inputs quietly.
    fn report(&self, server: &Server) {
        if let Some(given) = self.replayed {
            let counters = server.counters();
            let applied = counters.scheduled_inputs_applied;
            let refused = counters.scheduled_inputs_rejected;
            let left = given - applied - refused;
            eprintln!("replayed inputs: {applied} applied, {refused} refused, {left} not reached");
        }
    }
}

/// Run, recording the world's inputs or replaying them.
#[allow(clippy::too_many_arguments)]
pub fn run_with_inputs(
    simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera: CameraOptions,
    inputs: InputOptions,
    viewer: ViewerOptions,
    http_port: Option<u16>,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    run_selected_camera_http_port(
        simulation,
        world,
        running,
        iterations,
        CameraSelection::Independent(camera),
        inputs,
        viewer,
        http_port,
    )
}

pub fn run(
    simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera_worker: Option<PathBuf>,
    viewer: ViewerOptions,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    run_with_camera(
        simulation,
        world,
        running,
        iterations,
        CameraOptions {
            worker: camera_worker,
            mixed_pair: false,
        },
        viewer,
    )
}

pub fn run_with_camera(
    simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera: CameraOptions,
    viewer: ViewerOptions,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    run_with_camera_http_port(simulation, world, running, iterations, camera, viewer, None)
}

pub fn run_with_camera_http_port(
    simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera: CameraOptions,
    viewer: ViewerOptions,
    http_port: Option<u16>,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    run_selected_camera_http_port(
        simulation,
        world,
        running,
        iterations,
        CameraSelection::Independent(camera),
        InputOptions::default(),
        viewer,
        http_port,
    )
}

/// Run the installed synchronized RGBD/XYZ+RGB workflow on the same live-loop,
/// viewer and termination owners as the existing camera modes.
pub fn run_with_synchronized_camera_http_port(
    simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera: SynchronizedCameraOptions,
    viewer: ViewerOptions,
    http_port: Option<u16>,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    run_selected_camera_http_port(
        simulation,
        world,
        running,
        iterations,
        CameraSelection::Synchronized(camera),
        InputOptions::default(),
        viewer,
        http_port,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_selected_camera_http_port(
    mut simulation: Simulation,
    world: &str,
    running: bool,
    iterations: u64,
    camera: CameraSelection,
    mut inputs: InputOptions,
    viewer: ViewerOptions,
    http_port: Option<u16>,
) -> Result<(Simulation, u64), Box<dyn Error>> {
    if let Some(port) = http_port {
        super::web::OriginPolicy::selected(port)?;
    }
    let termination = Termination::install()?;
    let ViewerOptions {
        port: web_viewer,
        lifecycle_sdf,
        recording_path,
    } = viewer;
    // Validate the wall-clock range before creating workers or advancing physics.
    let step = simulation.step_duration();
    let factor = gz_sim_scene::declared_real_time_factor(&simulation);
    let period = wall_period(step, factor)?;
    Instant::now()
        .checked_add(period)
        .ok_or_else(|| io::Error::other("real-time update period exceeds wall-clock range"))?;
    simulation.set_paused(!running);
    let mut runtime = Runtime::new(simulation, world, camera)?;
    runtime.server_mut().prepare_run(Duration::from_secs(5))?;
    if let Some(resources) = inputs.resources.take() {
        runtime.server_mut().set_resources(Reporting(resources));
    }
    let mut inputs = InputRecording::start(&inputs, runtime.server_mut())?;
    let mut viewer = web_viewer
        .map(|port| match (http_port, lifecycle_sdf.as_ref()) {
            (Some(http_port), sdf) => super::web::Bridge::with_http_port(
                runtime.server().simulation(),
                world,
                port,
                sdf,
                recording_path.as_deref(),
                http_port,
            ),
            (None, Some(sdf)) => match recording_path.as_deref() {
                Some(path) => super::web::Bridge::new_recording(
                    runtime.server().simulation(),
                    world,
                    port,
                    sdf,
                    path,
                ),
                None => super::web::Bridge::new_with_lifecycle(
                    runtime.server().simulation(),
                    world,
                    port,
                    sdf,
                ),
            },
            (None, None) => super::web::Bridge::new(runtime.server().simulation(), world, port),
        })
        .transpose()?;
    if let Some(viewer) = &viewer {
        runtime.server_mut().add_create_check(viewer.check(world));
    }
    let mut completed = 0_u64;
    while !termination.requested() && (iterations == 0 || completed < iterations) {
        let started = Instant::now();
        let controls = viewer
            .as_mut()
            .map(|viewer| viewer.controls(runtime.server_mut()))
            .unwrap_or_default();
        runtime.server_mut().set_lidar_viewer_interest(
            viewer
                .as_ref()
                .is_some_and(|viewer| viewer.scan_interested()),
        );
        let ticked = runtime.tick();
        inputs.write(runtime.server_mut())?;
        let info = ticked?;

        if let Some(viewer) = &mut viewer {
            viewer.apply_lifecycle(runtime.server_mut(), world)?;
            viewer.publish(runtime.server().simulation(), world, controls)?;
        }
        if !info.dt.is_zero() {
            // Overflow would need 2^64 advancing ticks.
            completed += 1;
        }
        if iterations != 0 && completed == iterations {
            break;
        }
        let delay = if info.paused {
            POLL_INTERVAL
        } else {
            wall_period(step, runtime.server().real_time_factor())?
        };
        let deadline = started
            .checked_add(delay)
            .ok_or_else(|| io::Error::other("real-time update deadline overflow"))?;
        termination.wait_until(deadline);
    }
    if let Some(viewer) = &mut viewer {
        viewer.finish_recording(runtime.server().simulation(), world)?;
    }
    inputs.report(runtime.server());
    Ok((runtime.into_simulation(), completed))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_selection_preserves_independent_defaults_and_explicit_modes() {
        let (worker, mode) = CameraSelection::Independent(CameraOptions::default())
            .into_parts()
            .unwrap();
        assert!(worker.is_none());
        assert!(matches!(mode, CameraOutputMode::Scalar));
        let worker_path = PathBuf::from("/nonexistent/r14-worker");
        let (worker, mode) = CameraSelection::Independent(CameraOptions {
            worker: Some(worker_path.clone()),
            mixed_pair: true,
        })
        .into_parts()
        .unwrap();
        assert_eq!(worker, Some(worker_path.clone()));
        assert!(matches!(mode, CameraOutputMode::Mixed));
        let selected = |xyz_rgb_topic| {
            CameraSelection::Synchronized(SynchronizedCameraOptions {
                worker: worker_path.clone(),
                xyz_rgb_topic,
            })
            .into_parts()
        };
        #[cfg(feature = "rgb-camera")]
        {
            let (worker, mode) = selected(None).unwrap();
            assert_eq!(worker, Some(worker_path.clone()));
            assert!(matches!(mode, CameraOutputMode::Rgbd));
            let (worker, mode) = selected(Some("/r14/points".into())).unwrap();
            assert_eq!(worker, Some(worker_path));
            let CameraOutputMode::XyzRgb(cloud) = mode else {
                panic!("cloud mode missing")
            };
            assert_eq!(cloud.topic, "/r14/points");
            assert_eq!(cloud.max_message_bytes.get(), 16 * 1024 * 1024);
        }
        #[cfg(not(feature = "rgb-camera"))]
        {
            for topic in [None, Some("/r14/points".into())] {
                assert_eq!(
                    selected(topic).err().unwrap().to_string(),
                    "synchronized cameras require a build with the rgb-camera feature"
                );
            }
        }
    }

    #[test]
    fn pacing_preserves_simulation_step_and_checks_invalid_wall_periods() {
        let step = Duration::from_millis(2);
        assert_eq!(wall_period(step, 1.0).unwrap(), step);
        assert_eq!(wall_period(step, 0.5).unwrap(), Duration::from_millis(4));
        assert_eq!(wall_period(step, 2.0).unwrap(), Duration::from_millis(1));
        assert_eq!(wall_period(step, 0.0).unwrap(), Duration::ZERO);
        assert_eq!(wall_period(step, -0.0).unwrap(), Duration::ZERO);
        for factor in [
            -1.0,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
            f64::MIN_POSITIVE,
            f64::MAX,
        ] {
            assert!(wall_period(step, factor).is_err(), "{factor}");
        }
    }
}
