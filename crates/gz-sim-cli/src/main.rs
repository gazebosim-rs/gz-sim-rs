// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use gz_sim_cli::{live, with_fault};

use clap::Parser;

use gz_sim_core::Simulation;
use gz_sim_scene::{
    EntityKind, MapSlice, Name, PhysicsEngine, StateDifference, WorldPose, first_state_difference,
    occupancy_map, write_state,
};
use std::{
    error::Error,
    fs::File,
    io::{self, BufReader, BufWriter, Write},
    num::NonZeroU64,
    path::{Path, PathBuf},
    process::ExitCode,
    time::Duration,
};

/// Where --export-map cuts the world, in metres.
#[derive(clap::Args)]
struct MapArgs {
    /// Height of the middle of the slab. Whatever touches the slab is occupied.
    #[arg(long, default_value_t = MapSlice::default().height, allow_negative_numbers = true, requires = "export_map")]
    map_height: f64,
    /// Half the slab's thickness.
    #[arg(long, default_value_t = MapSlice::default().half_thickness, requires = "export_map")]
    map_half_thickness: f64,
    /// Side of a cell.
    #[arg(long, default_value_t = MapSlice::default().resolution, requires = "export_map")]
    map_resolution: f64,
    /// Free margin around everything the slab cuts.
    #[arg(long, default_value_t = MapSlice::default().padding, requires = "export_map")]
    map_padding: f64,
}

impl MapArgs {
    fn export(
        &self,
        simulation: &gz_sim_core::Simulation,
        to: &Path,
    ) -> Result<(), Box<dyn Error>> {
        let map = occupancy_map(
            simulation,
            &MapSlice {
                height: self.map_height,
                half_thickness: self.map_half_thickness,
                resolution: self.map_resolution,
                padding: self.map_padding,
            },
        )?;
        std::fs::create_dir_all(to)?;
        std::fs::write(to.join("map.pgm"), map.pgm())?;
        std::fs::write(to.join("map.yaml"), map.yaml("map.pgm"))?;
        Ok(())
    }
}

/// Run a supported SDF world or explicitly selected URDF model.
#[derive(Parser)]
#[command(name = "gz-sim-rs", version)]
struct Args {
    /// Local SDF world file/directory, Fuel world URL, explicit URDF file with --urdf, recording with --replay, or state log with --compare-state-log.
    file: PathBuf,
    /// Import the locked, bounded URDF subset; ordinary SDF and includes stay SDF-only.
    #[arg(long, conflicts_with_all = ["replay", "web_lifecycle"])]
    urdf: bool,
    /// Additional resource roots, appended after environment roots.
    #[arg(long)]
    resource_path: Vec<PathBuf>,
    /// Fuel cache root for worlds and model includes.
    #[arg(long)]
    fuel_cache_path: Option<PathBuf>,
    /// Download the Fuel world and model includes the cache misses; otherwise a miss fails.
    #[arg(long)]
    fuel_download: bool,
    #[arg(long, default_value = "67108864")]
    max_xml_bytes: NonZeroU64,
    /// Fail loading if resource warnings exceed this budget.
    #[arg(long, default_value_t = 1024)]
    max_resource_warnings: usize,
    #[arg(long, default_value = "rapier", value_parser = parse_engine, conflicts_with = "replay")]
    physics_engine: PhysicsEngine,
    /// Resolve friction at each contact point in local Rapier or local multi-fidelity.
    #[arg(long, conflicts_with = "replay")]
    rapier_per_point_friction: bool,
    /// Resolve cold isolated cylinder-cap impacts against fixed finite box faces in local Rapier.
    #[arg(long, conflicts_with = "replay")]
    rapier_axial_cap_impact: bool,
    /// Use a 120 Hz fixed-body contact response in local multi-fidelity physics (default 60 Hz).
    #[arg(long, conflicts_with = "replay")]
    stiff_static_contacts: bool,
    /// Collide with the convex hulls of the meshes of moving links in local multi-fidelity physics.
    #[arg(long, conflicts_with = "replay")]
    convex_hulls: bool,
    /// Use SDFormat friction for omitted collision surfaces in the local CPU engine.
    #[arg(long, conflicts_with = "replay")]
    sdf_default_friction: bool,
    /// Explicit Vulkan hardware selector for the optional gpu-batch physics engine.
    #[arg(long, conflicts_with = "replay")]
    gpu_adapter: Option<String>,
    /// Trusted local GPU process. Defaults to the sibling gz_pair_worker executable for resident GPU worlds.
    #[arg(long, conflicts_with = "replay")]
    physics_worker: Option<PathBuf>,
    #[arg(long, default_value = "default")]
    world: String,
    /// Advancing steps: offline default 1000; server default 0 means unlimited.
    #[arg(long)]
    iterations: Option<u64>,
    /// Publish clock, poses and IMU, and accept remote world controls.
    #[arg(short = 's', long)]
    server: bool,
    /// Start the server running instead of paused.
    #[arg(short = 'r', long, requires = "server")]
    run: bool,
    /// Write the world's occupancy map, map.pgm and map.yaml, to this directory and exit.
    #[arg(long, value_name = "DIRECTORY", conflicts_with_all = ["server", "run", "web_viewer", "camera_worker", "record_scene", "iterations", "replay"])]
    export_map: Option<PathBuf>,
    #[command(flatten)]
    map: MapArgs,
    /// Override the SDF physics step, in nanoseconds.
    #[arg(long)]
    step_ns: Option<NonZeroU64>,
    /// Seed of the sensor and odometry noise. The same seed gives each the same
    /// sequence of noise; a reset starts it again.
    #[arg(long, default_value_t = 0, conflicts_with = "replay")]
    seed: u64,
    /// Serve one local gzweb-rs WebSocket client; default HTTP ports are 8080, 8081 and 8082.
    #[arg(long, requires = "server", value_parser = clap::value_parser!(u16).range(1..))]
    web_viewer: Option<u16>,
    /// Admit only this loopback HTTP Origin port for WebSocket and visual assets.
    #[arg(long, requires = "web_viewer", value_parser = clap::value_parser!(u16).range(1024..))]
    web_http_port: Option<u16>,
    /// Enable bounded local template spawn/remove and entity-state editing.
    /// Camera-owned scene mutation requires a later renderer admission phase.
    #[arg(long, requires = "web_viewer", conflicts_with = "camera_worker")]
    web_lifecycle: bool,
    /// Record admitted scene/poses and committed browser controls into a new local directory.
    #[arg(long, requires = "web_lifecycle", conflicts_with_all = ["replay", "camera_worker"])]
    record_scene: Option<PathBuf>,
    /// Write each input that changes the world, with the step it takes effect on, to this new file.
    #[arg(
        long,
        value_name = "FILE",
        requires = "server",
        conflicts_with = "camera_worker"
    )]
    record_inputs: Option<PathBuf>,
    /// Apply the inputs a run recorded, each on its step, to repeat that run.
    #[arg(
        long,
        value_name = "FILE",
        requires = "server",
        conflicts_with = "camera_worker"
    )]
    replay_inputs: Option<PathBuf>,
    /// Present a finalized local recording read-only; no native world is created.
    #[arg(long, requires = "web_viewer", conflicts_with_all = ["web_lifecycle", "camera_worker", "record_inputs", "replay_inputs", "run", "iterations", "step_ns", "resource_path", "fuel_cache_path", "fuel_download"])]
    replay: bool,
    /// Trusted absolute offscreen worker executable (requires the rgb-camera build feature).
    #[arg(long, requires = "server")]
    camera_worker: Option<PathBuf>,
    /// Explicitly run one RGB and one depth camera with independent outputs.
    #[arg(long, requires = "camera_worker", conflicts_with = "camera_rgbd_pair")]
    camera_mixed_pair: bool,
    /// Explicitly run one co-located synchronized RGB and depth pair.
    #[arg(long, requires = "camera_worker", conflicts_with_all = ["camera_mixed_pair", "web_lifecycle", "record_scene", "replay"])]
    camera_rgbd_pair: bool,
    /// Publish an organized six-field XYZ+RGB cloud from the same RGBD capture.
    #[arg(long, requires = "camera_rgbd_pair", conflicts_with_all = ["camera_mixed_pair", "web_lifecycle", "record_scene", "replay"])]
    camera_xyzrgb_topic: Option<String>,
    /// Write what moves, at the start and as the run goes, to a new file.
    #[arg(long, value_name = "LOG", conflicts_with_all = ["server", "replay"])]
    state_log: Option<PathBuf>,
    /// Steps between the states written; the last one always is.
    #[arg(
        long,
        value_name = "STEPS",
        default_value = "1",
        requires = "state_log"
    )]
    state_log_every: NonZeroU64,
    /// Compare FILE, a state log, with this one instead of running a world.
    /// Names the first step and value that differ, and then fails.
    #[arg(long, value_name = "LOG", conflicts_with_all = ["server", "replay", "urdf", "state_log"])]
    compare_state_log: Option<PathBuf>,
}

/// Step `count` times, writing the state to a new file at `path` before the
/// first step, after every `every`th and after the last.
fn step_logged(
    simulation: &mut Simulation,
    count: u64,
    path: &Path,
    every: NonZeroU64,
) -> Result<(), Box<dyn Error>> {
    let named = |error: io::Error| format!("state log {}: {error}", path.display());
    let mut log = BufWriter::new(File::create_new(path).map_err(named)?);
    write_state(simulation, &mut log).map_err(named)?;
    let mut left = count;
    while left > 0 {
        let steps = left.min(every.get());
        // What was written before a fault is flushed as the log closes.
        simulation
            .step_exact(steps)
            .map_err(|error| with_fault(simulation, error))?;
        write_state(simulation, &mut log).map_err(named)?;
        left -= steps;
    }
    Ok(log.flush().map_err(named)?)
}

/// Fail with where the state logs at `paths` first differ.
fn compare_state_logs(paths: [&Path; 2]) -> Result<(), Box<dyn Error>> {
    let open = |path: &Path| {
        let file = File::open(path);
        let file = file.map_err(|error| format!("state log {}: {error}", path.display()))?;
        Ok::<_, String>(BufReader::new(file))
    };
    let [first, second] = paths;
    let difference = first_state_difference(open(first)?, open(second)?)?;
    let Some(StateDifference { step, lines }) = difference else {
        println!("no difference");
        return Ok(());
    };
    let [a, b] = lines.map(|line| line.unwrap_or_else(|| "(the log ends)".into()));
    let at = if step.is_empty() {
        "before any common step".into()
    } else {
        format!("at step {step} (epoch, ns)")
    };
    let (first, second) = (first.display(), second.display());
    Err(format!("the runs differ {at}\n{first}: {a}\n{second}: {b}").into())
}

/// Accepts short names and the upstream `gz sim --physics-engine` plugin names.
fn parse_engine(value: &str) -> Result<PhysicsEngine, String> {
    match value {
        "rapier" => Ok(PhysicsEngine::Rapier),
        "tpe" | "gz-physics-tpe-plugin" => Ok(PhysicsEngine::Tpe),
        "multifidelity" => Ok(PhysicsEngine::MultiFidelity),
        "gpu-batch" => Ok(PhysicsEngine::GpuBatch),
        _ => Err("expected rapier, tpe, multifidelity, or gpu-batch".into()),
    }
}

fn run(args: Args) -> Result<(), Box<dyn Error>> {
    if let Some(other) = &args.compare_state_log {
        return compare_state_logs([&args.file, other]);
    }
    let engine = args.physics_engine;
    if args.urdf && !args.file.is_file() {
        return Err("--urdf requires an explicit local file".into());
    }
    if args.rapier_per_point_friction && !engine.supports_per_point_friction() {
        return Err(
            "--rapier-per-point-friction requires local Rapier or local multi-fidelity".into(),
        );
    }
    if args.replay {
        if args.world != "default" {
            return Err("--replay accepts the recorded default world".into());
        }
        return match args.web_http_port {
            None => live::replay(
                &args.file,
                args.web_viewer.expect("clap requires viewer for replay"),
            ),
            Some(http_port) => live::replay_with_http_port(
                &args.file,
                args.web_viewer.expect("clap requires viewer for replay"),
                Some(http_port),
            ),
        };
    }
    if args.record_scene.is_some() && args.world != "default" {
        return Err("--record-scene requires the admitted default viewer world".into());
    }
    if args.web_lifecycle
        && !matches!(
            args.physics_engine,
            PhysicsEngine::Rapier | PhysicsEngine::MultiFidelity | PhysicsEngine::GpuBatch
        )
    {
        return Err(
            "--web-lifecycle requires the Rapier, multifidelity, or gpu-batch physics engine"
                .into(),
        );
    }
    #[cfg(not(feature = "rgb-camera"))]
    if args.camera_worker.is_some() {
        return Err("--camera-worker requires a build with the rgb-camera feature".into());
    }
    let mut roots = Vec::new();
    for variable in ["SDF_PATH", "GZ_SIM_RESOURCE_PATH"] {
        if let Some(value) = std::env::var_os(variable) {
            for path in std::env::split_paths(&value).filter(|path| !path.as_os_str().is_empty()) {
                if !roots.contains(&path) {
                    roots.push(path);
                }
            }
        }
    }
    for path in args.resource_path {
        if !roots.contains(&path) {
            roots.push(path);
        }
    }
    let mut resolver =
        gz_assets::LocalResources::new(std::env::current_dir()?, roots, args.max_xml_bytes.get())?;
    let mut fuel = gz_fuel_tools::ClientConfig::default();
    if let Some(path) = args.fuel_cache_path {
        fuel.cache_location = path;
    }
    let fuel = gz_fuel_tools::FuelClient::new(fuel);
    resolver = if args.fuel_download {
        resolver.with_downloading_fuel(fuel)
    } else {
        resolver.with_cached_fuel(fuel)
    };
    resolver.set_warning_limit(args.max_resource_warnings);
    let loaded = (|| -> Result<_, Box<dyn Error>> {
        let resource = resolver.read_world(&args.file)?;
        let mut noise_seed = [0; 32];
        noise_seed[..8].copy_from_slice(&args.seed.to_le_bytes());
        let options = gz_sim_scene::WorldLoadOptions {
            engine,
            step: args.step_ns.map(|step| Duration::from_nanos(step.get())),
            noise_seed,
            gpu_worker: args.physics_worker.as_deref(),
        };
        // Scene features may also be enabled by another workspace consumer.
        #[allow(clippy::needless_update)]
        let runtime = gz_sim_scene::WorldRuntimeOptions {
            rapier_per_point_friction: args.rapier_per_point_friction,
            rapier_axial_cap_impact: args.rapier_axial_cap_impact,
            stiff_static_contacts: args.stiff_static_contacts,
            convex_hulls: args.convex_hulls,
            sdf_default_friction: args.sdf_default_friction,
            gpu_adapter: args.gpu_adapter.as_deref(),
            mesh_resources: Some(&resolver),
            ..Default::default()
        };
        let loader = if args.urdf {
            gz_sim_scene::load_urdf_world_with_runtime
        } else {
            gz_sim_scene::load_world_with_runtime
        };
        let simulation = loader(
            &resource.xml,
            &resource.canonical_uri,
            &args.world,
            &resolver,
            options,
            runtime,
        )?;
        let lifecycle_sdf = if args.web_lifecycle {
            let mut sdf = sdformat::load_str(&resource.xml, &resource.canonical_uri, &resolver)?;
            for world in &mut sdf.worlds {
                resolver.locate_meshes(&mut world.models);
            }
            Some(sdf)
        } else {
            None
        };
        Ok((simulation, lifecycle_sdf))
    })();
    for warning in resolver.take_warnings()? {
        eprintln!("resource warning: {warning:?}");
    }
    let (mut simulation, lifecycle_sdf) = loaded?;
    if let Some(directory) = args.export_map {
        return args.map.export(&simulation, &directory);
    }
    let iterations = if args.server {
        let viewer = live::ViewerOptions {
            port: args.web_viewer,
            lifecycle_sdf,
            recording_path: args.record_scene,
        };
        let result = if args.camera_rgbd_pair {
            live::run_with_synchronized_camera_http_port(
                simulation,
                &args.world,
                args.run,
                args.iterations.unwrap_or(0),
                live::SynchronizedCameraOptions {
                    worker: args.camera_worker.expect("clap requires the camera worker"),
                    xyz_rgb_topic: args.camera_xyzrgb_topic,
                },
                viewer,
                args.web_http_port,
            )
        } else {
            live::run_with_inputs(
                simulation,
                &args.world,
                args.run,
                args.iterations.unwrap_or(0),
                live::CameraOptions {
                    worker: args.camera_worker,
                    mixed_pair: args.camera_mixed_pair,
                },
                live::InputOptions {
                    resources: Some(resolver),
                    record: args.record_inputs,
                    replay: args.replay_inputs,
                },
                viewer,
                args.web_http_port,
            )
        }?;
        simulation = result.0;
        result.1
    } else {
        let count = args.iterations.unwrap_or(1000);
        if let Some(path) = &args.state_log {
            step_logged(&mut simulation, count, path, args.state_log_every)?;
        } else {
            simulation
                .step_exact(count)
                .map_err(|error| with_fault(&simulation, error))?;
        }
        count
    };
    let elapsed = simulation.elapsed().as_nanos();
    let mut poses = simulation
        .world_mut()
        .query::<(&Name, &WorldPose, &EntityKind)>()
        .iter(simulation.world())
        .filter(|(_, _, kind)| **kind == EntityKind::Link)
        .map(|(name, pose, _)| (name.0.clone(), pose.translation))
        .collect::<Vec<_>>();
    poses.sort_by(|a, b| a.0.cmp(&b.0));
    let mut output = io::stdout().lock();
    writeln!(output, "simulation_ns={elapsed} iterations={}", iterations)?;
    for (name, [x, y, z]) in poses {
        writeln!(output, "{name} {x} {y} {z}")?;
    }
    for (name, body) in gz_sim_scene::deformable::bodies(&simulation) {
        let particles = body.particles();
        let min_z = particles
            .iter()
            .map(|p| p.position[2])
            .fold(f64::INFINITY, f64::min);
        writeln!(
            output,
            "deformable {name} particles={} min_z={min_z}",
            particles.len()
        )?;
    }
    Ok(())
}

fn main() -> ExitCode {
    match run(Args::parse()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
#[path = "../tests/private/recording_cli.rs"]
mod recording_cli_tests;

#[cfg(test)]
#[path = "../tests/private/rgbd_cli.rs"]
mod rgbd_cli_tests;
