// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
use clap::Parser;
use gz_mcap::{Options, Recorder, record};
use gz_sim_server::ServerOptions;
use signal_hook::consts::{SIGHUP, SIGINT, SIGTERM};
use std::{
    env,
    error::Error,
    fs::File,
    io::BufWriter,
    path::PathBuf,
    process::ExitCode,
    sync::{Arc, atomic::AtomicBool},
};
use zenoh::Wait;

/// Record Gazebo topics to an MCAP file until interrupted; a second interrupt
/// stops at once. Finds them as other Gazebo programs do, by GZ_PARTITION and
/// ZENOH_CONFIG.
#[derive(Parser)]
#[command(name = "gz-mcap", version)]
struct Args {
    /// The file to write, which must not exist.
    output: PathBuf,
    /// A topic, or several as a Zenoh key expression such as `/world/**`.
    #[arg(long = "topic", default_value = "/**")]
    topics: Vec<String>,
    /// Messages waiting to be written beyond this size are lost, and counted.
    #[arg(long, default_value_t = 256 << 20)]
    max_queued_bytes: usize,
}

fn run(args: Args) -> Result<(), Box<dyn Error + Send + Sync>> {
    let server = ServerOptions::from_env()?;
    let options = Options::new(&server, &args.topics, args.max_queued_bytes)?;
    let config = match env::var_os("ZENOH_CONFIG") {
        Some(path) => zenoh::Config::from_file(&path)
            .map_err(|error| format!("ZENOH_CONFIG {}: {error}", path.display()))?,
        None => zenoh::Config::default(),
    };
    let session = zenoh::open(config).wait()?;
    let stop = Arc::new(AtomicBool::new(false));
    for signal in [SIGHUP, SIGINT, SIGTERM] {
        // In this order, only a second signal exits at once.
        signal_hook::flag::register_conditional_shutdown(signal, 1, Arc::clone(&stop))?;
        signal_hook::flag::register(signal, Arc::clone(&stop))?;
    }
    let recorder = Recorder::new(BufWriter::new(File::create_new(&args.output)?))?;
    let (file, summary) = record(&session, &options, recorder, &stop)?;
    file.into_inner()?.sync_all()?;
    println!(
        "{} messages written, {} dropped, {} refused",
        summary.written, summary.dropped, summary.refused
    );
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
