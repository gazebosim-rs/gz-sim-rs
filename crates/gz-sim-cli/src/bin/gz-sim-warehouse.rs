// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Bounded warehouse mission and exact trace comparison.
use clap::{Parser, Subcommand};
use std::path::PathBuf;
#[derive(Parser)]
#[command(about = "Deliver warehouse payloads, reset and reproduce the mission")]
struct Args {
    #[command(subcommand)]
    command: Command,
}
#[derive(Subcommand)]
enum Command {
    /// Run two robots twice across reset; preserve recordings and applied inputs.
    Run {
        output: PathBuf,
        #[arg(long)]
        commands: Option<PathBuf>,
        #[arg(long)]
        blocked: bool,
    },
    /// Report the first differing simulation step and field (nonzero when different).
    Compare { expected: PathBuf, actual: PathBuf },
}
fn main() -> gz_sim_cli::warehouse_run::Result<()> {
    match Args::parse().command {
        Command::Run {
            output,
            commands,
            blocked,
        } => gz_sim_cli::warehouse_run::run(
            &output,
            &gz_sim_cli::warehouse_run::commands(commands.as_deref())?,
            blocked,
        ),
        Command::Compare { expected, actual } => {
            if let Some(difference) = gz_sim_cli::warehouse_run::compare(&expected, &actual)? {
                println!("{}", serde_json::to_string_pretty(&difference)?);
                return Err("mission traces differ".into());
            }
            println!("Mission traces match exactly.");
            Ok(())
        }
    }
}
