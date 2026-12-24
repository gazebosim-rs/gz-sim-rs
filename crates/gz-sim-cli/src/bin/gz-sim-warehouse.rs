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
    /// Follow bounded waypoint routes twice, with sensed obstacle waiting and reset.
    Navigate {
        output: PathBuf,
        #[arg(long, default_value = "clear", value_parser = ["clear", "temporary", "permanent"])]
        scenario: String,
        #[arg(long)]
        routes: Option<PathBuf>,
    },
    /// Coordinate two robots across a shared aisle, recording both reset epochs.
    Traffic {
        output: PathBuf,
        #[arg(long, default_value = "clear", value_parser = ["clear", "temporary", "permanent"])]
        scenario: String,
    },
    /// Execute a bounded delivery shift, including physical return jobs and reset.
    Shift {
        output: PathBuf,
        #[arg(long, default_value = "clear", value_parser = ["clear", "temporary", "permanent", "inside"])]
        scenario: String,
        /// Versioned job document; its scenario must match --scenario.
        #[arg(long)]
        jobs: Option<PathBuf>,
    },
    /// Report the first differing simulation step and field (nonzero when different).
    Compare {
        expected: PathBuf,
        actual: PathBuf,
        /// Admit the longer, bounded navigation trace instead of a v2.3 timeline.
        #[arg(long)]
        navigation: bool,
        /// Compare the longer shared-aisle trace, including reservations and yielding.
        #[arg(long, conflicts_with = "navigation")]
        traffic: bool,
        /// Compare complete delivery-shift observations.
        #[arg(long, conflicts_with_all = ["navigation", "traffic"])]
        shift: bool,
    },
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
        Command::Navigate {
            output,
            scenario,
            routes,
        } => {
            use gz_sim_cli::warehouse_navigation::Scenario;
            let scenario = match scenario.as_str() {
                "temporary" => Scenario::Temporary,
                "permanent" => Scenario::Permanent,
                _ => Scenario::Clear,
            };
            gz_sim_cli::navigation_run::run(
                &output,
                scenario,
                &gz_sim_cli::navigation_run::routes(routes.as_deref())?,
            )
        }
        Command::Traffic { output, scenario } => {
            use gz_sim_cli::warehouse_traffic::Scenario;
            let scenario = match scenario.as_str() {
                "temporary" => Scenario::Temporary,
                "permanent" => Scenario::Permanent,
                _ => Scenario::Clear,
            };
            gz_sim_cli::traffic_run::run(&output, scenario)
        }
        Command::Shift {
            output,
            scenario,
            jobs,
        } => {
            use gz_sim_cli::warehouse_shift::Scenario;
            let scenario = match scenario.as_str() {
                "temporary" => Scenario::Temporary,
                "permanent" => Scenario::Permanent,
                "inside" => Scenario::Inside,
                _ => Scenario::Clear,
            };
            let config = gz_sim_cli::shift_run::config(jobs.as_deref(), scenario)?;
            gz_sim_cli::shift_run::run(&output, &config)
        }
        Command::Compare {
            expected,
            actual,
            navigation,
            traffic,
            shift,
        } => {
            let difference = if shift {
                gz_sim_cli::shift_run::compare(&expected, &actual)?
            } else if traffic {
                gz_sim_cli::traffic_run::compare(&expected, &actual)?
            } else if navigation {
                gz_sim_cli::navigation_run::compare(&expected, &actual)?
            } else {
                gz_sim_cli::warehouse_run::compare(&expected, &actual)?
            };
            if let Some(difference) = difference {
                println!("{}", serde_json::to_string_pretty(&difference)?);
                return Err("mission traces differ".into());
            }
            println!("Mission traces match exactly.");
            Ok(())
        }
    }
}
