// Copyright (C) 2026 Open Source Robotics Foundation
// SPDX-License-Identifier: Apache-2.0
//! Runtime and recorded-scene export shared by the CLI and offline examples.
#[cfg(feature = "distributed-physics")]
mod grasp_placement;
pub mod live;
#[cfg(feature = "distributed-physics")]
pub use grasp_placement::{parse_grasp_fleet_placement, parse_grasp_placement};
mod operator_checkpoint;
pub use operator_checkpoint::OperatorCheckpoint;
mod web;

use std::error::Error;
pub use web::parked::ParkedFence;
pub use web::recording::{EXPORT_ASSET_PREFIX, export_archive, export_archive_at};
pub use web::{ArchiveVisuals, primitive_frame};

/// Reports the failed system's own diagnostic, such as a physics engine error,
/// instead of the generic terminal step error that wraps it.
pub fn with_fault(
    simulation: &gz_sim_core::Simulation,
    error: impl Into<Box<dyn Error>>,
) -> Box<dyn Error> {
    match simulation.fault() {
        Some(fault) => fault.to_string().into(),
        None => error.into(),
    }
}

/// Write the state of a completed durable session command and make delivery errors visible.
#[cfg(feature = "distributed-physics")]
pub fn write_session_report(report: &serde_json::Value) -> std::io::Result<()> {
    use std::io::{self, Write};
    let mut stdout = io::stdout().lock();
    serde_json::to_writer(&mut stdout, report)
        .map_err(io::Error::from)
        .and_then(|()| stdout.write_all(b"\n"))
        .and_then(|()| stdout.flush())
        .map_err(|error| io::Error::new(
            error.kind(),
            format!("command completed but its report could not be written; inspect the saved session before retrying: {error}"),
        ))
}
